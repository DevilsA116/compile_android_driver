/*
 * xie_mem.c — 内存读写引擎
 *
 * ===================== 两条路径 =====================
 *
 * 旧路径（v4 保留）：access_process_vm()
 *   一次调用搬一个条目。内核侧大致是：
 *       get_task_mm() -> get_user_pages_remote(1 页) -> memcpy 到内核缓冲
 *       -> put_page() -> mmput()
 *   代价：
 *     - 每页一次页表遍历（4MB 的读 = 1024 次页表遍历）
 *     - 每个条目一次 get_task_mm/mmput（task_lock 往返）
 *     - 数据经内核 bounce buffer 中转，多一次完整拷贝
 *
 * 新路径（快速路径）：批量 GUP + 直接拷贝
 *   - 一次 GUP 把连续区间一次 pin 住，页表遍历从 N 次降到 1 次
 *   - 整批共用一个 mm 引用
 *   - 匿名页直接从 pinned page 拷到用户缓冲，省掉 bounce 中转
 *
 * 两条路径结果必须完全一致。PARANOID 模式每次两条都跑并对拍，
 * 不一致就用旧路径的结果并计数 —— 这是给真机上的自检手段。
 *
 * ===================== v6 相对 v5 的三处硬改动 =====================
 *
 * (1) 复合页（THP）下的"槽 <-> 页"对应关系，v5 是错的。
 *
 *     v5 假设"GUP 返回的第 i 个页 = 第 i 个 4KB 槽"。
 *     但内核的 GUP 遇到 THP 时，返回的是复合页的 head，并且**跳过整个
 *     复合页**继续往后 pin。返回的页数因此比请求的槽数少，后面所有槽位
 *     全部错位 —— 读出来的是别的页的内容。
 *
 *     举个能打中的例子：一条 run = [普通页][THP 512 槽][普通页]
 *     GUP 返回 3 个页：[普通页][THP head][THP 之后的普通页]
 *     v5 会把第 3 个返回页当成"第 3 个槽"，
 *     而真正的第 3 个槽在 THP 里面 —— 内容完全不对。
 *
 *     v6 的做法：GUP 之后自己按返回顺序推算槽位游标。
 *       普通页       -> 游标 +1
 *       复合页 head  -> 游标 += 该复合页从当前 va 起还覆盖多少个槽
 *     推出来的槽表 slotmap[槽] = 真实的页下标，一一对应，不会错位。
 *     推不出来（复合页比 2MB 还大、不是匿名页、遇到 tail 页）就整条 run
 *     放弃快速路径，退回旧路径。慢可以，错不行。
 *
 * (2) 写路径默认走旧路径。
 *
 *     旧路径（access_process_vm + FOLL_WRITE）会触发正常的写缺页处理，
 *     COW 语义和 v4 逐字节一致。
 *     快速路径是直接往 pinned 页里写：用户缓冲非法时 copy_from_user 可能
 *     已经写了一部分，目标内存就留下了半截写入 —— 和 v4 不等价。
 *     所以 AUTO 模式下写走旧路径，读走快速路径。
 *     想用快速写，显式切到 FAST 模式（先在 PARANOID 下验证过再用）。
 *
 * (3) 固定开销砍到最低。
 *     - 单条请求：页数不多时全走栈，一次 kmalloc 都不用（ESP 读一个
 *       float 就是这种情况）
 *     - 批量请求：所有小数组合并成一次分配，每波再合并成一次分配
 *     - 统计：波内累加，一次 atomic64_add
 *     - 旧路径的 bounce buffer 按需分配，小的用栈
 *
 * ===================== 为什么不做页缓存 =====================
 *
 * 翻译缓存能省掉页表遍历，但进程随时可能 munmap/mremap/brk，
 * 缓存里的"地址 -> 页"映射会过期，读到旧数据，表现为画框飘。
 * 这是对的，不是错的优化，不碰。
 *
 * 快速路径省的是每次调用的固定开销：
 *   页表遍历（连续区间 1 次 vs N 次）、get_task_mm/mmput（整批 1 次 vs 每条 1 次）、
 *   bounce 中转（0 次 vs 1 次）。这些是实打实的，不影响正确性。
 *
 * ===================== 复合页（THP）处理 =====================
 *
 * 目标进程的内存可能是 2MB 的 THP。这时：
 *   - 落在复合页中间的虚拟地址，pinned page 是复合页的 head，
 *     head 的内核地址是复合页第一页的地址，
 *     所以"虚拟地址 -> 内核地址"不能简单加页内偏移。
 *   - 需要知道复合页由几个 4KB 构成页拼成。
 *
 * 做法：靠 PG_tail 从 head 往后扫（内核分配复合页时，除 head 外每页带 PG_tail），
 * 扫出几页就是几页。复合页的虚拟地址按自身大小对齐，
 * 所以复合页内偏移 = va & (comp_size - 1)。
 *
 * 任何一步不确定（不是匿名页 / head 的内核地址为空 / 扫不满 / 地址没对齐）
 * 一律放弃快速路径，退回旧路径。慢可以，错不行。
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/sched.h>
#include <linux/sched/mm.h>
#include <linux/mm.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/highmem.h>
#include <linux/atomic.h>

#include "xie_internal.h"

#ifndef CONFIG_XIE_FAST
#define CONFIG_XIE_FAST 1
#endif

/* 小于等于这个字节数的东西用栈上缓冲当 bounce，省一次 kmalloc */
#define XIE_STACK_BOUNCE 256U

/* ===================== 基础校验 ===================== */

/*
 * 地址合法性：
 *   - size 非零，且不超过单条上限
 *   - addr + size 不溢出
 *   - addr >= PAGE_SIZE，避开 NULL 页（崩在 NULL 上比返回错误难查得多）
 *   - addr + size <= TASK_SIZE
 */
int xie_addr_ok(xie_u64 addr, xie_u32 size)
{
	xie_u64 end;

	if (size == 0)
		return 0;
	if (size > XIE_MAX_XFER)
		return 0;

	end = addr + (xie_u64)size;
	if (end < addr)			/* 溢出 */
		return 0;
	if (addr < PAGE_SIZE)		/* NULL 页 */
		return 0;
	if (end > (xie_u64)TASK_SIZE)	/* 越过用户空间 */
		return 0;

	return 1;
}

/* ===================== 模式决策 ===================== */

/*
 * 这个模式/方向下要不要走快速路径。
 *
 * v6 的关键改动：AUTO 模式下写不走快速路径（COW 语义必须和 v4 一致）。
 * FAST / PARANOID 模式下写也走快速路径 —— 这两个模式本来就是用来
 * 验证快速路径的，不是生产用的。
 */
int xie_want_fast(int mode, int is_write)
{
	if (mode == XIE_MODE_LEGACY)
		return 0;
#if !CONFIG_XIE_FAST
	return 0;
#else
	if (is_write)
		return (mode == XIE_MODE_FAST || mode == XIE_MODE_PARANOID);
	return 1;
#endif
}

/* ===================== 复合页支持 ===================== */

/*
 * 从复合页的 head 往后扫，数出它由几个 4KB 构成页拼成。
 * 内核分配复合页（__GFP_COMP）时 head 带 PG_head，其余每页带 PG_tail。
 * 普通页走这里返回 1。
 *
 * 2MB 的 THP = head + 511 个 tail，第一个不属于它的页在下标 512 处，
 * 所以扫描必须能走到 k == 512 才能判定"扫完了"。
 * （v5 这里写的是 k < 512，差一，正好 2MB 的 THP 会被误判成扫不满，
 *   于是所有 THP 区域都走不了快速路径 —— 白白浪费了这条优化。）
 *
 * 扫不满说明这个复合页比 2MB 还大（hugetlb 的 1GB 页就是这种）。
 * 返回 0，调用方必须放弃快速路径 —— 按 2MB 算会读到隔壁的
 * 物理页，那是真的内存破坏。
 */
static xie_u32 xie_comp_pages(struct page *head)
{
	xie_u32 k;

	for (k = 1; k <= XIE_MAX_COMP_PAGES; k++) {
		struct page *p = nth_page(head, k);
		if (!PageTail(p))
			break;
	}
	if (k > XIE_MAX_COMP_PAGES)
		return 0;	/* 扫不满：比 2MB 还大，不能用 */

	return k;
}

/*
 * 把目标进程的虚拟地址 va 映射到内核地址。
 *
 *   pg     va 所在的 pinned page（可能是复合页的 head，也可能是
 *          被拆开的 THP 里的某一块）
 *   va     目标虚拟地址
 *   kaddr  出参：va 对应的内核地址
 *   avail  出参：从 va 起，在这一块（普通页或复合页）内还剩多少字节
 *                 可读可写。拷贝长度绝不能超过它，否则会写穿到相邻的
 *                 物理页上 —— 那是实打实的内存破坏。
 *
 * 返回 0 成功，-ENOTSUPP 表示这个页用不了快速路径（应退回旧路径）。
 */
static int xie_map_va(struct page *pg, xie_u64 va, void **kaddr, xie_u32 *avail)
{
	struct page *head;
	xie_u32 ncomp;
	xie_u64 comp_sz, off;
	void *base;

	/* 复合页中间的块 -> 找到 head */
	if (PageTail(pg))
		head = compound_head(pg);
	else
		head = pg;

	if (!head)
		return -ENOTSUPP;

	/* 只处理匿名页。文件映射页（.text/.rodata）走旧路径，
	 * 那部分读取量很小，不值得为它冒风险。 */
	if (!PageAnon(head))
		return -ENOTSUPP;

	if (!PageHead(head)) {
		/* 普通 4KB 页 */
		base = page_address(head);
		if (!base)
			return -ENOTSUPP;
		off = va & (PAGE_SIZE - 1);
		*kaddr = (void *)((unsigned long)base + (unsigned long)off);
		*avail = (xie_u32)(PAGE_SIZE - off);
		return 0;
	}

	/* 复合页 */
	ncomp = xie_comp_pages(head);
	if (!ncomp)
		return -ENOTSUPP;

	comp_sz = (xie_u64)ncomp << PAGE_SHIFT;
	base = page_address(head);
	if (!base)
		return -ENOTSUPP;

	/*
	 * 复合页的内核地址必须按自身大小对齐。
	 * 不对齐就说明 head->virtual 不是我们以为的那个东西
	 * （理论上不该发生），宁可不走快速路径，也不用一个可疑的地址去 memcpy。
	 */
	if (((unsigned long)base & (unsigned long)(comp_sz - 1)) != 0)
		return -ENOTSUPP;

	/*
	 * 复合页的虚拟地址按自身大小对齐（2MB 的 THP 落在 2MB 边界上）。
	 * 被拆开时拆出来的块也在 head_va + k*PAGE_SIZE 处。
	 * 所以 va 在复合页内的偏移 = va & (comp_sz - 1)。
	 */
	off = va & (comp_sz - 1);
	*kaddr = (void *)((unsigned long)base + (unsigned long)off);
	*avail = (xie_u32)(comp_sz - off);
	return 0;
}

/* ===================== 旧路径（access_process_vm） ===================== */

static int xie_legacy_entry(struct task_struct *tsk, xie_u64 src, xie_u64 dst,
			     xie_u32 size, int is_write, void *bounce)
{
	int n;

	if (is_write) {
		if (copy_from_user(bounce, (void __user *)(unsigned long)dst, size))
			return -EFAULT;
		n = access_process_vm(tsk, (unsigned long)src, bounce,
				      (int)size, FOLL_WRITE);
		if (n <= 0)
			return -EFAULT;
		return n;
	}

	n = access_process_vm(tsk, (unsigned long)src, bounce, (int)size, 0);
	if (n <= 0)
		return -EFAULT;
	if (copy_to_user((void __user *)(unsigned long)dst, bounce, (unsigned long)n))
		return -EFAULT;
	return n;
}

/*
 * 单条旧路径搬运。小的用栈上 bounce，大的才 kmalloc。
 */
static int xie_legacy_one(struct task_struct *tsk, xie_u64 src, xie_u64 dst,
			   xie_u32 size, int is_write)
{
	unsigned char stack_buf[XIE_STACK_BOUNCE];
	void *bounce = stack_buf;
	void *heap = NULL;
	int r;

	if (size > XIE_STACK_BOUNCE) {
		heap = kmalloc((size_t)size, GFP_KERNEL);
		if (!heap)
			return -ENOMEM;
		bounce = heap;
	}

	r = xie_legacy_entry(tsk, src, dst, size, is_write, bounce);

	kfree(heap);
	return r;
}

/* ===================== 页计划 ===================== */

struct xie_sortent {
	xie_u32 idx;		/* 原条目下标 */
	xie_u64 first_pfn;	/* 首地址所在页号 */
	xie_u64 last_pfn;	/* 末地址所在页号 */
	xie_u32 run;		/* 所属 run */
	xie_u32 off;		/* 在 run 内的槽偏移 */
};

struct xie_run {
	xie_u64 first_pfn;
	xie_u32 npages;		/* 期望槽数 */
	xie_u32 got;		/* 实际 pin 到的页数 */
	xie_u32 page_base;	/* 在 pages[] 里的起始下标 */
	xie_u32 slot_base;	/* 在 slotmap[] 里的起始下标 */
	xie_u32 nslots;		/* 真正覆盖的槽数 */
};

/*
 * 建页计划（第一步）：按首地址排序，把地址连续或重叠的条目合并成 run。
 * 一次 GUP 覆盖一个 run，页表遍历从 N 次降到 1 次。
 */
static void xie_plan_runs(const xie_u64 *addrs, const xie_u32 *sizes,
			   const xie_u32 *ents, xie_u32 nent,
			   struct xie_sortent *se, struct xie_run *runs,
			   xie_u32 *nruns)
{
	xie_u32 i, k, nr = 0;

	for (i = 0; i < nent; i++) {
		xie_u64 s = addrs[ents[i]];
		xie_u64 e = s + sizes[ents[i]] - 1;

		se[i].idx = ents[i];
		se[i].first_pfn = s >> PAGE_SHIFT;
		se[i].last_pfn = e >> PAGE_SHIFT;
	}

	/*
	 * 按精确地址排序（插入排序，条目数 <= 256，够用）。
	 * 必须按精确地址而不是页号：同一页内的条目如果只按页号排，
	 * 它们的相对顺序是原数组顺序，不保证地址递增，
	 * 后面的重叠检测就会漏判。
	 */
	for (i = 1; i < nent; i++) {
		struct xie_sortent tmp = se[i];

		k = i;
		while (k > 0 && addrs[se[k - 1].idx] > addrs[tmp.idx]) {
			se[k] = se[k - 1];
			k--;
		}
		se[k] = tmp;
	}

	/* 合并成 run */
	for (i = 0; i < nent; i++) {
		if (nr == 0) {
			runs[nr].first_pfn = se[i].first_pfn;
			runs[nr].npages = (xie_u32)(se[i].last_pfn - se[i].first_pfn + 1);
			runs[nr].got = 0;
			runs[nr].page_base = 0;
			runs[nr].slot_base = 0;
			runs[nr].nslots = 0;
			nr++;
		} else {
			struct xie_run *r = &runs[nr - 1];
			xie_u64 rlast = r->first_pfn + r->npages - 1;

			/* 重叠或相邻 -> 并进当前 run */
			if (se[i].first_pfn <= rlast + 1) {
				xie_u64 nlast = (se[i].last_pfn > rlast) ?
						se[i].last_pfn : rlast;
				r->npages = (xie_u32)(nlast - r->first_pfn + 1);
			} else {
				runs[nr].first_pfn = se[i].first_pfn;
				runs[nr].npages = (xie_u32)(se[i].last_pfn - se[i].first_pfn + 1);
				runs[nr].got = 0;
				runs[nr].page_base = 0;
				runs[nr].slot_base = 0;
				runs[nr].nslots = 0;
				nr++;
			}
		}
		se[i].run = nr - 1;
	}
	*nruns = nr;
}

/*
 * 建页计划（第二步）：给每个 run 分配页数组/槽表里的下标，
 * 并把每个条目的槽区间写进 ep。
 */
static void xie_plan_entries(const xie_u64 *addrs, const xie_u32 *sizes,
			      struct xie_sortent *se, xie_u32 nent,
			      struct xie_run *runs, xie_u32 nruns,
			      struct xie_ent_page *ep)
{
	xie_u32 i, pbase = 0, sbase = 0;

	/*
	 * 注意是按 **run** 累加，不是按条目。
	 * 一个 run 里可能有几十个条目，按条目累加会让下标错位，
	 * 写页数组时直接越界 —— 那是实打实的内核内存破坏。
	 */
	for (i = 0; i < nruns; i++) {
		runs[i].page_base = pbase;
		runs[i].slot_base = sbase;
		pbase += runs[i].npages;
		sbase += runs[i].npages;
	}

	for (i = 0; i < nent; i++) {
		struct xie_run *r = &runs[se[i].run];
		xie_u32 idx = se[i].idx;

		se[i].off = (xie_u32)(se[i].first_pfn - r->first_pfn);
		ep[idx].run_va = r->first_pfn << PAGE_SHIFT;
		ep[idx].slot_base = r->slot_base;
		ep[idx].first_slot = se[i].off;
		ep[idx].nslots = 0;
		ep[idx].count = (xie_u32)(se[i].last_pfn - se[i].first_pfn + 1);
		ep[idx].pinned = 0;
	}
}

/* ===================== 槽表重建（v6 的核心修正） ===================== */

/*
 * GUP 之后重建"槽 <-> 页"的真实对应关系。
 *
 *   pages    本 run 的页数组起点（pages[j] 是第 j 个返回页）
 *   page_base 该 run 在波内 pages[] 里的起始下标（写进槽表的是绝对下标）
 *   got      GUP 实际返回的页数
 *   npages   该 run 期望的槽数
 *   run_va   该 run 的起始虚拟地址
 *   slotmap  输出：槽号 -> pages[] 绝对下标
 *
 * 返回 0 成功（*nslots_out = 覆盖的槽数）；-1 表示这条 run 用不了快速路径。
 *
 * 核心：按返回顺序自己推算槽位游标。
 *   普通页       -> 游标 +1
 *   复合页 head  -> 游标 += 该复合页从当前 va 起还覆盖多少个 4KB 槽
 *
 * 推不出来（复合页比 2MB 还大、复合页不是匿名页、返回了 tail 页）
 * 一律返回 -1，整条 run 退回旧路径。
 */
static int xie_build_slotmap(struct page **pages, xie_u32 page_base,
			     xie_u32 got, xie_u32 npages, xie_u64 run_va,
			     xie_u32 *slotmap, xie_u32 *nslots_out)
{
	xie_u32 j, slot = 0;

	for (j = 0; j < got; j++) {
		struct page *pg = pages[j];
		xie_u32 nslots = 1;

		if (PageHead(pg)) {
			xie_u32 ncomp;
			xie_u64 comp_sz, off, va;

			/* 非匿名的复合页推不出偏移，放弃 */
			if (!PageAnon(pg))
				return -1;

			ncomp = xie_comp_pages(pg);
			if (!ncomp)
				return -1;

			comp_sz = (xie_u64)ncomp << PAGE_SHIFT;
			va = run_va + ((xie_u64)slot << PAGE_SHIFT);
			off = va & (comp_sz - 1);
			nslots = (xie_u32)((comp_sz - off) >> PAGE_SHIFT);
			if (!nslots)
				nslots = 1;
		} else if (PageTail(pg)) {
			/*
			 * 正常情况下 GUP 对复合页返回的是 head。
			 * 见到 tail 说明有没预料到的行为，放弃这条 run。
			 */
			return -1;
		}

		while (nslots-- > 0 && slot < npages) {
			slotmap[slot] = page_base + j;
			slot++;
		}
	}

	*nslots_out = slot;
	return 0;
}

/* ===================== chunk 生成与合并 ===================== */

/*
 * 为一个条目生成拷贝片段。
 * 返回 0 成功，-ENOTSUPP 表示这个条目走不了快速路径。
 */
static int xie_build_chunks(xie_u64 src, xie_u64 dst, xie_u32 size,
			     const struct xie_ent_page *ep,
			     struct page **pages, const xie_u32 *slotmap,
			     struct xie_chunk *chunks,
			     xie_u32 max_chunks, xie_u32 *nchunks)
{
	xie_u64 va = src;
	xie_u32 remaining = size;

	while (remaining) {
		struct page *pg;
		void *ka;
		xie_u32 avail, len, slot;
		xie_u64 page_va;

		page_va = va & ~(PAGE_SIZE - 1);
		slot = (xie_u32)((page_va - ep->run_va) >> PAGE_SHIFT);
		if (slot >= ep->nslots)
			return -ENOTSUPP;

		/* 槽 -> 真实页下标（槽表保证了不会错位） */
		pg = pages[slotmap[ep->slot_base + slot]];
		if (xie_map_va(pg, va, &ka, &avail) != 0)
			return -ENOTSUPP;

		len = (remaining < avail) ? remaining : avail;
		if (*nchunks >= max_chunks)
			return -ENOTSUPP;

		chunks[*nchunks].kaddr = ka;
		chunks[*nchunks].dst = dst;
		chunks[*nchunks].len = len;
		(*nchunks)++;

		va += len;
		dst += len;
		remaining -= len;
	}

	return 0;
}

/*
 * 合并相邻片段：源地址连续且目标地址连续时合成一次拷贝。
 * 典型收益：读一个结构体里的 32 个 float，它们在同一个页里，
 * 目标缓冲也连续 —— 32 次 copy_to_user 变成 1 次。
 */
static void xie_merge_chunks(struct xie_chunk *c, xie_u32 *n)
{
	xie_u32 i, out = 0;

	for (i = 0; i < *n; i++) {
		if (out > 0) {
			struct xie_chunk *p = &c[out - 1];
			struct xie_chunk *q = &c[i];

			if ((unsigned long)p->kaddr + p->len == (unsigned long)q->kaddr &&
			    p->dst + p->len == q->dst) {
				p->len += q->len;
				continue;
			}
		}
		c[out++] = c[i];
	}
	*n = out;
}

/* ===================== 单条搬运（零分配快路径） ===================== */

/*
 * 单条请求专用。ESP 读一个 float 就是这种：
 * 4 字节、1 个页、一次 ioctl。
 *
 * 页数 <= XIE_STACK_PAGES 时，页数组、槽表、chunk 表都放栈上 ——
 * 整条路径一次 kmalloc 都不用。超过才去堆上借。
 */
static int xie_xfer_single(struct task_struct *tsk, struct mm_struct *mm,
			   int is_write, xie_u64 addr, xie_u64 buf,
			   xie_u32 size, xie_s32 *done, int mode,
			   int *used_fast)
{
	struct page *stack_pages[XIE_STACK_PAGES];
	xie_u32 stack_slot[XIE_STACK_PAGES];
	struct xie_chunk stack_chunks[XIE_STACK_PAGES];
	struct page **pages = stack_pages;
	xie_u32 *slotmap = stack_slot;
	struct xie_chunk *chunks = stack_chunks;
	void *heap = NULL;
	struct xie_ent_page ep;
	/* v6.2 修复（P1-1）：页号必须用 u64。原来用 u32 截断，48 位 VA 内核上
	 * 地址 ≥2^44 时 GUP 会对错误地址 pin——静默读写错内存。批量路径
	 * （xie_plan_runs）本来就是 u64 页号，这里对齐。npages 差值有界，u32 安全。 */
	xie_u64 first_pfn, last_pfn;
	xie_u32 npages, nslots = 0, nchunks = 0;
	xie_u64 run_va;
	long got = 0;
	int use_fast, ok = 0;

	*done = -EINVAL;
	*used_fast = 0;

	if (!xie_addr_ok(addr, size))
		return 0;

	use_fast = xie_want_fast(mode, is_write);
	if (!use_fast) {
		*done = xie_legacy_one(tsk, addr, buf, size, is_write);
		return 0;
	}

	/* ---------------- 准备数组 ---------------- */
	first_pfn = addr >> PAGE_SHIFT;
	last_pfn = (addr + size - 1) >> PAGE_SHIFT;
	npages = last_pfn - first_pfn + 1;
	run_va = (xie_u64)first_pfn << PAGE_SHIFT;

	if (npages > XIE_STACK_PAGES) {
		size_t off_s, off_c;

		off_s = (npages * sizeof(struct page *) + 7) & ~(size_t)7;
		off_c = off_s + ((npages * sizeof(xie_u32) + 7) & ~(size_t)7);

		heap = kmalloc(off_c + (size_t)npages * sizeof(struct xie_chunk),
			       GFP_KERNEL);
		if (!heap)
			return -ENOMEM;

		pages = (struct page **)heap;
		slotmap = (xie_u32 *)((char *)heap + off_s);
		chunks = (struct xie_chunk *)((char *)heap + off_c);
	}

	memset(&ep, 0, sizeof(ep));
	ep.run_va = run_va;
	ep.slot_base = 0;
	ep.first_slot = 0;
	ep.nslots = 0;
	ep.count = npages;

	/* ---------------- pin ---------------- */
	{
		/* 6.6 已删除 FOLL_REMOTE：远程 GUP 由 get_user_pages_remote()
		 * 自身语义决定，目标 mm 已显式传入，不再需要该标志。 */
		unsigned int flags = 0;

		/*
		 * 写必须带 FOLL_WRITE：内核靠这个标志触发写缺页处理，
		 * 共享页才会先做 COW 再给回来。少了它就会直接写到共享页上，
		 * 把别的进程的数据改了 —— 那是最严重的一类破坏。
		 */
		if (is_write)
			flags |= FOLL_WRITE;

		/*
		 * locked 必须传 NULL。
		 *
		 * 6.6 的 get_user_pages_remote() 已去掉 task_struct 参数，签名是：
		 *     long get_user_pages_remote(struct mm_struct *mm,
		 *                                unsigned long start,
		 *                                unsigned long nr_pages,
		 *                                unsigned int gup_flags,
		 *                                struct page **pages, int *locked);
		 * 传 NULL 表示调用方没持有 mmap_lock，内核自己拿读锁；遇到需要
		 * 阻塞的缺页就返回已经 pin 到的部分页，我们按"没 pin 满"退回旧路径。
		 * 传非 NULL 的 locked 语义是"调用方已持锁并置 1"，这里不能传。
		 */
		got = get_user_pages_remote(mm, (unsigned long)run_va,
					     (unsigned long)npages, flags,
					     pages, NULL);
	}
	if (got > 0) {
		if (got > (long)npages)
			got = (long)npages;

		if (xie_build_slotmap(pages, 0, (xie_u32)got, npages, run_va,
				      slotmap, &nslots) == 0) {
			ep.nslots = nslots;
			ep.pinned = (nslots >= npages) ? 1 : 0;

			if (ep.pinned &&
			    xie_build_chunks(addr, buf, size, &ep, pages, slotmap,
					     chunks, npages, &nchunks) == 0) {
				xie_merge_chunks(chunks, &nchunks);

				/* ---------------- 执行拷贝 ----------------
				 * v6.2（P1-3）：快速写先整批校验用户缓冲可读，
				 * 再真正落笔。旧实现边写边验，用户缓冲非法时
				 * 目标内存留下半截写入且 done 报成功（协议注释
				 * 自认的坑）。多一次对用户缓冲的只读探测
				 *（copy_from_user 到 256B 栈缓冲分块扫一遍），
				 * 失败则整体退回旧路径，语义与 AUTO 一致。 */
				if (nchunks) {
					xie_u32 k;
					int copy_failed = 0;

					if (is_write) {
						unsigned char probe[XIE_STACK_BOUNCE];
						xie_u64 pend = (xie_u64)size;
						xie_u64 poff = 0;

						while (pend > 0) {
							xie_u32 chunk = (pend > XIE_STACK_BOUNCE)
									? XIE_STACK_BOUNCE
									: (xie_u32)pend;

							if (copy_from_user(probe,
								    (void __user *)(unsigned long)(buf + poff),
								    chunk)) {
								copy_failed = 1;
								break;
							}
							poff += chunk;
							pend -= chunk;
						}
					}

					for (k = 0; !copy_failed && k < nchunks; k++) {
						int r;

						if (is_write)
							r = copy_from_user(
								chunks[k].kaddr,
								(void __user *)(unsigned long)chunks[k].dst,
								chunks[k].len);
						else
							r = copy_to_user(
								(void __user *)(unsigned long)chunks[k].dst,
								chunks[k].kaddr,
								chunks[k].len);
						if (r) {
							copy_failed = 1;
							break;
						}
					}
					if (!copy_failed) {
						*done = (xie_s32)size;
						*used_fast = 1;
						ok = 1;
					}
				}
			}
		}
	}

	if (got > 0) {
		/* 4.19 没有 __put_user_pages，用 put_page 逐页释放 */
		int pi;
		for (pi = 0; pi < (int)got; pi++)
			put_page(pages[pi]);
	}
	kfree(heap);

	if (ok)
		return 0;

	/* ---------------- 快速路径没成 -> 旧路径 ---------------- */
	if (mode == XIE_MODE_FAST) {
		/* FAST 是覆盖率测试模式：搞不定就报 -EOPNOTSUPP，不静默退回 */
		*done = -EOPNOTSUPP;
		return 0;
	}

	*done = xie_legacy_one(tsk, addr, buf, size, is_write);
	return 0;
}

/* ===================== 批量搬运 ===================== */

/*
 * 一波（wave）的处理步骤：
 *   1. 建页计划：按地址排序 + 合并成 run
 *   2. pin：每条 run 一次 GUP，然后重建槽表
 *   3. 生成 chunk 并合并
 *   4. 执行拷贝
 *   5. 旧路径兜底
 *   6. paranoid 对拍
 *
 * 内存分配：每波一次（页数组 + 槽表 + chunk 表拼在一起）。
 * 小数组（ents/ep/se/runs/fast_used）整批一次。
 */
static int xie_process_wave(struct task_struct *tsk, struct mm_struct *mm,
			     int is_write, const xie_u64 *addrs,
			     const xie_u64 *bufs, const xie_u32 *sizes,
			     xie_s32 *done, int mode,
			     const xie_u32 *ents, xie_u32 nent,
			     struct xie_sortent *se, struct xie_run *runs,
			     struct xie_ent_page *ep, u8 *fast_used)
{
	struct page **pages = NULL;
	xie_u32 *slotmap = NULL;
	struct xie_chunk *chunks = NULL;
	void *heap = NULL;
	void *bounce = NULL;
	xie_u32 j, nruns = 0, npages = 0, nslots_total = 0, maxchunks = 0;
	xie_u32 maxsz = 0;
	int use_fast, wave_overlap = 0;
	int ret = 0;

	for (j = 0; j < nent; j++) {
		xie_u32 e = ents[j];
		if (sizes[e] > maxsz)
			maxsz = sizes[e];
	}

	/* ---------------- 建页计划 ---------------- */
	xie_plan_runs(addrs, sizes, ents, nent, se, runs, &nruns);
	xie_plan_entries(addrs, sizes, se, nent, runs, nruns, ep);

	for (j = 0; j < nruns; j++) {
		npages += runs[j].npages;
		nslots_total += runs[j].npages;
	}
	for (j = 0; j < nent; j++)
		maxchunks += ep[ents[j]].count + 1;
	if (maxchunks > XIE_MAX_CHUNKS)
		maxchunks = XIE_MAX_CHUNKS;

	/* ---------------- 重叠检测（只对写有意义） ---------------- */
	/*
	 * 同一波内条目地址重叠时，两条的先后顺序会影响写的结果。
	 * 为了和 v4 语义完全一致，这种波整体走旧路径。
	 * 读不受影响（每条读进自己的缓冲），所以只看写。
	 */
	if (is_write) {
		xie_u64 maxend = 0;

		for (j = 0; j < nent; j++) {
			xie_u32 ei = se[j].idx;
			xie_u64 s = addrs[ei];
			xie_u64 en = s + sizes[ei];

			if (j > 0 && s < maxend)
				wave_overlap = 1;
			if (en > maxend)
				maxend = en;
		}
	}

	use_fast = xie_want_fast(mode, is_write);
	if (wave_overlap)
		use_fast = 0;

	/* ---------------- 分配 ---------------- */
	if (use_fast) {
		size_t off_s, off_c;

		off_s = (npages * sizeof(struct page *) + 7) & ~(size_t)7;
		off_c = off_s + ((npages * sizeof(xie_u32) + 7) & ~(size_t)7);

		heap = kmalloc(off_c + (size_t)maxchunks * sizeof(struct xie_chunk),
			       GFP_KERNEL);
		if (!heap)
			return -ENOMEM;

		pages = (struct page **)heap;
		slotmap = (xie_u32 *)((char *)heap + off_s);
		chunks = (struct xie_chunk *)((char *)heap + off_c);
	}

	/* ---------------- pin ---------------- */
	if (use_fast) {
#if CONFIG_XIE_FAST
		unsigned int flags = 0;

		/* 6.6 无 FOLL_REMOTE；写必须 FOLL_WRITE 触发 COW，理由同上文 */
		if (is_write)
			flags |= FOLL_WRITE;

		for (j = 0; j < nruns; j++) {
			struct xie_run *r = &runs[j];
			long got;

			/* locked 传 NULL，理由同 xie_xfer_single 里那段注释；
			 * 6.6 的远程 GUP 不再接收 task_struct 参数 */
			got = get_user_pages_remote(mm,
						    (unsigned long)(r->first_pfn << PAGE_SHIFT),
						    (unsigned long)r->npages,
						    flags,
						    &pages[r->page_base], NULL);
			if (got <= 0) {
				r->got = 0;
				r->nslots = 0;
				continue;
			}
			if (got > (long)r->npages)
				got = (long)r->npages;
			r->got = (xie_u32)got;

			/* 重建槽表 */
			if (xie_build_slotmap(&pages[r->page_base], r->page_base,
					      r->got, r->npages,
					      r->first_pfn << PAGE_SHIFT,
					      &slotmap[r->slot_base],
					      &r->nslots) != 0)
				r->nslots = 0;
		}

		/* 条目的槽区间落到 run 上 */
		for (j = 0; j < nent; j++) {
			xie_u32 idx = se[j].idx;
			struct xie_run *r = &runs[se[j].run];

			ep[idx].slot_base = r->slot_base;
			ep[idx].nslots = r->nslots;
			ep[idx].pinned = (u8)((se[j].off + ep[idx].count <= r->nslots) ? 1 : 0);
		}
#else
		use_fast = 0;
#endif
	}

	/* ---------------- 快速路径：生成 chunk ---------------- */
	if (use_fast) {
		xie_u32 nchunks = 0;

		for (j = 0; j < nent; j++) {
			xie_u32 idx = ents[j];
			xie_u32 before = nchunks;

			if (!ep[idx].pinned)
				continue;
			if (xie_build_chunks(addrs[idx], bufs[idx],
					     sizes[idx], &ep[idx],
					     pages, slotmap,
					     chunks, maxchunks, &nchunks) != 0) {
				nchunks = before;
				continue;
			}
			fast_used[idx] = 1;
		}

		xie_merge_chunks(chunks, &nchunks);

		/* ---------------- 执行拷贝 ----------------
		 * v6.2（P1-3）：与单条路径同因——批量快速写先对全部用户
		 * 缓冲做只读预校验，非法缓冲整体退回旧路径，杜绝半截写入。
		 * 批量条目缓冲可能分散，逐条目逐块探一遍（bounced 栈缓冲）。 */
		{
			int copy_failed = 0;

			if (is_write) {
				unsigned char probe[XIE_STACK_BOUNCE];

				for (j = 0; j < nent && !copy_failed; j++) {
					xie_u32 idx = ents[j];
					xie_u64 pend = (xie_u64)sizes[idx];
					xie_u64 poff = 0;

					while (pend > 0) {
						xie_u32 chunk = (pend > XIE_STACK_BOUNCE)
								? XIE_STACK_BOUNCE
								: (xie_u32)pend;

						if (copy_from_user(probe,
							    (void __user *)(unsigned long)(bufs[idx] + poff),
							    chunk)) {
							copy_failed = 1;
							break;
						}
						poff += chunk;
						pend -= chunk;
					}
				}
			}

			for (j = 0; !copy_failed && j < nchunks; j++) {
				int r;

				if (is_write)
					r = copy_from_user(
						chunks[j].kaddr,
						(void __user *)(unsigned long)chunks[j].dst,
						chunks[j].len);
				else
					r = copy_to_user(
						(void __user *)(unsigned long)chunks[j].dst,
						chunks[j].kaddr,
						chunks[j].len);
				if (r) {
					copy_failed = 1;
					break;
				}
			}

			if (copy_failed) {
				/*
				 * 拷贝失败基本只可能是用户给的缓冲地址不合法。
				 * 这一波里所有走了快速路径的条目全部退回旧路径重做，
				 * 保证结果正确，顺序也回到 v4 语义。
				 */
				for (j = 0; j < nent; j++)
					fast_used[ents[j]] = 0;
			}
		}
	}

	/* ---------------- 旧路径兜底 ---------------- */
	{
		xie_u32 need_legacy = 0;

		for (j = 0; j < nent; j++) {
			xie_u32 idx = ents[j];

			if (fast_used[idx]) {
				done[idx] = (xie_s32)sizes[idx];
				continue;
			}
			need_legacy++;
		}

		if (need_legacy) {
			/*
			 * FAST 模式是"覆盖率测试"模式：
			 * 快速路径搞不定的条目直接报 -EOPNOTSUPP，
			 * 不静默退回旧路径。跑一遍就能看出
			 * 快速路径到底覆盖了多少。
			 * AUTO 才是生产用法（能走就走，走不了退回）。
			 */
			if (mode == XIE_MODE_FAST) {
				for (j = 0; j < nent; j++) {
					xie_u32 idx = ents[j];

					if (fast_used[idx])
						continue;
					done[idx] = -EOPNOTSUPP;
				}
			} else {
				/* bounce 按需分配：全走快速路径时一次都不分配 */
				if (!bounce) {
					bounce = kmalloc((size_t)maxsz, GFP_KERNEL);
					if (!bounce) {
						ret = -ENOMEM;
						goto out_pages;
					}
				}
				for (j = 0; j < nent; j++) {
					xie_u32 idx = ents[j];

					if (fast_used[idx])
						continue;
					done[idx] = xie_legacy_entry(tsk,
								       addrs[idx], bufs[idx],
								       sizes[idx],
								       is_write, bounce);
				}
			}
		}
	}

	/* ---------------- paranoid 对拍 ---------------- */
	if (mode == XIE_MODE_PARANOID && use_fast) {
		void *cmpbuf = NULL;

		if (!bounce) {
			bounce = kmalloc((size_t)maxsz, GFP_KERNEL);
			if (!bounce) {
				ret = -ENOMEM;
				goto out_pages;
			}
		}
		cmpbuf = kmalloc((size_t)maxsz, GFP_KERNEL);
		if (!cmpbuf) {
			ret = -ENOMEM;
			goto out_pages;
		}
		for (j = 0; j < nent; j++) {
			xie_u32 idx = ents[j];
			xie_u64 src = addrs[idx];
			xie_u64 dst = bufs[idx];
			xie_u32 sz = sizes[idx];
			int n;

			if (!fast_used[idx] || done[idx] <= 0)
				continue;

			/* 读回目标内容 */
			n = access_process_vm(tsk, (unsigned long)src,
					      bounce, (int)sz, 0);
			if (n != (int)sz)
				continue;

			if (copy_from_user(cmpbuf,
					   (void __user *)(unsigned long)dst,
					   sz))
				continue;

			if (memcmp(cmpbuf, bounce, sz)) {
				atomic64_inc(&xie_stat_mismatch);
				done[idx] = xie_legacy_entry(tsk, src, dst,
							     sz, is_write, bounce);
				fast_used[idx] = 0;
			}
		}
		kfree(cmpbuf);
	}

out_pages:
	/* ---------------- 放掉这一波 pin 的页 ----------------
	 * v6.2 修复（P0）：旧实现把 Σgot 当作 pages[] 的连续前缀长度逐个
	 * put_page。但 pages[] 按 page_base = 前序 run 的 npages 之和排布，
	 * 只要任一非末尾 run 部分 pin（0<got<npages，跨 VMA 边界/目标刚
	 * munmap 时的预期常态）或整段失败（got=0），[0, Σgot) 区间就会混入
	 * 未 pin 的陈旧槽：
	 *   1) put_page(陈旧指针) → 解引用垃圾页结构 → oops；
	 *      本机 panic_on_oops=1，直接整机重启（即"用一会儿毫无征兆重启"）。
	 *   2) 后段真实 pin 的页落在 [Σgot, Σnpages) 永不 put → 页引用泄漏。
	 * 正确做法：按 run 逐个释放自己的 got 页（page_base + pi）。
	 */
	if (pages) {
#if CONFIG_XIE_FAST
		{
			xie_u32 j2, pi;

			for (j2 = 0; j2 < nruns; j2++) {
				for (pi = 0; pi < runs[j2].got; pi++)
					put_page(pages[runs[j2].page_base + pi]);
			}
		}
#endif
	}

	kfree(heap);
	kfree(bounce);
	return ret;
}

/* ===================== 主流程 ===================== */

int xie_mem_xfer(struct task_struct *tsk, struct mm_struct *mm, int is_write,
		 const xie_u64 *addrs, const xie_u64 *bufs,
		 const xie_u32 *sizes, xie_s32 *done, xie_u32 count, int mode)
{
	struct xie_ent_page *ep = NULL;
	struct xie_sortent *se = NULL;
	struct xie_run *runs = NULL;
	xie_u32 *ents = NULL;
	u8 *fast_used = NULL;
	void *heap = NULL;
	xie_u32 nvalid = 0, i;
	xie_u64 total_bytes = 0;
	xie_u64 n_fast = 0, n_fallback = 0;
	int ret = 0;

	/* ---------------- 阶段 1：校验 ---------------- */
	for (i = 0; i < count; i++)
		done[i] = -EINVAL;

	/*
	 * 单条走零分配快路径：页数组、槽表、chunk 表都放栈上，
	 * 常见场景（读一个 float）一次 kmalloc 都不用。
	 */
	if (count == 1) {
		xie_s32 d = -EINVAL;
		int used_fast = 0;

		if (!xie_addr_ok(addrs[0], sizes[0]))
			return 0;

		ret = xie_xfer_single(tsk, mm, is_write, addrs[0], bufs[0],
				       sizes[0], &d, mode, &used_fast);
		done[0] = d;
		if (ret)
			return ret;
		if (d > 0) {
			atomic64_add((xie_u64)d, &xie_stat_bytes);
			if (used_fast)
				atomic64_inc(&xie_stat_fast_ok);
			else
				atomic64_inc(&xie_stat_fallback);
		}
		return 0;
	}

	/* ---------------- 批量：一次分配所有小数组 ---------------- */
	{
		size_t off_e, off_ep, off_se, off_r, off_f, total;

		off_e = 0;
		off_ep = (count * sizeof(xie_u32) + 7) & ~(size_t)7;
		off_se = off_ep + count * sizeof(struct xie_ent_page);
		off_r = off_se + count * sizeof(struct xie_sortent);
		off_f = off_r + count * sizeof(struct xie_run);
		total = off_f + count;

		heap = kmalloc(total, GFP_KERNEL);
		if (!heap)
			return -ENOMEM;

		ents = (xie_u32 *)((char *)heap + off_e);
		ep = (struct xie_ent_page *)((char *)heap + off_ep);
		se = (struct xie_sortent *)((char *)heap + off_se);
		runs = (struct xie_run *)((char *)heap + off_r);
		fast_used = (u8 *)((char *)heap + off_f);
		memset(fast_used, 0, count);
	}

	for (i = 0; i < count; i++) {
		if (!xie_addr_ok(addrs[i], sizes[i]))
			continue;
		ents[nvalid++] = i;
	}

	if (!nvalid) {
		kfree(heap);
		return 0;
	}

	/* ---------------- 阶段 2：分波处理 ---------------- */
	{
		xie_u32 start = 0;

		while (start < nvalid) {
			xie_u32 wave_end = start;
			xie_u32 est_pages = 0;
			int wave_ret;

			/*
			 * 组波：累计页数超上限就断开。
			 * 单条目最多 1024 页（4MB），永远装得下一波。
			 */
			while (wave_end < nvalid) {
				xie_u32 e = ents[wave_end];
				xie_u64 s = addrs[e];
				xie_u64 en = s + sizes[e] - 1;
				xie_u32 pgs = (xie_u32)((en >> PAGE_SHIFT) -
							(s >> PAGE_SHIFT) + 1);

				if (wave_end > start && est_pages + pgs > XIE_MAX_PAGES_PER_IO)
					break;
				est_pages += pgs;
				wave_end++;
			}

			wave_ret = xie_process_wave(tsk, mm, is_write, addrs, bufs,
						    sizes, done, mode,
						    &ents[start], wave_end - start,
						    se, runs, ep, fast_used);
			if (wave_ret) {
				ret = wave_ret;
				break;
			}

			start = wave_end;
		}
	}

	if (ret)
		goto out;

	/* ---------------- 统计：整批累加一次 ---------------- */
	for (i = 0; i < count; i++) {
		if (done[i] > 0)
			total_bytes += (xie_u64)done[i];
	}
	for (i = 0; i < count; i++) {
		if (done[i] <= 0)
			continue;
		if (fast_used[i])
			n_fast++;
		else
			n_fallback++;
	}
	atomic64_add(total_bytes, &xie_stat_bytes);
	if (n_fast)
		atomic64_add(n_fast, &xie_stat_fast_ok);
	if (n_fallback)
		atomic64_add(n_fallback, &xie_stat_fallback);

	ret = 0;

out:
	kfree(heap);
	return ret;
}