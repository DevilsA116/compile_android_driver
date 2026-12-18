/*
 * xie_vma.c — 内核态 VMA 遍历（v7 新增）
 *
 * ===================== 动机 =====================
 *
 * 扫描 / dump 原来靠用户态读 /proc/<pid>/maps。这条路径依赖 procfs 的
 * seq_show，游戏反作弊 hook 掉内核这一手，用户态看到的就是被删改过的
 * 映射表。v7 把遍历搬进内核：本模块持有 mmap_lock 读锁，用 6.6 的
 * maple tree 迭代器（VMA_ITERATOR / for_each_vma）遍历 VMA，
 * 把每条 VMA 打包成 xie_vma_entry 拷回用户态，全程不碰 procfs。
 *
 * ===================== 分批语义（无跨调用状态） =====================
 *
 * 大进程 VMA 上千条，一次 ioctl 装不下。分批游标 start_idx 由用户态持有，
 * 内核每次调用都从链表头数到 start_idx 再打包 —— **不保留任何跨调用
 * 状态**，天然无并发问题。VMA_LIST 返回 0 表示游标走到头（遍历结束）。
 *
 * ===================== 锁纪律 =====================
 *
 *   xie_task_get()      拿目标 task 引用（复用 xie_task.c 的 LRU 缓存）
 *   get_task_mm()       现取现还，不缓存 mm（同 xie_main.c 的模式）
 *   mmap_read_lock(mm)  只读遍历，绝不写 VMA
 *
 * 锁内只做纯内核内存操作（maple tree 走读、d_path、memcpy 到内核暂存区），
 * **不做任何可能睡眠的 copy_to_user** —— 用户拷贝在 mmap_read_unlock 之后进行。
 * d_path 用调用方缓冲、自旋锁保护遍历，不分配不睡眠，可以安全持锁调用。
 *
 * 暂存区按本批容量一次 kmalloc（上限 XIE_VMA_MAX_BATCH * 288B = 288KB，
 * 失败直接 -ENOMEM，不静默降级）。COUNT 路径只数链表，零分配。
 *
 * ===================== 路径防截断 =====================
 *
 * d_path() 装不下时返回错误而不是半截字符串，所以 256B 缓冲里凡是成功
 * 的结果必然完整（含 "(deleted)" 后缀）。取路径失败（如 unhashed）时
 * path 留空串，绝不给截断的路径。
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/sched.h>
#include <linux/sched/mm.h>
#include <linux/mm.h>
#include <linux/fs.h>
#include <linux/dcache.h>
#include <linux/mount.h>
#include <linux/rwsem.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "xie_protocol.h"
#include "xie_internal.h"

/* 用一条 VMA 填一个 xie_vma_entry（纯内核内存操作，调用方持 mmap_sem 读锁）。
 * 成功取到的路径必然完整；失败留空串。 */
static void xie_vma_fill_entry(struct xie_vma_entry *ent,
			       struct vm_area_struct *vma)
{
	memset(ent, 0, sizeof(*ent));

	ent->start = (xie_u64)vma->vm_start;
	ent->end = (xie_u64)vma->vm_end;
	ent->file_offset = (xie_u64)(vma->vm_pgoff << PAGE_SHIFT);

	if (vma->vm_flags & VM_READ)
		ent->flags |= XIE_VMA_R;
	if (vma->vm_flags & VM_WRITE)
		ent->flags |= XIE_VMA_W;
	if (vma->vm_flags & VM_EXEC)
		ent->flags |= XIE_VMA_X;
	if (!(vma->vm_flags & VM_SHARED))
		ent->flags |= XIE_VMA_PRIVATE;

	if (vma->vm_file && vma->vm_file->f_path.dentry) {
		char pathbuf[XIE_VMA_PATH_MAX];
		char *p;

		/* 防御性清零：任何 d_path 实现下都不读未初始化栈内存 */
		memset(pathbuf, 0, sizeof(pathbuf));
		p = d_path(&vma->vm_file->f_path, pathbuf, sizeof(pathbuf));
		if (!IS_ERR(p)) {
			/* 成功时串长 <= sizeof(pathbuf)-1；strnlen 上界兜底，
			 * len+1 <= 256，绝不截断也绝不越界 */
			size_t len = strnlen(p, sizeof(pathbuf));

			memcpy(ent->path, p, len + 1);
		}
		/* 失败：留空串（memset 已保证），不回半截路径 */
	}
	/* 匿名映射：vm_file 为空，path 保持空串 */
}

/* ---------------- XIE_VMA_COUNT ----------------
 * 入参 pid；出参 VMA 总数 + 建议缓冲大小。只走一遍链表，零分配。
 */
long xie_vma_count_ioctl(unsigned long arg)
{
	struct xie_vma_count_req req;
	struct task_struct *t = NULL;
	struct mm_struct *mm = NULL;
	struct vm_area_struct *vma;
	xie_u64 total = 0;
	int ret;

	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;

	if (req.pid <= 0)
		return -EINVAL;

	ret = xie_task_get(req.pid, &t);
	if (ret)
		return ret;

	mm = get_task_mm(t);
	if (!mm) {
		xie_task_put(t);
		return -ESRCH;
	}

	{
		VMA_ITERATOR(vmi, mm, 0);

		mmap_read_lock(mm);
		for_each_vma(vmi, vma)
			total++;
		mmap_read_unlock(mm);
	}

	mmput(mm);
	xie_task_put(t);

	req.count = (xie_u32)total;
	req.buf_bytes = total * (xie_u64)sizeof(struct xie_vma_entry);

	if (copy_to_user((void __user *)arg, &req, sizeof(req)))
		return -EFAULT;
	return 0;
}

/* ---------------- XIE_VMA_LIST ----------------
 * 入参 {pid, buf, buf_bytes, max_entries, start_idx}；出参 {out_count,
 * next_idx}，返回值 = 本批条数（0 = 遍历结束），负 errno 表示整批失败。
 *
 * 容量校验三道闸：
 *   1. buf 非空、buf_bytes 至少装得下一条；
 *   2. max_entries 夹到 XIE_VMA_MAX_BATCH；
 *   3. max_entries 再按 buf_bytes 夹一遍（指针和容量都来自用户态，都不可信）。
 */
long xie_vma_list_ioctl(unsigned long arg)
{
	struct xie_vma_list_req req;
	struct task_struct *t = NULL;
	struct mm_struct *mm = NULL;
	struct vm_area_struct *vma;
	struct xie_vma_entry *stage = NULL;
	xie_u64 seen = 0, packed = 0;
	xie_u32 cap;
	int ret = 0;

	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;

	if (req.pid <= 0)
		return -EINVAL;
	if (!req.buf || req.buf_bytes < (xie_u64)sizeof(struct xie_vma_entry))
		return -EINVAL;

	cap = req.max_entries;
	if (cap > XIE_VMA_MAX_BATCH)
		cap = XIE_VMA_MAX_BATCH;
	while (cap > 0 &&
	       (xie_u64)cap * (xie_u64)sizeof(struct xie_vma_entry) > req.buf_bytes)
		cap--;
	if (cap == 0)
		return -EINVAL;

	ret = xie_task_get(req.pid, &t);
	if (ret)
		return ret;

	mm = get_task_mm(t);
	if (!mm) {
		xie_task_put(t);
		return -ESRCH;
	}

	/* 暂存区在拿锁之前分配：kmalloc 可能睡眠，绝不持 mmap_sem 等内存 */
	stage = kmalloc((size_t)cap * sizeof(*stage), GFP_KERNEL | __GFP_NOWARN);
	if (!stage) {
		mmput(mm);
		xie_task_put(t);
		return -ENOMEM;
	}

	{
		VMA_ITERATOR(vmi, mm, 0);

		mmap_read_lock(mm);
		for_each_vma(vmi, vma) {
			if (seen < req.start_idx) {
				seen++;	/* 游标之前的直接跳过 */
				continue;
			}
			if (packed >= (xie_u64)cap)
				break;		/* 本批装满 */

			xie_vma_fill_entry(&stage[packed], vma);
			packed++;
			seen++;
		}
		mmap_read_unlock(mm);
	}

	mmput(mm);
	xie_task_put(t);

	/* 用户拷贝放在放锁之后：copy_to_user 可能睡眠，不占着目标进程的
	 * mmap_sem 缺页。逐条拷、逐条验返回。 */
	if (packed > 0) {
		xie_u64 i;

		for (i = 0; i < packed; i++) {
			void __user *dst = (void __user *)(unsigned long)
				(req.buf + i * (xie_u64)sizeof(struct xie_vma_entry));

			if (copy_to_user(dst, &stage[i],
					 sizeof(struct xie_vma_entry))) {
				ret = -EFAULT;
				break;
			}
		}
	}

	kfree(stage);

	if (ret)
		return ret;

	req.out_count = (xie_u32)packed;
	req.next_idx = (xie_u32)(req.start_idx + packed);

	if (copy_to_user((void __user *)arg, &req, sizeof(req)))
		return -EFAULT;

	/* 返回本批条数；0 = 游标已走到头 */
	return (long)packed;
}
