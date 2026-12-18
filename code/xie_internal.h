/*
 * xie_internal.h — 内核模块内部定义
 */
#ifndef _XIE_INTERNAL_H
#define _XIE_INTERNAL_H

#include <linux/types.h>
#include <linux/atomic.h>

#include "xie_protocol.h"

/* 单次 ioctl 最多同时 pin 的页数。
 * 4096 页 = 16MB。pin 住的页是不可换出的，钉太多会把内存吃光，
 * 所以批量请求超过这个量时按波次拆开处理，每波结束立刻放。
 */
#define XIE_MAX_PAGES_PER_IO  4096U

/* 扫描复合页（THP）构成页数的上限：512 页 = 2MB。
 * 内核的 THP 最大就是 2MB（order 9），留一倍余量。
 *
 * 扫不满（说明复合页比 2MB 还大，比如 hugetlb 的 1GB 页），
 * 一律当作"这个页用不了快速路径"，退回旧路径。绝不能按 2MB 算 ——
 * 算错了就会读到相邻的物理页。
 */
#define XIE_MAX_COMP_PAGES    512U

/* task/mm 缓存槽位数。多目标交替访问时单槽会颠簸。 */
#define XIE_TASK_SLOTS        8U

/* 一次 ioctl 内最多生成多少个拷贝片段（chunk）。
 * 上界 = 条目数 + 每条目跨越的页数，理论上 256 * 1024，
 * 实际给一个宽裕但有限的额度，防止异常输入把内核内存吃光。
 */
#define XIE_MAX_CHUNKS        (XIE_MAX_BATCH + XIE_MAX_BATCH * 1024U)

/* 单条请求走"零分配快路径"时，页数组用栈上缓冲的页数上限。
 * ESP 读取通常只有几字节，落在 1 个页里 —— 栈上放 8 个页足够覆盖绝大多数场景，
 * 整条 ioctl 一次 kmalloc 都不用。超出就走堆。
 */
#define XIE_STACK_PAGES       8U

/* 单条读写请求的描述（内核态） */
struct xie_range {
	xie_u64 src;      /* 目标进程虚拟地址 */
	xie_u64 dst;      /* 用户态缓冲地址 */
	xie_u32 size;     /* 字节数 */
	xie_s32 status;   /* 结果：>=0 实际搬运字节数，<0 负 errno */
};

/*
 * 条目对应的页槽信息
 *
 * v6 改了这里的含义。v5 假设"GUP 返回的第 i 个页 = 第 i 个 4KB 槽"，
 * 这个假设在遇到 THP 时是错的 —— 内核的 GUP 遇到复合页会返回 head
 * 并跳过整个复合页，返回的页数比请求的槽数少，后面所有槽位都会错位，
 * 读出来的是别的页的内容。
 *
 * v6 的做法是 GUP 之后自己重建"槽 <-> 页"的对应关系（见 xie_mem.c 的
 * xie_pin_run），槽位信息由 run 提供：
 */
struct xie_ent_page {
	xie_u64 run_va;     /* 所属 run 的起始虚拟地址 */
	xie_u32 slot_base;  /* 该 run 的槽表在波内槽表里的起始下标 */
	xie_u32 first_slot; /* 条目首地址在 run 内的槽号 */
	xie_u32 nslots;     /* 该 run 内真正 pin 住的槽数 */
	xie_u32 count;      /* 条目跨越的槽数 */
	xie_u8  pinned;     /* 1 = 这一段槽全部 pin 成功 */
};

/* 拷贝片段：内核地址 -> 用户地址，或反向 */
struct xie_chunk {
	void   *kaddr;    /* 内核地址 */
	xie_u64 dst;      /* 用户态地址 */
	xie_u32 len;
};

/* ---------------- task / mm 缓存 ---------------- */
struct xie_task_slot {
	xie_s32 pid;
	struct task_struct *tsk;
	unsigned long stamp;   /* LRU 时间戳，越大越新 */
};

extern struct xie_task_slot xie_slots[XIE_TASK_SLOTS];

/* 取目标进程的 task 引用。成功返回 0，失败返回负 errno。
 * 返回的引用必须用 xie_task_put() 归还。
 *
 * 注意：这里只缓存 task，不缓存 mm。
 * mm 用 get_task_mm() 现取现放 —— 进程 exec 换掉 mm 之后，
 * 缓存里的旧 mm 就是脏的，会读到上一个镜像的内存。
 * 每次 ioctl 取一次 mm 的开销很小（一次 task_lock），
 * 换来的是"永远不会读到过期 mm"这个性质。 */
int xie_task_get(xie_s32 pid, struct task_struct **out_tsk);

/* 归还引用 */
void xie_task_put(struct task_struct *tsk);

/* 清空缓存（模块卸载时调用） */
void xie_task_flush(void);

/* ---------------- 内存读写引擎 ---------------- */

/*
 * 核心搬运函数。
 *
 *   tsk/mm    目标进程，引用由调用方持有。mm 只在需要快速路径时才传，
 *             旧路径（access_process_vm）自己处理 mm，允许为 NULL。
 *   is_write  0 读，1 写
 *   addrs     每条的目标虚拟地址
 *   bufs      每条的用户态缓冲地址
 *   sizes     每条的字节数
 *   done      出参，每条的结果：>=0 实际搬运字节数，<0 负 errno
 *   count     条目数
 *   mode      工作模式（XIE_MODE_*）
 *
 * 返回 0 表示整批处理完成；返回负 errno 表示整批失败。
 */
int xie_mem_xfer(struct task_struct *tsk, struct mm_struct *mm, int is_write,
		 const xie_u64 *addrs, const xie_u64 *bufs,
		 const xie_u32 *sizes, xie_s32 *done, xie_u32 count, int mode);

/*
 * 这个模式/方向下要不要用快速路径（也就是要不要 mm）。
 * 调用方据此决定是否 get_task_mm() —— 旧路径自己会处理 mm。
 *
 * v6 的关键改动：AUTO 模式下**写**不走快速路径（COW 语义要和 v4 一致）。
 */
int xie_want_fast(int mode, int is_write);

/* 地址合法性检查：范围合法、在 TASK_SIZE 内、不溢出、避开 NULL 页 */
int xie_addr_ok(xie_u64 addr, xie_u32 size);

/* ---------------- 内核态 VMA 遍历 【v7 新增】 ----------------
 *
 * 实现在 xie_vma.c。入参/出参都在用户态结构体里，函数各自做：
 *   copy_from_user 校验入参 -> xie_task_get 拿 task 引用 -> get_task_mm
 *   现取 mm -> down_read(mmap_sem) 只读遍历 -> up_read -> mmput ->
 *   xie_task_put -> copy_to_user 回填。
 * 分批游标由用户态经 start_idx 持有，内核无跨调用状态。
 */
long xie_vma_count_ioctl(unsigned long arg);
long xie_vma_list_ioctl(unsigned long arg);

/* ---------------- 统计 ---------------- */
extern atomic64_t xie_stat_ops;
extern atomic64_t xie_stat_bytes;
extern atomic64_t xie_stat_fast_ok;
extern atomic64_t xie_stat_fallback;
extern atomic64_t xie_stat_mismatch;

/* ---------------- 运行时开关（不再用 module_param） ----------------
 *
 * v5 这三个是 module_param，会在 /sys/module/<模块名>/parameters/ 下留下
 * 三个可枚举的文件。v6 去掉 module_param，改用 XIE_SET_OPT ioctl 控制，
 * 加载后 sysfs 里干干净净。
 */
extern int xie_dbg_level;    /* 0=关 1=关键 2=详细 */
extern int xie_need_cap;     /* 1 = ioctl 要求 CAP_SYS_RAWIO */

/* ---------------- 调试 ----------------
 *
 * 注意：打印前缀刻意不用项目名。用 "xie: " 这种前缀，
 * dmesg 里一眼就能看出是内存读写驱动 —— 这是最廉价的指纹。
 * 这里用中性的 "drv: "，而且默认级别 0，一条都不打。
 */
#define xie_dbg(fmt, ...) \
	do { \
		if (unlikely(xie_dbg_level > 0)) \
			pr_info("drv: " fmt, ##__VA_ARGS__); \
	} while (0)

#define xie_dbg2(fmt, ...) \
	do { \
		if (unlikely(xie_dbg_level > 1)) \
			pr_info("drv: " fmt, ##__VA_ARGS__); \
	} while (0)

#endif /* _XIE_INTERNAL_H */
