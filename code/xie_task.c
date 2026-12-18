/*
 * xie_task.c — 目标进程 task 缓存
 *
 * v4 是单槽缓存：一个 pid 命中就用，进程换了就整个作废。
 * 实际使用里经常同时盯两三个进程（游戏本体 + 它的子进程），
 * 单槽会来回颠簸，每次都走 find_get_pid + get_pid_task 的 RCU 遍历。
 * v5 换成 8 槽 LRU。
 *
 * ===================== 锁的选择 =====================
 *
 * 用 mutex，不用 spinlock。
 * 原因：更新缓存时要 put_task_struct() 放掉旧引用，
 * 而 __put_task_struct() 里面会走 mmput / exit_mm / cgroup put / kfree，
 * 这些都可能睡眠。睡眠函数在自旋锁里调用是致命的
 * （sleeping function called from invalid context）。
 * v4 就是在 spin_lock_irqsave 里调 put_task_struct，这个必须改。
 *
 * mutex 在无竞争时是纳秒级，比 spinlock 慢一点点，但完全够用：
 * 一次 ioctl 最多加解锁几次，不是热路径上的每次条目操作。
 *
 * ===================== 引用计数 =====================
 *
 * 每个槽持有一份 task 引用（get_task_struct）。
 * 命中时再 get 一份给调用方 —— 两份引用，两个生命周期，互不影响。
 * 淘汰槽时 put_task_struct 放掉槽那份。
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/sched.h>
#include <linux/sched/task.h>
#include <linux/pid.h>
#include <linux/mm.h>
#include <linux/mutex.h>

#include "xie_internal.h"

static DEFINE_MUTEX(xie_task_mtx);
static unsigned long xie_lru_clock;

struct xie_task_slot xie_slots[XIE_TASK_SLOTS];

/* 进程是否在退出。PF_EXITING 一置位就说明马上要释放了，不能再用 */
static inline bool xie_task_dying(struct task_struct *t)
{
	return (READ_ONCE(t->flags) & PF_EXITING) != 0;
}

int xie_task_get(xie_s32 pid, struct task_struct **out_tsk)
{
	struct task_struct *t;
	struct pid *p;
	unsigned long flags;
	int i, victim;
	bool replaced = false;

	if (pid <= 0)
		return -EINVAL;

	/* ---------------- 快路径：缓存命中 ---------------- */
	mutex_lock(&xie_task_mtx);
	for (i = 0; i < (int)XIE_TASK_SLOTS; i++) {
		if (xie_slots[i].tsk && xie_slots[i].pid == pid) {
			t = xie_slots[i].tsk;

			if (xie_task_dying(t)) {
				/* 进程在退，缓存作废，顺手放掉引用 */
				xie_slots[i].tsk = NULL;
				xie_slots[i].pid = -1;
				put_task_struct(t);
				break;
			}

			get_task_struct(t);	/* 给调用方一份 */
			xie_slots[i].stamp = ++xie_lru_clock;
			mutex_unlock(&xie_task_mtx);
			*out_tsk = t;
			return 0;
		}
	}
	mutex_unlock(&xie_task_mtx);

	/* ---------------- 慢路径：真实查找 ---------------- */
	p = find_get_pid(pid);
	if (!p)
		return -ESRCH;

	t = get_pid_task(p, PIDTYPE_PID);
	put_pid(p);
	if (!t)
		return -ESRCH;

	if (xie_task_dying(t)) {
		put_task_struct(t);
		return -ESRCH;
	}

	/* ---------------- 更新缓存 ---------------- */
	mutex_lock(&xie_task_mtx);

	/* 已经有同 pid 的槽就替换它，否则找个空槽/最旧的槽 */
	victim = -1;
	for (i = 0; i < (int)XIE_TASK_SLOTS; i++) {
		if (!xie_slots[i].tsk) {
			victim = i;
			break;
		}
		if (xie_slots[i].pid == pid) {
			victim = i;
			replaced = true;
			break;
		}
	}
	if (victim < 0) {
		unsigned long oldest = ~0UL;

		/*
		 * v6：优先淘汰已经退出的进程。
		 * 死进程留在缓存里有两个坏处：
		 *   1. 占着槽位，活进程的缓存命中率下降
		 *   2. 拿着一个马上要被释放的 task 引用
		 * 所以先在"已退出"的槽里挑最旧的那个；
		 * 一个都没有再按 LRU 挑。
		 */
		for (i = 0; i < (int)XIE_TASK_SLOTS; i++) {
			if (!xie_task_dying(xie_slots[i].tsk))
				continue;
			if (xie_slots[i].stamp < oldest) {
				oldest = xie_slots[i].stamp;
				victim = i;
			}
		}

		if (victim < 0) {
			oldest = ~0UL;
			for (i = 0; i < (int)XIE_TASK_SLOTS; i++) {
				if (xie_slots[i].stamp < oldest) {
					oldest = xie_slots[i].stamp;
					victim = i;
				}
			}
		}
	}

	if (xie_slots[victim].tsk) {
		struct task_struct *old = xie_slots[victim].tsk;

		xie_slots[victim].tsk = NULL;
		xie_slots[victim].pid = -1;
		put_task_struct(old);
	}

	/* 槽持有从 get_pid_task 拿到的这份引用 */
	xie_slots[victim].tsk = t;
	xie_slots[victim].pid = pid;
	xie_slots[victim].stamp = ++xie_lru_clock;

	mutex_unlock(&xie_task_mtx);

	/* 再给调用方一份 */
	get_task_struct(t);
	(void)flags;
	(void)replaced;
	*out_tsk = t;
	return 0;
}

void xie_task_put(struct task_struct *tsk)
{
	if (tsk)
		put_task_struct(tsk);
}

void xie_task_flush(void)
{
	struct task_struct *dead[XIE_TASK_SLOTS];
	int i;

	mutex_lock(&xie_task_mtx);
	for (i = 0; i < (int)XIE_TASK_SLOTS; i++) {
		dead[i] = xie_slots[i].tsk;
		xie_slots[i].tsk = NULL;
		xie_slots[i].pid = -1;
		xie_slots[i].stamp = 0;
	}
	mutex_unlock(&xie_task_mtx);

	for (i = 0; i < (int)XIE_TASK_SLOTS; i++) {
		if (dead[i])
			put_task_struct(dead[i]);
	}
}
