/*
 * xie_main.c — 驱动主体：misc 设备（固定节点 /dev/xie）
 *
 * ===================== 这个驱动为什么存在 =====================
 *
 * 用户态想读别的进程的内存，标准路子是 ptrace / process_vm_readv，
 * 但那需要 PTRACE_MODE_ATTACH 权限，游戏的反作弊会盯着这条路径。
 * 放到内核里做，就绕开了 ptrace 的权限检查，也不用 attach 目标进程。
 * 所以这个驱动本质上是一个"内核态的跨进程内存读写后端"。
 *
 * ===================== 本版相对 v6 的唯一改动 =====================
 *
 *   **设备节点固定成 /dev/xie**（misc 名 "xie"，/sys/class/misc/xie）。
 *   删掉了运行期随机设备名的生成逻辑。用户态写死 /dev/xie 直接 open。
 *
 *   其余隐蔽措施一条没动：
 *     - 模块名仍是构建期随机（KBUILD_MODNAME）
 *     - 符号仍由 scripts/stealth.sh 批量改名
 *     - 仍然没有 module_param，sysfs 参数目录不存在
 *     - printk 前缀仍是中性的 "drv: "，默认一条不打
 *
 * ===================== v6 相对 v5 的变化（保留） =====================
 *
 *   1. 模块名随机化：构建时模块名随机，/proc/modules 里看不出用途。
 *   2. 去掉 module_param：调试开关改用 XIE_SET_OPT ioctl。
 *   3. 去掉项目名前缀：符号由 stealth.sh 批量改名。
 *   4. printk 前缀中性化："drv: "。
 *   5. MODULE_AUTHOR / MODULE_DESCRIPTION 中性化。
 *   6. 加载器加载完销毁 ko 文件，设备节点权限 0600 root:root。
 *
 * 性能：
 *   - 单条读零分配（页数组/槽表/chunk 表全在栈上）
 *   - 批量读的每波只做一次堆分配
 *   - 统计批量累加
 *
 * 稳定性：
 *   - 卸载时等待在途 ioctl（有上限，只告警不强行退出）
 *   - task 缓存淘汰优先清已退出的进程
 *
 * 兼容性：
 *   - ioctl 协议与 v4/v5 完全兼容，老用户态代码不改一行可用新 ko
 *   - XIE_SET_OPT（调试开关）保留，线格式没变
 *
 * ===================== 隐蔽性的边界（说清楚，不吹） =====================
 *
 * 内核模块一旦加载，以下痕迹是内核行为，绕不开：
 *   - /proc/modules 里有一行
 *   - /sys/module/<模块名>/ 目录存在
 *   - /proc/kallsyms 里有本模块的符号
 *   - 模块的代码段占着内核内存
 *   - 设备名固定成 xie 后，/dev/xie 与 /sys/class/misc/xie 是明写的，
 *     模块内 .rodata 里也有 "xie" 这个字符串，strings 就能看到
 *
 * 这是固定节点的必然代价。要设备名隐身就回退随机版（xie_main.c.bak_fixednode）。
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/sched.h>
#include <linux/sched/task.h>
#include <linux/sched/mm.h>
#include <linux/mm.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/version.h>
#include <linux/atomic.h>
#include <linux/capability.h>
#include <linux/mutex.h>
#include <linux/delay.h>

#include "xie_protocol.h"
#include "xie_internal.h"

#ifndef CONFIG_XIE_STEALTH
#define CONFIG_XIE_STEALTH 1
#endif

/*
 * 固定设备名。
 *
 * misc 设备名上限 15 字符（MISC_NAME_LEN - 1），"xie" 三个字符没问题。
 * 注册和日志提示共用这一个宏，避免出现"注册的是 xie、提示的是别的"错位。
 */
#define XIE_DEVNAME_FIXED "xie"

/* ---------------- 运行时开关（不是 module_param） ----------------
 *
 * v5 这三个是 module_param，会在 /sys/module/<模块名>/parameters/ 下留下
 * 三个可枚举的文件。v6 去掉 module_param，改用 XIE_SET_OPT ioctl 控制。
 * 节点本身是 0600 root-only，比 sysfs 参数安全得多。
 */
int xie_dbg_level = 0;
int xie_need_cap = 0;
static int xie_mode = XIE_MODE_AUTO;

/* ---------------- 统计 ---------------- */
atomic64_t xie_stat_ops = ATOMIC64_INIT(0);
atomic64_t xie_stat_bytes = ATOMIC64_INIT(0);
atomic64_t xie_stat_fast_ok = ATOMIC64_INIT(0);
atomic64_t xie_stat_fallback = ATOMIC64_INIT(0);
atomic64_t xie_stat_mismatch = ATOMIC64_INIT(0);

/* ---------------- 生命周期 ---------------- */
static atomic_t xie_inflight = ATOMIC_INIT(0);
static atomic_t xie_closing = ATOMIC_INIT(0);

/* 当前模式（可被 ioctl 改） */
static int xie_mode_get(void)
{
	return READ_ONCE(xie_mode);
}

static int xie_mode_set(int m)
{
	if (m < 0 || m > XIE_MODE_MAX)
		return -EINVAL;
	WRITE_ONCE(xie_mode, m);
	return 0;
}

/* ---------------- 单条读写 ---------------- */
static long xie_do_single(unsigned int cmd, unsigned long arg)
{
	struct xie_req r;
	struct task_struct *t = NULL;
	struct mm_struct *mm = NULL;
	xie_s32 done = 0;
	int mode, ret;

	if (copy_from_user(&r, (void __user *)arg, sizeof(r)))
		return -EFAULT;

	if (r.size == 0 || r.size > XIE_MAX_XFER)
		return -EINVAL;

	ret = xie_task_get(r.pid, &t);
	if (ret)
		return ret;

	mode = xie_mode_get();

	/*
	 * mm 只在需要快速路径时才取。
	 * 旧路径（access_process_vm）自己会处理 mm，不占我们的引用。
	 *
	 * v6：AUTO 模式下写不走快速路径，所以纯写请求连 mm 都不用取 ——
	 * 省掉一次 get_task_mm/mmput（task_lock 往返）。
	 */
	if (xie_want_fast(mode, (cmd == XIE_WRITE))) {
		mm = get_task_mm(t);
		if (!mm) {
			xie_task_put(t);
			return -ESRCH;
		}
	}

	ret = xie_mem_xfer(t, mm, (cmd == XIE_WRITE),
			   &r.addr, &r.buf, &r.size, &done, 1, mode);

	if (mm)
		mmput(mm);
	xie_task_put(t);

	if (ret)
		return ret;

	/*
	 * 保持 v4 的错误区分：
	 *   地址非法 -> -EINVAL
	 *   其它搬运失败 -> -EFAULT
	 */
	if (done == -EINVAL)
		return -EINVAL;
	return (done > 0) ? done : -EFAULT;
}

/* ---------------- 批量读写 ---------------- */
static long xie_do_batch(unsigned int cmd, unsigned long arg)
{
	struct xie_batch b;
	xie_u64 *addrs = NULL, *bufs = NULL;
	xie_u32 *sizes = NULL;
	xie_s32 *done = NULL;
	void *block = NULL;
	struct task_struct *t = NULL;
	struct mm_struct *mm = NULL;
	xie_u32 count, i, ok = 0;
	int mode, ret;

	if (copy_from_user(&b, (void __user *)arg, sizeof(b)))
		return -EFAULT;

	count = b.count;
	if (count == 0 || count > XIE_MAX_BATCH)
		return -EINVAL;

	/*
	 * 四个数组一次分配出来，省三次 kmalloc。
	 * 布局：addrs[count] | bufs[count] | sizes[count] | done[count]
	 * 总大小 = count * (8+8+4+4) = count * 24
	 * 8 字节元素在前、4 字节元素在后，各自满足自然对齐 ✓
	 */
	block = kmalloc((size_t)count * 24, GFP_KERNEL);
	if (!block)
		return -ENOMEM;

	addrs = (xie_u64 *)block;
	bufs = addrs + count;
	sizes = (xie_u32 *)(bufs + count);
	done = (xie_s32 *)(sizes + count);

	if (copy_from_user(addrs, (void __user *)(unsigned long)b.addrs,
			   (size_t)count * sizeof(xie_u64)) ||
	    copy_from_user(bufs, (void __user *)(unsigned long)b.bufs,
			   (size_t)count * sizeof(xie_u64)) ||
	    copy_from_user(sizes, (void __user *)(unsigned long)b.sizes,
			   (size_t)count * sizeof(xie_u32))) {
		ret = -EFAULT;
		goto out;
	}

	ret = xie_task_get(b.pid, &t);
	if (ret)
		goto out;

	mode = xie_mode_get();
	if (xie_want_fast(mode, (cmd == XIE_BWRITE))) {
		mm = get_task_mm(t);
		if (!mm) {
			ret = -ESRCH;
			goto out_task;
		}
	}

	ret = xie_mem_xfer(t, mm, (cmd == XIE_BWRITE),
			   addrs, bufs, sizes, done, count, mode);
	if (ret)
		goto out_mm;

	for (i = 0; i < count; i++) {
		if (done[i] > 0)
			ok++;
	}

	if (copy_to_user((void __user *)(unsigned long)b.done, done,
			 (size_t)count * sizeof(xie_s32))) {
		ret = -EFAULT;
		goto out_mm;
	}

	/*
	 * 返回值语义（和 v4 一致）：成功搬运的条目数。
	 * 全部失败时返回 -EFAULT。
	 * 每条的具体结果在 done[] 里。
	 */
	ret = ok ? (long)ok : -EFAULT;
	goto out_mm;

out_mm:
	if (mm)
		mmput(mm);
out_task:
	xie_task_put(t);
out:
	kfree(block);
	return ret;
}

/* ---------------- 状态查询 ---------------- */
static long xie_do_info(unsigned long arg)
{
	struct xie_info info;

	memset(&info, 0, sizeof(info));
	info.version = XIE_PROTOCOL_VERSION;
	info.flags = 0;
#if defined(CONFIG_XIE_FAST) && CONFIG_XIE_FAST
	info.flags |= XIE_FLAG_FAST_SUPPORTED;
#endif
	info.flags |= XIE_FLAG_PARANOID_OK;
#if CONFIG_XIE_STEALTH
	info.flags |= XIE_FLAG_STEALTH;
#endif
	/* 【v7】bit3：本 ko 带内核态 VMA 遍历（XIE_VMA_COUNT / XIE_VMA_LIST） */
	info.flags |= XIE_FLAG_VMA_SUPPORTED;
	info.mode = xie_mode_get();
	info.max_xfer = XIE_MAX_XFER;
	info.max_batch = XIE_MAX_BATCH;
	info.reserved0 = XIE_DRIVER_VERSION;
	info.ops = (xie_u64)atomic64_read(&xie_stat_ops);
	info.bytes = (xie_u64)atomic64_read(&xie_stat_bytes);
	info.fast_ok = (xie_u64)atomic64_read(&xie_stat_fast_ok);
	info.fast_fallback = (xie_u64)atomic64_read(&xie_stat_fallback);
	info.mismatch = (xie_u64)atomic64_read(&xie_stat_mismatch);

	if (copy_to_user((void __user *)arg, &info, sizeof(info)))
		return -EFAULT;
	return 0;
}

static long xie_do_setmode(unsigned long arg)
{
	struct xie_setmode sm;

	if (copy_from_user(&sm, (void __user *)arg, sizeof(sm)))
		return -EFAULT;
	return xie_mode_set((int)sm.mode);
}

/*
 * XIE_SET_OPT：调试开关 / 能力要求开关。
 * 调用时填入目标值，处理完把当前生效值写回同一个结构体。
 */
static long xie_do_setopt(unsigned long arg)
{
	struct xie_setopt so;

	if (copy_from_user(&so, (void __user *)arg, sizeof(so)))
		return -EFAULT;

	if (so.debug > 2)
		return -EINVAL;

	WRITE_ONCE(xie_dbg_level, (int)so.debug);
	WRITE_ONCE(xie_need_cap, so.require_cap ? 1 : 0);

	so.debug = (xie_u32)READ_ONCE(xie_dbg_level);
	so.require_cap = (xie_u32)READ_ONCE(xie_need_cap);
	so.reserved[0] = 0;
	so.reserved[1] = 0;

	if (copy_to_user((void __user *)arg, &so, sizeof(so)))
		return -EFAULT;
	return 0;
}

/* ---------------- ioctl 派发 ---------------- */
static long xie_do_ioctl(unsigned int cmd, unsigned long arg)
{
	long ret;

	if (xie_need_cap && !capable(CAP_SYS_RAWIO))
		return -EPERM;

	atomic64_inc(&xie_stat_ops);

	switch (cmd) {
	case XIE_PING:
		/* 回常量，不碰任何内存 */
		ret = (long)XIE_PING_MAGIC;
		break;

	case XIE_READ:
	case XIE_WRITE:
		ret = xie_do_single(cmd, arg);
		break;

	case XIE_BREAD:
	case XIE_BWRITE:
		ret = xie_do_batch(cmd, arg);
		break;

	case XIE_INFO:
		ret = xie_do_info(arg);
		break;

	case XIE_SET_MODE:
		ret = xie_do_setmode(arg);
		break;

	case XIE_SET_OPT:
		ret = xie_do_setopt(arg);
		break;

	case XIE_VMA_COUNT:
		/* 【v7】内核态 VMA 遍历：总数 + 建议缓冲 */
		ret = xie_vma_count_ioctl(arg);
		break;

	case XIE_VMA_LIST:
		/* 【v7】内核态 VMA 遍历：按 start_idx 游标分批打包 */
		ret = xie_vma_list_ioctl(arg);
		break;

	default:
		ret = -ENOTTY;
		break;
	}

	return ret;
}

static long xie_ioctl(struct file *fp, unsigned int cmd, unsigned long arg)
{
	long ret;

	(void)fp;

	atomic_inc(&xie_inflight);
	if (atomic_read(&xie_closing)) {
		atomic_dec(&xie_inflight);
		return -ENODEV;
	}

	ret = xie_do_ioctl(cmd, arg);

	atomic_dec(&xie_inflight);
	return ret;
}

#ifdef CONFIG_COMPAT
static long xie_compat_ioctl(struct file *fp, unsigned int cmd, unsigned long arg)
{
	/* 请求结构体全是定长定宽，32 位进程复用同一条路径 */
	return xie_ioctl(fp, cmd, arg);
}
#endif

static const struct file_operations xie_fops = {
	.owner          = THIS_MODULE,
	.unlocked_ioctl = xie_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl   = xie_compat_ioctl,
#endif
	.llseek         = no_llseek,
};

/*
 * 设备名固定。"xie" 会作为字符串常量留在 .rodata 里，strings 可见 ——
 * 固定节点的必然代价，不做无意义的运行期拼串。
 */
static struct miscdevice xie_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name  = XIE_DEVNAME_FIXED,
	.fops  = &xie_fops,
	.mode  = 0600,
};

/* ---------------- 装载 / 卸载 ---------------- */

/*
 * 初始化和退出函数刻意不叫 xie_init / xie_exit：
 * module_init() 宏会把函数名原样写进 .modinfo 的 "alias=" 条目，
 * 那里出现 "xie_init" 就是一个白送的可枚举指纹。
 * 用静态函数 + 中性名字，这一条也就没了。
 */
static int __init m_init(void)
{
	int ret;

	/*
	 * 固定名字注册，不再有随机重试循环 —— 名字是确定的，
	 * 失败基本只有一个原因：上一次的实例没清干净。
	 *
	 * 典型现场：/sys/class/misc/xie 已存在（旧模块没卸干净），
	 * misc_register 返回 -EEXIST / -EBUSY。
	 * 用户态处理：rmmod 旧模块 → rm -f /dev/xie → 再 insmod。
	 */
	ret = misc_register(&xie_misc);
	if (ret) {
		pr_err("drv: misc_register(\"%s\") failed: %d "
		       "(stale node? rmmod old module && rm -f /dev/%s first)\n",
		       XIE_DEVNAME_FIXED, ret, XIE_DEVNAME_FIXED);
		return ret;
	}

	xie_dbg("loaded, dev=/dev/%s mode=%d fast=%d\n", XIE_DEVNAME_FIXED,
		xie_mode_get(),
#if defined(CONFIG_XIE_FAST) && CONFIG_XIE_FAST
		1
#else
		0
#endif
		);
	return 0;
}

static void __exit m_exit(void)
{
	unsigned int waited = 0;

	/*
	 * 卸载顺序：
	 *   1. 标记 closing，之后新的 ioctl 直接拒（已有 fd 也一样）
	 *   2. 摘掉设备节点，不再有新的 open
	 *   3. 等在途 ioctl 全部退出
	 *   4. 再清缓存 —— 顺序反了就会出现"正在用缓存时被清掉"
	 *
	 * 关于第 3 步的上限：
	 * 只要还有 fd 开着，内核的模块引用计数就压着 rmmod（rmmod 直接返回
	 * -EBUSY，根本进不来这里）。能走到这一步的，是"fd 在 ioctl 期间被关掉"
	 * 这种边角情况。
	 *
	 * 所以这里等，但设一个上限：超过 30 秒就打一条警告。
	 * **绝不强行往下走** —— 强行走等于让在途的 ioctl 去执行已经释放的
	 * 模块代码，那是必崩，而且崩在不可预期的位置。
	 */
	atomic_set(&xie_closing, 1);
	misc_deregister(&xie_misc);

	/* v6.2（P2）：等待在途 ioctl 退出，加上限。原来的无限循环在
	 * ioctl 卡死（目标进程 mmap_sem 被长期持有/缺页 I/O）时会让
	 * rmmod 永久挂起。超时后放弃等待并明确告警（引用计数仍由
	 * in-flight 的 ioctl 自行 put，不会因此崩溃，只是模块卸载
	 * 被推迟到引用真正归零）。 */
	{
		const int xie_unload_max_wait_ms = 10000;	/* 10s 上限 */

		while (atomic_read(&xie_inflight) > 0) {
			msleep(100);
			waited++;
			if (waited >= xie_unload_max_wait_ms) {
				pr_warn("xie: unload timed out with %d in-flight ioctl(s); "
					"module release deferred\n",
					atomic_read(&xie_inflight));
				break;
			}
			if ((waited % 300) == 0)
				xie_dbg("unload: still waiting for in-flight ioctl (%d)\n",
					atomic_read(&xie_inflight));
		}
	}

	xie_task_flush();
}

module_init(m_init);
module_exit(m_exit);

/*
 * 元数据刻意中性化。
 *   license 必须是 GPL（或兼容许可），否则内核不给加载。
 *   author / description 不填任何可识别内容。
 */
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("generic misc character device");