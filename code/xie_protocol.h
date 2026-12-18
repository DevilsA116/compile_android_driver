/*
 * xie_protocol.h — 内核态与用户态共享的协议定义
 *
 * 这个文件同时被内核模块和用户态工具包含，所以：
 *   - 不能出现任何内核专有的宏或类型
 *   - 用户态侧自己 typedef 一组 xie_u32 / xie_u64，避免和 glibc 抢 __u32
 *   - 结构体布局必须两端一致，所以下面用 _Static_assert / static_assert 锁死
 *
 * ===================== 兼容性承诺 =====================
 *
 * v4 的协议码和结构体布局 100% 保留，v5 只新增两个命令码。
 * 旧的用户态程序不改一行代码就能继续用新的 ko。
 *
 * v6 同样遵守这条：**已有的命令码、结构体布局、返回值语义一个字节都没动**，
 * 只在末尾追加了一个新命令码和一个新结构体。
 *
 *   XIE_PROTOCOL_VERSION 保持 5 不变 —— 线格式真的没变，
 *   把它抬到 6 只会让旧工具误以为协议变了。
 *   驱动自身的版本用 XIE_DRIVER_VERSION，通过 XIE_INFO 的 reserved0 报出来。
 *
 * v6 为什么要新加 XIE_SET_OPT：
 *   v5 用 module_param 暴露 xie_debug / xie_mode / xie_require_cap，
 *   代价是加载后 /sys/module/<模块名>/parameters/ 一定存在 —— 这是一个
 *   明确的、可被枚举的指纹。v6 把 module_param 整个去掉，
 *   调试开关改用 ioctl 调整（设备节点本身就是 0600 root-only，
 *   比 sysfs 参数安全）。
 *
 * v7 为什么要新加 XIE_VMA_COUNT / XIE_VMA_LIST：
 *   扫描 / dump 原来靠用户态解析 /proc/<pid>/maps，游戏 hook 掉
 *   seq_show 就能隐藏映射。v7 把 VMA 遍历搬进内核，不碰 procfs。
 *   同样只追加：已有命令码、结构体布局、返回值语义一个字节没动，
 *   线格式版本仍是 5，XIE_DRIVER_VERSION 抬到 7。
 */

#ifndef _XIE_PROTOCOL_H
#define _XIE_PROTOCOL_H

#ifdef __KERNEL__
#include <linux/types.h>
#else
#include <stdint.h>
#include <stddef.h>

typedef uint8_t  xie_u8;
typedef uint32_t xie_u32;
typedef uint64_t xie_u64;
typedef int32_t  xie_s32;
typedef int64_t  xie_s64;
#endif

/* 用户态侧（内核侧用 linux/types.h 的 __u32 等，这里统一别名） */
#ifdef __KERNEL__
typedef __u8  xie_u8;
typedef __u32 xie_u32;
typedef __u64 xie_u64;
typedef __s32 xie_s32;
typedef __s64 xie_s64;
#endif

/* 线格式版本：v4 起的命令码和结构体布局至今未变，保持 5 */
#define XIE_PROTOCOL_VERSION 5

/* 驱动自身版本（v7 新增内核态 VMA 遍历命令，线格式依旧未变） */
#define XIE_DRIVER_VERSION 7

/* ---------------- 命令码（打散，不连号） ---------------- */
#define XIE_PING      0xE74A11C3UL   /* 回常量，不碰内存 */
#define XIE_READ      0xE791B2F5UL   /* 单条读 */
#define XIE_WRITE     0xE7C3D467UL   /* 单条写 */
#define XIE_BREAD     0xE7F58A19UL   /* 批量读 */
#define XIE_BWRITE    0xE72E6B8DUL   /* 批量写 */
#define XIE_INFO      0xE5A17001UL   /* 【v5 新增】取驱动状态与统计 */
#define XIE_SET_MODE  0xE5A17002UL   /* 【v5 新增】切换工作模式 */
#define XIE_SET_OPT   0xE5A17003UL   /* 【v6 新增】调试开关 / 能力要求开关 */
#define XIE_VMA_COUNT 0xE5A17004UL   /* 【v7 新增】目标进程 VMA 总数 + 建议缓冲 */
#define XIE_VMA_LIST  0xE5A17005UL   /* 【v7 新增】从 start_idx 起打包一批 VMA */

/* 命令码散列表：编译期自检，防止手抖写重复 */
#define XIE__ASSERT(c, msg) typedef char xie__assert_##msg[(c) ? 1 : -1]
XIE__ASSERT(XIE_PING != XIE_READ && XIE_PING != XIE_WRITE &&
	     XIE_PING != XIE_BREAD && XIE_PING != XIE_BWRITE &&
	     XIE_PING != XIE_INFO && XIE_PING != XIE_SET_MODE &&
	     XIE_PING != XIE_SET_OPT, xie_cmd_distinct);
XIE__ASSERT(XIE_VMA_COUNT != XIE_VMA_LIST &&
	     XIE_VMA_COUNT != XIE_PING && XIE_VMA_COUNT != XIE_READ &&
	     XIE_VMA_COUNT != XIE_WRITE && XIE_VMA_COUNT != XIE_BREAD &&
	     XIE_VMA_COUNT != XIE_BWRITE && XIE_VMA_COUNT != XIE_INFO &&
	     XIE_VMA_COUNT != XIE_SET_MODE && XIE_VMA_COUNT != XIE_SET_OPT &&
	     XIE_VMA_LIST != XIE_PING && XIE_VMA_LIST != XIE_READ &&
	     XIE_VMA_LIST != XIE_WRITE && XIE_VMA_LIST != XIE_BREAD &&
	     XIE_VMA_LIST != XIE_BWRITE && XIE_VMA_LIST != XIE_INFO &&
	     XIE_VMA_LIST != XIE_SET_MODE && XIE_VMA_LIST != XIE_SET_OPT,
	     xie_cmd_distinct_v7);

#define XIE_PING_MAGIC 0x58494521UL

/* ---------------- 上限 ---------------- */
#define XIE_MAX_XFER   (4UL * 1024UL * 1024UL)  /* 单条最大 4MB */
#define XIE_MAX_BATCH  256U                     /* 批量最大 256 条 */

/* ---------------- 工作模式 ----------------
 *
 * v5 新增概念。原来的实现只有一条路径（access_process_vm），
 * v5 加了一条基于 GUP 批量 pin 的快速路径，两条路径结果必须完全一致。
 *
 * v6 改了写路径的默认行为（重要）：
 *
 * AUTO     默认。读走快速路径；写走旧路径（access_process_vm）。
 *         理由：旧路径带完整的写缺页处理，COW 语义与 v4 逐字节一致；
 *         快速路径直接写 pinned 页，用户缓冲非法时可能留下半截写入。
 *         ESP 读场景是读多写少，写走旧路径不亏。
 * FAST     只走快速路径：快速路径不可用时直接报错，用来验证覆盖率。
 *         【v6 起写也走快速路径】想用快速写必须显式切到这个模式。
 * LEGACY   只走旧路径：v4 的行为，用来和快速路径对拍。
 * PARANOID 快速路径 + 每次都和旧路径对拍校验，不一致就用旧路径的结果
 *           —— 慢，但能证明快速路径是对的。上线前建议跑一段这个模式。
 */
#define XIE_MODE_AUTO     0
#define XIE_MODE_FAST     1
#define XIE_MODE_LEGACY   2
#define XIE_MODE_PARANOID 3
#define XIE_MODE_MAX      3

/* XIE_INFO 的 flags 位 */
#define XIE_FLAG_FAST_SUPPORTED 0x00000001U  /* 本 ko 编了 GUP 快速路径 */
#define XIE_FLAG_PARANOID_OK    0x00000002U  /* 支持 paranoid 自校验模式 */
#define XIE_FLAG_STEALTH        0x00000004U  /* 【v6 新增】本 ko 是隐蔽构建 */
#define XIE_FLAG_VMA_SUPPORTED  0x00000008U  /* 【v7 新增】bit3：支持内核态 VMA 遍历 */

/* ---------------- 单条请求 ---------------- */
struct xie_req {
	xie_s32 pid;
	xie_u32 size;
	xie_u64 addr;   /* 目标进程虚拟地址 */
	xie_u64 buf;    /* 用户态缓冲地址 */
};

/* ---------------- 批量请求 ----------------
 * addrs/bufs/sizes 都是用户态数组的首地址：
 *   addrs : xie_u64[]  每条的目标虚拟地址
 *   bufs  : xie_u64[]  每条的用户态缓冲地址
 *   sizes : xie_u32[]  每条的字节数
 *   done  : xie_s32[]  出参，每条的实际结果
 */
struct xie_batch {
	xie_s32 pid;
	xie_u32 count;
	xie_u64 addrs;
	xie_u64 bufs;
	xie_u64 sizes;
	xie_u64 done;
};

/* ---------------- 驱动状态（XIE_INFO 出参） ---------------- */
struct xie_info {
	xie_u32 version;        /* XIE_PROTOCOL_VERSION */
	xie_u32 flags;          /* XIE_FLAG_* */
	xie_u32 mode;           /* 当前工作模式 */
	xie_u32 max_xfer;       /* 单条上限 */
	xie_u32 max_batch;      /* 批量上限 */
	xie_u32 reserved0;      /* 【v6】驱动版本 XIE_DRIVER_VERSION */
	xie_u64 ops;            /* 累计 ioctl 次数 */
	xie_u64 bytes;          /* 累计搬运字节数 */
	xie_u64 fast_ok;        /* 走快速路径成功的条目数 */
	xie_u64 fast_fallback;  /* 退回旧路径的条目数 */
	xie_u64 mismatch;       /* paranoid 模式发现的快速路径错误数 */
	xie_u64 reserved1;
};

/* ---------------- XIE_SET_MODE 入参 ---------------- */
struct xie_setmode {
	xie_u32 mode;
	xie_u32 reserved;
};

/* ---------------- XIE_SET_OPT 入参/出参 【v6 新增】 ----------------
 *
 * v5 用 module_param 暴露的三个开关，在 v6 里改成 ioctl：
 *   debug      0=关 1=关键 2=详细（默认 0）
 *   require_cap 1=ioctl 要求 CAP_SYS_RAWIO（默认 0，靠节点权限兜底）
 *
 * 调用时填入目标值；内核处理完把**当前生效值**写回同一个结构体，
 * 所以一次调用既能设也能读。
 */
struct xie_setopt {
	xie_u32 debug;
	xie_u32 require_cap;
	xie_u32 reserved[2];
};

/* ---------------- 内核态 VMA 遍历 【v7 新增】 ----------------
 *
 * 动机：用户态解析 /proc/<pid>/maps 依赖 procfs 的 seq_show，游戏 hook
 * 内核这一手就能对用户态隐藏映射。v7 让内核自己持有 mmap_sem 走
 * mm->mmap 链表（4.19），把每条 VMA 打包成 xie_vma_entry 拷回用户态。
 *
 * 两步走（大进程 VMA 上千条，一次 ioctl 装不下）：
 *   1. XIE_VMA_COUNT：入参 pid，出参 VMA 总数 + 建议缓冲大小；
 *   2. XIE_VMA_LIST：入参 {pid, buf 指针, buf 容量, start_idx}，内核从
 *      第 start_idx 个 VMA 开始打包，返回本批条数（0 = 遍历结束）。
 *
 * 内核**不保留任何跨调用状态**：每次调用都从头数到 start_idx 再打包，
 * 分批游标完全由用户态持有 —— 无跨调用状态 = 无并发问题。
 *
 * path 用 d_path() 取，256 字节装不下的超长路径 d_path 直接报错
 * （绝不返回半截路径，防截断），此时 path 留空串；匿名映射同样是空串。
 */
#define XIE_VMA_PATH_MAX  256U   /* 单条路径上限（含 NUL） */
#define XIE_VMA_MAX_BATCH 1024U  /* 单次 VMA_LIST 最多打包条数（内核硬上限） */

struct xie_vma_count_req {
	xie_s32 pid;         /* 入参：目标进程 */
	xie_u32 count;       /* 出参：VMA 总数 */
	xie_u64 buf_bytes;   /* 出参：建议缓冲大小 = count * sizeof(xie_vma_entry) */
};

struct xie_vma_list_req {
	xie_s32 pid;          /* 入参：目标进程 */
	xie_u32 max_entries;  /* 入参：本批最多打包多少条（内核按 buf_bytes 再夹一遍） */
	xie_u64 buf;          /* 入参：用户态缓冲地址（xie_vma_entry 数组首地址） */
	xie_u64 buf_bytes;    /* 入参：缓冲容量（字节） */
	xie_u64 start_idx;    /* 入参：从第几个 VMA 开始（0 起，跨调用游标） */
	xie_u32 out_count;    /* 出参：本批条数 */
	xie_u32 next_idx;     /* 出参：下一批的 start_idx（start_idx + out_count） */
};

struct xie_vma_entry {
	xie_u64 start;        /* VMA 起始（含） */
	xie_u64 end;          /* VMA 结束（不含） */
	xie_u64 file_offset;  /* 文件映射内偏移（vm_pgoff << PAGE_SHIFT，匿名映射为 0） */
	xie_u8  flags;        /* XIE_VMA_R / W / X / PRIVATE */
	xie_u8  path[XIE_VMA_PATH_MAX];  /* NUL 结尾；匿名 / 取路径失败为空串 */
};

/* xie_vma_entry.flags 位 */
#define XIE_VMA_R       0x01U  /* VM_READ */
#define XIE_VMA_W       0x02U  /* VM_WRITE */
#define XIE_VMA_X       0x04U  /* VM_EXEC */
#define XIE_VMA_PRIVATE 0x08U  /* 私有（!VM_SHARED）；未置位 = 共享 */

/* ---------------- 布局锁定 ----------------
 * 两端布局必须完全一致。这里用 C11 的 _Static_assert，
 * 老 GCC 用 __builtin_offsetof 兜底。
 */
XIE__ASSERT(sizeof(struct xie_req) == 24, xie_req_size);
XIE__ASSERT(sizeof(struct xie_batch) == 40, xie_batch_size);
XIE__ASSERT(sizeof(struct xie_info) == 72, xie_info_size);
XIE__ASSERT(sizeof(struct xie_setmode) == 8, xie_setmode_size);
XIE__ASSERT(sizeof(struct xie_setopt) == 16, xie_setopt_size);

XIE__ASSERT(__builtin_offsetof(struct xie_req, pid) == 0, xie_req_pid);
XIE__ASSERT(__builtin_offsetof(struct xie_req, size) == 4, xie_req_size_off);
XIE__ASSERT(__builtin_offsetof(struct xie_req, addr) == 8, xie_req_addr);
XIE__ASSERT(__builtin_offsetof(struct xie_req, buf) == 16, xie_req_buf);

XIE__ASSERT(__builtin_offsetof(struct xie_batch, pid) == 0, xie_batch_pid);
XIE__ASSERT(__builtin_offsetof(struct xie_batch, count) == 4, xie_batch_count);
XIE__ASSERT(__builtin_offsetof(struct xie_batch, addrs) == 8, xie_batch_addrs);
XIE__ASSERT(__builtin_offsetof(struct xie_batch, bufs) == 16, xie_batch_bufs);
XIE__ASSERT(__builtin_offsetof(struct xie_batch, sizes) == 24, xie_batch_sizes);
XIE__ASSERT(__builtin_offsetof(struct xie_batch, done) == 32, xie_batch_done);

XIE__ASSERT(sizeof(struct xie_vma_count_req) == 16, xie_vma_count_size);
XIE__ASSERT(sizeof(struct xie_vma_list_req) == 40, xie_vma_list_size);
XIE__ASSERT(sizeof(struct xie_vma_entry) == 288, xie_vma_entry_size);

XIE__ASSERT(__builtin_offsetof(struct xie_vma_count_req, buf_bytes) == 8, xie_vma_count_buf);
XIE__ASSERT(__builtin_offsetof(struct xie_vma_list_req, start_idx) == 24, xie_vma_list_start);
XIE__ASSERT(__builtin_offsetof(struct xie_vma_list_req, out_count) == 32, xie_vma_list_out);
XIE__ASSERT(__builtin_offsetof(struct xie_vma_entry, flags) == 24, xie_vma_entry_flags);
XIE__ASSERT(__builtin_offsetof(struct xie_vma_entry, path) == 25, xie_vma_entry_path);

#undef XIE__ASSERT

#endif /* _XIE_PROTOCOL_H */
