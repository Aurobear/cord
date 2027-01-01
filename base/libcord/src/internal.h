/**
 * @file internal.h
 * @brief os/libcord/ 内部跨翻译单元共享契约（绝不对外导出）。
 *
 * 唯一职责：统一 local_shm.c / copy_words32.c / shm_path.c / shm_lock.c /
 * futex.c / ic_shm.c 提供的内部辅助接口，供 safety_page.c / snapshot_ring.c /
 * blob_pool.c / svc_ring.c 复用，零全局可变单例。
 * 内部 helper 一律使用短组件前缀，cord_* 前缀严格专属于对外公开 ABI。
 */

#ifndef CORD_INTERNAL_H
#define CORD_INTERNAL_H

#include "cord/barrier.h"
#include "cord/error.h"
#include "cord/shm_layout.h"
#include "cord/version.h"

#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_PATH_MAX_BYTES 256u
#define CORD_SPIN_BUDGET_NS 10000ULL /* 10 us 确定性无锁自旋上限 */

/* 对齐工具 */
static inline uint32_t align_up_u32(uint32_t val, uint32_t align) {
    return (val + (align - 1u)) & ~(align - 1u);
}

static inline int is_pow2_u32(uint32_t v) {
    return (v != 0u) && ((v & (v - 1u)) == 0u);
}

/* 介质分流屏障选择包装：local_shm 走 local_*，ic_shm 走 ic_* */
static inline void barrier_load(int is_ic) {
    if (is_ic != 0) {
        cord_barrier_ic_load();
    } else {
        cord_barrier_local_load();
    }
}

static inline void barrier_store(int is_ic) {
    if (is_ic != 0) {
        cord_barrier_ic_store();
    } else {
        cord_barrier_local_store();
    }
}

static inline void barrier_full(int is_ic) {
    if (is_ic != 0) {
        cord_barrier_ic_full();
    } else {
        cord_barrier_local_full();
    }
}

/* 无锁自旋预算到期判定：首次调用时置起点，返回 1 表示预算已耗尽 */
static inline int spin_expired(uint64_t* deadline_ns) {
    uint64_t now = cord_now_mono_ns();
    if (*deadline_ns == 0u) {
        *deadline_ns = now + CORD_SPIN_BUDGET_NS;
    }
    return now >= *deadline_ns;
}

/* errno 到 CORD_ERR_* 的通用映射 */
static inline int32_t errno_to_rc(int err) {
    switch (err) {
    case ENOENT:
        return CORD_ERR_NOENT;
    case EACCES:
    case EPERM:
        return CORD_ERR_PERM;
    case ENOMEM:
        return CORD_ERR_NOMEM;
    default:
        return CORD_ERR_IO;
    }
}

/* 32 位对齐字搬运（实现位于 copy_words32.c，禁止 -O2 退化为非对齐 memcpy） */
void copy_words32(void* dst, const void* src, uint32_t bytes);

/* 严格四级通道/服务名校验 (INV-17: <=47B, cord/<cat>/<inst>/<ep>, [a-z0-9_]) */
int32_t name_validate(const char* name);

/* 选项结构体自描述校验 (struct_size < min_sz -> INVAL, 未知 flags -> INVAL, 尾部非零 -> UNSUPPORTED) */
int32_t opts_validate(const void* opts, uint32_t min_size, uint32_t known_size, uint32_t flags,
                      uint32_t allowed_flags);

/* 生成随机非零 32 位实例 ID（基于 getrandom / CLOCK_MONOTONIC + pid，零全局单例） */
uint32_t rand_u32_nonzero(void);

/* 路径构造（读取 CORD_RUNTIME_DIR，默认 /run/cord，自动创建 shm/ 与 locks/ 目录） */
int32_t path_ensure_runtime_dirs(char* out_root, size_t root_cap);
int32_t path_shm(const char* name, char* out_path, size_t cap);
int32_t path_lock(const char* name, char* out_path, size_t cap);
int32_t path_ic_svc_lock(const char* name, char* out_path, size_t cap);

/* 持久锁文件 F_OFD_SETLK 辅助（永不 unlink 锁文件） */
int32_t lock_open_file(const char* lock_path, int* out_fd);
int32_t lock_try_range(int lock_fd, off_t start, off_t len);
int32_t lock_unlock_range(int lock_fd, off_t start, off_t len);
/* 返回 1=被其他打开文件描述持有, 0=未被持有, <0=系统错误 */
int32_t lock_is_held(int lock_fd, off_t start, off_t len);

/* tmpfs 核验（/run/cord/shm 须为 TMPFS_MAGIC，测试中设 CORD_ALLOW_NON_TMPFS=1 可豁免） */
int32_t shm_verify_fs(int fd);

/* 原子创建 SHM（同目录 .tmp -> ftruncate -> mmap -> 初始化回调 -> rename） */
int32_t shm_create_atomic(const char* shm_path, uint32_t total_bytes, int* out_fd, void** out_map,
                          char* out_tmp_path, size_t tmp_cap);
int32_t shm_publish_rename(const char* tmp_path, const char* final_path);

/* 打开并 mmap 已有本地 SHM（write_mode=0 强制 PROT_READ，write_mode=1 PROT_READ|PROT_WRITE） */
int32_t shm_open_existing(const char* shm_path, int write_mode, uint32_t min_bytes, int* out_fd,
                          void** out_map, uint32_t* out_file_bytes);

/* 校验 cord_shm_hdr_t 通用字段（magic / hdr_size / abi_major / incompat / total_size） */
int32_t shm_validate_hdr(const cord_shm_hdr_t* hdr, uint32_t expected_kind, uint32_t file_bytes,
                         uint64_t expected_schema_hash, uint64_t expected_layout_hash);

/* futex 系统调用轻量封装（仅用于非 RT 通道与 SVC_RING） */
int32_t futex_wait_u32(const uint32_t* addr, uint32_t expected, uint32_t timeout_ms);
void futex_wake_all_u32(uint32_t* addr);
/* 同时等待 count<=8 个 uint32_t 地址（Linux 5.16+ 走 futex_waitv，旧内核降级 500us 轮询） */
int32_t futex_waitv_u32(const uint32_t* const* addrs, const uint32_t* expected, uint32_t count,
                        uint32_t timeout_ms);

/* 跨核 ic_shm 辅助（CONFIG_CORD_IC_SHM=y 时启用真实实现，否则返回 CORD_ERR_UNSUPPORTED） */
typedef struct ic_mapping_s {
    int fd;
    void* region_base;
    uint32_t region_bytes;
    void* entry_ptr;
    uint32_t entry_bytes;
    uint64_t ic_layout_hash;
} ic_mapping_t;

int32_t ic_shm_open_entry(const char* name, uint32_t expected_kind, int write_mode, uint64_t ic_base_addr,
                          uint32_t ic_region_bytes, uint64_t expected_ic_layout_hash, ic_mapping_t* out_map);
int32_t ic_shm_open_safety(int write_mode, uint64_t ic_base_addr, uint32_t ic_region_bytes,
                           uint64_t expected_ic_layout_hash, ic_mapping_t* out_map);
void ic_shm_close(ic_mapping_t* m);

#ifdef __cplusplus
}
#endif

#endif /* CORD_INTERNAL_H */
