/**
 * @file safety.h
 * @brief 多域全局安全页（cord/sys/safety/state）纯机制原读/分槽写接口。
 *
 * 唯一职责：提供无锁逐槽原读与分槽写原语，绝不在库内承载心跳判活、防抖或联锁策略。
 */

#ifndef CORD_SAFETY_H
#define CORD_SAFETY_H

#include <stdint.h>

#include "cord/error.h"
#include "cord/shm_layout.h"
#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

/* cord_safety_opts_t.flags */
#define CORD_SAFETY_F_WRITER_GLOBAL (1u << 0)
#define CORD_SAFETY_F_WRITER_DOMAIN (1u << 1)
#define CORD_SAFETY_F_WRITER_PROXY  (1u << 2)
#define CORD_SAFETY_F_IC_SHM        (1u << 3)

/* 256B 不透明栈句柄（纯无状态原读/写句柄，>70% 余量） */
typedef struct cord_safety_s {
    CORD_ALIGNAS(8) uint8_t _opaque[256];
} cord_safety_t;

CORD_STATIC_ASSERT(sizeof(cord_safety_t) == 256u, "cord_safety_t must be 256B");

/* 64B 安全页创建/打开选项 */
typedef struct cord_safety_opts_s {
    uint32_t struct_size;
    uint32_t flags;
    uint32_t domain_id;
    uint32_t active_domain_mask;
    uint32_t global_critical_mask;
    uint32_t estop_only_mask;
    uint64_t layout_hash;
    uint64_t ic_layout_hash;
    uint64_t ic_base_addr;
    uint32_t ic_region_bytes;
    uint32_t reserved[3];
} cord_safety_opts_t;

CORD_STATIC_ASSERT(sizeof(cord_safety_opts_t) == 64u, "cord_safety_opts_t must be 64B");

#define CORD_SAFETY_OPTS_INIT \
    { (uint32_t)sizeof(cord_safety_opts_t), 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, { 0u, 0u, 0u } }

/* 64B 安全页只读元数据 */
typedef struct cord_safety_info_s {
    uint32_t struct_size;
    uint32_t abi_version;
    uint32_t max_domains;
    uint32_t active_domain_mask;
    uint32_t global_critical_mask;
    uint32_t estop_only_mask;
    uint32_t shm_instance_id;
    uint32_t _pad0;
    uint64_t layout_hash;
    uint64_t ic_layout_hash;
    uint32_t reserved[4];
} cord_safety_info_t;

CORD_STATIC_ASSERT(sizeof(cord_safety_info_t) == 64u, "cord_safety_info_t must be 64B");

#define CORD_SAFETY_INFO_INIT \
    { (uint32_t)sizeof(cord_safety_info_t), 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, { 0u, 0u, 0u, 0u } }

/* 64B 全局安全行载荷 (CL1) */
typedef struct cord_global_safety_s {
    uint32_t struct_size;
    uint32_t flags;
    uint32_t global_session_id;
    uint32_t global_estop_latch;
    uint32_t estop_source_mask;
    uint32_t proxy_flags;
    uint32_t state_revision;
    uint32_t _pad0;
    uint64_t proxy_rx_mono_ns;
    uint32_t reserved[6];
} cord_global_safety_t;

CORD_STATIC_ASSERT(sizeof(cord_global_safety_t) == 64u, "cord_global_safety_t must be 64B");

#define CORD_GLOBAL_SAFETY_INIT \
    { (uint32_t)sizeof(cord_global_safety_t), 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, { 0u, 0u, 0u, 0u, 0u, 0u } }

/* 64B 单域安全行载荷 (CL2..CL13) */
typedef struct cord_domain_safety_s {
    uint32_t struct_size;
    uint32_t flags;
    uint32_t domain_session_id;
    uint32_t active_epoch;
    uint32_t domain_fsm_state;
    uint32_t domain_flags;
    uint32_t fault_scope;
    uint32_t fault_summary_bits;
    uint32_t heartbeat;
    uint32_t heartbeat_timeout_ms;
    uint64_t last_update_mono_ns;
    uint32_t domain_revision;
    uint32_t reserved[3];
} cord_domain_safety_t;

CORD_STATIC_ASSERT(sizeof(cord_domain_safety_t) == 64u, "cord_domain_safety_t must be 64B");

#define CORD_DOMAIN_SAFETY_INIT \
    { (uint32_t)sizeof(cord_domain_safety_t), 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, { 0u, 0u, 0u } }

/* 896B 全页原子快照（32B 头 + 64B CL1 + 768B 12域槽 + 32B 尾留） */
typedef struct cord_safety_snapshot_s {
    uint32_t             struct_size;
    uint32_t             cl1_valid;
    uint32_t             slot_valid_mask;
    uint32_t             slot_busy_mask;
    uint32_t             _pad0;
    uint32_t             _reserved_hdr[3];
    cord_global_safety_t global;
    cord_domain_safety_t domains[CORD_SAFETY_MAX_DOMAINS];
    uint32_t             reserved_tail[8];
} cord_safety_snapshot_t;

CORD_STATIC_ASSERT(sizeof(cord_safety_snapshot_t) == 896u, "cord_safety_snapshot_t must be 896B");

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_safety_create(cord_safety_t* h,
                                                          const char* name,
                                                          const cord_safety_opts_t* opts);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_safety_open(cord_safety_t* h,
                                                        const char* name,
                                                        const cord_safety_opts_t* opts);

CORD_ABI_EXPORT void cord_safety_close(cord_safety_t* h);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_safety_get_info(const cord_safety_t* h,
                                                            cord_safety_info_t* out_info);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_safety_read(const cord_safety_t* h,
                                                        cord_safety_snapshot_t* out_snap);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_safety_write_global(cord_safety_t* h,
                                                                const cord_global_safety_t* st);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_safety_write_domain(cord_safety_t* h,
                                                                uint32_t domain_id,
                                                                const cord_domain_safety_t* st);

#ifdef __cplusplus
}
#endif

#endif /* CORD_SAFETY_H */
