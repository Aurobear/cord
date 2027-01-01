/**
 * @file shm_layout.h
 * @brief CordOS 共享内存头、多域安全页与 5 个内部控制结构精确字节布局。
 *
 * 唯一职责：冻结全小端、offset % 8 == 0、零隐式填充的共享内存二进制契约，
 * 与 os/contracts/abi_slots.json 及 C11/C++20 -Wpadded -Werror 编译期闭锁一致。
 */

#ifndef CORD_SHM_LAYOUT_H
#define CORD_SHM_LAYOUT_H

#include <stdint.h>

#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_SHM_MAGIC       0x44524F43u /* "CORD" little-endian */
#define CORD_SAFETY_MAGIC    0x59465343u /* "CSFY" little-endian */
#define CORD_IC_DIR_MAGIC    0x44434943u /* "CICD" little-endian */

#define CORD_SHM_HDR_BYTES       192u
#define CORD_SAFETY_PAGE_BYTES   1024u
#define CORD_SAFETY_MAX_DOMAINS  12u
#define CORD_SVC_SLOT_COUNT      8u
#define CORD_BLOB_MAX_SLOTS      64u
#define CORD_BLOB_MAX_READERS    32u
#define CORD_NAME_MAX_BYTES      48u /* 最多 47B ASCII + NUL */
#define CORD_IC_DIR_MAX_ENTRIES  31u

/* 通道类型 (cord_shm_hdr_t.kind) */
#define CORD_CH_SNAPSHOT_RING 1u
#define CORD_CH_BLOB_POOL     2u
#define CORD_CH_SVC_RING      3u

/* 不兼容特性位 (cord_shm_hdr_t.incompat_flags) */
#define CORD_INCOMPAT_F_RT_NO_SYSCALL (1u << 0)
#define CORD_INCOMPAT_F_IC_SHM        (1u << 1)
#define CORD_INCOMPAT_F_HAS_FUTEX     (1u << 2)

/* BLOB 槽状态 (cord_blob_slot_meta_t.state) */
#define CORD_BLOB_SLOT_FREE       0u
#define CORD_BLOB_SLOT_WRITING    1u
#define CORD_BLOB_SLOT_PUBLISHED  2u
#define CORD_BLOB_SLOT_RECLAIMING 3u

/* 执行器控制模式 (CORD_ACT_MODE_*) */
#define CORD_ACT_MODE_DISABLE 0u
#define CORD_ACT_MODE_CSP     1u
#define CORD_ACT_MODE_CSV     2u
#define CORD_ACT_MODE_CST     3u
#define CORD_ACT_MODE_MIT     4u
#define CORD_ACT_MODE_HOLD    5u

/* HAL 状态机 6 态 (CORD_FSM_*) */
#define CORD_FSM_INIT     0u
#define CORD_FSM_DISABLED 1u
#define CORD_FSM_HOLDING  2u
#define CORD_FSM_RUN      3u
#define CORD_FSM_FAULT    4u
#define CORD_FSM_ESTOP    5u

/* 域安全标志 (cord_domain_slot_t.domain_flags) */
#define CORD_DOM_F_ONLINE         (1u << 0)
#define CORD_DOM_F_CMD_INHIBIT    (1u << 1)
#define CORD_DOM_F_FAULT_ACTIVE   (1u << 2)
#define CORD_DOM_F_ESTOP_ASSERTED (1u << 3)

/* 安全页全局代理标志 (CL1.proxy_flags) */
#define CORD_SAFETY_F_PROXY_STALE (1u << 0)

/* 域故障传播范围 (cord_domain_slot_t.fault_scope) */
#define CORD_FAULT_SCOPE_LOCAL  0u
#define CORD_FAULT_SCOPE_GLOBAL 1u

/* 192B 公共通道/服务头 (3 条 64B 缓存行) */
typedef struct cord_shm_hdr_s {
    /* CL0a [0x00..0x3F] */
    uint32_t magic;
    uint32_t abi_version;
    uint32_t hdr_size;
    uint32_t kind;
    uint32_t compat_flags;
    uint32_t incompat_flags;
    uint32_t shm_instance_id;
    uint32_t max_readers;
    uint64_t layout_hash;
    uint64_t schema_hash;
    uint32_t slot_stride_bytes;
    uint32_t slot_count;
    uint32_t ring_depth;
    uint32_t data_offset_bytes;
    /* CL0b [0x40..0x7F] */
    uint32_t total_size_bytes;
    uint32_t lease_timeout_ms;
    uint32_t _reserved_cl0b[2];
    char     name[CORD_NAME_MAX_BYTES];
    /* CL1 [0x80..0xBF] 写者独占热行 */
    uint32_t write_seq;
    uint32_t latest_idx;
    uint32_t wake_word;
    uint32_t superseded;
    uint32_t writer_pid;
    uint32_t writer_heartbeat;
    uint32_t writer_session_id;
    uint32_t _pad_cl1[9];
} cord_shm_hdr_t;

CORD_STATIC_ASSERT(sizeof(cord_shm_hdr_t) == 192u, "cord_shm_hdr_t must be 192B");

/* 64B 单 Domain 安全槽 (CL2..CL13) */
typedef struct cord_domain_slot_s {
    uint32_t seqlock;
    uint32_t domain_id;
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
} cord_domain_slot_t;

CORD_STATIC_ASSERT(sizeof(cord_domain_slot_t) == 64u, "cord_domain_slot_t must be 64B");

/* 1024B 独立多域全局安全页 (16 条 64B 缓存行) */
typedef struct cord_safety_page_s {
    /* CL0 [0x000..0x03F] 只读身份 */
    uint32_t magic;
    uint32_t abi_version;
    uint32_t page_size;
    uint32_t max_domains;
    uint32_t active_domain_mask;
    uint32_t global_critical_mask;
    uint32_t estop_only_mask;
    uint32_t incompat_flags;
    uint64_t layout_hash;
    uint64_t ic_layout_hash;
    uint32_t shm_instance_id;
    uint32_t _pad_cl0[3];
    /* CL1 [0x040..0x07F] 全局安全与代理行 */
    uint32_t cl1_seqlock;
    uint32_t global_session_id;
    uint32_t global_estop_latch;
    uint32_t estop_source_mask;
    uint32_t proxy_flags;
    uint32_t state_revision;
    uint32_t superseded;
    uint32_t _pad0;
    uint64_t proxy_rx_mono_ns;
    uint32_t _pad_cl1[6];
    /* CL2..CL13 [0x080..0x37F] 12 个 Domain 槽 */
    cord_domain_slot_t domains[CORD_SAFETY_MAX_DOMAINS];
    /* CL14..CL15 [0x380..0x3FF] 扩展保留 */
    uint32_t _reserved_tail[32];
} cord_safety_page_t;

CORD_STATIC_ASSERT(sizeof(cord_safety_page_t) == 1024u, "cord_safety_page_t must be 1024B");

/* 64B SNAPSHOT_RING 每帧头 */
typedef struct cord_snap_slot_hdr_s {
    uint32_t seqlock;
    uint32_t frame_seq;
    uint64_t write_mono_ns;
    uint32_t payload_bytes;
    uint32_t frame_flags;
    uint32_t writer_session_id;
    uint32_t _pad_hdr;
    uint32_t reserved[8];
} cord_snap_slot_hdr_t;

CORD_STATIC_ASSERT(sizeof(cord_snap_slot_hdr_t) == 64u, "cord_snap_slot_hdr_t must be 64B");

/* 64B BLOB_POOL 槽元数据 */
typedef struct cord_blob_slot_meta_s {
    uint32_t state;
    uint32_t gen;
    uint32_t payload_bytes;
    uint32_t frame_seq;
    uint64_t commit_mono_ns;
    uint32_t reserved[10];
} cord_blob_slot_meta_t;

CORD_STATIC_ASSERT(sizeof(cord_blob_slot_meta_t) == 64u, "cord_blob_slot_meta_t must be 64B");

/* 320B BLOB_POOL 读者行 (5 条缓存行) */
typedef struct cord_blob_reader_row_s {
    uint64_t pinned_mask;
    uint32_t reader_pid;
    uint32_t reader_epoch;
    uint32_t _pad_hdr[12];
    uint32_t lease_start_ms[CORD_BLOB_MAX_SLOTS];
} cord_blob_reader_row_t;

CORD_STATIC_ASSERT(sizeof(cord_blob_reader_row_t) == 320u, "cord_blob_reader_row_t must be 320B");

/* 128B SVC_RING 槽控制头 (客户端与服务端分占 2 条 64B 缓存行) */
typedef struct cord_svc_slot_hdr_s {
    /* 行 0 [0x00..0x3F] 客户端独占写 */
    uint32_t req_seq;
    uint32_t call_id;
    uint32_t req_bytes;
    uint32_t client_pid;
    uint32_t timeout_ms;
    uint32_t _pad_req[11];
    /* 行 1 [0x40..0x7F] 服务端独占写 */
    uint32_t resp_seq;
    uint32_t resp_call_id;
    uint32_t srv_busy;
    int32_t  status;
    uint32_t resp_bytes;
    uint32_t _pad_resp[11];
} cord_svc_slot_hdr_t;

CORD_STATIC_ASSERT(sizeof(cord_svc_slot_hdr_t) == 128u, "cord_svc_slot_hdr_t must be 128B");

/* 128B ic_shm 跨核目录条目 */
typedef struct cord_ic_dir_entry_s {
    uint32_t kind;
    uint32_t offset_bytes;
    uint32_t size_bytes;
    uint32_t flags;
    uint64_t schema_hash;
    char     name[CORD_NAME_MAX_BYTES];
    uint32_t reserved[14];
} cord_ic_dir_entry_t;

CORD_STATIC_ASSERT(sizeof(cord_ic_dir_entry_t) == 128u, "cord_ic_dir_entry_t must be 128B");

/* 4096B ic_shm 跨核目录 (+0x1000) */
typedef struct cord_ic_dir_s {
    uint32_t magic;
    uint32_t abi_version;
    uint32_t entry_count;
    uint32_t region_total_bytes;
    uint64_t ic_layout_hash;
    uint32_t safety_page_offset_bytes;
    uint32_t safety_page_bytes;
    uint32_t reserved[8];
    cord_ic_dir_entry_t entries[CORD_IC_DIR_MAX_ENTRIES];
    uint32_t reserved_tail[16];
} cord_ic_dir_t;

CORD_STATIC_ASSERT(sizeof(cord_ic_dir_t) == 4096u, "cord_ic_dir_t must be 4096B");

#ifdef __cplusplus
}
#endif

#endif /* CORD_SHM_LAYOUT_H */
