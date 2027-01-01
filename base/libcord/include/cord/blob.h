/**
 * @file blob.h
 * @brief 大包双向零拷贝租约池（BLOB_POOL，仅 local_shm、非 RT 感知/网桥路径）公开 C11 接口。
 */

#ifndef CORD_BLOB_H
#define CORD_BLOB_H

#include <stdint.h>

#include "cord/channel.h"
#include "cord/error.h"
#include "cord/pod/blob.h"
#include "cord/shm_layout.h"
#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

/* cord_blob_opts_t.flags */
#define CORD_BLOB_F_HAS_FUTEX (1u << 0)

/* 1024B 不透明栈句柄（含进程私有 pthread_mutex_t 与 64 槽租约表） */
typedef struct cord_blob_s {
    CORD_ALIGNAS(16) uint8_t _opaque[1024];
} cord_blob_t;

CORD_STATIC_ASSERT(sizeof(cord_blob_t) == 1024u, "cord_blob_t must be 1024B");

/* 64B 大包租约值对象（纯整数元数据，零裸指针） */
typedef struct cord_blob_lease_s {
    uint32_t struct_size;
    uint32_t shm_instance_id;
    uint32_t slot_idx;
    uint32_t gen;
    uint32_t payload_offset_bytes;
    uint32_t payload_bytes;
    uint32_t reserved[10];
} cord_blob_lease_t;

CORD_STATIC_ASSERT(sizeof(cord_blob_lease_t) == 64u, "cord_blob_lease_t must be 64B");

#define CORD_BLOB_LEASE_INIT \
    { (uint32_t)sizeof(cord_blob_lease_t), 0u, 0u, 0u, 0u, 0u, { 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u } }

/* 64B Blob 池创建/打开选项 */
typedef struct cord_blob_opts_s {
    uint32_t struct_size;
    uint32_t flags;
    uint32_t slot_bytes;
    uint32_t ring_depth;
    uint32_t max_readers;
    uint32_t lease_timeout_ms;
    uint64_t expected_schema_hash;
    uint64_t layout_hash;
    uint32_t reserved[6];
} cord_blob_opts_t;

CORD_STATIC_ASSERT(sizeof(cord_blob_opts_t) == 64u, "cord_blob_opts_t must be 64B");

#define CORD_BLOB_OPTS_INIT \
    { (uint32_t)sizeof(cord_blob_opts_t), 0u, 0u, 0u, 0u, 0u, 0u, 0u, { 0u, 0u, 0u, 0u, 0u, 0u } }

/* 128B Blob 池只读信息 */
typedef struct cord_blob_info_s {
    uint32_t struct_size;
    uint32_t abi_version;
    uint32_t shm_instance_id;
    uint32_t slot_bytes;
    uint32_t ring_depth;
    uint32_t max_readers;
    uint32_t lease_timeout_ms;
    uint32_t total_size_bytes;
    uint64_t layout_hash;
    uint64_t schema_hash;
    char     name[CORD_NAME_MAX_BYTES];
    uint32_t reserved[8];
} cord_blob_info_t;

CORD_STATIC_ASSERT(sizeof(cord_blob_info_t) == 128u, "cord_blob_info_t must be 128B");

#define CORD_BLOB_INFO_INIT                                                                       \
    { (uint32_t)sizeof(cord_blob_info_t), 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, { 0 },              \
      { 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u } }

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_blob_create(cord_blob_t* h,
                                                        const char* name,
                                                        const cord_blob_opts_t* opts);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_blob_open(cord_blob_t* h,
                                                      const char* name,
                                                      const cord_blob_opts_t* opts);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_blob_close(cord_blob_t* h);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_blob_get_info(const cord_blob_t* h,
                                                          cord_blob_info_t* out_info);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_blob_begin_write(cord_blob_t* h,
                                                             uint32_t min_bytes,
                                                             cord_blob_hdr_t** out_hdr,
                                                             void** out_payload,
                                                             uint32_t* out_cap_bytes);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_blob_abort_write(cord_blob_t* h);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_blob_commit_write(cord_blob_t* h,
                                                              uint32_t payload_bytes,
                                                              uint32_t flags);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_blob_acquire_latest(cord_blob_t* h,
                                                                cord_blob_lease_t* out_lease);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_blob_acquire_next(cord_blob_t* h,
                                                              cord_cursor_t* cur,
                                                              cord_blob_lease_t* out_lease,
                                                              uint32_t* out_missed);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_blob_view(const cord_blob_t* h,
                                                      const cord_blob_lease_t* lease,
                                                      const cord_blob_hdr_t** out_hdr,
                                                      const void** out_payload,
                                                      uint32_t* out_bytes);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_blob_release(cord_blob_t* h,
                                                         cord_blob_lease_t* lease);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_blob_wait(cord_blob_t* h,
                                                      uint32_t last_seq,
                                                      uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* CORD_BLOB_H */
