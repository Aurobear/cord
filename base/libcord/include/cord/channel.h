/**
 * @file channel.h
 * @brief 定长高速快照环通道（SNAPSHOT_RING）公开 C11 接口。
 */

#ifndef CORD_CHANNEL_H
#define CORD_CHANNEL_H

#include <stdint.h>

#include "cord/error.h"
#include "cord/shm_layout.h"
#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

/* cord_chan_opts_t.flags */
#define CORD_CHAN_F_CREATE_READER_OWNED (1u << 0)
#define CORD_CHAN_F_OPEN_WRITER         (1u << 1)
#define CORD_CHAN_F_RT_NO_SYSCALL       (1u << 2)
#define CORD_CHAN_F_HAS_FUTEX           (1u << 3)
#define CORD_CHAN_F_IC_SHM              (1u << 4)

/* 256B 不透明栈句柄 */
typedef struct cord_chan_s {
    CORD_ALIGNAS(8) uint8_t _opaque[256];
} cord_chan_t;

CORD_STATIC_ASSERT(sizeof(cord_chan_t) == 256u, "cord_chan_t must be 256B");

/* 32B 读者游标（轻量栈值对象，豁免 64B 倍数） */
typedef struct cord_cursor_s {
    uint32_t last_seq;
    uint32_t initialized;
    uint32_t reserved[6];
} cord_cursor_t;

CORD_STATIC_ASSERT(sizeof(cord_cursor_t) == 32u, "cord_cursor_t must be 32B");

#define CORD_CURSOR_INIT { 0u, 0u, { 0u, 0u, 0u, 0u, 0u, 0u } }

/* 64B 帧逻辑元数据值对象 */
typedef struct cord_frame_meta_s {
    uint64_t write_mono_ns;
    uint32_t frame_seq;
    uint32_t payload_bytes;
    uint32_t frame_flags;
    uint32_t writer_session_id;
    uint32_t reserved[10];
} cord_frame_meta_t;

CORD_STATIC_ASSERT(sizeof(cord_frame_meta_t) == 64u, "cord_frame_meta_t must be 64B");

#define CORD_FRAME_META_INIT \
    { 0u, 0u, 0u, 0u, 0u, { 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u } }

/* 64B 通道创建/打开选项 */
typedef struct cord_chan_opts_s {
    uint32_t struct_size;
    uint32_t flags;
    uint32_t slot_stride_bytes;
    uint32_t slot_count;
    uint32_t ring_depth;
    uint32_t _pad0;
    uint64_t expected_schema_hash;
    uint64_t layout_hash;
    uint64_t ic_layout_hash;
    uint64_t ic_base_addr;
    uint32_t ic_region_bytes;
    uint32_t reserved[1];
} cord_chan_opts_t;

CORD_STATIC_ASSERT(sizeof(cord_chan_opts_t) == 64u, "cord_chan_opts_t must be 64B");

#define CORD_CHAN_OPTS_INIT \
    { (uint32_t)sizeof(cord_chan_opts_t), 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, { 0u } }

/* 128B 通道只读信息 */
typedef struct cord_chan_info_s {
    uint32_t struct_size;
    uint32_t abi_version;
    uint32_t kind;
    uint32_t compat_flags;
    uint32_t incompat_flags;
    uint32_t shm_instance_id;
    uint32_t slot_stride_bytes;
    uint32_t slot_count;
    uint32_t ring_depth;
    uint32_t total_size_bytes;
    uint64_t layout_hash;
    uint64_t schema_hash;
    char     name[CORD_NAME_MAX_BYTES];
    uint32_t reserved[6];
} cord_chan_info_t;

CORD_STATIC_ASSERT(sizeof(cord_chan_info_t) == 128u, "cord_chan_info_t must be 128B");

#define CORD_CHAN_INFO_INIT                                                                       \
    { (uint32_t)sizeof(cord_chan_info_t), 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, { 0 },      \
      { 0u, 0u, 0u, 0u, 0u, 0u } }

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_chan_create(cord_chan_t* h,
                                                        const char* name,
                                                        const cord_chan_opts_t* opts);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_chan_open(cord_chan_t* h,
                                                      const char* name,
                                                      const cord_chan_opts_t* opts);

CORD_ABI_EXPORT void cord_chan_close(cord_chan_t* h);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_chan_get_info(const cord_chan_t* h,
                                                          cord_chan_info_t* out_info);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_chan_write(cord_chan_t* h,
                                                       const void* src,
                                                       uint32_t bytes,
                                                       const cord_frame_meta_t* meta);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_chan_read_latest(cord_chan_t* h,
                                                             void* dst,
                                                             uint32_t dst_bytes,
                                                             cord_frame_meta_t* out_meta);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_chan_read_next(cord_chan_t* h,
                                                           cord_cursor_t* cur,
                                                           void* dst,
                                                           uint32_t dst_bytes,
                                                           cord_frame_meta_t* out_meta,
                                                           uint32_t* out_missed);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_chan_wait(cord_chan_t* h,
                                                      uint32_t last_seq,
                                                      uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* CORD_CHANNEL_H */
