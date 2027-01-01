/**
 * @file pod/action_chunk.h
 * @brief 高层策略轨迹块头 POD（精确 128B，后接 align8 float 步数组）。
 */

#ifndef CORD_POD_ACTION_CHUNK_H
#define CORD_POD_ACTION_CHUNK_H

#include <stdint.h>

#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_CHUNK_FMT_Q_F32    1u
#define CORD_CHUNK_FMT_Q_DQ_F32 2u

typedef struct cord_action_chunk_hdr_s {
    uint64_t stamp_mono_ns;
    uint64_t target_start_mono_ns;
    uint32_t update_seq;
    uint32_t hal_session_id;
    uint32_t control_epoch;
    uint32_t source_id;
    uint32_t horizon_len;
    uint32_t max_horizon;
    uint32_t dof_count;
    uint32_t step_dt_us;
    uint32_t step_format;
    uint32_t step_stride_bytes;
    uint32_t cmd_flags;
    uint32_t start_offset_us;
    uint32_t ref_state_seq;
    uint32_t reserved[15];
} cord_action_chunk_hdr_t;

CORD_STATIC_ASSERT(sizeof(cord_action_chunk_hdr_t) == 128u, "cord_action_chunk_hdr_t must be 128B");

#ifdef __cplusplus
}
#endif

#endif /* CORD_POD_ACTION_CHUNK_H */
