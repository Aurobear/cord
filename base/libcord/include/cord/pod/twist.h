/**
 * @file pod/twist.h
 * @brief 高层底盘/行走速度意图 POD（精确 128B，m/s 与 rad/s）。
 */

#ifndef CORD_POD_TWIST_H
#define CORD_POD_TWIST_H

#include <stdint.h>

#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct cord_twist_cmd_s {
    uint64_t stamp_mono_ns;
    double   linear_mps[3];
    double   angular_rad_s[3];
    uint32_t update_seq;
    uint32_t hal_session_id;
    uint32_t control_epoch;
    uint32_t source_id;
    uint32_t priority;
    uint32_t cmd_flags;
    uint32_t timeout_ms;
    uint32_t frame_id_hash_lo;
    uint32_t frame_id_hash_hi;
    uint32_t reserved0;
    uint32_t reserved[8];
} cord_twist_cmd_t;

CORD_STATIC_ASSERT(sizeof(cord_twist_cmd_t) == 128u, "cord_twist_cmd_t must be 128B");

#ifdef __cplusplus
}
#endif

#endif /* CORD_POD_TWIST_H */
