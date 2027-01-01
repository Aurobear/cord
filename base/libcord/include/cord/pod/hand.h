/**
 * @file pod/hand.h
 * @brief 6–16 轴定轴/手势型灵巧手状态与指令 POD（各精确 256B）。
 */

#ifndef CORD_POD_HAND_H
#define CORD_POD_HAND_H

#include <stdint.h>

#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct cord_hand_state_s {
    uint64_t stamp_mono_ns;
    uint32_t update_seq;
    uint32_t hal_session_id;
    uint32_t control_epoch;
    uint32_t hand_id;
    uint32_t dof_count;
    uint32_t status_flags;
    uint32_t fault_code;
    uint32_t vendor_error;
    float    bus_voltage_v;
    float    max_temp_c;
    uint32_t reserved[4];
    float    q[16];
    float    dq[16];
    float    force[16];
} cord_hand_state_t;

CORD_STATIC_ASSERT(sizeof(cord_hand_state_t) == 256u, "cord_hand_state_t must be 256B");

typedef struct cord_hand_cmd_s {
    uint64_t stamp_mono_ns;
    uint32_t update_seq;
    uint32_t hal_session_id;
    uint32_t control_epoch;
    uint32_t hand_id;
    uint32_t dof_count;
    uint32_t mode;
    uint32_t cmd_flags;
    uint32_t gesture_id;
    uint32_t active_mask;
    uint32_t reserved[5];
    float    q_des[16];
    float    vel_limit[16];
    float    force_limit[16];
} cord_hand_cmd_t;

CORD_STATIC_ASSERT(sizeof(cord_hand_cmd_t) == 256u, "cord_hand_cmd_t must be 256B");

#ifdef __cplusplus
}
#endif

#endif /* CORD_POD_HAND_H */
