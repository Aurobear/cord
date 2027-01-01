/**
 * @file pod/joint.h
 * @brief 关节执行器状态与控制指令 POD（各精确 128B，SI 单位）。
 */

#ifndef CORD_POD_JOINT_H
#define CORD_POD_JOINT_H

#include <stdint.h>

#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

/* cord_joint_state_t.state_flags */
#define CORD_JSTATE_F_ONLINE      (1u << 0)
#define CORD_JSTATE_F_ENABLED     (1u << 1)
#define CORD_JSTATE_F_CALIBRATED  (1u << 2)
#define CORD_JSTATE_F_FAULT       (1u << 3)
#define CORD_JSTATE_F_TRIPPED     (1u << 4)
#define CORD_JSTATE_F_WKC_INVALID (1u << 5)
#define CORD_JSTATE_F_FK_INVALID  (1u << 6)
#define CORD_JSTATE_F_BYPASS_MODE (1u << 7)
#define CORD_JSTATE_F_SPARSE_SLOT (1u << 8)

/* cord_joint_cmd_t.cmd_flags */
#define CORD_JCMD_F_VALID         (1u << 0)
#define CORD_JCMD_F_HOLD_CURRENT  (1u << 1)
#define CORD_JCMD_F_BYPASS_TARGET (1u << 2)
#define CORD_JCMD_F_USE_VEL_FF    (1u << 3)
#define CORD_JCMD_F_USE_TAU_FF    (1u << 4)

typedef struct cord_joint_state_s {
    uint64_t stamp_mono_ns;
    double   q;
    double   dq;
    double   ddq;
    double   tau;
    double   q_motor;
    double   dq_motor;
    double   tau_motor;
    uint32_t update_seq;
    uint32_t hal_session_id;
    uint32_t control_epoch;
    uint32_t joint_id;
    uint32_t state_flags;
    uint32_t mode_actual;
    uint32_t status_word;
    uint32_t fault_code;
    uint32_t vendor_error;
    float    motor_temp_c;
    float    driver_temp_c;
    float    bus_voltage_v;
    float    phase_current_a;
    uint32_t rx_age_us;
    uint32_t reserved[2];
} cord_joint_state_t;

CORD_STATIC_ASSERT(sizeof(cord_joint_state_t) == 128u, "cord_joint_state_t must be 128B");

typedef struct cord_joint_cmd_s {
    uint64_t stamp_mono_ns;
    double   q_des;
    double   dq_des;
    double   tau_ff;
    double   kp;
    double   kd;
    double   torque_limit;
    double   vel_limit;
    uint32_t update_seq;
    uint32_t hal_session_id;
    uint32_t control_epoch;
    uint32_t joint_id;
    uint32_t mode;
    uint32_t cmd_flags;
    uint32_t source_id;
    uint32_t priority;
    float    max_pos_step;
    uint32_t reserved[7];
} cord_joint_cmd_t;

CORD_STATIC_ASSERT(sizeof(cord_joint_cmd_t) == 128u, "cord_joint_cmd_t must be 128B");

#ifdef __cplusplus
}
#endif

#endif /* CORD_POD_JOINT_H */
