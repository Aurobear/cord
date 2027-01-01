/**
 * @file kinematic_backend.cpp
 * @brief 内置运动学/弹簧阻尼物理后端实现。
 */

#include "kinematic_backend.hpp"

#include <cord/error.h>
#include <cord/shm_layout.h>
#include <cord/sim_plant_pdi.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <new>

namespace cord::simd {

namespace {

constexpr double kInertia = 0.05;
constexpr double kDamping = 0.5;
constexpr double kGravityTorque = 0.5;
constexpr double kCspKp = 40.0;
constexpr double kCspKd = 2.0;
constexpr double kCsvKd = 2.0;
constexpr double kHoldKp = 40.0;
constexpr double kHoldKd = 2.0;
constexpr double kVelocityLimit = 30.0;
constexpr double kDefaultTorqueLimit = 50.0;

bool cmd_finite(const cord_hal_mech_cmd_t& cmd) noexcept {
    return std::isfinite(cmd.q_des) && std::isfinite(cmd.dq_des) && std::isfinite(cmd.tau_ff) &&
           std::isfinite(cmd.kp) && std::isfinite(cmd.kd) && std::isfinite(cmd.torque_limit);
}

double clamp_sym(double value, double limit) noexcept {
    if (!std::isfinite(value)) {
        return 0.0;
    }
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

double gravity_torque(double q) noexcept {
    return kGravityTorque * std::cos(q);
}

struct JointState {
    double q = 0.0;
    double dq = 0.0;
    double ddq = 0.0;
    double tau = 0.0;
    double hold_q = 0.0;
    uint32_t prev_mode = CORD_ACT_MODE_DISABLE;
    uint32_t mode_actual = CORD_ACT_MODE_DISABLE;
};

struct KinematicBackend {
    uint32_t actuator_count = 0u;
    uint32_t imu_count = 0u;
    double dt_s = 0.001;
    uint32_t imu_update_seq = 0u;
    JointState joints[CORD_SIM_MAX_ACTUATORS]{};
};

void step_joint(JointState& joint, const cord_hal_mech_cmd_t& raw_cmd, double dt) noexcept {
    cord_hal_mech_cmd_t cmd = raw_cmd;
    uint32_t mode = (cmd.mode <= CORD_ACT_MODE_HOLD) ? cmd.mode : CORD_ACT_MODE_DISABLE;
    if (!cmd_finite(cmd)) {
        mode = CORD_ACT_MODE_DISABLE;
        std::memset(&cmd, 0, sizeof(cmd));
        cmd.mode = CORD_ACT_MODE_DISABLE;
    }
    const double limit =
        (std::isfinite(cmd.torque_limit) && cmd.torque_limit > 0.0) ? cmd.torque_limit : kDefaultTorqueLimit;
    if (mode == CORD_ACT_MODE_HOLD && joint.prev_mode != CORD_ACT_MODE_HOLD) {
        joint.hold_q = joint.q;
    }
    const double tau_grav = gravity_torque(joint.q);
    double tau_motor = 0.0;
    double tau_total = 0.0;
    switch (mode) {
    case CORD_ACT_MODE_CSP: {
        const double tau_unsat = kCspKp * (cmd.q_des - joint.q) + kCspKd * (0.0 - joint.dq) + tau_grav;
        tau_motor = clamp_sym(tau_unsat, limit);
        tau_total = tau_motor - tau_grav - kDamping * joint.dq;
        break;
    }
    case CORD_ACT_MODE_CSV: {
        const double tau_unsat = kCsvKd * (cmd.dq_des - joint.dq) + tau_grav;
        tau_motor = clamp_sym(tau_unsat, limit);
        tau_total = tau_motor - tau_grav - kDamping * joint.dq;
        break;
    }
    case CORD_ACT_MODE_CST: {
        tau_motor = clamp_sym(cmd.tau_ff, limit);
        tau_total = tau_motor - tau_grav - kDamping * joint.dq;
        break;
    }
    case CORD_ACT_MODE_MIT: {
        const double tau_unsat =
            cmd.tau_ff + cmd.kp * (cmd.q_des - joint.q) + cmd.kd * (cmd.dq_des - joint.dq) + tau_grav;
        tau_motor = clamp_sym(tau_unsat, limit);
        tau_total = tau_motor - tau_grav - kDamping * joint.dq;
        break;
    }
    case CORD_ACT_MODE_HOLD: {
        const double tau_unsat = kHoldKp * (joint.hold_q - joint.q) - kHoldKd * joint.dq + tau_grav;
        tau_motor = clamp_sym(tau_unsat, limit);
        tau_total = tau_motor - tau_grav - kDamping * joint.dq;
        break;
    }
    case CORD_ACT_MODE_DISABLE:
    default: {
        mode = CORD_ACT_MODE_DISABLE;
        tau_motor = 0.0;
        tau_total = -tau_grav - kDamping * joint.dq;
        break;
    }
    }
    const double effective_dt = (dt > 1e-9) ? dt : 1e-3;
    const double prev_dq = joint.dq;
    joint.ddq = tau_total / kInertia;
    joint.dq += joint.ddq * effective_dt;
    joint.dq = clamp_sym(joint.dq, kVelocityLimit);
    joint.q += joint.dq * effective_dt;
    joint.ddq = (joint.dq - prev_dq) / effective_dt;
    joint.tau = tau_motor;
    joint.mode_actual = mode;
    joint.prev_mode = mode;
}

void fill_imu(cord_imu_t& imu, uint32_t sensor_id, uint32_t seq) noexcept {
    std::memset(&imu, 0, sizeof(imu));
    imu.stamp_mono_ns = 0u;
    imu.quat[0] = 1.0;
    imu.quat[1] = 0.0;
    imu.quat[2] = 0.0;
    imu.quat[3] = 0.0;
    imu.gyro[0] = 0.0;
    imu.gyro[1] = 0.0;
    imu.gyro[2] = 0.0;
    imu.accel[0] = 0.0;
    imu.accel[1] = 0.0;
    imu.accel[2] = 9.81;
    imu.update_seq = seq;
    imu.hal_session_id = 0u;
    imu.sensor_id = sensor_id;
    imu.status_flags = CORD_SENSOR_F_ONLINE | CORD_SENSOR_F_VALID;
    imu.fault_code = CORD_FAULT_NONE;
    imu.temp_c = 30.0f;
    imu.mag[0] = 0.0f;
    imu.mag[1] = 0.0f;
    imu.mag[2] = 0.0f;
    imu.reserved = 0u;
}

int32_t kin_create(const cord_sim_backend_cfg_t* cfg, void** out_ctx) {
    if (cfg == nullptr || out_ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    *out_ctx = nullptr;
    if (cfg->struct_size != static_cast<uint32_t>(sizeof(cord_sim_backend_cfg_t))) {
        return CORD_ERR_LAYOUT_MISMATCH;
    }
    if (cfg->actuator_count == 0u || cfg->actuator_count > CORD_SIM_MAX_ACTUATORS) {
        return CORD_ERR_INVAL;
    }
    if (cfg->imu_count > CORD_SIM_MAX_IMUS) {
        return CORD_ERR_INVAL;
    }
    if (cfg->step_dt_ns == 0u || cfg->step_dt_ns > 100000000ULL) {
        return CORD_ERR_INVAL;
    }
    KinematicBackend* backend = new (std::nothrow) KinematicBackend();
    if (backend == nullptr) {
        return CORD_ERR_NOMEM;
    }
    backend->actuator_count = cfg->actuator_count;
    backend->imu_count = cfg->imu_count;
    backend->dt_s = static_cast<double>(cfg->step_dt_ns) * 1e-9;
    if (!std::isfinite(backend->dt_s) || backend->dt_s <= 0.0) {
        delete backend;
        return CORD_ERR_INVAL;
    }
    *out_ctx = backend;
    return CORD_OK;
}

void kin_destroy(void* ctx) {
    delete static_cast<KinematicBackend*>(ctx);
}

int32_t kin_reset(void* ctx) {
    KinematicBackend* backend = static_cast<KinematicBackend*>(ctx);
    if (backend == nullptr) {
        return CORD_ERR_INVAL;
    }
    for (uint32_t i = 0u; i < CORD_SIM_MAX_ACTUATORS; ++i) {
        backend->joints[i] = JointState{};
    }
    backend->imu_update_seq = 0u;
    return CORD_OK;
}

int32_t kin_step(void* ctx, const cord_hal_mech_cmd_t* cmds, uint32_t cmd_count,
                 cord_hal_mech_state_t* out_states, uint32_t state_count, cord_imu_t* out_imu,
                 uint32_t imu_count) {
    KinematicBackend* backend = static_cast<KinematicBackend*>(ctx);
    if (backend == nullptr || out_states == nullptr) {
        return CORD_ERR_INVAL;
    }
    if (state_count < backend->actuator_count || imu_count < backend->imu_count) {
        return CORD_ERR_RANGE;
    }
    for (uint32_t i = 0u; i < state_count; ++i) {
        std::memset(&out_states[i], 0, sizeof(out_states[i]));
    }
    if (out_imu != nullptr) {
        for (uint32_t i = 0u; i < imu_count; ++i) {
            std::memset(&out_imu[i], 0, sizeof(out_imu[i]));
        }
    }
    for (uint32_t i = 0u; i < backend->actuator_count; ++i) {
        cord_hal_mech_cmd_t cmd{};
        cmd.mode = CORD_ACT_MODE_DISABLE;
        if (cmds != nullptr && i < cmd_count) {
            cmd = cmds[i];
        }
        JointState& joint = backend->joints[i];
        step_joint(joint, cmd, backend->dt_s);
        cord_hal_mech_state_t& state = out_states[i];
        state.stamp_mono_ns = 0u;
        state.q_mech = joint.q;
        state.dq_mech = joint.dq;
        state.ddq_mech = joint.ddq;
        state.tau_mech = joint.tau;
        state.status_word = (joint.mode_actual == CORD_ACT_MODE_DISABLE) ? 0u : 1u;
        state.mode_actual = joint.mode_actual;
        state.fault_code = CORD_FAULT_NONE;
        state.vendor_error = 0u;
        state.motor_temp_c = 35.0f;
        state.driver_temp_c = 40.0f;
        state.bus_voltage_v = 48.0f;
        state.phase_current_a = 0.5f;
        state.flags = 0u;
        state.reserved = 0u;
    }
    if (out_imu != nullptr && backend->imu_count > 0u) {
        ++backend->imu_update_seq;
        for (uint32_t i = 0u; i < backend->imu_count; ++i) {
            fill_imu(out_imu[i], i, backend->imu_update_seq);
        }
    }
    return CORD_OK;
}

int32_t kin_get_caps(const void* ctx, uint32_t* out_supported_modes_mask) {
    if (ctx == nullptr || out_supported_modes_mask == nullptr) {
        return CORD_ERR_INVAL;
    }
    *out_supported_modes_mask =
        CORD_SIM_BACKEND_MODE_BIT(CORD_ACT_MODE_DISABLE) | CORD_SIM_BACKEND_MODE_BIT(CORD_ACT_MODE_CSP) |
        CORD_SIM_BACKEND_MODE_BIT(CORD_ACT_MODE_CSV) | CORD_SIM_BACKEND_MODE_BIT(CORD_ACT_MODE_CST) |
        CORD_SIM_BACKEND_MODE_BIT(CORD_ACT_MODE_MIT) | CORD_SIM_BACKEND_MODE_BIT(CORD_ACT_MODE_HOLD);
    return CORD_OK;
}

const cord_sim_backend_ops_t kKinematicOps = {
    CORD_SIM_BACKEND_ABI_VERSION,
    static_cast<uint32_t>(sizeof(cord_sim_backend_ops_t)),
    "kinematic",
    kin_create,
    kin_destroy,
    kin_reset,
    kin_step,
    kin_get_caps,
};

}  // namespace

const cord_sim_backend_ops_t* create_kinematic_backend_ops() noexcept {
    return &kKinematicOps;
}

}  // namespace cord::simd
