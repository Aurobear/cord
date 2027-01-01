/**
 * @file dummy_plugin.cpp
 * @brief 单测用最小动态后端插件 libcord-sim-dummy-test.so。
 *
 * 唯一职责：验证 cord-simd --backend-plugin 经 dlopen + 唯一导出符号
 * cord_sim_backend_plugin_entry 零改码接入任意物理引擎后端。
 */

#include <cord/error.h>
#include <cord/shm_layout.h>
#include <cord/sim_backend.h>
#include <cord/sim_plant_pdi.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <new>

namespace {

struct DummyBackend {
    uint32_t actuator_count = 0u;
    uint32_t imu_count = 0u;
    uint32_t imu_seq = 0u;
};

bool cmd_finite(const cord_hal_mech_cmd_t& cmd) noexcept {
    return std::isfinite(cmd.q_des) && std::isfinite(cmd.dq_des) && std::isfinite(cmd.tau_ff) &&
           std::isfinite(cmd.kp) && std::isfinite(cmd.kd) && std::isfinite(cmd.torque_limit);
}

int32_t dummy_create(const cord_sim_backend_cfg_t* cfg, void** out_ctx) {
    if (cfg == nullptr || out_ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    *out_ctx = nullptr;
    if (cfg->struct_size != static_cast<uint32_t>(sizeof(cord_sim_backend_cfg_t))) {
        return CORD_ERR_LAYOUT_MISMATCH;
    }
    if (cfg->actuator_count == 0u || cfg->actuator_count > CORD_SIM_MAX_ACTUATORS ||
        cfg->imu_count > CORD_SIM_MAX_IMUS || cfg->step_dt_ns == 0u) {
        return CORD_ERR_INVAL;
    }
    DummyBackend* backend = new (std::nothrow) DummyBackend();
    if (backend == nullptr) {
        return CORD_ERR_NOMEM;
    }
    backend->actuator_count = cfg->actuator_count;
    backend->imu_count = cfg->imu_count;
    *out_ctx = backend;
    return CORD_OK;
}

void dummy_destroy(void* ctx) {
    delete static_cast<DummyBackend*>(ctx);
}

int32_t dummy_reset(void* ctx) {
    DummyBackend* backend = static_cast<DummyBackend*>(ctx);
    if (backend == nullptr) {
        return CORD_ERR_INVAL;
    }
    backend->imu_seq = 0u;
    return CORD_OK;
}

int32_t dummy_step(void* ctx, const cord_hal_mech_cmd_t* cmds, uint32_t cmd_count,
                   cord_hal_mech_state_t* out_states, uint32_t state_count, cord_imu_t* out_imu,
                   uint32_t imu_count) {
    DummyBackend* backend = static_cast<DummyBackend*>(ctx);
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
        uint32_t mode = (cmd.mode <= CORD_ACT_MODE_HOLD) ? cmd.mode : CORD_ACT_MODE_DISABLE;
        if (!cmd_finite(cmd)) {
            mode = CORD_ACT_MODE_DISABLE;
        }
        cord_hal_mech_state_t& state = out_states[i];
        state.mode_actual = mode;
        state.status_word = (mode == CORD_ACT_MODE_DISABLE) ? 0u : 1u;
        state.fault_code = CORD_FAULT_NONE;
        state.q_mech = (mode == CORD_ACT_MODE_DISABLE) ? 0.0 : cmd.q_des;
        state.dq_mech = (mode == CORD_ACT_MODE_DISABLE) ? 0.0 : cmd.dq_des;
        state.tau_mech = (mode == CORD_ACT_MODE_DISABLE) ? 0.0 : cmd.tau_ff;
        state.motor_temp_c = 35.0f;
        state.driver_temp_c = 40.0f;
        state.bus_voltage_v = 48.0f;
        state.phase_current_a = 0.5f;
    }
    if (out_imu != nullptr && backend->imu_count > 0u) {
        ++backend->imu_seq;
        for (uint32_t i = 0u; i < backend->imu_count; ++i) {
            cord_imu_t& imu = out_imu[i];
            imu.quat[0] = 1.0;
            imu.accel[2] = 9.81;
            imu.update_seq = backend->imu_seq;
            imu.sensor_id = i;
            imu.status_flags = CORD_SENSOR_F_ONLINE | CORD_SENSOR_F_VALID;
            imu.fault_code = CORD_FAULT_NONE;
            imu.temp_c = 30.0f;
        }
    }
    return CORD_OK;
}

int32_t dummy_get_caps(const void* ctx, uint32_t* out_supported_modes_mask) {
    if (ctx == nullptr || out_supported_modes_mask == nullptr) {
        return CORD_ERR_INVAL;
    }
    *out_supported_modes_mask =
        CORD_SIM_BACKEND_MODE_BIT(CORD_ACT_MODE_DISABLE) | CORD_SIM_BACKEND_MODE_BIT(CORD_ACT_MODE_CSP) |
        CORD_SIM_BACKEND_MODE_BIT(CORD_ACT_MODE_CSV) | CORD_SIM_BACKEND_MODE_BIT(CORD_ACT_MODE_CST) |
        CORD_SIM_BACKEND_MODE_BIT(CORD_ACT_MODE_MIT) | CORD_SIM_BACKEND_MODE_BIT(CORD_ACT_MODE_HOLD);
    return CORD_OK;
}

const cord_sim_backend_ops_t kDummyOps = {
    CORD_SIM_BACKEND_ABI_VERSION,
    static_cast<uint32_t>(sizeof(cord_sim_backend_ops_t)),
    "dummy-test",
    dummy_create,
    dummy_destroy,
    dummy_reset,
    dummy_step,
    dummy_get_caps,
};

}  // namespace

extern "C" CORD_ABI_EXPORT const cord_sim_backend_ops_t* cord_sim_backend_plugin_entry(void) {
    return &kDummyOps;
}
