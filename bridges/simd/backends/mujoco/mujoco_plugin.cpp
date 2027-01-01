/**
 * @file mujoco_plugin.cpp
 * @brief MuJoCo 动态后端插件 libcord-sim-mujoco.so（标准可插拔后端范本）。
 *
 * 唯一职责：实现 cord_sim_backend_ops_t 并通过唯一导出符号
 * cord_sim_backend_plugin_entry 暴露给 cord-simd；支持全模式白名单、
 * 力矩限幅、NaN/Inf 拒绝强制 DISABLE、mj_step 后 isfinite 检查与全量清零。
 * 未来 backends/{isaac,gazebo,genesis}/ 均按本文件同构实现。
 */

#include <cord/error.h>
#include <cord/shm_layout.h>
#include <cord/sim_backend.h>
#include <cord/sim_plant_pdi.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <mujoco/mujoco.h>
#include <new>

namespace {

constexpr double kDefaultTorqueLimit = 50.0;
constexpr double kCspKp = 40.0;
constexpr double kCspKd = 2.0;
constexpr double kCsvKd = 2.0;
constexpr double kHoldKp = 40.0;
constexpr double kHoldKd = 2.0;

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

struct MuJoCoBackend {
    mjModel* model = nullptr;
    mjData* data = nullptr;
    uint32_t actuator_count = 0u;
    uint32_t imu_count = 0u;
    double dt_s = 0.001;
    uint32_t imu_update_seq = 0u;
    double hold_q[CORD_SIM_MAX_ACTUATORS]{};
    uint32_t prev_mode[CORD_SIM_MAX_ACTUATORS]{};
    int qpos_adr[CORD_SIM_MAX_ACTUATORS]{};
    int dof_adr[CORD_SIM_MAX_ACTUATORS]{};
};

void zero_outputs(cord_hal_mech_state_t* out_states, uint32_t state_count, cord_imu_t* out_imu,
                  uint32_t imu_count) noexcept {
    if (out_states != nullptr) {
        for (uint32_t i = 0u; i < state_count; ++i) {
            std::memset(&out_states[i], 0, sizeof(out_states[i]));
            out_states[i].mode_actual = CORD_ACT_MODE_DISABLE;
            out_states[i].fault_code = CORD_FAULT_NONE;
        }
    }
    if (out_imu != nullptr) {
        for (uint32_t i = 0u; i < imu_count; ++i) {
            std::memset(&out_imu[i], 0, sizeof(out_imu[i]));
            out_imu[i].quat[0] = 1.0;
            out_imu[i].accel[2] = 9.81;
            out_imu[i].status_flags = CORD_SENSOR_F_ONLINE | CORD_SENSOR_F_VALID;
            out_imu[i].fault_code = CORD_FAULT_NONE;
            out_imu[i].temp_c = 30.0f;
        }
    }
}

void fill_imu(cord_imu_t& imu, uint32_t sensor_id, uint32_t seq) noexcept {
    std::memset(&imu, 0, sizeof(imu));
    imu.stamp_mono_ns = 0u;
    imu.quat[0] = 1.0;
    imu.accel[2] = 9.81;
    imu.update_seq = seq;
    imu.hal_session_id = 0u;
    imu.sensor_id = sensor_id;
    imu.status_flags = CORD_SENSOR_F_ONLINE | CORD_SENSOR_F_VALID;
    imu.fault_code = CORD_FAULT_NONE;
    imu.temp_c = 30.0f;
}

int32_t mj_create(const cord_sim_backend_cfg_t* cfg, void** out_ctx) {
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
    if (cfg->model_path[0] == '\0') {
        return CORD_ERR_NOENT;
    }
    char err[1024] = {};
    mjModel* model = mj_loadXML(cfg->model_path, nullptr, err, sizeof(err));
    if (model == nullptr) {
        return CORD_ERR_CORRUPT;
    }
    mjData* data = mj_makeData(model);
    if (data == nullptr) {
        mj_deleteModel(model);
        return CORD_ERR_NOMEM;
    }
    if (model->nu < static_cast<int>(cfg->actuator_count) ||
        model->nq < static_cast<int>(cfg->actuator_count) ||
        model->nv < static_cast<int>(cfg->actuator_count)) {
        mj_deleteData(data);
        mj_deleteModel(model);
        return CORD_ERR_INVAL;
    }
    MuJoCoBackend* backend = new (std::nothrow) MuJoCoBackend();
    if (backend == nullptr) {
        mj_deleteData(data);
        mj_deleteModel(model);
        return CORD_ERR_NOMEM;
    }
    backend->model = model;
    backend->data = data;
    backend->actuator_count = cfg->actuator_count;
    backend->imu_count = cfg->imu_count;
    backend->dt_s = static_cast<double>(cfg->step_dt_ns) * 1e-9;
    if (!std::isfinite(backend->dt_s) || backend->dt_s <= 0.0) {
        mj_deleteData(data);
        mj_deleteModel(model);
        delete backend;
        return CORD_ERR_INVAL;
    }
    /* 按执行器绑定关节缓存 qpos/dof 偏移，正确兼容带 <freejoint/> 的浮基座模型 */
    for (uint32_t i = 0u; i < backend->actuator_count; ++i) {
        int q_idx = static_cast<int>(i);
        int v_idx = static_cast<int>(i);
        if (model->actuator_trnid != nullptr && model->jnt_qposadr != nullptr &&
            model->jnt_dofadr != nullptr) {
            const int jnt_id = model->actuator_trnid[2u * i];
            if (jnt_id >= 0 && jnt_id < model->njnt) {
                const int qa = model->jnt_qposadr[jnt_id];
                const int va = model->jnt_dofadr[jnt_id];
                if (qa >= 0 && qa < model->nq && va >= 0 && va < model->nv) {
                    q_idx = qa;
                    v_idx = va;
                }
            }
        }
        backend->qpos_adr[i] = q_idx;
        backend->dof_adr[i] = v_idx;
    }
    model->opt.timestep = backend->dt_s;
    *out_ctx = backend;
    return CORD_OK;
}

void mj_destroy(void* ctx) {
    MuJoCoBackend* backend = static_cast<MuJoCoBackend*>(ctx);
    if (backend == nullptr) {
        return;
    }
    if (backend->data != nullptr) {
        mj_deleteData(backend->data);
        backend->data = nullptr;
    }
    if (backend->model != nullptr) {
        mj_deleteModel(backend->model);
        backend->model = nullptr;
    }
    delete backend;
}

int32_t mj_reset(void* ctx) {
    MuJoCoBackend* backend = static_cast<MuJoCoBackend*>(ctx);
    if (backend == nullptr || backend->model == nullptr || backend->data == nullptr) {
        return CORD_ERR_INVAL;
    }
    mj_resetData(backend->model, backend->data);
    for (uint32_t i = 0u; i < CORD_SIM_MAX_ACTUATORS; ++i) {
        backend->hold_q[i] = 0.0;
        backend->prev_mode[i] = CORD_ACT_MODE_DISABLE;
    }
    backend->imu_update_seq = 0u;
    return CORD_OK;
}

int32_t mj_step(void* ctx, const cord_hal_mech_cmd_t* cmds, uint32_t cmd_count,
                cord_hal_mech_state_t* out_states, uint32_t state_count, cord_imu_t* out_imu,
                uint32_t imu_count) {
    MuJoCoBackend* backend = static_cast<MuJoCoBackend*>(ctx);
    if (backend == nullptr || backend->model == nullptr || backend->data == nullptr ||
        out_states == nullptr) {
        return CORD_ERR_INVAL;
    }
    if (state_count < backend->actuator_count || imu_count < backend->imu_count) {
        return CORD_ERR_RANGE;
    }
    zero_outputs(out_states, state_count, out_imu, imu_count);
    mjModel* model = backend->model;
    mjData* data = backend->data;

    for (uint32_t i = 0u; i < static_cast<uint32_t>(model->nu); ++i) {
        data->ctrl[i] = 0.0;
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
            std::memset(&cmd, 0, sizeof(cmd));
            cmd.mode = CORD_ACT_MODE_DISABLE;
        }
        const double limit = (std::isfinite(cmd.torque_limit) && cmd.torque_limit > 0.0)
                                 ? cmd.torque_limit
                                 : kDefaultTorqueLimit;
        const double q = data->qpos[backend->qpos_adr[i]];
        const double dq = data->qvel[backend->dof_adr[i]];
        if (mode == CORD_ACT_MODE_HOLD && backend->prev_mode[i] != CORD_ACT_MODE_HOLD) {
            backend->hold_q[i] = q;
        }
        double tau = 0.0;
        switch (mode) {
        case CORD_ACT_MODE_CSP:
            tau = kCspKp * (cmd.q_des - q) + kCspKd * (0.0 - dq);
            break;
        case CORD_ACT_MODE_CSV:
            tau = kCsvKd * (cmd.dq_des - dq);
            break;
        case CORD_ACT_MODE_CST:
            tau = cmd.tau_ff;
            break;
        case CORD_ACT_MODE_MIT:
            tau = cmd.tau_ff + cmd.kp * (cmd.q_des - q) + cmd.kd * (cmd.dq_des - dq);
            break;
        case CORD_ACT_MODE_HOLD:
            tau = kHoldKp * (backend->hold_q[i] - q) - kHoldKd * dq;
            break;
        case CORD_ACT_MODE_DISABLE:
        default:
            mode = CORD_ACT_MODE_DISABLE;
            tau = 0.0;
            break;
        }
        tau = clamp_sym(tau, limit);
        data->ctrl[i] = tau;
        backend->prev_mode[i] = mode;
    }

    mj_step(model, data);

    bool finite = true;
    for (uint32_t i = 0u; i < static_cast<uint32_t>(model->nq); ++i) {
        if (!std::isfinite(data->qpos[i])) {
            finite = false;
            break;
        }
    }
    for (uint32_t i = 0u; finite && i < static_cast<uint32_t>(model->nv); ++i) {
        if (!std::isfinite(data->qvel[i]) || !std::isfinite(data->qacc[i])) {
            finite = false;
            break;
        }
    }
    for (uint32_t i = 0u; finite && i < static_cast<uint32_t>(model->nu); ++i) {
        if (!std::isfinite(data->ctrl[i])) {
            finite = false;
            break;
        }
    }
    if (!finite) {
        mj_resetData(model, data);
        for (uint32_t i = 0u; i < CORD_SIM_MAX_ACTUATORS; ++i) {
            backend->hold_q[i] = 0.0;
            backend->prev_mode[i] = CORD_ACT_MODE_DISABLE;
        }
        zero_outputs(out_states, state_count, out_imu, imu_count);
        return CORD_OK;
    }

    for (uint32_t i = 0u; i < backend->actuator_count; ++i) {
        cord_hal_mech_state_t& state = out_states[i];
        state.stamp_mono_ns = 0u;
        state.q_mech = data->qpos[backend->qpos_adr[i]];
        state.dq_mech = data->qvel[backend->dof_adr[i]];
        state.ddq_mech = data->qacc[backend->dof_adr[i]];
        state.tau_mech = data->ctrl[i];
        state.status_word = (backend->prev_mode[i] == CORD_ACT_MODE_DISABLE) ? 0u : 1u;
        state.mode_actual = backend->prev_mode[i];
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

int32_t mj_get_caps(const void* ctx, uint32_t* out_supported_modes_mask) {
    if (ctx == nullptr || out_supported_modes_mask == nullptr) {
        return CORD_ERR_INVAL;
    }
    *out_supported_modes_mask =
        CORD_SIM_BACKEND_MODE_BIT(CORD_ACT_MODE_DISABLE) | CORD_SIM_BACKEND_MODE_BIT(CORD_ACT_MODE_CSP) |
        CORD_SIM_BACKEND_MODE_BIT(CORD_ACT_MODE_CSV) | CORD_SIM_BACKEND_MODE_BIT(CORD_ACT_MODE_CST) |
        CORD_SIM_BACKEND_MODE_BIT(CORD_ACT_MODE_MIT) | CORD_SIM_BACKEND_MODE_BIT(CORD_ACT_MODE_HOLD);
    return CORD_OK;
}

const cord_sim_backend_ops_t kMujocoOps = {
    CORD_SIM_BACKEND_ABI_VERSION,
    static_cast<uint32_t>(sizeof(cord_sim_backend_ops_t)),
    "mujoco",
    mj_create,
    mj_destroy,
    mj_reset,
    mj_step,
    mj_get_caps,
};

}  // namespace

extern "C" CORD_ABI_EXPORT const cord_sim_backend_ops_t* cord_sim_backend_plugin_entry(void) {
    return &kMujocoOps;
}
