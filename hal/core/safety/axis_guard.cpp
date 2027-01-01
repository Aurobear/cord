/**
 * @file axis_guard.cpp
 * @brief 单轴保护监视、三态限位、模式门禁与 Step 8 统一软件 MIT 实现。
 */

#include "cord/core/safety.hpp"

#include <cmath>

namespace cord::core {

namespace {

constexpr double kSlowDriftAlpha = 0.004987520807317685; /* 1 - exp(-1ms / 200ms) */

double effective_effort_limit(const AxisGuardState& st, const AxisConfig& cfg) noexcept {
    if (std::isfinite(st.runtime_effort_limit) && st.runtime_effort_limit > 0.0) {
        return st.runtime_effort_limit;
    }
    if (std::isfinite(cfg.effort_limit) && cfg.effort_limit > 0.0) {
        return cfg.effort_limit;
    }
    return 0.0;
}

double clamp_symmetric(double value, double limit) noexcept {
    if (!(limit > 0.0)) {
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

void fill_disable_cmd(cord_hal_mech_cmd_t& out) noexcept {
    out = cord_hal_mech_cmd_t{};
    out.mode = CORD_ACT_MODE_DISABLE;
}

void fill_hold_cmd(cord_hal_mech_cmd_t& out, const AxisConfig& cfg, const AxisGuardState& st,
                   double anchor_joint) noexcept {
    out = cord_hal_mech_cmd_t{};
    out.mode = CORD_ACT_MODE_HOLD;
    out.q_des = cfg.sign * (anchor_joint + cfg.zero_offset);
    out.torque_limit = effective_effort_limit(st, cfg);
}

}  // namespace

void axis_guard_init(AxisGuardState& st, const AxisConfig& cfg) noexcept {
    st = AxisGuardState{};
    st.state_hold_q_anchor = 0.0;
    st.state_hold_anchor_valid = false;
    st.prev_state_hold = false;
    if (std::isfinite(cfg.effort_limit) && cfg.effort_limit > 0.0) {
        st.runtime_effort_limit = cfg.effort_limit;
    } else {
        st.runtime_effort_limit = 0.0;
    }
}

void axis_guard_unlock_on_enable(AxisGuardState& st) noexcept {
    st.tripped = false;
    st.trip_fault_code = CORD_FAULT_NONE;
    st.torque_over_since_ns = 0u;
    st.vel_over_since_ns = 0u;
    st.pos_over_since_ns = 0u;
    st.slow_drift_base = 0.0;
    st.slow_drift_init = false;
    st.last_valid_q_des = 0.0;
    st.hold_q_anchor = 0.0;
    st.hold_anchor_valid = false;
    st.prev_hold_flag = false;
    st.state_hold_q_anchor = 0.0;
    st.state_hold_anchor_valid = false;
    st.prev_state_hold = false;
}

bool axis_guard_set_effort_limit(AxisGuardState& st, const AxisConfig& cfg, double new_limit) noexcept {
    if (!std::isfinite(new_limit) || new_limit <= 0.0) {
        return false;
    }
    double clamped = new_limit;
    if (std::isfinite(cfg.effort_limit) && cfg.effort_limit > 0.0 && clamped > cfg.effort_limit) {
        clamped = cfg.effort_limit;
    }
    st.runtime_effort_limit = clamped;
    return true;
}

bool axis_guard_monitor(AxisGuardState& st, const AxisConfig& cfg, double q_fb, double dq_fb, double tau_fb,
                        uint32_t actual_sent_mode, uint64_t now_mono_ns, uint32_t& out_fault_code) noexcept {
    if (st.tripped) {
        out_fault_code = st.trip_fault_code;
        return true;
    }
    out_fault_code = CORD_FAULT_NONE;
    if (!std::isfinite(q_fb) || !std::isfinite(dq_fb) || !std::isfinite(tau_fb)) {
        st.tripped = true;
        st.trip_fault_code = CORD_FAULT_SAFETY_AXIS_TRIP;
        out_fault_code = st.trip_fault_code;
        return true;
    }
    if (actual_sent_mode == CORD_ACT_MODE_DISABLE) {
        st.torque_over_since_ns = 0u;
        st.vel_over_since_ns = 0u;
        st.pos_over_since_ns = 0u;
        st.slow_drift_init = false;
        return false;
    }

    const double effort_limit = effective_effort_limit(st, cfg);

    /* 力矩超限持续窗。 */
    if (effort_limit > 0.0 && std::fabs(tau_fb) > effort_limit) {
        if (st.torque_over_since_ns == 0u) {
            st.torque_over_since_ns = now_mono_ns;
        }
        const uint64_t window_ns = static_cast<uint64_t>(cfg.torque_trip_ms) * 1000000ULL;
        if (now_mono_ns >= st.torque_over_since_ns && (now_mono_ns - st.torque_over_since_ns) >= window_ns) {
            st.tripped = true;
            st.trip_fault_code = CORD_FAULT_SAFETY_AXIS_TRIP;
            out_fault_code = st.trip_fault_code;
            return true;
        }
    } else {
        st.torque_over_since_ns = 0u;
    }

    /* 速度超限持续窗。 */
    if (cfg.vel_limit > 0.0 && std::fabs(dq_fb) > cfg.vel_limit) {
        if (st.vel_over_since_ns == 0u) {
            st.vel_over_since_ns = now_mono_ns;
        }
        const uint64_t window_ns = static_cast<uint64_t>(cfg.vel_trip_ms) * 1000000ULL;
        if (now_mono_ns >= st.vel_over_since_ns && (now_mono_ns - st.vel_over_since_ns) >= window_ns) {
            st.tripped = true;
            st.trip_fault_code = CORD_FAULT_SAFETY_AXIS_TRIP;
            out_fault_code = st.trip_fault_code;
            return true;
        }
    } else {
        st.vel_over_since_ns = 0u;
    }

    /* 位置保护：continuous 旁路，实发 DISABLE 已在上面整体挂起。 */
    const bool pos_guard_enabled = cfg.has_pos_limits && cfg.joint_type != CORD_JOINT_TYPE_CONTINUOUS &&
                                   std::isfinite(cfg.pos_min) && std::isfinite(cfg.pos_max) &&
                                   cfg.pos_max > cfg.pos_min;
    if (!pos_guard_enabled) {
        st.pos_over_since_ns = 0u;
        st.slow_drift_init = false;
        return false;
    }

    const bool above = q_fb > cfg.pos_max;
    const bool below = q_fb < cfg.pos_min;
    if (!above && !below) {
        st.pos_over_since_ns = 0u;
        st.slow_drift_init = false;
        return false;
    }

    const double direction = above ? 1.0 : -1.0;
    const double interval = cfg.pos_max - cfg.pos_min;
    const double depth = above ? (q_fb - cfg.pos_max) : (cfg.pos_min - q_fb);

    bool position_condition = depth > (0.05 * interval);
    if (!position_condition && cfg.vel_limit > 0.0) {
        position_condition = (direction * dq_fb) > (0.5 * cfg.vel_limit);
    }
    if (!position_condition && effort_limit > 0.0) {
        position_condition = (direction * tau_fb) > effort_limit;
    }

    if (!st.slow_drift_init) {
        st.slow_drift_base = q_fb;
        st.slow_drift_init = true;
    } else {
        st.slow_drift_base += kSlowDriftAlpha * (q_fb - st.slow_drift_base);
    }
    if (direction * (q_fb - st.slow_drift_base) > cfg.slow_drift_thresh) {
        position_condition = true;
    }

    if (position_condition) {
        if (st.pos_over_since_ns == 0u) {
            st.pos_over_since_ns = now_mono_ns;
        }
        const uint64_t window_ns = static_cast<uint64_t>(cfg.pos_trip_ms) * 1000000ULL;
        if (now_mono_ns >= st.pos_over_since_ns && (now_mono_ns - st.pos_over_since_ns) >= window_ns) {
            st.tripped = true;
            st.trip_fault_code = CORD_FAULT_SAFETY_AXIS_TRIP;
            out_fault_code = st.trip_fault_code;
            return true;
        }
    } else {
        st.pos_over_since_ns = 0u;
    }
    return false;
}

AxisEvalResult axis_guard_process_cmd(AxisGuardState& st, const AxisConfig& cfg, const cord_joint_cmd_t& cmd,
                                      double q_fb, double dq_fb, uint32_t fsm_state, bool force_disable,
                                      bool force_hold) noexcept {
    AxisEvalResult result{};

    /* 非 RUN 态、跳闸或强制失能：安全输出 DISABLE 并清除全部悬停锚点。 */
    if (force_disable || st.tripped || fsm_state == CORD_FSM_INIT || fsm_state == CORD_FSM_DISABLED ||
        fsm_state == CORD_FSM_FAULT || fsm_state == CORD_FSM_ESTOP) {
        st.prev_state_hold = false;
        st.state_hold_anchor_valid = false;
        st.prev_hold_flag = false;
        st.hold_anchor_valid = false;
        if (st.tripped) {
            result.fault_code = st.trip_fault_code;
        }
        fill_disable_cmd(result.out_mech_cmd);
        return result;
    }

    /* 状态悬停（HOLDING / force_hold）使用独立锚点，与 RUN 态 HOLD_CURRENT 彻底分离。 */
    const bool in_state_hold = (fsm_state == CORD_FSM_HOLDING) || force_hold;
    if (in_state_hold) {
        if (!st.prev_state_hold || !st.state_hold_anchor_valid) {
            double anchor = st.last_valid_q_des;
            if (force_hold && std::isfinite(cmd.q_des)) {
                anchor = cmd.q_des;
            } else if (std::isfinite(q_fb)) {
                anchor = q_fb;
            }
            st.state_hold_q_anchor = anchor;
            st.state_hold_anchor_valid = true;
        }
        st.prev_state_hold = true;
        /* 悬停期间 RUN 态 HOLD_CURRENT 锚点不参与保持。 */
        st.prev_hold_flag = false;
        st.hold_anchor_valid = false;
        fill_hold_cmd(result.out_mech_cmd, cfg, st, st.state_hold_q_anchor);
        return result;
    }

    /* 离开 HOLDING/force_hold：清除状态悬停锚点，下次进入重新锁存。 */
    st.prev_state_hold = false;
    st.state_hold_anchor_valid = false;

    if (fsm_state != CORD_FSM_RUN) {
        result.cmd_rejected = true;
        fill_disable_cmd(result.out_mech_cmd);
        return result;
    }

    /* 有限性 / 负增益 / 负力矩上限拦截。 */
    const bool finite_ok = std::isfinite(cmd.q_des) && std::isfinite(cmd.dq_des) &&
                           std::isfinite(cmd.tau_ff) && std::isfinite(cmd.kp) && std::isfinite(cmd.kd) &&
                           std::isfinite(cmd.torque_limit) && std::isfinite(cmd.vel_limit) &&
                           std::isfinite(q_fb) && std::isfinite(dq_fb);
    if (!finite_ok || cmd.kp < 0.0 || cmd.kd < 0.0 || cmd.torque_limit < 0.0) {
        result.cmd_rejected = true;
        st.prev_hold_flag = false;
        st.hold_anchor_valid = false;
        if (!std::isfinite(cmd.q_des)) {
            result.limit_state = LimitState::kRejected;
        }
        if (std::isfinite(q_fb)) {
            fill_hold_cmd(result.out_mech_cmd, cfg, st, q_fb);
        } else {
            fill_disable_cmd(result.out_mech_cmd);
        }
        return result;
    }

    const uint32_t mode = cmd.mode;
    if (mode == CORD_ACT_MODE_DISABLE) {
        st.prev_hold_flag = false;
        st.hold_anchor_valid = false;
        fill_disable_cmd(result.out_mech_cmd);
        return result;
    }
    if (mode < CORD_ACT_MODE_CSP || mode > CORD_ACT_MODE_HOLD) {
        result.cmd_rejected = true;
        st.prev_hold_flag = false;
        st.hold_anchor_valid = false;
        fill_hold_cmd(result.out_mech_cmd, cfg, st, q_fb);
        return result;
    }

    double kp = cmd.kp;
    double kd = cmd.kd;
    if (kp > cfg.kp_max) {
        kp = cfg.kp_max;
        result.cmd_clamped = true;
    }
    if (kd > cfg.kd_max) {
        kd = cfg.kd_max;
        result.cmd_clamped = true;
    }

    const uint32_t flags = cmd.cmd_flags;
    const bool hold_flag = (flags & CORD_JCMD_F_HOLD_CURRENT) != 0u;
    if (hold_flag) {
        if (!st.prev_hold_flag || !st.hold_anchor_valid) {
            st.hold_q_anchor = q_fb;
            st.hold_anchor_valid = true;
        }
        st.prev_hold_flag = true;
    } else {
        /* 下降沿或非 HOLD_CURRENT 帧：立刻清除锚点，杜绝陈旧锚点复用。 */
        st.hold_anchor_valid = false;
        st.prev_hold_flag = false;
    }

    double q_des = cmd.q_des;
    double dq_des = ((flags & CORD_JCMD_F_USE_VEL_FF) != 0u || mode == CORD_ACT_MODE_CSV ||
                     mode == CORD_ACT_MODE_MIT)
                        ? cmd.dq_des
                        : 0.0;
    double tau_ff = ((flags & CORD_JCMD_F_USE_TAU_FF) != 0u || mode == CORD_ACT_MODE_CST ||
                     mode == CORD_ACT_MODE_MIT)
                        ? cmd.tau_ff
                        : 0.0;

    if (hold_flag) {
        q_des = st.hold_q_anchor;
        dq_des = 0.0;
        tau_ff = 0.0;
    } else if ((flags & CORD_JCMD_F_VALID) == 0u) {
        if (mode == CORD_ACT_MODE_CSP || mode == CORD_ACT_MODE_MIT) {
            q_des = st.last_valid_q_des;
            dq_des = 0.0;
            tau_ff = 0.0;
        } else {
            /* CSV / CST 模式下无有效帧时清零目标。 */
            dq_des = 0.0;
            tau_ff = 0.0;
            if (mode == CORD_ACT_MODE_CSV || mode == CORD_ACT_MODE_CST) {
                q_des = st.last_valid_q_des;
            }
        }
    }

    if (mode == CORD_ACT_MODE_HOLD) {
        double anchor = q_fb;
        if (hold_flag) {
            anchor = st.hold_q_anchor;
        } else if (std::isfinite(cmd.q_des)) {
            anchor = cmd.q_des;
        }
        fill_hold_cmd(result.out_mech_cmd, cfg, st, anchor);
        return result;
    }

    /* 三态限位：越界后允许向安全区内回拉，防锁死。 */
    LimitState limit_state = LimitState::kInside;
    bool limit_rejected = false;
    if (cfg.has_pos_limits && cfg.joint_type != CORD_JOINT_TYPE_CONTINUOUS && std::isfinite(cfg.pos_min) &&
        std::isfinite(cfg.pos_max) && cfg.pos_max > cfg.pos_min) {
        if (q_des >= cfg.pos_min && q_des <= cfg.pos_max) {
            limit_state = LimitState::kInside;
        } else {
            const bool feedback_outside = q_fb < cfg.pos_min || q_fb > cfg.pos_max;
            if (feedback_outside) {
                limit_state = LimitState::kAlreadyOutside;
                bool pulling_back = true;
                if (q_fb > cfg.pos_max && q_des > q_fb) {
                    pulling_back = false;
                } else if (q_fb < cfg.pos_min && q_des < q_fb) {
                    pulling_back = false;
                }
                if (!pulling_back) {
                    limit_rejected = true;
                }
            } else {
                limit_state = LimitState::kRejected;
                limit_rejected = true;
            }
        }
    }
    result.limit_state = limit_state;
    if (limit_rejected) {
        result.cmd_rejected = true;
        fill_hold_cmd(result.out_mech_cmd, cfg, st, q_fb);
        return result;
    }

    /* 所有校验通过后才更新 last_valid_q_des，非法/越界帧绝不污染。 */
    if ((flags & CORD_JCMD_F_VALID) != 0u || hold_flag) {
        st.last_valid_q_des = q_des;
    }

    /* 目标速度对称限幅。 */
    if (std::isfinite(cfg.vel_limit) && cfg.vel_limit > 0.0) {
        const double clamped_dq = clamp_symmetric(dq_des, cfg.vel_limit);
        if (clamped_dq != dq_des) {
            result.cmd_clamped = true;
        }
        dq_des = clamped_dq;
    }

    /* 有效力矩上限：cmd.torque_limit 仅可收紧不可放宽 runtime limit。 */
    const double runtime_limit = effective_effort_limit(st, cfg);
    const double eff_lim =
        (cmd.torque_limit > 0.0 && cmd.torque_limit < runtime_limit) ? cmd.torque_limit : runtime_limit;

    /* Step 8 统一软件 MIT（仅 MIT + use_sw_mit）与力矩限幅。 */
    double tau = tau_ff;
    double out_kp = 0.0;
    double out_kd = 0.0;
    if (mode == CORD_ACT_MODE_MIT) {
        if (cfg.use_sw_mit) {
            tau = kp * (q_des - q_fb) + kd * (dq_des - dq_fb) + tau_ff;
            /* 软件 MIT 已折算 PD 力矩，清零增益避免下游重复叠乘。 */
            out_kp = 0.0;
            out_kd = 0.0;
        } else {
            out_kp = kp;
            out_kd = kd;
        }
    } else {
        /* CSP/CSV/CST/HOLD 不携带 kp/kd。 */
        out_kp = 0.0;
        out_kd = 0.0;
    }
    const double clamped_tau = clamp_symmetric(tau, eff_lim);
    if (clamped_tau != tau) {
        result.cmd_clamped = true;
    }

    cord_hal_mech_cmd_t out{};
    out.q_des = cfg.sign * (q_des + cfg.zero_offset);
    out.dq_des = cfg.sign * dq_des;
    out.tau_ff = cfg.sign * clamped_tau;
    out.kp = out_kp;
    out.kd = out_kd;
    out.torque_limit = eff_lim;
    out.mode = mode;
    out.cmd_flags = 0u;
    result.out_mech_cmd = out;
    return result;
}

}  // namespace cord::core
