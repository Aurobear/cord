/**
 * @file mech_group_guard.cpp
 * @brief 机构门控：模式一致性、奇异 hold-last、连续超限级联与输入故障同拍级联。
 */

#include "cord/core/safety.hpp"

#include <cmath>

namespace cord::core {

void mech_group_init(MechGroupState& st, bool default_bypass) noexcept {
    st = MechGroupState{};
    st.bypass_mode = default_bypass;
}

bool mech_group_set_mode(MechGroupState& st, bool bypass, uint32_t fsm_state) noexcept {
    if (st.faulted) {
        return false;
    }
    if (fsm_state != CORD_FSM_DISABLED && fsm_state != CORD_FSM_HOLDING) {
        return false;
    }
    st.bypass_mode = bypass;
    st.sing_streak = 0u;
    st.has_last_valid = false;
    return true;
}

MechGroupCheck mech_group_validate_modes(const uint32_t* modes, uint32_t count) noexcept {
    MechGroupCheck result{};
    if (modes == nullptr || count == 0u || count > CORD_HAL_TRANSFORM_MAX_DOF) {
        result.ok = false;
        result.hold_last = true;
        return result;
    }
    const uint32_t first = modes[0];
    for (uint32_t index = 1u; index < count; ++index) {
        if (modes[index] != first) {
            result.ok = false;
            result.hold_last = true;
            return result;
        }
    }
    return result;
}

MechGroupCheck mech_group_handle_transform_diag(MechGroupState& st, const MechGroupConfig& cfg,
                                                const cord_hal_transform_diag_t& diag,
                                                bool any_input_faulted) noexcept {
    MechGroupCheck result{};

    if (any_input_faulted) {
        st.faulted = true;
        st.sing_streak = 0u;
        result.ok = false;
        result.hold_last = false;
        result.cascade_disable = true;
        result.fault_code = CORD_FAULT_SAFETY_AXIS_TRIP;
        return result;
    }

    if (st.faulted) {
        result.ok = false;
        result.hold_last = true;
        result.cascade_disable = true;
        result.fault_code = CORD_FAULT_XFORM_SINGULARITY;
        return result;
    }

    if (st.bypass_mode) {
        result.ok = true;
        return result;
    }

    const bool status_ok = diag.status == CORD_HAL_TRANSFORM_OK;
    const bool sigma_invalid = !std::isfinite(diag.sigma_min) || diag.sigma_min < cfg.min_sigma;
    const bool singular_status =
        diag.status == CORD_HAL_TRANSFORM_SINGULARITY || diag.status == CORD_HAL_TRANSFORM_NO_CONVERGE;
    const bool singular = status_ok ? sigma_invalid : singular_status;

    if (!status_ok && !singular) {
        /* 维度错/非有限/越界等硬变换错误立即级联失能。 */
        st.faulted = true;
        st.sing_streak = 0u;
        result.ok = false;
        result.hold_last = true;
        result.cascade_disable = true;
        result.fault_code = CORD_FAULT_XFORM_SINGULARITY;
        return result;
    }

    if (singular) {
        ++st.sing_streak;
        result.ok = false;
        result.hold_last = true;
        result.fault_code = CORD_FAULT_XFORM_SINGULARITY;
        const uint32_t limit_ticks = (cfg.sing_limit_ticks == 0u) ? 1u : cfg.sing_limit_ticks;
        if (st.sing_streak >= limit_ticks) {
            st.faulted = true;
            result.cascade_disable = true;
        }
        return result;
    }

    st.sing_streak = 0u;
    result.ok = true;
    return result;
}

}  // namespace cord::core
