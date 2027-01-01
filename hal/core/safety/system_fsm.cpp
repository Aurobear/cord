/**
 * @file system_fsm.cpp
 * @brief SafetyCage 6×6 状态机、过渡子态与五步原子恢复前检实现。
 */

#include "cord/core/safety.hpp"

namespace cord::core {

void SystemFsm::enter_state(uint32_t next, FsmSubState sub, uint64_t now_ns, bool bump_epoch) noexcept {
    state_ = next;
    sub_state_ = sub;
    sub_enter_ns_ = now_ns;
    if (bump_epoch) {
        ++active_epoch_;
        ++domain_revision_;
    }
}

void SystemFsm::reset(bool calib_corrupt_locked) noexcept {
    state_ = CORD_FSM_INIT;
    sub_state_ = FsmSubState::kNone;
    active_epoch_ = 0u;
    domain_revision_ = 1u;
    sub_enter_ns_ = 0u;
    cmd_inhibit_ = true;
    calib_locked_ = calib_corrupt_locked;
    fault_cleared_ = true;
}

TransitionReason SystemFsm::finish_init(bool ok, bool fatal, uint64_t now_ns) noexcept {
    if (state_ != CORD_FSM_INIT) {
        return TransitionReason::kStateRejected;
    }
    if (fatal) {
        trigger_estop(now_ns);
        return TransitionReason::kOk;
    }
    if (!ok) {
        trigger_error(now_ns);
        return TransitionReason::kOk;
    }
    enter_state(CORD_FSM_DISABLED, FsmSubState::kDisablingPending, now_ns, false);
    cmd_inhibit_ = true;
    return TransitionReason::kOk;
}

void SystemFsm::trigger_error(uint64_t now_ns) noexcept {
    if (state_ == CORD_FSM_ESTOP) {
        return;
    }
    fault_cleared_ = false;
    enter_state(CORD_FSM_FAULT, FsmSubState::kFaultDisabling, now_ns, true);
    cmd_inhibit_ = true;
}

void SystemFsm::trigger_estop(uint64_t now_ns) noexcept {
    fault_cleared_ = false;
    enter_state(CORD_FSM_ESTOP, FsmSubState::kNone, now_ns, true);
    cmd_inhibit_ = true;
}

void SystemFsm::mark_fault_cleared() noexcept {
    if (state_ == CORD_FSM_FAULT) {
        fault_cleared_ = true;
    }
}

void SystemFsm::tick(const FsmTickInputs& in) noexcept {
    if (in.calib_corrupt_locked) {
        calib_locked_ = true;
    }
    if (state_ == CORD_FSM_ESTOP) {
        return;
    }
    if (in.effective_estop) {
        trigger_estop(in.now_mono_ns);
        return;
    }
    if (in.domain_error_fault) {
        if (state_ != CORD_FSM_FAULT) {
            trigger_error(in.now_mono_ns);
            return;
        }
        fault_cleared_ = false;
    }

    switch (state_) {
    case CORD_FSM_DISABLED:
        if (sub_state_ == FsmSubState::kDisablingPending) {
            if (in.all_buses_disable_confirmed) {
                enter_state(CORD_FSM_DISABLED, FsmSubState::kDisabledConfirmed, in.now_mono_ns, false);
            } else if (in.disable_timeout_expired) {
                trigger_error(in.now_mono_ns);
            }
        }
        break;
    case CORD_FSM_HOLDING:
        if (sub_state_ == FsmSubState::kEnablingPending) {
            if (in.enable_timeout_or_hw_fault) {
                trigger_error(in.now_mono_ns);
            } else if (in.all_critical_enabled) {
                enter_state(CORD_FSM_HOLDING, FsmSubState::kHoldingReady, in.now_mono_ns, false);
                cmd_inhibit_ = false;
            }
        }
        break;
    case CORD_FSM_FAULT:
        if (sub_state_ == FsmSubState::kFaultDisabling &&
            (in.all_buses_disable_confirmed || in.disable_timeout_expired)) {
            enter_state(CORD_FSM_FAULT, FsmSubState::kFaultConfirmed, in.now_mono_ns, false);
        }
        break;
    default:
        break;
    }
}

TransitionReason SystemFsm::request_state(uint32_t target_state, const FsmTickInputs& in,
                                          bool driver_fault_clear_on_enable) noexcept {
    if (in.calib_corrupt_locked) {
        calib_locked_ = true;
    }
    if (state_ == CORD_FSM_ESTOP) {
        return TransitionReason::kEstopLatched;
    }
    if (target_state > CORD_FSM_ESTOP) {
        return TransitionReason::kStateRejected;
    }
    if (target_state == CORD_FSM_ESTOP) {
        trigger_estop(in.now_mono_ns);
        return TransitionReason::kOk;
    }
    if (calib_locked_ && (target_state == CORD_FSM_HOLDING || target_state == CORD_FSM_RUN)) {
        return TransitionReason::kCalibLocked;
    }

    switch (state_) {
    case CORD_FSM_INIT:
        if (target_state == CORD_FSM_DISABLED) {
            enter_state(CORD_FSM_DISABLED, FsmSubState::kDisablingPending, in.now_mono_ns, false);
            cmd_inhibit_ = true;
            return TransitionReason::kOk;
        }
        if (target_state == CORD_FSM_FAULT) {
            trigger_error(in.now_mono_ns);
            return TransitionReason::kOk;
        }
        return TransitionReason::kStateRejected;

    case CORD_FSM_DISABLED:
        if (target_state == CORD_FSM_DISABLED) {
            return TransitionReason::kOk;
        }
        if (target_state == CORD_FSM_HOLDING) {
            if (sub_state_ != FsmSubState::kDisabledConfirmed) {
                return TransitionReason::kStateRejected;
            }
            if (in.cal_tx_busy) {
                return TransitionReason::kCalBusy;
            }
            if (in.fault_clear_in_progress) {
                return TransitionReason::kFaultNotCleared;
            }
            if (!in.limits_settled_for_recovery) {
                return TransitionReason::kLimitsNotSettled;
            }
            if (in.effective_estop) {
                return TransitionReason::kEstopLatched;
            }
            enter_state(CORD_FSM_HOLDING, FsmSubState::kEnablingPending, in.now_mono_ns, true);
            cmd_inhibit_ = true;
            return TransitionReason::kOk;
        }
        if (target_state == CORD_FSM_FAULT) {
            trigger_error(in.now_mono_ns);
            return TransitionReason::kOk;
        }
        return TransitionReason::kStateRejected;

    case CORD_FSM_HOLDING:
        if (target_state == CORD_FSM_HOLDING) {
            return TransitionReason::kOk;
        }
        if (target_state == CORD_FSM_DISABLED) {
            enter_state(CORD_FSM_DISABLED, FsmSubState::kDisablingPending, in.now_mono_ns, true);
            cmd_inhibit_ = true;
            return TransitionReason::kOk;
        }
        if (target_state == CORD_FSM_RUN) {
            if (sub_state_ != FsmSubState::kHoldingReady) {
                return TransitionReason::kStateRejected;
            }
            if (in.effective_estop) {
                return TransitionReason::kEstopLatched;
            }
            if (in.domain_error_fault) {
                return TransitionReason::kStateRejected;
            }
            enter_state(CORD_FSM_RUN, FsmSubState::kNone, in.now_mono_ns, false);
            cmd_inhibit_ = false;
            return TransitionReason::kOk;
        }
        if (target_state == CORD_FSM_FAULT) {
            trigger_error(in.now_mono_ns);
            return TransitionReason::kOk;
        }
        return TransitionReason::kStateRejected;

    case CORD_FSM_RUN:
        if (target_state == CORD_FSM_RUN) {
            return TransitionReason::kOk;
        }
        if (target_state == CORD_FSM_HOLDING) {
            enter_state(CORD_FSM_HOLDING, FsmSubState::kHoldingReady, in.now_mono_ns, false);
            cmd_inhibit_ = false;
            return TransitionReason::kOk;
        }
        if (target_state == CORD_FSM_DISABLED) {
            enter_state(CORD_FSM_DISABLED, FsmSubState::kDisablingPending, in.now_mono_ns, true);
            cmd_inhibit_ = true;
            return TransitionReason::kOk;
        }
        if (target_state == CORD_FSM_FAULT) {
            trigger_error(in.now_mono_ns);
            return TransitionReason::kOk;
        }
        return TransitionReason::kStateRejected;

    case CORD_FSM_FAULT:
        if (target_state == CORD_FSM_FAULT) {
            return TransitionReason::kOk;
        }
        if (target_state == CORD_FSM_DISABLED) {
            if (sub_state_ != FsmSubState::kFaultConfirmed) {
                return TransitionReason::kStateRejected;
            }
            if (!fault_cleared_ || in.fault_clear_in_progress) {
                return TransitionReason::kFaultNotCleared;
            }
            enter_state(CORD_FSM_DISABLED, FsmSubState::kDisablingPending, in.now_mono_ns, true);
            cmd_inhibit_ = true;
            return TransitionReason::kOk;
        }
        if (target_state == CORD_FSM_HOLDING) {
            if (!driver_fault_clear_on_enable) {
                return TransitionReason::kStateRejected;
            }
            if (sub_state_ != FsmSubState::kFaultConfirmed) {
                return TransitionReason::kStateRejected;
            }
            if (!fault_cleared_ || in.fault_clear_in_progress) {
                return TransitionReason::kFaultNotCleared;
            }
            if (!in.limits_settled_for_recovery) {
                return TransitionReason::kLimitsNotSettled;
            }
            if (in.effective_estop) {
                return TransitionReason::kEstopLatched;
            }
            if (in.cal_tx_busy) {
                return TransitionReason::kCalBusy;
            }
            fault_cleared_ = false;
            enter_state(CORD_FSM_HOLDING, FsmSubState::kEnablingPending, in.now_mono_ns, true);
            cmd_inhibit_ = true;
            return TransitionReason::kOk;
        }
        return TransitionReason::kStateRejected;

    default:
        return TransitionReason::kStateRejected;
    }
}

}  // namespace cord::core
