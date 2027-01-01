/**
 * @file calibration_tx.cpp
 * @brief 两阶段标零事务：主拍前置校验、并联单电机孤立标零拒绝与原子提交/中止。
 */

#include "cord/core/safety.hpp"

#include <cmath>

namespace cord::core {

void CalibrationTx::reset() noexcept {
    phase_ = CalTxPhase::kIdle;
    target_axis_ = 0u;
    staged_zero_ = 0.0;
}

int32_t CalibrationTx::prepare(const CalPrepareRequest& req, double proposed_zero) noexcept {
    if (req.calib_corrupt_locked) {
        return CORD_ERR_PERM;
    }
    if (phase_ != CalTxPhase::kIdle) {
        return CORD_ERR_BUSY;
    }
    /* 并联机构必须整组调 ik_zero_pose，严禁单电机孤立标零。 */
    if (req.is_parallel_member && !req.whole_transform_zero) {
        return CORD_ERR_PERM;
    }
    if (req.fsm_state != CORD_FSM_DISABLED || req.fsm_sub != FsmSubState::kDisabledConfirmed) {
        return CORD_ERR_INVAL;
    }
    if (!req.has_rx) {
        return CORD_ERR_INVAL;
    }
    if (req.rx_age_ns > 50000000ULL) {
        return CORD_ERR_TIMEOUT;
    }
    if (!std::isfinite(req.abs_vel) || !std::isfinite(req.v_still) || !std::isfinite(proposed_zero)) {
        return CORD_ERR_INVAL;
    }
    if (!(req.abs_vel < req.v_still)) {
        return CORD_ERR_RANGE;
    }
    if (req.axis_error_code != 0u) {
        return CORD_ERR_INVAL;
    }

    phase_ = CalTxPhase::kPrepared;
    target_axis_ = req.target_axis;
    staged_zero_ = proposed_zero;
    return CORD_OK;
}

int32_t CalibrationTx::commit(double& target_zero_offset) noexcept {
    if (phase_ != CalTxPhase::kPrepared) {
        return CORD_ERR_INVAL;
    }
    target_zero_offset = staged_zero_;
    phase_ = CalTxPhase::kIdle;
    target_axis_ = 0u;
    staged_zero_ = 0.0;
    return CORD_OK;
}

void CalibrationTx::abort() noexcept {
    phase_ = CalTxPhase::kIdle;
    target_axis_ = 0u;
    staged_zero_ = 0.0;
}

}  // namespace cord::core
