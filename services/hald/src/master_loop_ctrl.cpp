/**
 * @file master_loop_ctrl.cpp
 * @brief MasterLoop 控制队列消费、二次门禁复查与两阶段标定事务提交。
 */

#include "master_loop_internal.hpp"

#include <cord/error.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <sched.h>

namespace cord::hald {

void MasterLoop::Impl::emit_reply(const CtrlRequest& req, int32_t status, CtrlReason reason,
                                  uint32_t value_u32, double value_f64, const double* values,
                                  const uint32_t* value_axes, uint32_t value_count) {
    CtrlReply reply;
    reply.request_id = req.request_id;
    reply.op = req.op;
    reply.status = status;
    reply.reason = static_cast<uint32_t>(reason);
    reply.current_revision = revision;
    reply.active_epoch = fsm.active_epoch();
    reply.value_u32 = value_u32;
    reply.value_f64 = value_f64;
    reply.value_count = std::min(value_count, kCtrlReplyMaxValues);
    for (uint32_t i = 0u; i < reply.value_count; ++i) {
        reply.values[i] = values[i];
        reply.value_axes[i] = value_axes[i];
    }
    /* 有界重推：应答队列满时短暂让出并重试，绝不静默丢应答 */
    for (uint32_t attempt = 0u; attempt < 64u; ++attempt) {
        if (reply_queue.try_push(reply)) {
            return;
        }
        if ((attempt & 7u) == 7u) {
            (void)::sched_yield();
        }
    }
}

void MasterLoop::Impl::handle_cal_prepare(const CtrlRequest& req, uint64_t now) {
    const uint32_t axis_idx = req.arg_u32;
    if (axis_idx >= axes.size()) {
        emit_reply(req, CORD_ERR_INVAL, CtrlReason::kInvalidArgument, 0u, 0.0, nullptr, nullptr, 0u);
        return;
    }
    const bool calib_locked = calib.corrupt_locked || fsm.calib_locked();
    if (calib_locked) {
        emit_reply(req, CORD_ERR_PERM, CtrlReason::kStateRejected, 0u, 0.0, nullptr, nullptr, 0u);
        return;
    }
    AxisRuntime& axis = axes[axis_idx];
    const bool whole = (req.aux_u32 & kCalFlagWholeTransform) != 0u;
    const bool zero_current = (req.aux_u32 & kCalFlagZeroCurrent) != 0u;
    const bool is_parallel = axis.in_transform;
    double proposed_zero = 0.0;
    double new_values[8] = {0.0};
    uint32_t new_axes[8] = {0u};
    uint32_t new_count = 0u;
    if (whole && is_parallel) {
        const int32_t tf_idx = axis.transform_index;
        if (tf_idx < 0 || static_cast<std::size_t>(tf_idx) >= transforms.size()) {
            emit_reply(req, CORD_ERR_INVAL, CtrlReason::kInvalidArgument, 0u, 0.0, nullptr, nullptr, 0u);
            return;
        }
        TransformRuntime& rt = transforms[static_cast<std::size_t>(tf_idx)];
        if (rt.output_count > CORD_HAL_TRANSFORM_MAX_DOF || rt.input_count > CORD_HAL_TRANSFORM_MAX_DOF) {
            emit_reply(req, CORD_ERR_INVAL, CtrlReason::kInvalidArgument, 0u, 0.0, nullptr, nullptr, 0u);
            return;
        }
        std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> jnt_zero{};
        std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> out_zero{};
        cord_hal_transform_diag_t diag{};
        const int32_t rc = rt.ops->ik_zero_pose(rt.ctx, jnt_zero.data(), rt.output_count, out_zero.data(),
                                                rt.input_count, &diag);
        if (rc != CORD_OK) {
            emit_reply(req, CORD_ERR_INVAL, CtrlReason::kHardwareFault, 0u, 0.0, nullptr, nullptr, 0u);
            return;
        }
        bool target_found = false;
        for (uint32_t j = 0u; j < rt.input_count; ++j) {
            const uint32_t ax = static_cast<uint32_t>(rt.input_axes[j]);
            AxisRuntime& input_axis = axes[ax];
            const double target_axis_joint = rt.input_direction[j] * (out_zero[j] - rt.input_offset[j]);
            const double new_zero = input_axis.zero_offset + input_axis.q - target_axis_joint;
            new_axes[new_count] = ax;
            new_values[new_count] = new_zero;
            ++new_count;
            if (ax == axis_idx) {
                proposed_zero = new_zero;
                target_found = true;
            }
        }
        if (!target_found) {
            emit_reply(req, CORD_ERR_INVAL, CtrlReason::kInvalidArgument, 0u, 0.0, nullptr, nullptr, 0u);
            return;
        }
    } else {
        proposed_zero = zero_current ? (axis.zero_offset + axis.q) : req.value_f64;
        new_axes[0] = axis_idx;
        new_values[0] = proposed_zero;
        new_count = 1u;
    }
    core::CalPrepareRequest cal_req;
    cal_req.target_axis = axis_idx;
    cal_req.is_parallel_member = is_parallel;
    cal_req.whole_transform_zero = whole && is_parallel;
    cal_req.calib_corrupt_locked = calib_locked;
    cal_req.fsm_state = fsm.state();
    cal_req.fsm_sub = fsm.sub_state();
    cal_req.has_rx = axis.receipt.has_rx != 0u;
    const uint64_t rx_time = axis.receipt.local_rx_mono_ns;
    cal_req.rx_age_ns = (rx_time == 0u || now < rx_time) ? 0u : (now - rx_time);
    if (rx_time == 0u) {
        cal_req.rx_age_ns = 0xFFFFFFFFFFFFFFFFULL;
    }
    cal_req.abs_vel = std::fabs(axis.dq);
    cal_req.v_still = axis.cfg.v_still;
    cal_req.axis_error_code = axis.measured_fault_code;
    const int32_t rc = cal_tx.prepare(cal_req, proposed_zero);
    if (rc != CORD_OK) {
        CtrlReason reason = CtrlReason::kInvalidArgument;
        if (rc == CORD_ERR_BUSY) {
            reason = CtrlReason::kBusy;
        } else if (rc == CORD_ERR_PERM) {
            reason = CtrlReason::kStateRejected;
        } else if (rc == CORD_ERR_TIMEOUT || rc == CORD_ERR_RANGE) {
            reason = CtrlReason::kStateRejected;
        }
        emit_reply(req, rc, reason, 0u, 0.0, nullptr, nullptr, 0u);
        return;
    }
    pending_cal_valid = true;
    pending_cal_target = axis_idx;
    pending_cal_whole = whole && is_parallel;
    pending_cal_count = new_count;
    for (uint32_t i = 0u; i < new_count; ++i) {
        pending_cal_axes[i] = new_axes[i];
        pending_cal_values[i] = new_values[i];
    }
    emit_reply(req, CORD_OK, CtrlReason::kOk, axis_idx, proposed_zero, new_values, new_axes, new_count);
}

void MasterLoop::Impl::handle_cal_commit(const CtrlRequest& req) {
    if (!pending_cal_valid) {
        emit_reply(req, CORD_ERR_INVAL, CtrlReason::kStateRejected, 0u, 0.0, nullptr, nullptr, 0u);
        return;
    }
    double target_zero = 0.0;
    const int32_t rc = cal_tx.commit(target_zero);
    if (rc != CORD_OK) {
        emit_reply(req, rc, CtrlReason::kStateRejected, 0u, 0.0, nullptr, nullptr, 0u);
        return;
    }
    if (pending_cal_whole) {
        for (uint32_t i = 0u; i < pending_cal_count; ++i) {
            const uint32_t ax_idx = pending_cal_axes[i];
            if (ax_idx >= axes.size()) {
                continue;
            }
            AxisRuntime& axis = axes[ax_idx];
            axis.zero_offset = pending_cal_values[i];
            axis.cfg.zero_offset = axis.zero_offset;
            if (axis.calib_entry_index >= 0 &&
                static_cast<std::size_t>(axis.calib_entry_index) < calib.entries.size()) {
                calib.entries[static_cast<std::size_t>(axis.calib_entry_index)].zero_offset =
                    axis.zero_offset;
            }
        }
    } else if (pending_cal_target < axes.size()) {
        AxisRuntime& axis = axes[static_cast<std::size_t>(pending_cal_target)];
        axis.zero_offset = target_zero;
        axis.cfg.zero_offset = target_zero;
        if (axis.calib_entry_index >= 0 &&
            static_cast<std::size_t>(axis.calib_entry_index) < calib.entries.size()) {
            calib.entries[static_cast<std::size_t>(axis.calib_entry_index)].zero_offset = target_zero;
        }
    }
    pending_cal_valid = false;
    pending_cal_count = 0u;
    ++revision;
    emit_reply(req, CORD_OK, CtrlReason::kOk, pending_cal_target, target_zero, nullptr, nullptr, 0u);
}

void MasterLoop::Impl::drain_ctrl_queue(uint64_t now, core::FsmTickInputs& fin, bool& domain_error_fault) {
    CtrlRequest req;
    while (req_queue.try_pop(req)) {
        switch (static_cast<CtrlOp>(req.op)) {
        case CtrlOp::kEstopFast: {
            fsm.trigger_estop(now);
            sync_revision_from_fsm();
            emit_reply(req, CORD_OK, CtrlReason::kOk, 0u, 0.0, nullptr, nullptr, 0u);
            break;
        }
        case CtrlOp::kStateSet: {
            const uint32_t target_state = req.arg_u32;
            if (target_state > CORD_FSM_ESTOP) {
                emit_reply(req, CORD_ERR_INVAL, CtrlReason::kInvalidArgument, 0u, 0.0, nullptr, nullptr, 0u);
                break;
            }
            const core::TransitionReason tr =
                fsm.request_state(target_state, fin, driver_fault_clear_on_enable());
            sync_revision_from_fsm();
            if (tr == core::TransitionReason::kOk) {
                if (target_state == CORD_FSM_ESTOP) {
                    domain_error_fault = false;
                }
                emit_reply(req, CORD_OK, CtrlReason::kOk, fsm.state(), 0.0, nullptr, nullptr, 0u);
            } else {
                CtrlReason reason = CtrlReason::kStateRejected;
                int32_t status = CORD_ERR_PERM;
                if (tr == core::TransitionReason::kCalBusy) {
                    reason = CtrlReason::kBusy;
                    status = CORD_ERR_BUSY;
                } else if (tr == core::TransitionReason::kCalibLocked ||
                           tr == core::TransitionReason::kEstopLatched ||
                           tr == core::TransitionReason::kFaultNotCleared ||
                           tr == core::TransitionReason::kLimitsNotSettled ||
                           tr == core::TransitionReason::kStateRejected) {
                    reason = CtrlReason::kStateRejected;
                    status = CORD_ERR_INVAL;
                }
                emit_reply(req, status, reason, fsm.state(), 0.0, nullptr, nullptr, 0u);
            }
            break;
        }
        case CtrlOp::kFaultClear: {
            if (fsm.state() == CORD_FSM_ESTOP) {
                emit_reply(req, CORD_ERR_PERM, CtrlReason::kStateRejected, 0u, 0.0, nullptr, nullptr, 0u);
                break;
            }
            if (fsm.state() == CORD_FSM_FAULT && fsm.sub_state() != core::FsmSubState::kFaultConfirmed) {
                emit_reply(req, CORD_ERR_PERM, CtrlReason::kStateRejected, 0u, 0.0, nullptr, nullptr, 0u);
                break;
            }
            if (fault_clear_in_progress) {
                emit_reply(req, CORD_ERR_BUSY, CtrlReason::kBusy, 0u, 0.0, nullptr, nullptr, 0u);
                break;
            }
            fault_clear_in_progress = true;
            fault_clear_ticks_left = 2u;
            fin.fault_clear_in_progress = true;
            emit_reply(req, CORD_OK, CtrlReason::kOk, 0u, 0.0, nullptr, nullptr, 0u);
            break;
        }
        case CtrlOp::kCalPrepare: {
            handle_cal_prepare(req, now);
            break;
        }
        case CtrlOp::kCalCommit: {
            handle_cal_commit(req);
            break;
        }
        case CtrlOp::kCalAbort: {
            cal_tx.abort();
            pending_cal_valid = false;
            pending_cal_count = 0u;
            emit_reply(req, CORD_OK, CtrlReason::kOk, 0u, 0.0, nullptr, nullptr, 0u);
            break;
        }
        case CtrlOp::kEffortLimitSet: {
            const uint32_t ax_idx = req.arg_u32;
            if (ax_idx >= axes.size()) {
                emit_reply(req, CORD_ERR_INVAL, CtrlReason::kInvalidArgument, 0u, 0.0, nullptr, nullptr, 0u);
                break;
            }
            AxisRuntime& axis = axes[ax_idx];
            if (!core::axis_guard_set_effort_limit(axis.guard, axis.cfg, req.value_f64)) {
                emit_reply(req, CORD_ERR_INVAL, CtrlReason::kInvalidArgument, 0u, 0.0, nullptr, nullptr, 0u);
                break;
            }
            ++revision;
            emit_reply(req, CORD_OK, CtrlReason::kOk, ax_idx, axis.guard.runtime_effort_limit, nullptr,
                       nullptr, 0u);
            break;
        }
        case CtrlOp::kMechModeSet: {
            const uint32_t tf_idx = req.arg_u32;
            if (tf_idx >= transforms.size()) {
                emit_reply(req, CORD_ERR_INVAL, CtrlReason::kInvalidArgument, 0u, 0.0, nullptr, nullptr, 0u);
                break;
            }
            TransformRuntime& rt = transforms[tf_idx];
            const bool bypass = (req.aux_u32 != 0u);
            if (!core::mech_group_set_mode(rt.mech_state, bypass, fsm.state())) {
                emit_reply(req, CORD_ERR_PERM, CtrlReason::kStateRejected, 0u, 0.0, nullptr, nullptr, 0u);
                break;
            }
            ++revision;
            emit_reply(req, CORD_OK, CtrlReason::kOk, tf_idx, 0.0, nullptr, nullptr, 0u);
            break;
        }
        default: {
            emit_reply(req, CORD_ERR_UNSUPPORTED, CtrlReason::kNotSupported, 0u, 0.0, nullptr, nullptr, 0u);
            break;
        }
        }
    }
}

}  // namespace cord::hald
