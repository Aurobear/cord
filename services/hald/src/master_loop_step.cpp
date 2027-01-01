/**
 * @file master_loop_step.cpp
 * @brief MasterLoop Step 1–9 单拍主路径、并联槽/直驱统一保护语义与无锁状态快照发布。
 */

#include "master_loop_internal.hpp"

#include <cord/error.h>
#include <cord/pod/joint.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>

namespace cord::hald {

void MasterLoop::Impl::record_fault(uint32_t code, core::FaultSeverity severity, uint32_t axis_or_bus,
                                    uint32_t vendor, uint64_t now) {
    if (code == CORD_FAULT_NONE) {
        return;
    }
    core::FaultRecord rec;
    rec.stamp_mono_ns = now;
    rec.fault_code = code;
    rec.vendor_code = vendor;
    rec.axis_or_bus = axis_or_bus;
    rec.severity = severity;
    rec.fsm_state = fsm.state();
    rec.epoch = fsm.active_epoch();
    (void)journal.push(rec);
    if (recent_fault_count < kStatusRecentFaults) {
        recent_faults[recent_fault_count] = rec;
        ++recent_fault_count;
    } else {
        for (uint32_t i = 1u; i < kStatusRecentFaults; ++i) {
            recent_faults[i - 1u] = recent_faults[i];
        }
        recent_faults[kStatusRecentFaults - 1u] = rec;
    }
    last_fault_code = code;
}

void MasterLoop::Impl::sync_revision_from_fsm() {
    const uint32_t fsm_rev = fsm.domain_revision();
    if (fsm_rev != last_fsm_rev) {
        last_fsm_rev = fsm_rev;
        ++revision;
    }
}

void MasterLoop::Impl::handle_group_fault(uint32_t group_index, uint32_t code, bool& domain_error_fault) {
    if (group_index >= groups.size()) {
        domain_error_fault = true;
        return;
    }
    GroupRuntime& group = groups[group_index];
    if (!group.faulted) {
        group.faulted = true;
        group.fault_code = code;
        if (group_index < 32u) {
            group_fault_summary |= (1u << group_index);
        }
        if (group.fault_scope_global) {
            domain_error_fault = true;
        }
    }
}

void MasterLoop::Impl::handle_axis_fault(uint32_t axis_index, uint32_t code, uint64_t now,
                                         bool& domain_error_fault) {
    if (axis_index >= axes.size()) {
        domain_error_fault = true;
        return;
    }
    AxisRuntime& axis = axes[axis_index];
    if (axis.trip_reported) {
        return;
    }
    axis.trip_reported = true;
    const uint32_t trip_code = (code == CORD_FAULT_NONE) ? CORD_FAULT_SAFETY_AXIS_TRIP : code;
    record_fault(trip_code, core::FaultSeverity::kError, axis_index, axis.measured_vendor_error, now);
    if (axis.has_group) {
        handle_group_fault(axis.group_index, trip_code, domain_error_fault);
    } else {
        domain_error_fault = true;
    }
}

void MasterLoop::Impl::note_transition(uint32_t before_state, uint32_t before_sub, uint64_t now,
                                       bool& domain_error_fault) {
    const uint32_t state = fsm.state();
    const uint32_t sub = static_cast<uint32_t>(fsm.sub_state());
    if (state == CORD_FSM_ESTOP && before_state != CORD_FSM_ESTOP) {
        estop_phase_start_ns = now;
        capture_estop_baselines(true);
        core::FaultRecord trigger;
        trigger.stamp_mono_ns = now;
        trigger.fault_code =
            (last_fault_code != CORD_FAULT_NONE) ? last_fault_code : CORD_FAULT_SAFETY_HW_ESTOP;
        trigger.axis_or_bus = 0u;
        trigger.severity = core::FaultSeverity::kFatal;
        trigger.fsm_state = state;
        trigger.epoch = fsm.active_epoch();
        if (!wrote_estop_blackbox) {
            journal.freeze_estop_blackbox(trigger);
            wrote_estop_blackbox = true;
            record_fault(trigger.fault_code, core::FaultSeverity::kFatal, 0u, 0u, now);
        }
    }
    if ((sub == static_cast<uint32_t>(core::FsmSubState::kDisablingPending) && before_sub != sub) ||
        (sub == static_cast<uint32_t>(core::FsmSubState::kFaultDisabling) && before_sub != sub)) {
        disable_phase_start_ns = now;
        capture_disable_baselines(true);
    }
    if (state == CORD_FSM_FAULT && before_state != CORD_FSM_FAULT) {
        disable_phase_start_ns = now;
        capture_disable_baselines(true);
    }
    if (sub == static_cast<uint32_t>(core::FsmSubState::kEnablingPending) && before_sub != sub) {
        enable_phase_start_ns = now;
        for (AxisRuntime& axis : axes) {
            core::axis_guard_unlock_on_enable(axis.guard);
            axis.trip_reported = false;
        }
    }
    if (state == CORD_FSM_RUN && before_state != CORD_FSM_RUN) {
        for (GroupRuntime& group : groups) {
            group.stale_since_ns = now;
            group.timeout_holding = false;
            for (SlotRuntime& slot : group.slots) {
                slot.disabled_latched = false;
                cord_joint_cmd_t& last = slot.eff_cmd;
                std::memset(&last, 0, sizeof(last));
                last.mode = CORD_ACT_MODE_HOLD;
                last.q_des = slot.q;
                last.dq_des = 0.0;
                last.tau_ff = 0.0;
                last.torque_limit = slot.effort_limit;
                last.vel_limit = slot.vel_limit;
                last.cmd_flags = CORD_JCMD_F_VALID;
                slot.guard.last_valid_q_des = slot.q;
                slot.guard.hold_anchor_valid = false;
                slot.guard.prev_hold_flag = false;
                slot.guard.state_hold_anchor_valid = false;
                slot.guard.prev_state_hold = false;
                slot.has_eff_cmd = true;
            }
        }
        for (AxisRuntime& axis : axes) {
            axis.guard.last_valid_q_des = axis.q;
        }
    }
    if (state != CORD_FSM_RUN) {
        for (GroupRuntime& group : groups) {
            group.timeout_holding = false;
            for (SlotRuntime& slot : group.slots) {
                slot.disabled_latched = false;
            }
        }
    }
    if (fsm.state() == CORD_FSM_ESTOP) {
        domain_error_fault = false;
    }
    last_fsm_state = state;
    last_fsm_sub = sub;
}

void MasterLoop::Impl::step_write_safety_page(uint64_t now) {
    if (!safety_open) {
        return;
    }
    const bool calib_locked = calib.corrupt_locked || fsm.calib_locked();
    cord_domain_safety_t ds = CORD_DOMAIN_SAFETY_INIT;
    ds.domain_session_id = domain_session_id;
    ds.active_epoch = teardown_epoch_active ? teardown_epoch : fsm.active_epoch();
    ds.domain_fsm_state = fsm.state();
    uint32_t flags = CORD_DOM_F_ONLINE;
    if (fsm.cmd_inhibit() || session_changed || !admitting || calib_locked) {
        flags |= CORD_DOM_F_CMD_INHIBIT;
    }
    if (fsm.state() == CORD_FSM_FAULT) {
        flags |= CORD_DOM_F_FAULT_ACTIVE;
    }
    if (fsm.state() == CORD_FSM_ESTOP || teardown_epoch_active) {
        if (fsm.state() == CORD_FSM_ESTOP) {
            flags |= CORD_DOM_F_ESTOP_ASSERTED;
        }
        if (teardown_epoch_active && fsm.state() != CORD_FSM_ESTOP) {
            flags |= CORD_DOM_F_CMD_INHIBIT;
        }
    }
    ds.domain_flags = flags;
    ds.fault_scope = domain_fault_scope_global ? CORD_FAULT_SCOPE_GLOBAL : CORD_FAULT_SCOPE_LOCAL;
    ds.fault_summary_bits = group_fault_summary;
    ds.heartbeat = ++heartbeat;
    ds.heartbeat_timeout_ms = heartbeat_timeout_ms;
    ds.last_update_mono_ns = now;
    ds.domain_revision = revision;
    const int32_t rc = cord_safety_write_domain(&safety_handle, domain_id, &ds);
    if (rc == CORD_ERR_SESSION_CHANGED) {
        session_changed = true;
    }
    if (safety_global_open) {
        cord_global_safety_t global = CORD_GLOBAL_SAFETY_INIT;
        global.struct_size = static_cast<uint32_t>(sizeof(global));
        global.global_session_id = global_session_id;
        global.global_estop_latch = (fsm.state() == CORD_FSM_ESTOP) ? 1u : 0u;
        global.estop_source_mask =
            (fsm.state() == CORD_FSM_ESTOP) ? (1u << domain_id) : 0u;
        global.state_revision = revision;
        global.proxy_rx_mono_ns = 0u;
        const int32_t grc = cord_safety_write_global(&safety_global_handle, &global);
        if (grc == CORD_ERR_SESSION_CHANGED) {
            session_changed = true;
        }
    }
}

void MasterLoop::Impl::publish_status(uint64_t now) {
    const bool calib_locked = calib.corrupt_locked || fsm.calib_locked();
    DomainStatus status;
    status.fsm_state = fsm.state();
    status.sub_state = static_cast<uint32_t>(fsm.sub_state());
    status.active_epoch = teardown_epoch_active ? teardown_epoch : fsm.active_epoch();
    status.domain_revision = revision;
    status.fault_code = last_fault_code;
    status.fault_summary_bits = group_fault_summary;
    status.domain_flags = CORD_DOM_F_ONLINE;
    if (fsm.cmd_inhibit() || session_changed || !admitting || calib_locked) {
        status.domain_flags |= CORD_DOM_F_CMD_INHIBIT;
    }
    if (fsm.state() == CORD_FSM_FAULT) {
        status.domain_flags |= CORD_DOM_F_FAULT_ACTIVE;
    }
    if (fsm.state() == CORD_FSM_ESTOP) {
        status.domain_flags |= CORD_DOM_F_ESTOP_ASSERTED;
    }
    status.heartbeat = heartbeat;
    status.last_tick_ns = now;
    status.cmd_inhibit = (fsm.cmd_inhibit() || session_changed || !admitting) ? 1u : 0u;
    status.calib_locked = calib_locked ? 1u : 0u;
    status.session_changed = session_changed ? 1u : 0u;
    status.group_fault_mask = group_fault_summary;
    status.tick_count = tick_count;
    status.overrun_count = overrun_count;
    status.fault_dropped = journal.dropped_count();
    status.fault_pending = journal.pending_count();
    status.fault_blackbox_frozen = journal.blackbox_frozen() ? 1u : 0u;
    status.fault_first_valid = journal.has_first_fault() ? 1u : 0u;
    if (journal.has_first_fault()) {
        status.first_fault = journal.first_fault();
    }
    if (journal.blackbox_frozen()) {
        status.estop_trigger = journal.estop_trigger();
    }
    status.recent_fault_count = recent_fault_count;
    for (uint32_t i = 0u; i < recent_fault_count; ++i) {
        status.recent_faults[i] = recent_faults[i];
    }
    status.cycle_max_ns = cycle_max_ns;
    for (uint32_t b = 0u; b < num_buses() && b < kHalMaxBuses; ++b) {
        if (!busy_dead(b, bus_diags)) {
            status.bus_online_mask |= (1u << b);
        }
    }
    const uint32_t active = active_slot.load(std::memory_order_seq_cst);
    uint32_t chosen = active;
    bool found = false;
    for (uint32_t off = 1u; off < detail::kStatusSlotCount; ++off) {
        const uint32_t idx = (active + off) & detail::kStatusSlotMask;
        if (slot_readers[idx].load(std::memory_order_seq_cst) == 0u) {
            chosen = idx;
            found = true;
            break;
        }
    }
    if (!found) {
        /* 所有候选槽均被读者占用：跳过本拍发布，绝不阻塞 1kHz 控制 */
        return;
    }
    status_slots[chosen] = status;
    active_slot.store(chosen, std::memory_order_seq_cst);
}

void MasterLoop::Impl::handle_slots_prepare(uint64_t now, uint32_t live_state, bool state_disable,
                                            bool force_hold_all, bool& domain_error_fault) {
    (void)state_disable;
    (void)force_hold_all;
    const uint32_t active_epoch = fsm.active_epoch();
    for (GroupRuntime& group : groups) {
        if (live_state != CORD_FSM_RUN) {
            group.cmd_busy_streak = 0u;
        }
        const uint32_t slot_bytes = group.slot_count * 128u;
        bool frame_ok = false;
        cord_frame_meta_t meta = CORD_FRAME_META_INIT;
        bool timeout_action_hold = false;
        if (live_state == CORD_FSM_RUN) {
            const int32_t raw_rc =
                cord_chan_read_latest(&group.cmd_chan, cmd_read_scratch.data(), slot_bytes, &meta);
            if (raw_rc == CORD_ERR_BUSY) {
                ++group.cmd_busy_streak;
                if (group.cmd_busy_streak > 2u && !group.faulted) {
                    record_fault(CORD_FAULT_SAFETY_CMD_STALE, core::FaultSeverity::kError, 0u, 0u, now);
                    handle_group_fault(group.group_index, CORD_FAULT_SAFETY_CMD_STALE, domain_error_fault);
                    if (group.fault_scope_global && fsm.state() != CORD_FSM_FAULT &&
                        fsm.state() != CORD_FSM_ESTOP) {
                        const uint32_t pre_state = fsm.state();
                        const uint32_t pre_sub = static_cast<uint32_t>(fsm.sub_state());
                        fsm.trigger_error(now);
                        sync_revision_from_fsm();
                        note_transition(pre_state, pre_sub, now, domain_error_fault);
                    }
                }
            } else {
                group.cmd_busy_streak = 0u;
            }
            int32_t rc = raw_rc;
            if (rc == CORD_ERR_SESSION_CHANGED) {
                session_changed = true;
                rc = CORD_ERR_AGAIN;
            }
            if (rc == CORD_OK && meta.payload_bytes != slot_bytes) {
                rc = CORD_ERR_RANGE;
            }
            if (rc == CORD_OK) {
                if (meta.writer_session_id != 0u) {
                    if (!group.has_seen_writer) {
                        group.has_seen_writer = true;
                        group.last_writer_session = meta.writer_session_id;
                    } else if (meta.writer_session_id != group.last_writer_session) {
                        group.last_writer_session = meta.writer_session_id;
                        group.has_seen_writer = true;
                        group.writer_change_pending = true;
                    }
                }
                bool session_ok = true;
                bool first_hold = false;
                bool first_checked = false;
                for (uint32_t s = 0u; s < group.slot_count; ++s) {
                    SlotRuntime& slot = group.slots[s];
                    if (slot.sparse || slot.ignore) {
                        continue;
                    }
                    const cord_joint_cmd_t& cmd = cmd_read_scratch[s];
                    if (cmd.hal_session_id != domain_session_id || cmd.control_epoch != active_epoch ||
                        active_epoch == 0u) {
                        session_ok = false;
                    }
                    if (!first_checked) {
                        first_checked = true;
                        first_hold = (cmd.cmd_flags & CORD_JCMD_F_HOLD_CURRENT) != 0u;
                    }
                }
                if (!session_ok) {
                    rc = CORD_ERR_AGAIN;
                } else if (group.writer_change_pending) {
                    if (!first_hold) {
                        (void)fsm.request_state(CORD_FSM_HOLDING, last_fsm_inputs,
                                                driver_fault_clear_on_enable());
                        sync_revision_from_fsm();
                        group.writer_change_pending = false;
                        group.timeout_holding = false;
                        rc = CORD_ERR_AGAIN;
                    } else {
                        group.writer_change_pending = false;
                        frame_ok = true;
                    }
                } else {
                    frame_ok = true;
                }
            }
            if (frame_ok) {
                const uint64_t write_ns = meta.write_mono_ns;
                if (write_ns != 0u && now >= write_ns) {
                    const uint64_t age = now - write_ns;
                    if (age > static_cast<uint64_t>(group.cmd_timeout_ms) * 1000000ULL) {
                        frame_ok = false;
                        if (group.stale_since_ns == 0u) {
                            group.stale_since_ns = write_ns;
                        }
                    }
                }
            }
            if (!frame_ok) {
                if (group.stale_since_ns == 0u) {
                    group.stale_since_ns = now;
                }
                const uint64_t stale_age = (now >= group.stale_since_ns) ? (now - group.stale_since_ns) : 0u;
                if (stale_age > static_cast<uint64_t>(group.cmd_timeout_ms) * 1000000ULL &&
                    live_state == CORD_FSM_RUN) {
                    if (group.cmd_timeout_fault) {
                        if (!group.faulted) {
                            record_fault(CORD_FAULT_SAFETY_CMD_STALE, core::FaultSeverity::kError, 0u, 0u,
                                         now);
                            handle_group_fault(group.group_index, CORD_FAULT_SAFETY_CMD_STALE,
                                               domain_error_fault);
                            if (group.fault_scope_global && fsm.state() != CORD_FSM_FAULT &&
                                fsm.state() != CORD_FSM_ESTOP) {
                                const uint32_t pre_state = fsm.state();
                                const uint32_t pre_sub = static_cast<uint32_t>(fsm.sub_state());
                                fsm.trigger_error(now);
                                sync_revision_from_fsm();
                                note_transition(pre_state, pre_sub, now, domain_error_fault);
                            }
                        }
                    } else if (!group.timeout_holding) {
                        group.timeout_holding = true;
                        for (uint32_t s = 0u; s < group.slot_count; ++s) {
                            group.timeout_hold_q[s] = group.slots[s].q;
                        }
                    }
                    timeout_action_hold = group.timeout_holding;
                }
            } else {
                group.stale_since_ns = 0u;
                group.timeout_holding = false;
                timeout_action_hold = false;
            }
        }
        for (uint32_t s = 0u; s < group.slot_count; ++s) {
            SlotRuntime& slot = group.slots[s];
            if (slot.sparse || slot.ignore) {
                slot.has_eff_cmd = false;
                continue;
            }
            if (live_state != CORD_FSM_RUN) {
                cord_joint_cmd_t& cmd = slot.eff_cmd;
                std::memset(&cmd, 0, sizeof(cmd));
                cmd.mode = (live_state == CORD_FSM_HOLDING) ? CORD_ACT_MODE_HOLD : CORD_ACT_MODE_DISABLE;
                cmd.q_des = slot.q;
                cmd.dq_des = 0.0;
                cmd.tau_ff = 0.0;
                cmd.kp = 0.0;
                cmd.kd = 0.0;
                cmd.torque_limit = slot.effort_limit;
                cmd.vel_limit = slot.vel_limit;
                cmd.cmd_flags = CORD_JCMD_F_VALID;
                slot.has_eff_cmd = true;
                slot.cmd_was_disabled = (live_state != CORD_FSM_HOLDING);
                slot.cmd_was_rejected = false;
            } else if (frame_ok && !group.faulted) {
                slot.eff_cmd = cmd_read_scratch[s];
                slot.has_eff_cmd = true;
                slot.cmd_was_disabled = false;
                slot.cmd_was_rejected = false;
            } else if (timeout_action_hold && !group.faulted) {
                cord_joint_cmd_t& cmd = slot.eff_cmd;
                std::memset(&cmd, 0, sizeof(cmd));
                cmd.mode = CORD_ACT_MODE_HOLD;
                cmd.q_des = group.timeout_hold_q[s];
                cmd.torque_limit = slot.effort_limit;
                cmd.vel_limit = slot.vel_limit;
                cmd.cmd_flags = CORD_JCMD_F_VALID;
                slot.has_eff_cmd = true;
                slot.cmd_was_disabled = false;
                slot.cmd_was_rejected = false;
            } else if (group.faulted) {
                cord_joint_cmd_t& cmd = slot.eff_cmd;
                std::memset(&cmd, 0, sizeof(cmd));
                cmd.mode = CORD_ACT_MODE_DISABLE;
                cmd.q_des = slot.q;
                cmd.torque_limit = slot.effort_limit;
                cmd.vel_limit = slot.vel_limit;
                slot.has_eff_cmd = true;
                slot.cmd_was_disabled = true;
                slot.cmd_was_rejected = false;
            } else {
                if (!slot.has_eff_cmd) {
                    std::memset(&slot.eff_cmd, 0, sizeof(slot.eff_cmd));
                    slot.eff_cmd.mode = CORD_ACT_MODE_HOLD;
                    slot.eff_cmd.q_des = slot.q;
                    slot.eff_cmd.torque_limit = slot.effort_limit;
                    slot.eff_cmd.vel_limit = slot.vel_limit;
                    slot.eff_cmd.cmd_flags = CORD_JCMD_F_VALID;
                }
                slot.cmd_was_disabled = false;
                slot.cmd_was_rejected = true;
            }
            if (live_state != CORD_FSM_RUN) {
                slot.disabled_latched = false;
            }
        }
    }
}

void MasterLoop::Impl::handle_transform_slots(uint64_t now, uint32_t live_state, bool state_disable,
                                              bool force_hold_all, bool force_disable_all,
                                              bool& domain_error_fault) {
    for (std::size_t ti = 0u; ti < transforms.size(); ++ti) {
        TransformRuntime& rt = transforms[ti];
        const int32_t gi = rt.group_index;
        if (gi < 0 || static_cast<std::size_t>(gi) >= groups.size()) {
            continue;
        }
        GroupRuntime& group = groups[static_cast<std::size_t>(gi)];
        const bool group_faulted = group.faulted;
        bool force_disable_inputs = state_disable || group_faulted || force_disable_all;
        bool force_hold_inputs = force_hold_all || (live_state == CORD_FSM_HOLDING);
        if (force_disable_inputs) {
            for (uint32_t j = 0u; j < rt.input_count; ++j) {
                const uint32_t ax = static_cast<uint32_t>(rt.input_axes[j]);
                axis_force_disable[ax] = true;
                axis_has_cmd[ax] = true;
                std::memset(&axis_joint_cmds[ax], 0, sizeof(axis_joint_cmds[ax]));
            }
            continue;
        }
        if (!rt.mech_state.bypass_mode && (!rt.fk_valid || rt.hold_this_tick)) {
            /* FK 失败/奇异未级联失能：Step 7 开头整组 hold-last */
            for (uint32_t j = 0u; j < rt.input_count; ++j) {
                const uint32_t ax = static_cast<uint32_t>(rt.input_axes[j]);
                axis_force_hold[ax] = true;
                axis_has_cmd[ax] = true;
                std::memset(&axis_joint_cmds[ax], 0, sizeof(axis_joint_cmds[ax]));
            }
            continue;
        }
        bool any_input_faulted = false;
        for (uint32_t j = 0u; j < rt.input_count; ++j) {
            const AxisRuntime& axis = axes[static_cast<std::size_t>(rt.input_axes[j])];
            if (axis.guard.tripped) {
                any_input_faulted = true;
            }
        }
        if (group.cmd_timeout_ms > 0u && group.timeout_holding) {
            force_hold_inputs = true;
        }
        bool need_hold = force_hold_inputs;
        bool all_disable = true;
        bool all_same_mode = true;
        uint32_t rep_mode = CORD_ACT_MODE_CSP;
        std::array<uint32_t, CORD_HAL_TRANSFORM_MAX_DOF> modes{};
        uint32_t mode_count = 0u;
        if (live_state == CORD_FSM_RUN && !force_hold_inputs) {
            for (uint32_t s = 0u; s < group.slot_count; ++s) {
                SlotRuntime& slot = group.slots[s];
                if (slot.sparse || slot.ignore || slot.transform_index != static_cast<int32_t>(ti)) {
                    continue;
                }
                if (slot.cmd_was_disabled ||
                    (slot.has_eff_cmd && slot.eff_cmd.mode == CORD_ACT_MODE_DISABLE)) {
                    slot.disabled_latched = true;
                }
                if (slot.disabled_latched) {
                    slot.eff_cmd.mode = CORD_ACT_MODE_DISABLE;
                    slot.cmd_was_disabled = true;
                }
                if (!slot.has_eff_cmd) {
                    continue;
                }
                const bool dis = (slot.eff_cmd.mode == CORD_ACT_MODE_DISABLE);
                if (!dis) {
                    all_disable = false;
                }
                if (mode_count < CORD_HAL_TRANSFORM_MAX_DOF) {
                    modes[mode_count] = dis ? 0xFFFFFFFEu : slot.eff_cmd.mode;
                    ++mode_count;
                }
            }
            if (mode_count > 0u) {
                const core::MechGroupCheck mode_check =
                    core::mech_group_validate_modes(modes.data(), mode_count);
                all_same_mode = mode_check.ok;
                rep_mode = modes[0];
            }
            if (mode_count == 0u || all_disable) {
                force_disable_inputs = true;
            } else if (!all_same_mode) {
                need_hold = true;
            }
            if (force_disable_inputs) {
                for (uint32_t j = 0u; j < rt.input_count; ++j) {
                    const uint32_t ax = static_cast<uint32_t>(rt.input_axes[j]);
                    axis_force_disable[ax] = true;
                    axis_has_cmd[ax] = true;
                    std::memset(&axis_joint_cmds[ax], 0, sizeof(axis_joint_cmds[ax]));
                }
                continue;
            }
            if (!need_hold && !rt.mech_state.bypass_mode) {
                /* solved 并联槽复用同一 AxisGuard 软件 MIT/有限性/增益/三态限位/悬停语义 */
                for (uint32_t s = 0u; s < group.slot_count; ++s) {
                    SlotRuntime& slot = group.slots[s];
                    if (slot.sparse || slot.ignore || slot.transform_index != static_cast<int32_t>(ti)) {
                        continue;
                    }
                    if (!slot.has_eff_cmd) {
                        continue;
                    }
                    cord_joint_cmd_t cmd = slot.eff_cmd;
                    const bool hold_flag = (cmd.cmd_flags & CORD_JCMD_F_HOLD_CURRENT) != 0u;
                    const bool force_slot_hold = (cmd.mode == CORD_ACT_MODE_HOLD) && !hold_flag;
                    const core::AxisEvalResult eval = core::axis_guard_process_cmd(
                        slot.guard, slot.guard_cfg, cmd, slot.q, slot.dq, CORD_FSM_RUN, false,
                        force_slot_hold);
                    if (eval.cmd_rejected) {
                        slot.cmd_was_rejected = true;
                        need_hold = true;
                        break;
                    }
                    slot.cmd_was_rejected = false;
                    slot.eff_cmd.q_des = eval.out_mech_cmd.q_des;
                    slot.eff_cmd.dq_des = eval.out_mech_cmd.dq_des;
                    slot.eff_cmd.tau_ff = eval.out_mech_cmd.tau_ff;
                    slot.eff_cmd.kp = 0.0;
                    slot.eff_cmd.kd = 0.0;
                    if (slot.eff_cmd.torque_limit <= 0.0) {
                        slot.eff_cmd.torque_limit = slot.effort_limit;
                    }
                    if (slot.eff_cmd.vel_limit <= 0.0) {
                        slot.eff_cmd.vel_limit = slot.vel_limit;
                    }
                }
            }
        }
        if (need_hold) {
            for (uint32_t j = 0u; j < rt.input_count; ++j) {
                const uint32_t ax = static_cast<uint32_t>(rt.input_axes[j]);
                axis_force_hold[ax] = true;
                axis_has_cmd[ax] = true;
                std::memset(&axis_joint_cmds[ax], 0, sizeof(axis_joint_cmds[ax]));
            }
            continue;
        }
        if (live_state != CORD_FSM_RUN) {
            for (uint32_t j = 0u; j < rt.input_count; ++j) {
                const uint32_t ax = static_cast<uint32_t>(rt.input_axes[j]);
                axis_force_hold[ax] = (live_state == CORD_FSM_HOLDING);
                axis_has_cmd[ax] = true;
                std::memset(&axis_joint_cmds[ax], 0, sizeof(axis_joint_cmds[ax]));
            }
            continue;
        }
        if (rt.mech_state.bypass_mode) {
            bool bypass_ok = true;
            for (uint32_t s = 0u; s < group.slot_count; ++s) {
                const SlotRuntime& slot = group.slots[s];
                if (slot.sparse || slot.ignore || slot.transform_index != static_cast<int32_t>(ti)) {
                    continue;
                }
                if (slot.output_index >= rt.input_count) {
                    bypass_ok = false;
                    break;
                }
            }
            if (!bypass_ok) {
                for (uint32_t j = 0u; j < rt.input_count; ++j) {
                    const uint32_t ax = static_cast<uint32_t>(rt.input_axes[j]);
                    axis_force_hold[ax] = true;
                    axis_has_cmd[ax] = true;
                    std::memset(&axis_joint_cmds[ax], 0, sizeof(axis_joint_cmds[ax]));
                }
                continue;
            }
            /* bypass 直接透传目标（含 kp/kd/tau_ff），交 Step 8 统一软件 MIT 与限幅 */
            for (uint32_t s = 0u; s < group.slot_count; ++s) {
                SlotRuntime& slot = group.slots[s];
                if (slot.sparse || slot.ignore || slot.transform_index != static_cast<int32_t>(ti)) {
                    continue;
                }
                if (!slot.has_eff_cmd) {
                    continue;
                }
                const uint32_t out = slot.output_index;
                const uint32_t ax = static_cast<uint32_t>(rt.input_axes[out]);
                AxisRuntime& axis = axes[ax];
                cord_joint_cmd_t acmd = slot.eff_cmd;
                const double dir = rt.input_direction[out];
                const double off = rt.input_offset[out];
                acmd.q_des = dir * (slot.eff_cmd.q_des - off);
                acmd.dq_des = dir * slot.eff_cmd.dq_des;
                acmd.tau_ff = dir * slot.eff_cmd.tau_ff;
                acmd.kp = slot.eff_cmd.kp;
                acmd.kd = slot.eff_cmd.kd;
                const double slot_limit =
                    (slot.eff_cmd.torque_limit > 0.0) ? slot.eff_cmd.torque_limit : axis.cfg.effort_limit;
                acmd.torque_limit = std::min(slot_limit, axis.cfg.effort_limit);
                if (acmd.vel_limit <= 0.0) {
                    acmd.vel_limit = axis.cfg.vel_limit;
                }
                axis_joint_cmds[ax] = acmd;
                axis_has_cmd[ax] = true;
            }
            continue;
        }
        for (uint32_t j = 0u; j < rt.output_count; ++j) {
            tf_jnt_q_des[j] = 0.0;
            tf_jnt_dq_des[j] = 0.0;
            tf_jnt_tau_des[j] = 0.0;
            tf_jnt_q_fb[j] = 0.0;
        }
        bool have_all_outputs = true;
        for (uint32_t s = 0u; s < group.slot_count; ++s) {
            SlotRuntime& slot = group.slots[s];
            if (slot.sparse || slot.ignore || slot.transform_index != static_cast<int32_t>(ti)) {
                continue;
            }
            if (slot.output_index >= rt.output_count) {
                have_all_outputs = false;
                break;
            }
            const uint32_t out = slot.output_index;
            tf_jnt_q_des[out] = slot.eff_cmd.q_des;
            tf_jnt_dq_des[out] = slot.eff_cmd.dq_des;
            tf_jnt_q_fb[out] = slot.q;
            if (slot.eff_cmd.mode == CORD_ACT_MODE_MIT || slot.eff_cmd.mode == CORD_ACT_MODE_CST) {
                tf_jnt_tau_des[out] = slot.eff_cmd.tau_ff;
            } else {
                tf_jnt_tau_des[out] = 0.0;
            }
        }
        if (!have_all_outputs) {
            for (uint32_t j = 0u; j < rt.input_count; ++j) {
                const uint32_t ax = static_cast<uint32_t>(rt.input_axes[j]);
                axis_force_hold[ax] = true;
                axis_has_cmd[ax] = true;
                std::memset(&axis_joint_cmds[ax], 0, sizeof(axis_joint_cmds[ax]));
            }
            continue;
        }
        for (uint32_t j = 0u; j < rt.input_count; ++j) {
            const AxisRuntime& axis = axes[static_cast<std::size_t>(rt.input_axes[j])];
            tf_act_q_fb[j] = rt.input_direction[j] * axis.q + rt.input_offset[j];
        }
        const uint32_t bypass = rt.mech_state.bypass_mode ? 1u : 0u;
        cord_hal_transform_diag_t diag{};
        const int32_t ik_rc =
            rt.ops->ik(rt.ctx, tf_jnt_q_des.data(), tf_jnt_dq_des.data(), tf_jnt_tau_des.data(),
                       tf_jnt_q_fb.data(), tf_act_q_fb.data(), rt.output_count, rt.input_count, bypass,
                       tf_act_out_q.data(), tf_act_out_dq.data(), tf_act_out_tau.data(), &diag);
        rt.last_diag = diag;
        core::MechGroupCheck check =
            core::mech_group_handle_transform_diag(rt.mech_state, rt.group_cfg, diag, any_input_faulted);
        if (ik_rc != CORD_OK || check.cascade_disable || check.hold_last || !check.ok) {
            if (diag.status != rt.last_diag_status) {
                rt.last_diag_status = diag.status;
                record_fault(
                    check.fault_code != CORD_FAULT_NONE ? check.fault_code : CORD_FAULT_XFORM_SINGULARITY,
                    core::FaultSeverity::kError, static_cast<uint32_t>(ti), 0u, now);
            }
            if (check.cascade_disable) {
                handle_group_fault(static_cast<uint32_t>(gi), check.fault_code, domain_error_fault);
                for (uint32_t j = 0u; j < rt.input_count; ++j) {
                    const uint32_t ax = static_cast<uint32_t>(rt.input_axes[j]);
                    axis_force_disable[ax] = true;
                    axis_has_cmd[ax] = true;
                    std::memset(&axis_joint_cmds[ax], 0, sizeof(axis_joint_cmds[ax]));
                }
                continue;
            }
            for (uint32_t j = 0u; j < rt.input_count; ++j) {
                const uint32_t ax = static_cast<uint32_t>(rt.input_axes[j]);
                axis_force_hold[ax] = true;
                axis_has_cmd[ax] = true;
                std::memset(&axis_joint_cmds[ax], 0, sizeof(axis_joint_cmds[ax]));
            }
            continue;
        }
        rt.last_diag_status = diag.status;
        for (uint32_t j = 0u; j < rt.output_count; ++j) {
            rt.last_valid_q[j] = tf_jnt_q_des[j];
        }
        rt.has_last_valid = true;
        for (uint32_t j = 0u; j < rt.input_count; ++j) {
            const uint32_t ax = static_cast<uint32_t>(rt.input_axes[j]);
            AxisRuntime& axis = axes[ax];
            cord_joint_cmd_t& acmd = axis_joint_cmds[ax];
            std::memset(&acmd, 0, sizeof(acmd));
            const double dir = rt.input_direction[j];
            const double off = rt.input_offset[j];
            acmd.mode = (rep_mode == CORD_ACT_MODE_DISABLE) ? CORD_ACT_MODE_DISABLE : rep_mode;
            acmd.q_des = dir * (tf_act_out_q[j] - off);
            acmd.dq_des = dir * tf_act_out_dq[j];
            acmd.tau_ff = dir * tf_act_out_tau[j];
            acmd.kp = 0.0;
            acmd.kd = 0.0;
            if (acmd.mode == CORD_ACT_MODE_CSP || acmd.mode == CORD_ACT_MODE_HOLD) {
                acmd.dq_des = 0.0;
                acmd.tau_ff = 0.0;
            }
            acmd.torque_limit = axis.cfg.effort_limit;
            acmd.vel_limit = axis.cfg.vel_limit;
            acmd.cmd_flags = CORD_JCMD_F_VALID;
            axis_has_cmd[ax] = true;
        }
    }
}

bool MasterLoop::Impl::step_impl() {
    const uint64_t tick_start = now_ns();
    if (replay_anchor != nullptr) {
        replay_anchor->session_id = domain_session_id;
        replay_anchor->control_epoch = teardown_epoch_active ? teardown_epoch : fsm.active_epoch();
    }
    if (fast_estop_requested.exchange(false, std::memory_order_acq_rel)) {
        fsm.trigger_estop(tick_start);
        sync_revision_from_fsm();
    }
    if (stop_admission_requested.exchange(false, std::memory_order_acq_rel)) {
        admitting = false;
    }
    /* Step 1：物理读 + 回执 + sign/zero + ddq */
    std::memset(axis_mech_states.data(), 0, sizeof(cord_hal_mech_state_t) * axis_mech_states.size());
    cord_hal_si_frame_t frame{};
    frame.actuators = axis_mech_states.data();
    frame.actuator_count = num_axes();
    frame.imus = imu_scratch.data();
    frame.imu_count = imu_capacity;
    for (uint32_t b = 0u; b < kHalMaxBuses; ++b) {
        std::memset(&bus_meta[b], 0, sizeof(bus_meta[b]));
    }
    int32_t io_rc = backend_ops->read_all(backend_ctx, &frame, bus_meta.data(), num_buses());
    bool domain_error_fault = false;
    if (io_rc != CORD_OK) {
        record_fault(CORD_FAULT_BUS_HEARTBEAT_LOST, core::FaultSeverity::kFatal, 0u, 0u, tick_start);
        domain_error_fault = true;
    }
    for (uint32_t i = 0u; i < num_axes(); ++i) {
        axis_mech_states[i] = frame.actuators[i];
    }
    cord_hal_tx_receipt_t receipts_tmp[kHalMaxAxes];
    std::memset(receipts_tmp, 0, sizeof(receipts_tmp));
    io_rc = backend_ops->get_tx_receipts(backend_ctx, receipts_tmp, num_axes());
    if (io_rc != CORD_OK) {
        domain_error_fault = true;
    }
    for (uint32_t i = 0u; i < num_axes(); ++i) {
        axis_receipts[i] = receipts_tmp[i];
    }
    for (uint32_t b = 0u; b < num_buses(); ++b) {
        bus_is_rt[b] = bus_cfgs[b].type != "serial_peripheral";
    }
    if (backend_ops->get_bus_diag != nullptr) {
        (void)backend_ops->get_bus_diag(backend_ctx, bus_diags.data(), num_buses());
    }
    core::watchdog_mark_step(wd_state, 1u);
    for (uint32_t i = 0u; i < num_axes(); ++i) {
        AxisRuntime& axis = axes[i];
        const cord_hal_mech_state_t& ms = axis_mech_states[i];
        axis.mech = ms;
        axis.receipt = axis_receipts[i];
        axis.online = (axis.receipt.online != 0u);
        if (!axis.online) {
            if (axis.offline_since_ns == 0u) {
                axis.offline_since_ns = tick_start;
            }
        } else {
            axis.offline_since_ns = 0u;
        }
        const bool rx_changed = (axis.receipt.rx_seq != axis.prev_rx_seq);
        const uint64_t rx_time =
            (axis.receipt.local_rx_mono_ns != 0u) ? axis.receipt.local_rx_mono_ns : tick_start;
        const double q_j = axis.sign * ms.q_mech - axis.zero_offset;
        const double dq_j = axis.sign * ms.dq_mech;
        const double tau_j = axis.sign * ms.tau_mech;
        double ddq_j = axis.sign * ms.ddq_mech;
        if (rx_changed && axis.has_prev_rx && rx_time > axis.prev_rx_time_ns) {
            const double dt = static_cast<double>(rx_time - axis.prev_rx_time_ns) * 1e-9;
            if (dt > 1e-9) {
                ddq_j = (dq_j - axis.prev_dq_joint) / dt;
            }
        }
        axis.q = q_j;
        axis.dq = dq_j;
        axis.ddq = ddq_j;
        axis.tau = tau_j;
        axis.measured_fault_code = ms.fault_code;
        axis.measured_vendor_error = ms.vendor_error;
        if (rx_changed) {
            axis.prev_rx_seq = axis.receipt.rx_seq;
            axis.prev_rx_time_ns = rx_time;
            axis.prev_dq_joint = dq_j;
            axis.has_prev_rx = true;
        }
    }
    /* Step 2：同步 FK（bypass 模式直接映射新鲜轴反馈，跳过 fk） */
    core::watchdog_mark_step(wd_state, 2u);
    for (std::size_t ti = 0u; ti < transforms.size(); ++ti) {
        TransformRuntime& rt = transforms[ti];
        if (rt.mech_state.bypass_mode) {
            rt.fk_valid = true;
            rt.hold_this_tick = false;
            if (rt.group_index >= 0 && static_cast<std::size_t>(rt.group_index) < groups.size()) {
                GroupRuntime& group = groups[static_cast<std::size_t>(rt.group_index)];
                for (SlotRuntime& slot : group.slots) {
                    if (slot.sparse || slot.ignore || slot.transform_index != static_cast<int32_t>(ti)) {
                        continue;
                    }
                    if (slot.output_index >= rt.input_count) {
                        continue;
                    }
                    const uint32_t out = slot.output_index;
                    const AxisRuntime& axis = axes[static_cast<std::size_t>(rt.input_axes[out])];
                    slot.q = rt.input_direction[out] * axis.q + rt.input_offset[out];
                    slot.dq = rt.input_direction[out] * axis.dq;
                    slot.tau = rt.input_direction[out] * axis.tau;
                }
            }
            continue;
        }
        std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> act_q{};
        std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> act_dq{};
        std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> act_tau{};
        for (uint32_t j = 0u; j < rt.input_count; ++j) {
            const AxisRuntime& axis = axes[static_cast<std::size_t>(rt.input_axes[j])];
            act_q[j] = rt.input_direction[j] * axis.q + rt.input_offset[j];
            act_dq[j] = rt.input_direction[j] * axis.dq;
            act_tau[j] = rt.input_direction[j] * axis.tau;
        }
        std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> jnt_q{};
        std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> jnt_dq{};
        std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> jnt_tau{};
        cord_hal_transform_diag_t diag{};
        const int32_t fk_rc = rt.ops->fk(rt.ctx, act_q.data(), act_dq.data(), act_tau.data(), rt.input_count,
                                         jnt_q.data(), jnt_dq.data(), jnt_tau.data(), rt.output_count, &diag);
        bool finite_ok = true;
        for (uint32_t j = 0u; j < rt.output_count; ++j) {
            if (!std::isfinite(jnt_q[j]) || !std::isfinite(jnt_dq[j]) || !std::isfinite(jnt_tau[j])) {
                finite_ok = false;
            }
        }
        rt.last_diag = diag;
        rt.fk_valid = (fk_rc == CORD_OK && diag.status == CORD_HAL_TRANSFORM_OK && finite_ok);
        if (!rt.fk_valid) {
            if (diag.status != rt.last_diag_status) {
                rt.last_diag_status = diag.status;
                record_fault(CORD_FAULT_XFORM_SINGULARITY, core::FaultSeverity::kError,
                             static_cast<uint32_t>(ti), 0u, tick_start);
            }
            bool any_faulted = false;
            for (uint32_t j = 0u; j < rt.input_count; ++j) {
                if (axes[static_cast<std::size_t>(rt.input_axes[j])].guard.tripped) {
                    any_faulted = true;
                }
            }
            const core::MechGroupCheck check =
                core::mech_group_handle_transform_diag(rt.mech_state, rt.group_cfg, diag, any_faulted);
            rt.hold_this_tick = true;
            if (check.cascade_disable && rt.group_index >= 0) {
                handle_group_fault(static_cast<uint32_t>(rt.group_index), check.fault_code,
                                   domain_error_fault);
            }
            continue;
        }
        rt.hold_this_tick = false;
        if (rt.group_index >= 0 && static_cast<std::size_t>(rt.group_index) < groups.size()) {
            GroupRuntime& group = groups[static_cast<std::size_t>(rt.group_index)];
            for (SlotRuntime& slot : group.slots) {
                if (slot.sparse || slot.ignore || slot.transform_index != static_cast<int32_t>(ti) ||
                    slot.output_index >= rt.output_count) {
                    continue;
                }
                slot.q = jnt_q[slot.output_index];
                slot.dq = jnt_dq[slot.output_index];
                slot.tau = jnt_tau[slot.output_index];
            }
        }
    }
    for (GroupRuntime& group : groups) {
        for (SlotRuntime& slot : group.slots) {
            if (slot.sparse || slot.ignore || !slot.direct || slot.axis_index < 0) {
                continue;
            }
            const AxisRuntime& axis = axes[static_cast<std::size_t>(slot.axis_index)];
            slot.q = axis.q;
            slot.dq = axis.dq;
            slot.tau = axis.tau;
        }
    }
    /* Step 3：保护与多域联锁 */
    core::watchdog_mark_step(wd_state, 3u);
    cord_hal_safety_din_t din{};
    bool hw_estop = false;
    if (backend_ops->read_safety_din != nullptr &&
        backend_ops->read_safety_din(backend_ctx, &din) == CORD_OK) {
        hw_estop = (din.hw_estop_asserted != 0u) || (din.sto_active != 0u);
    }
    cord_safety_snapshot_t snap{};
    snap.struct_size = static_cast<uint32_t>(sizeof(snap));
    int32_t read_rc = CORD_OK;
    if (safety_open) {
        read_rc = cord_safety_read(&safety_handle, &snap);
    }
    if (read_rc == CORD_ERR_SESSION_CHANGED) {
        session_changed = true;
    } else if (read_rc != CORD_OK) {
        session_changed = true;
    }
    core::InterlockResult interlock{};
    if (!session_changed) {
        interlock = core::eval_safety_interlock(interlock_cfg, snap, tick_start, fsm.state(), hw_estop,
                                                interlock_obs);
    } else {
        interlock.effective_estop = hw_estop;
        interlock.cmd_inhibit = true;
    }
    if (interlock.proxy_stale) {
        record_fault(CORD_FAULT_LINKD_PROXY_STALE, core::FaultSeverity::kError, 0u, 0u, tick_start);
    }
    bool fatal_estop = interlock.effective_estop || hw_estop;
    if (hw_estop) {
        record_fault(CORD_FAULT_SAFETY_HW_ESTOP, core::FaultSeverity::kFatal, 0u, 0u, tick_start);
    }
    if (interlock.cascade_fault) {
        domain_error_fault = true;
    }
    uint32_t offline_critical = 0u;
    for (const AxisRuntime& axis : axes) {
        if (!axis.spec.safety_critical || axis.online || axis.offline_since_ns == 0u) {
            continue;
        }
        if (tick_start >= axis.offline_since_ns &&
            (tick_start - axis.offline_since_ns) >= detail::kOfflineTimeoutNs) {
            ++offline_critical;
        }
    }
    bool imu_fresh = false;
    if (imu_capacity > 0u) {
        for (uint32_t i = 0u; i < imu_capacity; ++i) {
            const cord_imu_t& imu = imu_scratch[i];
            if ((imu.status_flags & CORD_SENSOR_F_STALE) != 0u) {
                continue;
            }
            if (imu.stamp_mono_ns != 0u && tick_start >= imu.stamp_mono_ns &&
                (tick_start - imu.stamp_mono_ns) <= detail::kImuStaleNs) {
                imu_fresh = true;
                break;
            }
        }
    }
    const core::WatchdogResult wd =
        core::watchdog_eval(wd_state, wd_cfg, tick_start, last_step_elapsed_ns, bus_meta.data(),
                            bus_is_rt.data(), num_buses(), offline_critical, imu_required, imu_fresh);
    bool wkc_invalid_now = false;
    for (uint32_t b = 0u; b < num_buses(); ++b) {
        if (bus_meta[b].wkc_actual != bus_meta[b].wkc_expected) {
            wkc_invalid_now = true;
        }
    }
    if (wd.max_severity >= core::FaultSeverity::kWarning) {
        record_fault(wd.fault_code, wd.max_severity, 0u, 0u, tick_start);
    }
    if (wd.max_severity == core::FaultSeverity::kFatal) {
        fatal_estop = true;
    } else if (wd.max_severity == core::FaultSeverity::kError) {
        domain_error_fault = true;
    }
    for (uint32_t i = 0u; i < num_axes(); ++i) {
        AxisRuntime& axis = axes[i];
        uint32_t fault_code = CORD_FAULT_NONE;
        const bool tripped = core::axis_guard_monitor(axis.guard, axis.cfg, axis.q, axis.dq, axis.tau,
                                                      axis.receipt.actual_sent_mode, tick_start, fault_code);
        if (tripped) {
            if (fsm.state() == CORD_FSM_RUN || fsm.state() == CORD_FSM_HOLDING) {
                handle_axis_fault(i, fault_code, tick_start, domain_error_fault);
            } else if (!axis.trip_reported) {
                axis.trip_reported = true;
                record_fault(fault_code == CORD_FAULT_NONE ? CORD_FAULT_SAFETY_AXIS_TRIP : fault_code,
                             core::FaultSeverity::kError, i, axis.measured_vendor_error, tick_start);
            }
        } else {
            axis.trip_reported = false;
        }
    }
    const bool in_disabling =
        (fsm.state() == CORD_FSM_DISABLED && fsm.sub_state() == core::FsmSubState::kDisablingPending) ||
        (fsm.state() == CORD_FSM_FAULT && fsm.sub_state() == core::FsmSubState::kFaultDisabling);
    const bool disable_ok = in_disabling ? disable_confirmed(tick_start) : false;
    const bool disable_timeout = in_disabling ? disable_timeout_expired(tick_start) : false;
    const bool in_enabling =
        (fsm.state() == CORD_FSM_HOLDING && fsm.sub_state() == core::FsmSubState::kEnablingPending);
    const bool enable_ok = in_enabling ? all_critical_enabled() : false;
    const bool enable_timeout = in_enabling ? enable_timeout_or_fault(tick_start) : false;
    if (enable_timeout && !enable_ok && in_enabling) {
        record_fault(CORD_FAULT_DRV_ENABLE_TIMEOUT, core::FaultSeverity::kError, 0u, 0u, tick_start);
    }
    core::FsmTickInputs fin;
    fin.now_mono_ns = tick_start;
    fin.all_buses_disable_confirmed = disable_ok;
    fin.disable_timeout_expired = disable_timeout && !disable_ok;
    fin.all_critical_enabled = enable_ok;
    fin.enable_timeout_or_hw_fault = enable_timeout && !enable_ok;
    fin.fault_clear_in_progress = fault_clear_in_progress;
    fin.limits_settled_for_recovery = limits_settled_for_recovery();
    fin.effective_estop = fatal_estop;
    fin.domain_error_fault = domain_error_fault;
    fin.calib_corrupt_locked = calib.corrupt_locked;
    fin.cal_tx_busy = cal_tx.busy();
    last_fsm_inputs = fin;
    const uint32_t pre_tick_state = fsm.state();
    const uint32_t pre_tick_sub = static_cast<uint32_t>(fsm.sub_state());
    fsm.tick(fin);
    sync_revision_from_fsm();
    note_transition(pre_tick_state, pre_tick_sub, tick_start, domain_error_fault);
    /* 刷新最新 fin 后再消费控制队列，避免旧 disable_timeout 误判队列新切出的子态 */
    {
        const bool cur_in_disabling =
            (fsm.state() == CORD_FSM_DISABLED && fsm.sub_state() == core::FsmSubState::kDisablingPending) ||
            (fsm.state() == CORD_FSM_FAULT && fsm.sub_state() == core::FsmSubState::kFaultDisabling);
        const bool cur_disable_ok = cur_in_disabling ? disable_confirmed(tick_start) : false;
        const bool cur_disable_timeout = cur_in_disabling ? disable_timeout_expired(tick_start) : false;
        const bool cur_in_enabling =
            (fsm.state() == CORD_FSM_HOLDING && fsm.sub_state() == core::FsmSubState::kEnablingPending);
        const bool cur_enable_ok = cur_in_enabling ? all_critical_enabled() : false;
        const bool cur_enable_timeout = cur_in_enabling ? enable_timeout_or_fault(tick_start) : false;
        fin.now_mono_ns = tick_start;
        fin.all_buses_disable_confirmed = cur_disable_ok;
        fin.disable_timeout_expired = cur_disable_timeout && !cur_disable_ok;
        fin.all_critical_enabled = cur_enable_ok;
        fin.enable_timeout_or_hw_fault = cur_enable_timeout && !cur_enable_ok;
        fin.fault_clear_in_progress = fault_clear_in_progress;
        fin.limits_settled_for_recovery = limits_settled_for_recovery();
        fin.effective_estop = fatal_estop;
        fin.domain_error_fault = domain_error_fault;
        fin.calib_corrupt_locked = calib.corrupt_locked;
        fin.cal_tx_busy = cal_tx.busy();
    }
    last_fsm_inputs = fin;
    const uint32_t post_tick_state = fsm.state();
    const uint32_t post_tick_sub = static_cast<uint32_t>(fsm.sub_state());
    drain_ctrl_queue(tick_start, fin, domain_error_fault);
    const bool queue_changed =
        (fsm.state() != post_tick_state) || (static_cast<uint32_t>(fsm.sub_state()) != post_tick_sub);
    if (queue_changed) {
        sync_revision_from_fsm();
        note_transition(post_tick_state, post_tick_sub, tick_start, domain_error_fault);
    }
    if (fault_clear_in_progress) {
        if (fault_clear_ticks_left > 0u) {
            --fault_clear_ticks_left;
        }
        if (fault_clear_ticks_left == 0u) {
            fault_clear_in_progress = false;
            if (fsm.state() == CORD_FSM_FAULT) {
                fsm.mark_fault_cleared();
            }
            reset_group_fault_latches();
        }
    }
    last_fsm_inputs = fin;
    sync_revision_from_fsm();
    uint32_t live_state = fsm.state();
    bool state_disable = (live_state == CORD_FSM_INIT || live_state == CORD_FSM_DISABLED ||
                          live_state == CORD_FSM_FAULT || live_state == CORD_FSM_ESTOP);
    bool force_disable_all = state_disable || session_changed || !admitting || teardown_epoch_active;
    bool force_hold_all = (live_state == CORD_FSM_HOLDING);
    /* Step 4：写本域各 Actuator Group StatePDI */
    core::watchdog_mark_step(wd_state, 4u);
    ++tick_seq;
    for (GroupRuntime& group : groups) {
        std::array<cord_joint_state_t, kHalMaxAxes> states{};
        const uint32_t slots = group.slot_count;
        for (uint32_t s = 0u; s < slots; ++s) {
            SlotRuntime& slot = group.slots[s];
            cord_joint_state_t& st = states[s];
            st.stamp_mono_ns = tick_start;
            st.update_seq = tick_seq;
            st.hal_session_id = domain_session_id;
            st.control_epoch = fsm.active_epoch();
            st.joint_id = s;
            if (slot.sparse) {
                st.state_flags = CORD_JSTATE_F_SPARSE_SLOT;
                st.mode_actual = CORD_ACT_MODE_DISABLE;
                continue;
            }
            st.q = slot.q;
            st.dq = slot.dq;
            st.tau = slot.tau;
            if (slot.direct && slot.axis_index >= 0) {
                const std::size_t ax = static_cast<std::size_t>(slot.axis_index);
                const AxisRuntime& axis = axes[ax];
                st.ddq = axis.ddq;
                st.mode_actual = axis.receipt.actual_sent_mode;
                st.status_word = axis.mech.status_word;
                st.fault_code = axis.measured_fault_code;
                st.vendor_error = axis.measured_vendor_error;
                st.motor_temp_c = axis.mech.motor_temp_c;
                st.driver_temp_c = axis.mech.driver_temp_c;
                st.bus_voltage_v = axis.mech.bus_voltage_v;
                st.phase_current_a = axis.mech.phase_current_a;
                if (axis.online) {
                    st.state_flags |= CORD_JSTATE_F_ONLINE;
                }
                if (axis.receipt.actual_sent_mode != CORD_ACT_MODE_DISABLE) {
                    st.state_flags |= CORD_JSTATE_F_ENABLED;
                }
                if (axis.guard.tripped || group.faulted) {
                    st.state_flags |= CORD_JSTATE_F_TRIPPED;
                }
                if (axis.guard.tripped || group.faulted || axis.measured_fault_code != 0u) {
                    st.state_flags |= CORD_JSTATE_F_FAULT;
                }
            } else if (slot.transform_index >= 0) {
                const TransformRuntime& rt = transforms[static_cast<std::size_t>(slot.transform_index)];
                if (!rt.fk_valid) {
                    st.state_flags |= CORD_JSTATE_F_FK_INVALID;
                }
                if (rt.mech_state.bypass_mode) {
                    st.state_flags |= CORD_JSTATE_F_BYPASS_MODE;
                }
                bool all_enabled = true;
                bool any_online = false;
                for (uint32_t j = 0u; j < rt.input_count; ++j) {
                    const AxisRuntime& axis = axes[static_cast<std::size_t>(rt.input_axes[j])];
                    if (axis.receipt.actual_sent_mode == CORD_ACT_MODE_DISABLE) {
                        all_enabled = false;
                    }
                    if (axis.online) {
                        any_online = true;
                    }
                }
                if (any_online) {
                    st.state_flags |= CORD_JSTATE_F_ONLINE;
                }
                if (all_enabled) {
                    st.state_flags |= CORD_JSTATE_F_ENABLED;
                }
                if (group.faulted || rt.mech_state.faulted) {
                    st.state_flags |= CORD_JSTATE_F_TRIPPED | CORD_JSTATE_F_FAULT;
                }
                const AxisRuntime& first_axis = axes[static_cast<std::size_t>(rt.input_axes[0])];
                st.mode_actual = first_axis.receipt.actual_sent_mode;
                st.status_word = first_axis.mech.status_word;
                st.fault_code = first_axis.measured_fault_code;
                st.vendor_error = first_axis.measured_vendor_error;
                st.motor_temp_c = first_axis.mech.motor_temp_c;
                st.driver_temp_c = first_axis.mech.driver_temp_c;
                st.bus_voltage_v = first_axis.mech.bus_voltage_v;
                st.phase_current_a = first_axis.mech.phase_current_a;
            }
            if (!calib.corrupt_locked && !calib.zero_initialized) {
                st.state_flags |= CORD_JSTATE_F_CALIBRATED;
            }
            if (wkc_invalid_now) {
                st.state_flags |= CORD_JSTATE_F_WKC_INVALID;
                if (group.has_last_state) {
                    st.update_seq = group.last_state[s].update_seq;
                    st.stamp_mono_ns = group.last_state[s].stamp_mono_ns;
                }
            }
        }
        if (wkc_invalid_now) {
            for (uint32_t s = 0u; s < slots; ++s) {
                if (group.has_last_state) {
                    const uint32_t seq = group.last_state[s].update_seq;
                    const uint64_t stamp = group.last_state[s].stamp_mono_ns;
                    const uint32_t flags = states[s].state_flags | CORD_JSTATE_F_WKC_INVALID;
                    states[s] = group.last_state[s];
                    states[s].update_seq = seq;
                    states[s].stamp_mono_ns = stamp;
                    states[s].state_flags = flags;
                }
            }
        }
        group.last_state = states;
        group.has_last_state = true;
        cord_frame_meta_t meta = CORD_FRAME_META_INIT;
        meta.write_mono_ns = tick_start;
        meta.frame_seq = tick_seq;
        meta.frame_flags = wkc_invalid_now ? CORD_JSTATE_F_WKC_INVALID : 0u;
        const int32_t wr_rc = cord_chan_write(&group.state_chan, states.data(), slots * 128u, &meta);
        if (wr_rc == CORD_ERR_SESSION_CHANGED) {
            session_changed = true;
        }
    }
    /* Step 5：读 AppCmdPDI 与裁决 */
    core::watchdog_mark_step(wd_state, 5u);
    handle_slots_prepare(tick_start, live_state, state_disable, force_hold_all, domain_error_fault);
    live_state = fsm.state();
    state_disable = (live_state == CORD_FSM_INIT || live_state == CORD_FSM_DISABLED ||
                     live_state == CORD_FSM_FAULT || live_state == CORD_FSM_ESTOP);
    force_disable_all = state_disable || session_changed || !admitting || teardown_epoch_active;
    force_hold_all = (live_state == CORD_FSM_HOLDING);
    /* Step 6：关节限幅与三态裁决准备轴命令 */
    core::watchdog_mark_step(wd_state, 6u);
    for (uint32_t i = 0u; i < num_axes(); ++i) {
        axis_has_cmd[i] = false;
        axis_force_disable[i] = force_disable_all;
        axis_force_hold[i] = false;
        std::memset(&axis_joint_cmds[i], 0, sizeof(axis_joint_cmds[i]));
        axis_joint_cmds[i].mode = CORD_ACT_MODE_DISABLE;
    }
    for (GroupRuntime& group : groups) {
        for (SlotRuntime& slot : group.slots) {
            if (slot.sparse || slot.ignore || !slot.direct || slot.axis_index < 0) {
                continue;
            }
            const uint32_t ax = static_cast<uint32_t>(slot.axis_index);
            if (live_state == CORD_FSM_RUN && !force_disable_all) {
                if (slot.eff_cmd.mode == CORD_ACT_MODE_DISABLE) {
                    slot.disabled_latched = true;
                }
                if (slot.disabled_latched) {
                    cord_joint_cmd_t& cmd = slot.eff_cmd;
                    cmd.mode = CORD_ACT_MODE_DISABLE;
                }
            }
            axis_joint_cmds[ax] = slot.eff_cmd;
            axis_has_cmd[ax] = true;
            if (group.faulted) {
                axis_force_disable[ax] = true;
            }
            if (group.timeout_holding) {
                axis_force_hold[ax] = (live_state == CORD_FSM_RUN);
            }
        }
    }
    /* Step 7：同步 IK 与关节空间 MIT 映射 */
    core::watchdog_mark_step(wd_state, 7u);
    handle_transform_slots(tick_start, live_state, state_disable, force_hold_all, force_disable_all,
                           domain_error_fault);
    /* Step 8：电机限幅 + 统一软件 MIT */
    core::watchdog_mark_step(wd_state, 8u);
    for (uint32_t i = 0u; i < num_axes(); ++i) {
        AxisRuntime& axis = axes[i];
        cord_joint_cmd_t cmd = axis_has_cmd[i] ? axis_joint_cmds[i] : cord_joint_cmd_t{};
        if (!axis_has_cmd[i]) {
            cmd.mode = CORD_ACT_MODE_DISABLE;
        }
        if (cmd.torque_limit <= 0.0) {
            cmd.torque_limit = axis.cfg.effort_limit;
        }
        if (cmd.vel_limit <= 0.0) {
            cmd.vel_limit = axis.cfg.vel_limit;
        }
        bool force_disable = axis_force_disable[i] || !axis.online;
        const bool force_hold = axis_force_hold[i];
        if (axis.has_group && axis.group_index < groups.size() && groups[axis.group_index].faulted) {
            force_disable = true;
        }
        const uint32_t cur_state = fsm.state();
        core::AxisEvalResult eval = core::axis_guard_process_cmd(axis.guard, axis.cfg, cmd, axis.q, axis.dq,
                                                                 cur_state, force_disable, force_hold);
        if (axis.guard.tripped) {
            force_disable = true;
            eval.out_mech_cmd.mode = CORD_ACT_MODE_DISABLE;
            eval.out_mech_cmd.q_des = 0.0;
            eval.out_mech_cmd.dq_des = 0.0;
            eval.out_mech_cmd.tau_ff = 0.0;
            eval.out_mech_cmd.kp = 0.0;
            eval.out_mech_cmd.kd = 0.0;
        }
        /* Step 8 已执行统一软件 MIT，清空增益避免后端 MIT 二次叠加（严格 1×） */
        eval.out_mech_cmd.kp = 0.0;
        eval.out_mech_cmd.kd = 0.0;
        const bool finite =
            std::isfinite(eval.out_mech_cmd.q_des) && std::isfinite(eval.out_mech_cmd.dq_des) &&
            std::isfinite(eval.out_mech_cmd.tau_ff) && std::isfinite(eval.out_mech_cmd.torque_limit);
        if (!finite || force_disable) {
            cord_hal_mech_cmd_t disable{};
            disable.mode = CORD_ACT_MODE_DISABLE;
            disable.torque_limit = axis.cfg.effort_limit;
            eval.out_mech_cmd = disable;
        }
        axis_cmds_out[i] = eval.out_mech_cmd;
    }
    /* Step 9：物理写 + ESTOP 独立静默 */
    core::watchdog_mark_step(wd_state, 9u);
    cord_hal_si_cmd_t si_cmd{};
    si_cmd.actuators = axis_cmds_out.data();
    si_cmd.actuator_count = num_axes();
    si_cmd.hands = nullptr;
    si_cmd.hand_count = 0u;
    int64_t pll_delta = 0;
    io_rc = backend_ops->write_all(backend_ctx, &si_cmd, &pll_delta);
    if (io_rc != CORD_OK) {
        domain_error_fault = true;
    }
    std::memset(receipts_tmp, 0, sizeof(receipts_tmp));
    if (backend_ops->get_tx_receipts(backend_ctx, receipts_tmp, num_axes()) == CORD_OK) {
        for (uint32_t i = 0u; i < num_axes(); ++i) {
            axis_receipts[i] = receipts_tmp[i];
            axes[i].receipt = receipts_tmp[i];
        }
    }
    for (uint32_t b = 0u; b < num_buses(); ++b) {
        bus_is_rt[b] = bus_cfgs[b].type != "serial_peripheral";
    }
    live_state = fsm.state();
    if (live_state == CORD_FSM_ESTOP) {
        if (backend_ops->get_bus_diag != nullptr) {
            (void)backend_ops->get_bus_diag(backend_ctx, bus_diags.data(), num_buses());
        }
        for (uint32_t b = 0u; b < num_buses(); ++b) {
            if (bus_quiesced[b]) {
                continue;
            }
            if (busy_dead(b, bus_diags)) {
                bus_quiesced[b] = true;
                continue;
            }
            bool mode_ok = true;
            uint32_t min_delta = 0xFFFFFFFFu;
            bool any = false;
            for (std::size_t i = 0u; i < axes.size(); ++i) {
                if (axes[i].bus_index != b) {
                    continue;
                }
                any = true;
                const cord_hal_tx_receipt_t& r = axis_receipts[i];
                if (r.online == 0u) {
                    continue;
                }
                if (r.actual_sent_mode != CORD_ACT_MODE_DISABLE) {
                    mode_ok = false;
                }
                const uint32_t delta = r.tx_disable_seq - estop_baseline[b];
                if (delta < min_delta) {
                    min_delta = delta;
                }
            }
            if (!any) {
                bus_quiesced[b] = true;
                continue;
            }
            const uint64_t timeout_ns = static_cast<uint64_t>(bus_timeout_ns(b)) * 1000000ULL;
            const bool timed_out =
                (tick_start >= estop_phase_start_ns && (tick_start - estop_phase_start_ns) >= timeout_ns);
            if ((mode_ok && min_delta >= 3u) || timed_out) {
                if (backend_ops->quiesce_tx != nullptr) {
                    (void)backend_ops->quiesce_tx(backend_ctx, b);
                }
                bus_quiesced[b] = true;
            }
        }
    }
    /* 看门狗执行序校验：必须在安全页发布前生效 */
    const bool steps_ok = core::watchdog_verify_steps(wd_state);
    if (!steps_ok) {
        record_fault(CORD_FAULT_SAFETY_DEADLINE_WARN, core::FaultSeverity::kError, 0u, 0u, tick_start);
        domain_error_fault = true;
    }
    if (domain_error_fault && fsm.state() != CORD_FSM_FAULT && fsm.state() != CORD_FSM_ESTOP) {
        const uint32_t pre_state = fsm.state();
        const uint32_t pre_sub = static_cast<uint32_t>(fsm.sub_state());
        fsm.trigger_error(tick_start);
        sync_revision_from_fsm();
        note_transition(pre_state, pre_sub, tick_start, domain_error_fault);
    }
    step_write_safety_page(tick_start);
    const uint64_t tick_end = now_ns();
    last_step_elapsed_ns = (tick_end >= tick_start) ? (tick_end - tick_start) : 0u;
    if (last_step_elapsed_ns > cycle_max_ns) {
        cycle_max_ns = last_step_elapsed_ns;
    }
    if (last_step_elapsed_ns > static_cast<uint64_t>(cycle_us) * 1000ULL) {
        ++overrun_count;
    }
    last_tick_ns = tick_end;
    ++tick_count;
    publish_status(tick_end);
    return CORD_OK;
}

}  // namespace cord::hald
