/**
 * @file master_loop_assembly.cpp
 * @brief MasterLoop 装配阶段：RDT/轴/组/变换/通道/安全页、统一回滚与标定条目预填。
 */

#include "master_loop_internal.hpp"
#include "mock_backend.hpp"

#include <cord/barrier.h>
#include <cord/safety.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

namespace cord::hald {

MasterLoop::Impl::Impl() {
    for (auto& reader : slot_readers) {
        reader.store(0u, std::memory_order_relaxed);
    }
    active_slot.store(0u, std::memory_order_relaxed);
}

uint64_t MasterLoop::Impl::now_ns() const {
    if (clock != nullptr && clock->now_mono_ns != nullptr) {
        return clock->now_mono_ns(clock->ctx);
    }
    return cord_now_mono_ns();
}

int32_t MasterLoop::Impl::find_axis(const std::string& name) const {
    for (std::size_t i = 0u; i < axes.size(); ++i) {
        if (axes[i].spec.device_name == name) {
            return static_cast<int32_t>(i);
        }
    }
    return -1;
}

int32_t MasterLoop::Impl::find_transform(const std::string& name) const {
    for (std::size_t i = 0u; i < transforms.size(); ++i) {
        if (transforms[i].transform.name == name) {
            return static_cast<int32_t>(i);
        }
    }
    return -1;
}

uint32_t MasterLoop::Impl::bus_timeout_ns(uint32_t bus_idx) const {
    uint64_t cycle_us_local = 1000u;
    if (bus_idx < bus_cfgs.size()) {
        cycle_us_local = static_cast<uint64_t>(bus_cfgs[bus_idx].cycle_us);
    }
    const uint64_t timeout = cycle_us_local * 1000ULL * 3ULL;
    return (timeout > detail::kMinBusTimeoutNs) ? static_cast<uint32_t>(timeout / 1000000ULL)
                                                : static_cast<uint32_t>(100u);
}

bool MasterLoop::Impl::busy_dead(uint32_t bus_idx,
                                 const std::array<cord_hal_bus_diag_t, kHalMaxBuses>& diags) const {
    if (bus_idx < bus_cfgs.size() && diags[bus_idx].bus_state == CORD_HAL_BUS_STATE_BUS_OFF) {
        return true;
    }
    uint32_t axis_on_bus = 0u;
    uint32_t axis_offline = 0u;
    for (const AxisRuntime& axis : axes) {
        if (axis.bus_index == bus_idx) {
            ++axis_on_bus;
            if (!axis.online) {
                ++axis_offline;
            }
        }
    }
    return axis_on_bus > 0u && axis_offline == axis_on_bus;
}

uint32_t MasterLoop::Impl::min_seq_on_bus(uint32_t bus_idx, bool use_post) const {
    uint32_t min_seq = 0xFFFFFFFFu;
    bool any = false;
    for (std::size_t i = 0u; i < axes.size(); ++i) {
        if (axes[i].bus_index != bus_idx) {
            continue;
        }
        const cord_hal_tx_receipt_t& r = use_post ? axis_receipts[i] : axes[i].receipt;
        if (!any || r.tx_disable_seq < min_seq) {
            min_seq = r.tx_disable_seq;
            any = true;
        }
    }
    return any ? min_seq : 0u;
}

void MasterLoop::Impl::capture_disable_baselines(bool use_post) {
    for (uint32_t b = 0u; b < num_buses(); ++b) {
        disable_baseline[b] = min_seq_on_bus(b, use_post);
        disable_baseline_valid[b] = true;
    }
}

void MasterLoop::Impl::capture_estop_baselines(bool use_post) {
    for (uint32_t b = 0u; b < num_buses(); ++b) {
        estop_baseline[b] = min_seq_on_bus(b, use_post);
        bus_quiesced[b] = false;
    }
}

bool MasterLoop::Impl::disable_confirmed(uint64_t now) const {
    (void)now;
    for (uint32_t b = 0u; b < num_buses(); ++b) {
        if (busy_dead(b, bus_diags)) {
            continue;
        }
        const uint32_t baseline = disable_baseline_valid[b] ? disable_baseline[b] : 0u;
        bool has_axis = false;
        bool confirmed = true;
        for (std::size_t i = 0u; i < axes.size(); ++i) {
            if (axes[i].bus_index != b) {
                continue;
            }
            has_axis = true;
            const cord_hal_tx_receipt_t& r = axes[i].receipt;
            if (r.online == 0u) {
                continue;
            }
            if (r.actual_sent_mode != CORD_ACT_MODE_DISABLE) {
                confirmed = false;
                break;
            }
            const uint32_t delta = r.tx_disable_seq - baseline;
            if (delta < 2u) {
                confirmed = false;
                break;
            }
        }
        if (has_axis && !confirmed) {
            return false;
        }
    }
    return true;
}

bool MasterLoop::Impl::disable_timeout_expired(uint64_t now) const {
    uint64_t max_timeout_ns = detail::kMinBusTimeoutNs;
    for (uint32_t b = 0u; b < num_buses(); ++b) {
        const uint64_t bus_ns = static_cast<uint64_t>(bus_timeout_ns(b)) * 1000000ULL;
        max_timeout_ns = std::max(max_timeout_ns, bus_ns);
    }
    return now >= disable_phase_start_ns && (now - disable_phase_start_ns) >= max_timeout_ns;
}

bool MasterLoop::Impl::all_critical_enabled() const {
    for (const AxisRuntime& axis : axes) {
        if (!axis.spec.safety_critical) {
            continue;
        }
        const cord_hal_tx_receipt_t& r = axis.receipt;
        if (r.online == 0u || r.has_rx == 0u || r.actual_sent_mode == CORD_ACT_MODE_DISABLE) {
            return false;
        }
    }
    return true;
}

bool MasterLoop::Impl::enable_timeout_or_fault(uint64_t now) const {
    for (const AxisRuntime& axis : axes) {
        if (!axis.spec.safety_critical) {
            continue;
        }
        const cord_hal_tx_receipt_t& r = axis.receipt;
        if (r.online != 0u && r.actual_sent_mode != CORD_ACT_MODE_DISABLE) {
            continue;
        }
        uint32_t timeout_ms = axis.spec.enable_confirm_timeout_ms;
        if (timeout_ms == 0u) {
            timeout_ms = detail::kDefaultEnableTimeoutMs;
        }
        const uint64_t timeout_ns = static_cast<uint64_t>(timeout_ms) * 1000000ULL;
        if (now >= enable_phase_start_ns && (now - enable_phase_start_ns) >= timeout_ns) {
            return true;
        }
        if (axis.measured_fault_code != 0u) {
            return true;
        }
    }
    return false;
}

bool MasterLoop::Impl::limits_settled_for_recovery() const {
    for (const AxisRuntime& axis : axes) {
        if (!std::isfinite(axis.q) || !std::isfinite(axis.dq) || !std::isfinite(axis.tau)) {
            return false;
        }
        if (std::fabs(axis.dq) > axis.cfg.vel_limit) {
            return false;
        }
        const double effort =
            (axis.guard.runtime_effort_limit > 0.0) ? axis.guard.runtime_effort_limit : axis.cfg.effort_limit;
        if (std::fabs(axis.tau) > effort) {
            return false;
        }
    }
    return true;
}

bool MasterLoop::Impl::driver_fault_clear_on_enable() const {
    return (driver_caps_mask & CORD_HAL_DRV_CAP_FAULT_CLEAR_ON_ENABLE) != 0u;
}

void MasterLoop::Impl::aggregate_driver_caps() {
    uint32_t backend_caps = 0u;
    if (backend_ops != nullptr && backend_ops == mock_backend_ops()) {
        backend_caps = mock_backend_driver_caps();
    }
    uint32_t caps = 0xFFFFFFFFu;
    bool any = false;
    for (const AxisRuntime& axis : axes) {
        if (!axis.spec.safety_critical) {
            continue;
        }
        any = true;
        caps &= backend_caps;
    }
    driver_caps_mask = any ? caps : backend_caps;
}

void MasterLoop::Impl::prefill_calibration_entries() {
    for (AxisRuntime& axis : axes) {
        int32_t found = -1;
        for (std::size_t e = 0u; e < calib.entries.size(); ++e) {
            if (calib.entries[e].name == axis.spec.device_name) {
                found = static_cast<int32_t>(e);
                break;
            }
        }
        if (found < 0) {
            CalibrationEntry entry;
            entry.name = axis.spec.device_name;
            entry.joint_type = detail::joint_type_string(axis.spec.joint_type);
            entry.zero_offset = axis.zero_offset;
            calib.entries.push_back(std::move(entry));
            found = static_cast<int32_t>(calib.entries.size() - 1u);
        }
        axis.calib_entry_index = found;
    }
}

int32_t MasterLoop::Impl::open_safety_page(std::string* error) {
    cord_safety_opts_t opts = CORD_SAFETY_OPTS_INIT;
    opts.flags = CORD_SAFETY_F_WRITER_DOMAIN;
    opts.domain_id = domain_id;
    opts.active_domain_mask = rdt.safety_page.active_domain_mask;
    opts.global_critical_mask = rdt.safety_page.global_critical_mask;
    opts.estop_only_mask = rdt.safety_page.estop_only_mask;
    opts.layout_hash = rdt.hashes.layout_hash;
    opts.ic_layout_hash = rdt.hashes.ic_layout_hash;
    int32_t rc = cord_safety_open(&safety_handle, "cord/sys/safety/state", &opts);
    if (rc == CORD_ERR_NOENT) {
        cord_safety_t creator{};
        cord_safety_opts_t create_opts = opts;
        create_opts.flags = CORD_SAFETY_F_WRITER_GLOBAL;
        rc = cord_safety_create(&creator, "cord/sys/safety/state", &create_opts);
        if (rc != CORD_OK) {
            if (error != nullptr) {
                *error = "创建安全页失败: " + std::string(cord_err_str(rc));
            }
            return rc;
        }
        const bool is_main_domain = (domain_id == 0u) || domain_fault_scope_global;
        if (is_main_domain) {
            /* 主域创建后立即写一次初始 CL1，并把 WRITER_GLOBAL 句柄保留到 teardown，
             * 避免 byte-0 锁释放窗口被并发进程新建页面踩 superseded。 */
            cord_global_safety_t global = CORD_GLOBAL_SAFETY_INIT;
            global.struct_size = static_cast<uint32_t>(sizeof(global));
            global.global_session_id = global_session_id;
            global.state_revision = revision;
            global.proxy_rx_mono_ns = 0u;
            (void)cord_safety_write_global(&creator, &global);
            safety_global_handle = creator;
            safety_global_open = true;
            rc = cord_safety_open(&safety_handle, "cord/sys/safety/state", &opts);
            if (rc != CORD_OK) {
                cord_safety_close(&safety_global_handle);
                safety_global_open = false;
            }
        } else {
            cord_safety_close(&creator);
            rc = cord_safety_open(&safety_handle, "cord/sys/safety/state", &opts);
        }
    }
    if (rc != CORD_OK) {
        if (error != nullptr) {
            *error = "打开安全页写句柄失败: " + std::string(cord_err_str(rc));
        }
        return rc;
    }
    safety_open = true;
    return CORD_OK;
}

int32_t MasterLoop::Impl::create_channels(std::string* error) {
    for (std::size_t gi = 0u; gi < groups.size(); ++gi) {
        GroupRuntime& group = groups[gi];
        const std::string state_name = "cord/actuator/" + group.cfg.name + "/state";
        const std::string cmd_name = "cord/actuator/" + group.cfg.name + "/cmd";
        const RdtChannel* state_meta = find_channel(rdt, state_name);
        const RdtChannel* cmd_meta = find_channel(rdt, cmd_name);
        const uint32_t slots = detail::max_u32(group.slot_count, 1u);
        uint32_t state_depth = group.cfg.state_ring_depth;
        uint32_t cmd_depth = group.cfg.cmd_ring_depth;
        if (state_meta != nullptr && state_meta->ring_depth >= 4u) {
            state_depth = state_meta->ring_depth;
        }
        if (cmd_meta != nullptr && cmd_meta->ring_depth >= 4u) {
            cmd_depth = cmd_meta->ring_depth;
        }
        cord_chan_opts_t opts = CORD_CHAN_OPTS_INIT;
        opts.flags = CORD_CHAN_F_RT_NO_SYSCALL;
        opts.slot_stride_bytes = 128u;
        opts.slot_count = slots;
        opts.ring_depth = detail::next_pow2_at_least_four(state_depth);
        opts.expected_schema_hash = (state_meta != nullptr) ? state_meta->schema_hash : 0u;
        opts.layout_hash = rdt.hashes.layout_hash;
        int32_t rc = cord_chan_create(&group.state_chan, state_name.c_str(), &opts);
        if (rc != CORD_OK) {
            if (error != nullptr) {
                *error = "创建 StatePDI 失败: " + state_name + " " + cord_err_str(rc);
            }
            return rc;
        }
        group.state_chan_open = true;
        cord_chan_opts_t cmd_opts = CORD_CHAN_OPTS_INIT;
        cmd_opts.flags = CORD_CHAN_F_CREATE_READER_OWNED | CORD_CHAN_F_RT_NO_SYSCALL;
        cmd_opts.slot_stride_bytes = 128u;
        cmd_opts.slot_count = slots;
        cmd_opts.ring_depth = detail::next_pow2_at_least_four(cmd_depth);
        cmd_opts.expected_schema_hash = (cmd_meta != nullptr) ? cmd_meta->schema_hash : 0u;
        cmd_opts.layout_hash = rdt.hashes.layout_hash;
        rc = cord_chan_create(&group.cmd_chan, cmd_name.c_str(), &cmd_opts);
        if (rc != CORD_OK) {
            if (error != nullptr) {
                *error = "创建 AppCmdPDI 失败: " + cmd_name + " " + cord_err_str(rc);
            }
            return rc;
        }
        group.cmd_chan_open = true;
    }
    return CORD_OK;
}

void MasterLoop::Impl::close_channels() noexcept {
    for (std::size_t i = groups.size(); i > 0u; --i) {
        GroupRuntime& group = groups[i - 1u];
        if (group.cmd_chan_open) {
            cord_chan_close(&group.cmd_chan);
            group.cmd_chan_open = false;
        }
        if (group.state_chan_open) {
            cord_chan_close(&group.state_chan);
            group.state_chan_open = false;
        }
    }
}

int32_t MasterLoop::Impl::build_axes_and_groups(std::string* error) {
    std::vector<AxisSpec> specs;
    std::vector<std::string> bus_names_local;
    const int32_t rc = build_domain_axes(rdt, domain_name, calib, specs, &bus_names_local, error);
    if (rc != CORD_OK) {
        return rc;
    }
    bus_names = bus_names_local;
    if (bus_names.empty()) {
        bus_names.push_back("main");
    }
    if (bus_names.size() > kHalMaxBuses) {
        if (error != nullptr) {
            *error = "域内总线数超过上限";
        }
        return CORD_ERR_RANGE;
    }
    for (const std::string& bus_name : bus_names) {
        RdtBus bus;
        bus.name = bus_name;
        bus.domain = domain_name;
        bus.cycle_us = cycle_us;
        bus.type = "unknown";
        for (const RdtBus& cand : rdt.buses) {
            if (cand.name == bus_name) {
                bus = cand;
                break;
            }
        }
        bus_cfgs.push_back(std::move(bus));
    }
    axes.reserve(specs.size());
    for (const AxisSpec& spec : specs) {
        AxisRuntime axis;
        axis.spec = spec;
        axis.sign = (spec.sign < 0.0) ? -1.0 : 1.0;
        axis.zero_offset = spec.zero_offset;
        for (std::size_t b = 0u; b < bus_names.size(); ++b) {
            if (bus_names[b] == spec.bus_name) {
                axis.bus_index = static_cast<uint32_t>(b);
                break;
            }
        }
        axis.cfg.joint_type = spec.joint_type;
        axis.cfg.pos_min = spec.pos_min;
        axis.cfg.pos_max = spec.pos_max;
        axis.cfg.vel_limit = spec.vel_limit;
        axis.cfg.effort_limit = spec.effort_limit;
        axis.cfg.kp_max = spec.kp_max;
        axis.cfg.kd_max = spec.kd_max;
        axis.cfg.slow_drift_thresh = spec.slow_drift_thresh;
        axis.cfg.v_still = spec.v_still;
        axis.cfg.sign = axis.sign;
        axis.cfg.zero_offset = axis.zero_offset;
        axis.cfg.torque_trip_ms = spec.torque_trip_ms;
        axis.cfg.vel_trip_ms = spec.vel_trip_ms;
        axis.cfg.pos_trip_ms = spec.pos_trip_ms;
        axis.cfg.has_pos_limits = spec.has_pos_limits;
        axis.cfg.use_sw_mit = true;
        core::axis_guard_init(axis.guard, axis.cfg);
        axis.in_transform = spec.in_transform;
        axes.push_back(std::move(axis));
    }
    if (axes.size() > kHalMaxAxes) {
        if (error != nullptr) {
            *error = "域内轴数超过上限";
        }
        return CORD_ERR_RANGE;
    }
    for (const RdtGroup& rdt_group : rdt.actuator_groups) {
        if (rdt_group.domain != domain_name) {
            continue;
        }
        if (groups.size() >= kHalMaxGroups) {
            if (error != nullptr) {
                *error = "域内执行器组超过上限";
            }
            return CORD_ERR_RANGE;
        }
        GroupRuntime group;
        group.cfg = rdt_group;
        group.group_index = static_cast<uint32_t>(groups.size());
        group.fault_scope_global = (rdt_group.fault_scope == "global");
        group.cmd_timeout_ms =
            (rdt_group.cmd_timeout_ms == 0u) ? detail::kDefaultCmdTimeoutMs : rdt_group.cmd_timeout_ms;
        group.cmd_timeout_fault = (rdt_group.cmd_timeout_action != "hold");
        uint32_t max_slot = 0u;
        bool any_slot = false;
        for (const RdtSlot& slot : rdt_group.slots) {
            if (!any_slot || slot.slot > max_slot) {
                max_slot = slot.slot;
                any_slot = true;
            }
        }
        group.slot_count = any_slot ? (max_slot + 1u) : 1u;
        if (group.slot_count > kHalMaxAxes) {
            if (error != nullptr) {
                *error = "组槽位数超过上限";
            }
            return CORD_ERR_RANGE;
        }
        group.slots.resize(group.slot_count);
        group.timeout_hold_q.assign(group.slot_count, 0.0);
        for (uint32_t s = 0u; s < group.slot_count; ++s) {
            SlotRuntime& slot = group.slots[s];
            slot.slot = s;
            slot.sparse = true;
        }
        for (const RdtSlot& rdt_slot : rdt_group.slots) {
            if (rdt_slot.slot >= group.slot_count) {
                continue;
            }
            SlotRuntime& slot = group.slots[rdt_slot.slot];
            slot.joint_name = rdt_slot.joint_name;
            slot.joint_type = rdt_slot.joint_type;
            slot.sparse = rdt_slot.sparse;
            slot.ignore = rdt_slot.ignore;
            slot.direct = (rdt_slot.source == "direct");
            slot.output_index =
                (rdt_slot.output_index >= 0) ? static_cast<uint32_t>(rdt_slot.output_index) : 0u;
            slot.has_pos_limit = rdt_slot.has_pos_limit;
            slot.pos_min = rdt_slot.pos_min;
            slot.pos_max = rdt_slot.pos_max;
            slot.effort_limit = rdt_slot.has_effort_limit ? rdt_slot.effort_limit : 50.0;
            slot.vel_limit = rdt_slot.has_velocity_limit ? rdt_slot.velocity_limit : 10.0;
            slot.guard_cfg = core::AxisConfig{};
            slot.guard_cfg.joint_type = slot.joint_type;
            slot.guard_cfg.pos_min = slot.pos_min;
            slot.guard_cfg.pos_max = slot.pos_max;
            slot.guard_cfg.vel_limit = slot.vel_limit;
            slot.guard_cfg.effort_limit = slot.effort_limit;
            slot.guard_cfg.kp_max = 500.0;
            slot.guard_cfg.kd_max = 50.0;
            slot.guard_cfg.slow_drift_thresh = 0.01;
            slot.guard_cfg.v_still = 0.05;
            slot.guard_cfg.sign = 1.0;
            slot.guard_cfg.zero_offset = 0.0;
            slot.guard_cfg.has_pos_limits = slot.has_pos_limit;
            slot.guard_cfg.use_sw_mit = true;
            core::axis_guard_init(slot.guard, slot.guard_cfg);
            if (slot.direct) {
                const int32_t axis_idx = find_axis(rdt_slot.ref);
                if (axis_idx < 0) {
                    if (error != nullptr) {
                        *error = "直驱槽引用未找到执行器: " + rdt_slot.ref;
                    }
                    return CORD_ERR_NOENT;
                }
                slot.axis_index = axis_idx;
                AxisRuntime& axis = axes[static_cast<std::size_t>(axis_idx)];
                if (!axis.has_group) {
                    axis.has_group = true;
                    axis.group_index = group.group_index;
                }
            } else if (!slot.sparse && !slot.ignore) {
                slot.transform_index = -2; /* 延迟绑定到 transforms */
            }
        }
        groups.push_back(std::move(group));
    }
    return CORD_OK;
}

int32_t MasterLoop::Impl::build_transforms(std::string* error) {
    transforms.reserve(kHalMaxTransforms);
    for (const RdtTransform& rdt_tf : rdt.transforms) {
        bool referenced = false;
        for (const GroupRuntime& group : groups) {
            for (const SlotRuntime& slot : group.slots) {
                if (!slot.sparse && slot.direct == false && slot.transform_index == -2 &&
                    group.cfg.slots.size() > 0u) {
                    for (const RdtSlot& rdt_slot : group.cfg.slots) {
                        if (rdt_slot.slot == slot.slot && rdt_slot.ref == rdt_tf.name) {
                            referenced = true;
                            break;
                        }
                    }
                }
                if (referenced) {
                    break;
                }
            }
            if (referenced) {
                break;
            }
        }
        if (!referenced) {
            continue;
        }
        if (transforms.size() >= kHalMaxTransforms) {
            if (error != nullptr) {
                *error = "域内机构变换超过上限";
            }
            return CORD_ERR_RANGE;
        }
        TransformRuntime rt;
        rt.transform = rdt_tf;
        rt.default_bypass = (rdt_tf.default_mode == "bypass");
        rt.ops = core::find_transform_ops(rdt_tf.kind.c_str());
        if (rt.ops == nullptr) {
            if (error != nullptr) {
                *error = "未知机构变换类型: " + rdt_tf.kind;
            }
            return CORD_ERR_UNSUPPORTED;
        }
        rt.input_count = static_cast<uint32_t>(rdt_tf.inputs.size());
        rt.output_count = static_cast<uint32_t>(rdt_tf.output_types.size());
        if (rt.output_count == 0u && rt.ops->output_dof > 0u) {
            rt.output_count = rt.ops->output_dof;
        }
        if (rt.input_count == 0u || rt.input_count > CORD_HAL_TRANSFORM_MAX_DOF || rt.output_count == 0u ||
            rt.output_count > CORD_HAL_TRANSFORM_MAX_DOF) {
            if (error != nullptr) {
                *error = "机构变换维度非法";
            }
            return CORD_ERR_RANGE;
        }
        rt.input_axes.assign(rt.input_count, -1);
        for (uint32_t j = 0u; j < rt.input_count; ++j) {
            const int32_t axis_idx = find_axis(rdt_tf.inputs[j].device);
            if (axis_idx < 0) {
                if (error != nullptr) {
                    *error = "机构变换输入未找到执行器: " + rdt_tf.inputs[j].device;
                }
                return CORD_ERR_NOENT;
            }
            rt.input_axes[j] = axis_idx;
            rt.input_direction[j] = (rdt_tf.inputs[j].direction < 0) ? -1.0 : 1.0;
            rt.input_offset[j] = rdt_tf.inputs[j].fixed_offset;
        }
        rt.group_cfg.output_dof = rt.output_count;
        rt.group_cfg.input_dof = rt.input_count;
        rt.group_cfg.sing_limit_ticks = 3u;
        rt.group_cfg.min_sigma = rt.ankle_cfg.min_sigma;
        for (uint32_t j = 0u; j < rt.output_count && j < CORD_HAL_TRANSFORM_MAX_DOF; ++j) {
            if (j < rdt_tf.output_limits.size() && rdt_tf.output_limits[j].present) {
                rt.group_cfg.out_min[j] = rdt_tf.output_limits[j].min_value;
                rt.group_cfg.out_max[j] = rdt_tf.output_limits[j].max_value;
            } else {
                rt.group_cfg.out_min[j] = -3.141592653589793;
                rt.group_cfg.out_max[j] = 3.141592653589793;
            }
        }
        if (rdt_tf.kind == "parallel_ankle_2dof") {
            rt.ankle_cfg = core::ParallelAnkleConfig{};
            const std::string side = rdt_tf.params.get_string("side", "left");
            rt.ankle_cfg.side_sign = (side == "right") ? -1.0 : 1.0;
            rt.ankle_cfg.d_bar = rdt_tf.params.get_double("d_bar", rt.ankle_cfg.d_bar);
            rt.ankle_cfg.l_arm = rdt_tf.params.get_double("l_arm", rt.ankle_cfg.l_arm);
            rt.ankle_cfg.pitch_min = rdt_tf.params.get_double("pitch_min", rt.ankle_cfg.pitch_min);
            rt.ankle_cfg.pitch_max = rdt_tf.params.get_double("pitch_max", rt.ankle_cfg.pitch_max);
            rt.ankle_cfg.roll_min = rdt_tf.params.get_double("roll_min", rt.ankle_cfg.roll_min);
            rt.ankle_cfg.roll_max = rdt_tf.params.get_double("roll_max", rt.ankle_cfg.roll_max);
            rt.ankle_cfg.min_sigma = rdt_tf.params.get_double("min_sigma", rt.ankle_cfg.min_sigma);
            rt.ankle_cfg.max_iterations = static_cast<uint32_t>(std::max<int64_t>(
                1,
                rdt_tf.params.get_int("max_iterations", static_cast<int64_t>(rt.ankle_cfg.max_iterations))));
            rt.group_cfg.min_sigma = rt.ankle_cfg.min_sigma;
        }
        core::mech_group_init(rt.mech_state, rt.default_bypass);
        transforms.push_back(std::move(rt));
        TransformRuntime& stored = transforms.back();
        const int32_t create_rc = stored.ops->create(&stored.ankle_cfg, &stored.ctx);
        if (create_rc != CORD_OK) {
            transforms.pop_back();
            if (error != nullptr) {
                *error = "机构变换 create 失败";
            }
            return create_rc;
        }
    }
    for (std::size_t gi = 0u; gi < groups.size(); ++gi) {
        GroupRuntime& group = groups[gi];
        for (const RdtSlot& rdt_slot : group.cfg.slots) {
            if (rdt_slot.slot >= group.slot_count || rdt_slot.sparse || rdt_slot.ignore) {
                continue;
            }
            if (rdt_slot.source != "transform") {
                continue;
            }
            const int32_t tf_idx = find_transform(rdt_slot.ref);
            if (tf_idx < 0) {
                if (error != nullptr) {
                    *error = "找到未绑定的变换引用: " + rdt_slot.ref;
                }
                return CORD_ERR_NOENT;
            }
            TransformRuntime& rt = transforms[static_cast<std::size_t>(tf_idx)];
            const int32_t out_idx = rdt_slot.output_index;
            if (out_idx < 0 || static_cast<uint32_t>(out_idx) >= rt.output_count) {
                if (error != nullptr) {
                    *error = "变换输出槽索引越界";
                }
                return CORD_ERR_RANGE;
            }
            if (rt.group_index < 0) {
                rt.group_index = static_cast<int32_t>(gi);
            } else if (rt.group_index != static_cast<int32_t>(gi)) {
                if (error != nullptr) {
                    *error = "同一变换跨多个执行器组不受支持";
                }
                return CORD_ERR_UNSUPPORTED;
            }
            SlotRuntime& slot = group.slots[rdt_slot.slot];
            slot.transform_index = tf_idx;
            slot.output_index = static_cast<uint32_t>(out_idx);
        }
    }
    for (std::size_t ti = 0u; ti < transforms.size(); ++ti) {
        TransformRuntime& rt = transforms[ti];
        for (uint32_t j = 0u; j < rt.input_count; ++j) {
            AxisRuntime& axis = axes[static_cast<std::size_t>(rt.input_axes[j])];
            axis.in_transform = true;
            axis.transform_index = static_cast<int32_t>(ti);
            axis.transform_input = j;
            if (!axis.has_group && rt.group_index >= 0) {
                axis.has_group = true;
                axis.group_index = static_cast<uint32_t>(rt.group_index);
            }
        }
    }
    return CORD_OK;
}

void MasterLoop::Impl::cleanup_partial_init() noexcept {
    for (std::size_t i = transforms.size(); i > 0u; --i) {
        TransformRuntime& rt = transforms[i - 1u];
        if (rt.ops != nullptr && rt.ctx != nullptr) {
            rt.ops->destroy(rt.ctx);
            rt.ctx = nullptr;
        }
    }
    close_channels();
    if (safety_open) {
        cord_safety_close(&safety_handle);
        safety_open = false;
    }
    if (safety_global_open) {
        cord_safety_close(&safety_global_handle);
        safety_global_open = false;
    }
    if (backend_started && backend_ctx != nullptr && backend_ops != nullptr && backend_ops->stop != nullptr) {
        backend_ops->stop(backend_ctx);
        backend_started = false;
    }
    if (owns_backend_ctx && backend_ctx != nullptr && backend_ops != nullptr &&
        backend_ops->destroy != nullptr) {
        backend_ops->destroy(backend_ctx);
    }
    backend_ctx = nullptr;
    owns_backend_ctx = false;
    transforms.clear();
    groups.clear();
    axes.clear();
    bus_cfgs.clear();
    bus_names.clear();
    calib = LoadedCalibration{};
    initialized = false;
    admitting = false;
    teardown_epoch_active = false;
}

}  // namespace cord::hald

namespace cord::hald {

int32_t MasterLoop::init(const MasterLoopConfig& config, std::string* error) {
    if (impl_ == nullptr || config.rdt == nullptr || config.calibration == nullptr) {
        if (error != nullptr) {
            *error = "MasterLoop 配置缺失 RDT 或标定";
        }
        return CORD_ERR_INVAL;
    }
    Impl& im = *impl_;
    im.cleanup_partial_init();
    im.teardown_epoch_active = false;
    while (!im.req_queue.empty()) {
        CtrlRequest dummy;
        (void)im.req_queue.try_pop(dummy);
    }
    while (!im.reply_queue.empty()) {
        CtrlReply dummy;
        (void)im.reply_queue.try_pop(dummy);
    }
    im.rdt = *config.rdt;
    im.calib = *config.calibration;
    im.domain_name = config.domain_name;
    const RdtDomain* domain = find_domain(im.rdt, im.domain_name);
    if (domain == nullptr) {
        if (error != nullptr) {
            *error = "RDT 中未找到 Domain: " + im.domain_name;
        }
        return CORD_ERR_NOENT;
    }
    im.domain_cfg = *domain;
    im.domain_id = domain->domain_id;
    im.domain_session_id = (config.domain_session_id != 0u) ? config.domain_session_id : 1u;
    im.global_session_id = (config.global_session_id != 0u) ? config.global_session_id : 2u;
    im.cycle_us = (domain->cycle_us == 0u) ? 1000u : domain->cycle_us;
    im.heartbeat_timeout_ms = domain->heartbeat_timeout_ms;
    im.domain_fault_scope_global = (domain->fault_scope == "global");
    im.clock = config.clock;
    im.backend_ops = config.backend_ops;
    im.backend_ctx = config.backend_ctx;
    im.owns_backend_ctx = config.owns_backend_ctx;
    im.replay_anchor = config.replay_anchor;
    im.torn_down = false;
    im.initialized = false;
    im.admitting = true;
    im.session_changed = false;
    im.teardown_epoch_active = false;
    im.heartbeat = 0u;
    im.tick_seq = 0u;
    im.tick_count = 0u;
    im.overrun_count = 0u;
    im.revision = 1u;
    im.last_fsm_rev = 1u;
    im.recent_fault_count = 0u;
    im.last_fault_code = CORD_FAULT_NONE;
    im.group_fault_summary = 0u;
    im.pending_cal_valid = false;
    im.pending_cal_count = 0u;
    im.fault_clear_in_progress = false;
    im.fault_clear_ticks_left = 0u;
    im.backend_started = false;
    im.imu_required = false;
    im.imu_capacity = 0u;
    im.wrote_estop_blackbox = false;
    im.driver_caps_mask = 0u;
    im.status_slots = {};
    for (auto& reader : im.slot_readers) {
        reader.store(0u, std::memory_order_relaxed);
    }
    im.active_slot.store(0u, std::memory_order_relaxed);
    im.cal_tx.reset();
    if (im.backend_ops == nullptr) {
        if (error != nullptr) {
            *error = "MasterLoop 缺少 backend_ops";
        }
        return CORD_ERR_INVAL;
    }
    if (im.backend_ctx == nullptr) {
        if (config.backend_cfg == nullptr || im.backend_ops->create == nullptr) {
            if (error != nullptr) {
                *error = "MasterLoop 缺少后端配置或创建函数";
            }
            return CORD_ERR_INVAL;
        }
        void* created = nullptr;
        const int32_t crc = im.backend_ops->create(config.backend_cfg, &created);
        if (crc != CORD_OK || created == nullptr) {
            if (error != nullptr) {
                *error = "后端 create 失败: " + std::string(cord_err_str(crc));
            }
            return crc != CORD_OK ? crc : CORD_ERR_IO;
        }
        im.backend_ctx = created;
        im.owns_backend_ctx = true;
    }
    int32_t rc = im.build_axes_and_groups(error);
    if (rc != CORD_OK) {
        im.cleanup_partial_init();
        return rc;
    }
    im.prefill_calibration_entries();
    im.aggregate_driver_caps();
    rc = im.build_transforms(error);
    if (rc != CORD_OK) {
        im.cleanup_partial_init();
        return rc;
    }
    uint32_t imu_count = 0u;
    for (const RdtDevice& device : im.rdt.devices) {
        if (device.cls == "imu" && (device.domain.empty() || device.domain == im.domain_name)) {
            if (device.safety_critical) {
                im.imu_required = true;
            }
            ++imu_count;
        }
    }
    im.imu_capacity = std::min<uint32_t>(imu_count, 4u);
    im.wd_cfg = core::WatchdogConfig{};
    im.wd_cfg.cycle_us = im.cycle_us;
    im.wd_cfg.wkc_fault_cycles = 3u;
    im.wd_cfg.slave_offline_timeout_ms = 50u;
    im.wd_cfg.imu_first_frame_timeout_ms = 5000u;
    im.wd_cfg.imu_stale_timeout_ms = 50u;
    im.wd_cfg.deadline_warn_pct = 75u;
    im.wd_cfg.deadline_fault_streak = 3u;
    im.wd_cfg.bus_hb_stall_ticks = 50u;
    im.wd_cfg.single_slave_offline_estop = true;
    im.interlock_cfg = core::InterlockConfig{};
    im.interlock_cfg.active_domain_mask = im.rdt.safety_page.active_domain_mask;
    im.interlock_cfg.global_critical_mask = im.rdt.safety_page.global_critical_mask;
    im.interlock_cfg.estop_only_mask = im.rdt.safety_page.estop_only_mask;
    im.interlock_cfg.self_domain_id = im.domain_id;
    for (const std::string& cascade_name : im.domain_cfg.cascade_from) {
        const RdtDomain* dep = find_domain(im.rdt, cascade_name);
        if (dep != nullptr && dep->domain_id < kHalMaxDomains) {
            im.interlock_cfg.cascade_from_mask |= (1u << dep->domain_id);
        }
    }
    im.interlock_obs = core::InterlockObserver{};
    const uint64_t init_now = im.now_ns();
    core::watchdog_init(im.wd_state, init_now);
    im.fsm.reset(im.calib.corrupt_locked);
    if (im.fsm.state() == CORD_FSM_INIT) {
        (void)im.fsm.finish_init(true, false, init_now);
    }
    im.last_fsm_rev = im.fsm.domain_revision();
    im.revision = im.last_fsm_rev;
    im.last_fsm_state = im.fsm.state();
    im.last_fsm_sub = static_cast<uint32_t>(im.fsm.sub_state());
    if (im.calib.corrupt_locked) {
        im.record_fault(CORD_FAULT_RDT_CALIB_CORRUPT, core::FaultSeverity::kFatal, 0u, 0u, init_now);
    }
    rc = im.open_safety_page(error);
    if (rc != CORD_OK) {
        im.cleanup_partial_init();
        return rc;
    }
    rc = im.create_channels(error);
    if (rc != CORD_OK) {
        im.cleanup_partial_init();
        return rc;
    }
    if (im.backend_ops->start != nullptr) {
        rc = im.backend_ops->start(im.backend_ctx);
        if (rc != CORD_OK) {
            if (error != nullptr) {
                *error = "后端 start 失败: " + std::string(cord_err_str(rc));
            }
            im.cleanup_partial_init();
            return rc;
        }
        im.backend_started = true;
    }
    im.capture_disable_baselines(false);
    im.disable_phase_start_ns = init_now;
    im.wrote_estop_blackbox = false;
    im.initialized = true;
    im.step_write_safety_page(init_now);
    im.publish_status(init_now);
    return CORD_OK;
}

}  // namespace cord::hald
