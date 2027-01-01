/**
 * @file master_loop_internal.hpp
 * @brief MasterLoop 私有实现状态（1kHz 单拍领域模型）跨拆分单元共享定义。
 *
 * 仅供 os/daemons/hald/src/master_loop_{assembly,step,ctrl,teardown}.cpp 包含；
 * 不暴露到公共头，不引入任何全局单例。
 */

#pragma once

#include "master_loop.hpp"

#include <cord/channel.h>
#include <cord/core/transforms.hpp>
#include <cord/pod/joint.h>
#include <cord/safety.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

namespace cord::hald {

namespace detail {

constexpr uint32_t kDefaultCmdTimeoutMs = 30u;
constexpr uint32_t kDefaultEnableTimeoutMs = 200u;
constexpr uint64_t kOfflineTimeoutNs = 50ULL * 1000000ULL;
constexpr uint64_t kImuStaleNs = 50ULL * 1000000ULL;
constexpr uint64_t kMinBusTimeoutNs = 100ULL * 1000000ULL;
constexpr uint32_t kStatusSlotCount = 4u;
constexpr uint32_t kStatusSlotMask = kStatusSlotCount - 1u;

inline uint32_t next_pow2_at_least_four(uint32_t value) {
    uint32_t v = (value < 4u) ? 4u : value;
    if (v > 64u) {
        v = 64u;
    }
    --v;
    v |= v >> 1u;
    v |= v >> 2u;
    v |= v >> 4u;
    v |= v >> 8u;
    v |= v >> 16u;
    ++v;
    return v;
}

inline uint32_t max_u32(uint32_t a, uint32_t b) {
    return (a > b) ? a : b;
}

inline const char* joint_type_string(uint32_t joint_type) {
    if (joint_type == CORD_JOINT_TYPE_PRISMATIC) {
        return "prismatic";
    }
    if (joint_type == CORD_JOINT_TYPE_CONTINUOUS) {
        return "continuous";
    }
    return "revolute";
}

}  // namespace detail

struct MasterLoop::Impl {
    struct AxisRuntime {
        AxisSpec spec;
        core::AxisConfig cfg{};
        core::AxisGuardState guard{};
        uint32_t bus_index = 0u;
        uint32_t group_index = 0u;
        bool has_group = false;
        bool in_transform = false;
        int32_t transform_index = -1;
        uint32_t transform_input = 0u;
        double sign = 1.0;
        double zero_offset = 0.0;
        double q = 0.0;
        double dq = 0.0;
        double ddq = 0.0;
        double tau = 0.0;
        cord_hal_mech_state_t mech{};
        cord_hal_tx_receipt_t receipt{};
        uint32_t prev_rx_seq = 0u;
        uint64_t prev_rx_time_ns = 0u;
        double prev_dq_joint = 0.0;
        bool has_prev_rx = false;
        bool online = false;
        uint64_t offline_since_ns = 0u;
        uint32_t measured_fault_code = 0u;
        uint32_t measured_vendor_error = 0u;
        bool trip_reported = false;
        int32_t calib_entry_index = -1;
    };

    struct SlotRuntime {
        uint32_t slot = 0u;
        std::string joint_name;
        uint32_t joint_type = 0u;
        bool sparse = false;
        bool ignore = false;
        bool direct = false;
        int32_t axis_index = -1;
        int32_t transform_index = -1;
        uint32_t output_index = 0u;
        bool has_pos_limit = false;
        double pos_min = -3.141592653589793;
        double pos_max = 3.141592653589793;
        double effort_limit = 50.0;
        double vel_limit = 10.0;
        double q = 0.0;
        double dq = 0.0;
        double tau = 0.0;
        core::AxisConfig guard_cfg{};
        core::AxisGuardState guard{};
        bool disabled_latched = false;
        cord_joint_cmd_t eff_cmd{};
        bool has_eff_cmd = false;
        bool cmd_was_rejected = false;
        bool cmd_was_disabled = false;
    };

    struct GroupRuntime {
        RdtGroup cfg;
        uint32_t group_index = 0u;
        bool fault_scope_global = true;
        uint32_t slot_count = 0u;
        std::vector<SlotRuntime> slots;
        bool faulted = false;
        uint32_t fault_code = 0u;
        bool timeout_holding = false;
        std::vector<double> timeout_hold_q;
        uint64_t stale_since_ns = 0u;
        uint32_t last_writer_session = 0u;
        bool has_seen_writer = false;
        bool writer_change_pending = false;
        uint32_t cmd_busy_streak = 0u;
        uint32_t cmd_timeout_ms = 30u;
        bool cmd_timeout_fault = true;
        cord_chan_t state_chan{};
        bool state_chan_open = false;
        cord_chan_t cmd_chan{};
        bool cmd_chan_open = false;
        std::array<cord_joint_state_t, kHalMaxAxes> last_state{};
        bool has_last_state = false;
    };

    struct TransformRuntime {
        RdtTransform transform;
        const cord_hal_transform_ops_t* ops = nullptr;
        void* ctx = nullptr;
        core::ParallelAnkleConfig ankle_cfg{};
        uint32_t input_count = 0u;
        uint32_t output_count = 0u;
        std::vector<int32_t> input_axes;
        int32_t group_index = -1;
        std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> input_direction{};
        std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> input_offset{};
        core::MechGroupConfig group_cfg{};
        core::MechGroupState mech_state{};
        bool default_bypass = false;
        bool fk_valid = false;
        cord_hal_transform_diag_t last_diag{};
        uint32_t last_diag_status = 0xFFFFFFFFu;
        bool hold_this_tick = false;
        std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> last_valid_q{};
        bool has_last_valid = false;
    };

    LoadedRdt rdt;
    LoadedCalibration calib;
    std::string domain_name;
    RdtDomain domain_cfg;
    uint32_t domain_id = 0u;
    uint32_t domain_session_id = 0u;
    uint32_t global_session_id = 0u;
    uint32_t cycle_us = 1000u;
    uint32_t heartbeat_timeout_ms = 20u;
    bool domain_fault_scope_global = true;
    const cord_clock_t* clock = nullptr;
    const cord_hal_backend_ops_t* backend_ops = nullptr;
    void* backend_ctx = nullptr;
    bool owns_backend_ctx = false;
    bool backend_started = false;
    ReplayAnchor* replay_anchor = nullptr;
    uint32_t driver_caps_mask = 0u;

    std::vector<std::string> bus_names;
    std::vector<RdtBus> bus_cfgs;
    std::vector<AxisRuntime> axes;
    std::vector<GroupRuntime> groups;
    std::vector<TransformRuntime> transforms;
    bool imu_required = false;
    uint32_t imu_capacity = 0u;

    core::SystemFsm fsm;
    core::FaultJournal journal;
    core::CalibrationTx cal_tx;
    core::WatchdogState wd_state{};
    core::WatchdogConfig wd_cfg{};
    core::InterlockConfig interlock_cfg{};
    core::InterlockObserver interlock_obs{};

    cord_safety_t safety_handle{};
    bool safety_open = false;
    cord_safety_t safety_global_handle{};
    bool safety_global_open = false;

    std::array<cord_hal_mech_state_t, kHalMaxAxes> axis_mech_states{};
    std::array<cord_hal_tx_receipt_t, kHalMaxAxes> axis_receipts{};
    std::array<cord_hal_mech_cmd_t, kHalMaxAxes> axis_cmds_out{};
    std::array<cord_hal_bus_rx_meta_t, kHalMaxBuses> bus_meta{};
    std::array<bool, kHalMaxBuses> bus_is_rt{};
    std::array<cord_hal_bus_diag_t, kHalMaxBuses> bus_diags{};
    std::array<cord_imu_t, 4u> imu_scratch{};
    std::array<cord_joint_cmd_t, kHalMaxAxes> cmd_read_scratch{};
    std::array<cord_joint_cmd_t, kHalMaxAxes> axis_joint_cmds{};
    std::array<bool, kHalMaxAxes> axis_has_cmd{};
    std::array<bool, kHalMaxAxes> axis_force_disable{};
    std::array<bool, kHalMaxAxes> axis_force_hold{};
    std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> tf_jnt_q_des{};
    std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> tf_jnt_dq_des{};
    std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> tf_jnt_tau_des{};
    std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> tf_jnt_q_fb{};
    std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> tf_act_q_fb{};
    std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> tf_act_out_q{};
    std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> tf_act_out_dq{};
    std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> tf_act_out_tau{};

    CtrlRequestQueue req_queue;
    CtrlReplyQueue reply_queue;
    std::atomic<bool> fast_estop_requested{false};
    std::atomic<bool> stop_admission_requested{false};

    bool initialized = false;
    bool admitting = true;
    bool torn_down = false;
    bool session_changed = false;
    bool teardown_epoch_active = false;
    uint32_t teardown_epoch = 0u;
    uint32_t revision = 1u;
    uint32_t last_fsm_rev = 1u;
    uint32_t heartbeat = 0u;
    uint32_t tick_seq = 0u;
    uint32_t tick_count = 0u;
    uint32_t overrun_count = 0u;
    uint64_t last_tick_ns = 0u;
    uint64_t last_step_elapsed_ns = 0u;
    uint64_t cycle_max_ns = 0u;
    uint64_t disable_phase_start_ns = 0u;
    uint64_t enable_phase_start_ns = 0u;
    uint64_t estop_phase_start_ns = 0u;
    std::array<uint32_t, kHalMaxBuses> disable_baseline{};
    std::array<bool, kHalMaxBuses> disable_baseline_valid{};
    std::array<uint32_t, kHalMaxBuses> estop_baseline{};
    std::array<bool, kHalMaxBuses> bus_quiesced{};
    bool fault_clear_in_progress = false;
    uint32_t fault_clear_ticks_left = 0u;
    uint32_t group_fault_summary = 0u;
    uint32_t last_fault_code = 0u;
    std::array<core::FaultRecord, kStatusRecentFaults> recent_faults{};
    uint32_t recent_fault_count = 0u;
    double pending_cal_values[8] = {0.0};
    uint32_t pending_cal_axes[8] = {0u};
    uint32_t pending_cal_count = 0u;
    uint32_t pending_cal_target = 0u;
    bool pending_cal_whole = false;
    bool pending_cal_valid = false;
    uint32_t last_fsm_state = 0u;
    uint32_t last_fsm_sub = 0u;
    core::FsmTickInputs last_fsm_inputs{};
    bool wrote_estop_blackbox = false;

    /* 4 槽无锁状态发布：单 RT 写者 + 低频率非 RT 读者（seq_cst Dekker 互斥，TSan-clean） */
    mutable std::array<DomainStatus, detail::kStatusSlotCount> status_slots{};
    mutable std::array<std::atomic<uint32_t>, detail::kStatusSlotCount> slot_readers{};
    mutable std::atomic<uint32_t> active_slot{0u};

    Impl();

    uint64_t now_ns() const;
    uint32_t num_buses() const { return static_cast<uint32_t>(bus_cfgs.size()); }
    uint32_t num_axes() const { return static_cast<uint32_t>(axes.size()); }

    int32_t find_axis(const std::string& name) const;
    int32_t find_transform(const std::string& name) const;
    uint32_t bus_timeout_ns(uint32_t bus_idx) const;
    bool busy_dead(uint32_t bus_idx, const std::array<cord_hal_bus_diag_t, kHalMaxBuses>& diags) const;
    uint32_t min_seq_on_bus(uint32_t bus_idx, bool use_post) const;
    void capture_disable_baselines(bool use_post);
    void capture_estop_baselines(bool use_post);
    bool disable_confirmed(uint64_t now) const;
    bool disable_timeout_expired(uint64_t now) const;
    bool all_critical_enabled() const;
    bool enable_timeout_or_fault(uint64_t now) const;
    bool limits_settled_for_recovery() const;
    bool driver_fault_clear_on_enable() const;

    void handle_group_fault(uint32_t group_index, uint32_t code, bool& domain_error_fault);
    void handle_axis_fault(uint32_t axis_index, uint32_t code, uint64_t now, bool& domain_error_fault);
    void record_fault(uint32_t code, core::FaultSeverity severity, uint32_t axis_or_bus, uint32_t vendor,
                      uint64_t now);
    void sync_revision_from_fsm();
    void note_transition(uint32_t before_state, uint32_t before_sub, uint64_t now, bool& domain_error_fault);
    void reset_group_fault_latches();

    int32_t open_safety_page(std::string* error);
    int32_t create_channels(std::string* error);
    void close_channels() noexcept;
    int32_t build_axes_and_groups(std::string* error);
    int32_t build_transforms(std::string* error);
    void prefill_calibration_entries();
    void aggregate_driver_caps();
    void cleanup_partial_init() noexcept;

    void emit_reply(const CtrlRequest& req, int32_t status, CtrlReason reason, uint32_t value_u32,
                    double value_f64, const double* values, const uint32_t* value_axes, uint32_t value_count);
    void handle_cal_prepare(const CtrlRequest& req, uint64_t now);
    void handle_cal_commit(const CtrlRequest& req);
    void drain_ctrl_queue(uint64_t now, core::FsmTickInputs& fin, bool& domain_error_fault);

    void step_write_safety_page(uint64_t now);
    void publish_status(uint64_t now);
    void handle_slots_prepare(uint64_t now, uint32_t live_state, bool state_disable, bool force_hold_all,
                              bool& domain_error_fault);
    void handle_transform_slots(uint64_t now, uint32_t live_state, bool state_disable, bool force_hold_all,
                                bool force_disable_all, bool& domain_error_fault);
    bool step_impl();

    int32_t teardown_impl();
};

}  // namespace cord::hald
