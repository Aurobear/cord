/**
 * @file cord/core/safety.hpp
 * @brief L1 平台无关 SafetyCage 纯核心公共接口（rt_pure_core：禁异常/RTTI/堆分配/POSIX）。
 *
 * 唯一职责：冻结 os/core/safety/ 与 os/daemons/hald/ 之间的 C++20 接口契约，
 * 供 MasterLoop 单线程独占调用，零内部锁、零全局可变单例。
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "cord/error.h"
#include "cord/hal/bus.h"
#include "cord/hal/driver.h"
#include "cord/hal/transform.h"
#include "cord/pod/joint.h"
#include "cord/safety.h"
#include "cord/shm_layout.h"

namespace cord::core {

inline constexpr uint32_t kMaxAxes = 64u;
inline constexpr uint32_t kMaxGroups = 8u;
inline constexpr uint32_t kMaxTransforms = 16u;
inline constexpr uint32_t kMaxBuses = 8u;
inline constexpr uint32_t kFaultJournalCapacity = 128u;
inline constexpr uint32_t kSlotBusyDebounceTicks = 3u;

/* ---------- 1. 两级多域联锁（safety_interlock.cpp） ---------- */

struct InterlockConfig {
    uint32_t active_domain_mask = 0u;
    uint32_t global_critical_mask = 0u;
    uint32_t estop_only_mask = 0u;
    uint32_t cascade_from_mask = 0u;
    uint32_t self_domain_id = 0u;
    uint32_t busy_debounce_ticks = kSlotBusyDebounceTicks;
};

struct InterlockObserver {
    std::array<uint32_t, CORD_SAFETY_MAX_DOMAINS> last_hb{};
    std::array<uint64_t, CORD_SAFETY_MAX_DOMAINS> last_change_ns{};
    std::array<uint8_t, CORD_SAFETY_MAX_DOMAINS>  seen{};
    std::array<uint8_t, CORD_SAFETY_MAX_DOMAINS>  busy_streak{};
    uint64_t                                      last_eval_ns = 0u;
};

struct InterlockResult {
    bool     effective_estop = false;
    bool     cascade_fault = false;
    bool     cmd_inhibit = false;
    bool     proxy_stale = false;
    uint32_t heartbeat_timeout_mask = 0u;
    uint32_t slot_busy_fault_mask = 0u;
    uint32_t estop_source_mask = 0u;
};

InterlockResult eval_safety_interlock(const InterlockConfig& cfg,
                                      const cord_safety_snapshot_t& snap,
                                      uint64_t now_mono_ns,
                                      uint32_t self_fsm_state,
                                      bool hw_estop_asserted,
                                      InterlockObserver& obs) noexcept;

/* ---------- 2. 每域无锁 SPSC 故障日志环（fault_journal.cpp） ---------- */

enum class FaultSeverity : uint32_t {
    kInfo = 1u,
    kWarning = 2u,
    kError = 3u,
    kFatal = 4u,
};

struct FaultRecord {
    uint64_t      stamp_mono_ns = 0u;
    uint32_t      fault_code = CORD_FAULT_NONE;
    uint32_t      vendor_code = 0u;
    uint32_t      axis_or_bus = 0u;
    FaultSeverity severity = FaultSeverity::kInfo;
    uint32_t      fsm_state = CORD_FSM_INIT;
    uint32_t      epoch = 0u;
};

class FaultJournal {
public:
    void reset() noexcept;
    bool push(const FaultRecord& rec) noexcept;
    bool pop(FaultRecord& out) noexcept;
    void freeze_estop_blackbox(const FaultRecord& trigger) noexcept;

    [[nodiscard]] uint32_t dropped_count() const noexcept { return dropped_; }
    [[nodiscard]] bool     has_first_fault() const noexcept { return has_first_fault_; }
    [[nodiscard]] const FaultRecord& first_fault() const noexcept { return first_fault_; }
    [[nodiscard]] bool     blackbox_frozen() const noexcept { return blackbox_frozen_; }
    [[nodiscard]] const FaultRecord& estop_trigger() const noexcept { return estop_trigger_; }
    [[nodiscard]] uint32_t pending_count() const noexcept;

private:
    std::array<FaultRecord, kFaultJournalCapacity> ring_{};
    uint32_t                                       head_ = 0u;
    uint32_t                                       tail_ = 0u;
    uint32_t                                       dropped_ = 0u;
    bool                                           has_first_fault_ = false;
    FaultRecord                                    first_fault_{};
    bool                                           blackbox_frozen_ = false;
    FaultRecord                                    estop_trigger_{};
};

/* ---------- 3. SystemFsm 6×6 状态机与过渡子态（system_fsm.cpp） ---------- */

enum class FsmSubState : uint32_t {
    kNone = 0u,
    kDisablingPending = 1u,
    kDisabledConfirmed = 2u,
    kEnablingPending = 3u,
    kHoldingReady = 4u,
    kFaultDisabling = 5u,
    kFaultConfirmed = 6u,
};

enum class TransitionReason : uint32_t {
    kOk = 0u,
    kStateRejected = 1u,
    kCalibLocked = 2u,
    kFaultNotCleared = 3u,
    kLimitsNotSettled = 4u,
    kEstopLatched = 5u,
    kCalBusy = 6u,
};

struct FsmTickInputs {
    uint64_t now_mono_ns = 0u;
    bool     all_buses_disable_confirmed = false;
    bool     disable_timeout_expired = false;
    bool     all_critical_enabled = false;
    bool     enable_timeout_or_hw_fault = false;
    bool     fault_clear_in_progress = false;
    bool     limits_settled_for_recovery = true;
    bool     effective_estop = false;
    bool     domain_error_fault = false;
    bool     calib_corrupt_locked = false;
    bool     cal_tx_busy = false;
};

class SystemFsm {
public:
    void reset(bool calib_corrupt_locked) noexcept;

    [[nodiscard]] TransitionReason finish_init(bool ok, bool fatal, uint64_t now_ns) noexcept;
    [[nodiscard]] TransitionReason request_state(uint32_t target_state,
                                                 const FsmTickInputs& in,
                                                 bool driver_fault_clear_on_enable) noexcept;
    void                           tick(const FsmTickInputs& in) noexcept;
    void                           trigger_error(uint64_t now_ns) noexcept;
    void                           trigger_estop(uint64_t now_ns) noexcept;
    void                           mark_fault_cleared() noexcept;

    [[nodiscard]] uint32_t    state() const noexcept { return state_; }
    [[nodiscard]] FsmSubState sub_state() const noexcept { return sub_state_; }
    [[nodiscard]] uint32_t    active_epoch() const noexcept { return active_epoch_; }
    [[nodiscard]] uint32_t    domain_revision() const noexcept { return domain_revision_; }
    [[nodiscard]] bool        cmd_inhibit() const noexcept { return cmd_inhibit_; }
    [[nodiscard]] bool        calib_locked() const noexcept { return calib_locked_; }
    [[nodiscard]] bool        fault_cleared() const noexcept { return fault_cleared_; }
    [[nodiscard]] uint64_t    sub_enter_ns() const noexcept { return sub_enter_ns_; }

private:
    void enter_state(uint32_t next, FsmSubState sub, uint64_t now_ns, bool bump_epoch) noexcept;

    uint32_t    state_ = CORD_FSM_INIT;
    FsmSubState sub_state_ = FsmSubState::kNone;
    uint32_t    active_epoch_ = 0u;
    uint32_t    domain_revision_ = 1u;
    uint64_t    sub_enter_ns_ = 0u;
    bool        cmd_inhibit_ = true;
    bool        calib_locked_ = false;
    bool        fault_cleared_ = true;
};

/* ---------- 4. AxisGuard 单轴保护、限幅与 Step 8 统一软件 MIT（axis_guard.cpp） ---------- */

enum class LimitState : uint32_t {
    kInside = 0u,
    kRejected = 1u,
    kAlreadyOutside = 2u,
};

struct AxisConfig {
    uint32_t joint_type = CORD_JOINT_TYPE_REVOLUTE;
    double   pos_min = -3.14;
    double   pos_max = 3.14;
    double   vel_limit = 10.0;
    double   effort_limit = 50.0;
    double   kp_max = 500.0;
    double   kd_max = 50.0;
    double   slow_drift_thresh = 0.01;
    double   v_still = 0.05;
    double   sign = 1.0;
    double   zero_offset = 0.0;
    uint32_t torque_trip_ms = 20u;
    uint32_t vel_trip_ms = 10u;
    uint32_t pos_trip_ms = 5u;
    bool     has_pos_limits = true;
    bool     use_sw_mit = true;
};

struct AxisGuardState {
    bool     tripped = false;
    uint32_t trip_fault_code = CORD_FAULT_NONE;
    uint64_t torque_over_since_ns = 0u;
    uint64_t vel_over_since_ns = 0u;
    uint64_t pos_over_since_ns = 0u;
    double   slow_drift_base = 0.0;
    bool     slow_drift_init = false;
    double   runtime_effort_limit = 0.0;
    double   last_valid_q_des = 0.0;
    double   hold_q_anchor = 0.0;
    bool     hold_anchor_valid = false;
    bool     prev_hold_flag = false;
    double   state_hold_q_anchor = 0.0;
    bool     state_hold_anchor_valid = false;
    bool     prev_state_hold = false;
};

struct AxisEvalResult {
    bool               tripped_now = false;
    bool               cmd_clamped = false;
    bool               cmd_rejected = false;
    LimitState         limit_state = LimitState::kInside;
    uint32_t           fault_code = CORD_FAULT_NONE;
    cord_hal_mech_cmd_t out_mech_cmd{};
};

void axis_guard_init(AxisGuardState& st, const AxisConfig& cfg) noexcept;
void axis_guard_unlock_on_enable(AxisGuardState& st) noexcept;
bool axis_guard_set_effort_limit(AxisGuardState& st, const AxisConfig& cfg, double new_limit) noexcept;

/* Step 3：依据实发回执 actual_sent_mode 门控 ProtectMonitor */
bool axis_guard_monitor(AxisGuardState& st,
                        const AxisConfig& cfg,
                        double q_fb,
                        double dq_fb,
                        double tau_fb,
                        uint32_t actual_sent_mode,
                        uint64_t now_mono_ns,
                        uint32_t& out_fault_code) noexcept;

/* Step 6/8：校验有限性/增益/三态限位、统一软件 MIT 并在 Step 8 clamp 输出机械原域指令 */
AxisEvalResult axis_guard_process_cmd(AxisGuardState& st,
                                      const AxisConfig& cfg,
                                      const cord_joint_cmd_t& cmd,
                                      double q_fb,
                                      double dq_fb,
                                      uint32_t fsm_state,
                                      bool force_disable,
                                      bool force_hold) noexcept;

/* ---------- 5. MechGroupGuard 机构门控与级联失能（mech_group_guard.cpp） ---------- */

struct MechGroupConfig {
    uint32_t output_dof = 2u;
    uint32_t input_dof = 2u;
    uint32_t sing_limit_ticks = 3u;
    double   min_sigma = 1e-3;
    std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> out_min{};
    std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> out_max{};
};

struct MechGroupState {
    bool     bypass_mode = false;
    bool     faulted = false;
    uint32_t sing_streak = 0u;
    std::array<double, CORD_HAL_TRANSFORM_MAX_DOF> last_valid_q{};
    bool     has_last_valid = false;
};

struct MechGroupCheck {
    bool     ok = true;
    bool     hold_last = false;
    bool     cascade_disable = false;
    uint32_t fault_code = CORD_FAULT_NONE;
};

void           mech_group_init(MechGroupState& st, bool default_bypass) noexcept;
bool           mech_group_set_mode(MechGroupState& st, bool bypass, uint32_t fsm_state) noexcept;
MechGroupCheck mech_group_validate_modes(const uint32_t* modes, uint32_t count) noexcept;
MechGroupCheck mech_group_handle_transform_diag(MechGroupState& st,
                                                const MechGroupConfig& cfg,
                                                const cord_hal_transform_diag_t& diag,
                                                bool any_input_faulted) noexcept;

/* ---------- 6. WatchdogHub 三维健康监控（watchdog_hub.cpp） ---------- */

struct WatchdogConfig {
    uint32_t cycle_us = 1000u;
    uint32_t wkc_fault_cycles = 3u;
    uint32_t slave_offline_timeout_ms = 50u;
    uint32_t imu_first_frame_timeout_ms = 5000u;
    uint32_t imu_stale_timeout_ms = 50u;
    uint32_t deadline_warn_pct = 75u;
    uint32_t deadline_fault_streak = 3u;
    uint32_t bus_hb_stall_ticks = 50u;
    bool     single_slave_offline_estop = true;
};

struct WatchdogState {
    uint32_t wkc_miss_streak = 0u;
    uint32_t deadline_over_streak = 0u;
    uint32_t step_checkpoint_mask = 0u;
    uint64_t start_mono_ns = 0u;
    uint64_t last_imu_ns = 0u;
    bool     imu_ever_seen = false;
    std::array<uint32_t, kMaxBuses> last_bus_hb{};
    std::array<uint32_t, kMaxBuses> bus_stall_streak{};
};

struct WatchdogResult {
    FaultSeverity max_severity = FaultSeverity::kInfo;
    uint32_t      fault_code = CORD_FAULT_NONE;
    bool          wkc_invalid = false;
    bool          deadline_warn = false;
};

void           watchdog_init(WatchdogState& st, uint64_t start_mono_ns) noexcept;
void           watchdog_mark_step(WatchdogState& st, uint32_t step_1_to_9) noexcept;
bool           watchdog_verify_steps(WatchdogState& st) noexcept;
WatchdogResult watchdog_eval(WatchdogState& st,
                             const WatchdogConfig& cfg,
                             uint64_t now_mono_ns,
                             uint64_t tick_elapsed_ns,
                             const cord_hal_bus_rx_meta_t* buses,
                             const bool* bus_is_rt,
                             uint32_t bus_count,
                             uint32_t offline_critical_slaves,
                             bool imu_required,
                             bool imu_fresh) noexcept;

/* ---------- 7. CalibrationTx 两阶段标零事务（calibration_tx.cpp） ---------- */

enum class CalTxPhase : uint32_t {
    kIdle = 0u,
    kPrepared = 1u,
};

struct CalPrepareRequest {
    uint32_t target_axis = 0u;
    bool     is_parallel_member = false;
    bool     whole_transform_zero = false;
    bool     calib_corrupt_locked = false;
    uint32_t fsm_state = CORD_FSM_DISABLED;
    FsmSubState fsm_sub = FsmSubState::kNone;
    bool     has_rx = false;
    uint64_t rx_age_ns = 0u;
    double   abs_vel = 0.0;
    double   v_still = 0.05;
    uint32_t axis_error_code = 0u;
};

class CalibrationTx {
public:
    void     reset() noexcept;
    int32_t  prepare(const CalPrepareRequest& req, double proposed_zero) noexcept;
    int32_t  commit(double& target_zero_offset) noexcept;
    void     abort() noexcept;

    [[nodiscard]] bool       busy() const noexcept { return phase_ != CalTxPhase::kIdle; }
    [[nodiscard]] CalTxPhase phase() const noexcept { return phase_; }
    [[nodiscard]] uint32_t   target_axis() const noexcept { return target_axis_; }

private:
    CalTxPhase phase_ = CalTxPhase::kIdle;
    uint32_t   target_axis_ = 0u;
    double     staged_zero_ = 0.0;
};

}  // namespace cord::core
