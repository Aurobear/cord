/**
 * @file test_safety_core.cpp
 * @brief L1 SafetyCage 纯核心单测：联锁/日志/FSM/AxisGuard/机构门控/看门狗/标定事务。
 */

#include "cord/core/safety.hpp"

#include <cmath>
#include <cstdio>

namespace {

int failures = 0;

#define CORD_TEST_CHECK(condition)                                                    \
    do {                                                                              \
        if (!(condition)) {                                                           \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
            ++failures;                                                               \
        }                                                                             \
    } while (0)

using namespace cord::core;

void test_interlock() {
    InterlockConfig cfg{};
    cfg.active_domain_mask = 0xBu;
    cfg.global_critical_mask = 1u << 0;
    cfg.estop_only_mask = 1u << 2;
    cfg.cascade_from_mask = 1u << 1;
    cfg.busy_debounce_ticks = 3u;

    cord_safety_snapshot_t snap{};
    snap.domains[0].domain_flags = CORD_DOM_F_ONLINE;
    snap.domains[0].heartbeat = 7u;
    snap.domains[0].heartbeat_timeout_ms = 50u;

    InterlockObserver obs{};
    InterlockResult r = eval_safety_interlock(cfg, snap, 100000000ULL, CORD_FSM_RUN, false, obs);
    CORD_TEST_CHECK(!r.effective_estop);
    CORD_TEST_CHECK((r.heartbeat_timeout_mask & 1u) == 0u);

    /* 50ms 内无超时。 */
    r = eval_safety_interlock(cfg, snap, 140000000ULL, CORD_FSM_RUN, false, obs);
    CORD_TEST_CHECK(!r.effective_estop);

    /* 心跳未变超时 -> global_critical 域触发 ESTOP。 */
    r = eval_safety_interlock(cfg, snap, 160000000ULL, CORD_FSM_RUN, false, obs);
    CORD_TEST_CHECK(r.effective_estop);
    CORD_TEST_CHECK((r.heartbeat_timeout_mask & 1u) != 0u);
    CORD_TEST_CHECK(r.cmd_inhibit);

    /* 心跳递增刷新，超时消失。 */
    snap.domains[0].heartbeat = 8u;
    r = eval_safety_interlock(cfg, snap, 170000000ULL, CORD_FSM_RUN, false, obs);
    CORD_TEST_CHECK(!r.effective_estop);
    CORD_TEST_CHECK((r.heartbeat_timeout_mask & 1u) == 0u);

    /* 3 拍 slot_busy 防抖。 */
    InterlockObserver busy_obs{};
    cord_safety_snapshot_t busy_snap{};
    busy_snap.domains[0].domain_flags = CORD_DOM_F_ONLINE;
    busy_snap.domains[0].heartbeat_timeout_ms = 100000u;
    busy_snap.slot_busy_mask = 1u;
    busy_snap.domains[0].heartbeat = 1u;
    r = eval_safety_interlock(cfg, busy_snap, 1000000ULL, CORD_FSM_RUN, false, busy_obs);
    CORD_TEST_CHECK(!r.effective_estop);
    CORD_TEST_CHECK((r.slot_busy_fault_mask & 1u) == 0u);
    busy_snap.domains[0].heartbeat = 2u;
    r = eval_safety_interlock(cfg, busy_snap, 2000000ULL, CORD_FSM_RUN, false, busy_obs);
    CORD_TEST_CHECK(!r.effective_estop);
    busy_snap.domains[0].heartbeat = 3u;
    r = eval_safety_interlock(cfg, busy_snap, 3000000ULL, CORD_FSM_RUN, false, busy_obs);
    CORD_TEST_CHECK(r.effective_estop);
    CORD_TEST_CHECK((r.slot_busy_fault_mask & 1u) != 0u);

    /* estop_only_mask 域：只认 ESTOP_ASSERTED。 */
    InterlockConfig estop_only_cfg{};
    estop_only_cfg.estop_only_mask = 1u << 2;
    cord_safety_snapshot_t estop_only_snap{};
    estop_only_snap.domains[2].domain_flags = CORD_DOM_F_ESTOP_ASSERTED;
    InterlockObserver estop_obs{};
    r = eval_safety_interlock(estop_only_cfg, estop_only_snap, 1000ULL, CORD_FSM_DISABLED, false, estop_obs);
    CORD_TEST_CHECK(r.effective_estop);
    CORD_TEST_CHECK((r.estop_source_mask & (1u << 2)) != 0u);

    /* PROXY_STALE / 硬件急停 / global latch。 */
    cord_safety_snapshot_t proxy_snap{};
    proxy_snap.global.proxy_flags = CORD_SAFETY_F_PROXY_STALE;
    InterlockObserver proxy_obs{};
    r = eval_safety_interlock(estop_only_cfg, proxy_snap, 1000ULL, CORD_FSM_RUN, false, proxy_obs);
    CORD_TEST_CHECK(r.effective_estop);
    CORD_TEST_CHECK(r.proxy_stale);

    cord_safety_snapshot_t empty_snap{};
    InterlockObserver hw_obs{};
    r = eval_safety_interlock(estop_only_cfg, empty_snap, 1000ULL, CORD_FSM_RUN, true, hw_obs);
    CORD_TEST_CHECK(r.effective_estop);

    cord_safety_snapshot_t latch_snap{};
    latch_snap.global.global_estop_latch = 1u;
    InterlockObserver latch_obs{};
    r = eval_safety_interlock(estop_only_cfg, latch_snap, 1000ULL, CORD_FSM_RUN, false, latch_obs);
    CORD_TEST_CHECK(r.effective_estop);

    /* 可恢复故障联锁：仅 HOLDING/RUN 级联 FAULT，DISABLED 仅置 CMD_INHIBIT。 */
    InterlockConfig cascade_cfg{};
    cascade_cfg.global_critical_mask = 1u << 0;
    cord_safety_snapshot_t cascade_snap{};
    cascade_snap.domains[0].domain_flags = CORD_DOM_F_FAULT_ACTIVE | CORD_DOM_F_ONLINE;
    InterlockObserver cascade_obs{};
    r = eval_safety_interlock(cascade_cfg, cascade_snap, 1000ULL, CORD_FSM_DISABLED, false, cascade_obs);
    CORD_TEST_CHECK(!r.effective_estop);
    CORD_TEST_CHECK(!r.cascade_fault);
    CORD_TEST_CHECK(r.cmd_inhibit);
    r = eval_safety_interlock(cascade_cfg, cascade_snap, 2000ULL, CORD_FSM_HOLDING, false, cascade_obs);
    CORD_TEST_CHECK(r.cascade_fault);
    CORD_TEST_CHECK(!r.effective_estop);
    r = eval_safety_interlock(cascade_cfg, cascade_snap, 3000ULL, CORD_FSM_RUN, false, cascade_obs);
    CORD_TEST_CHECK(r.cascade_fault);
    r = eval_safety_interlock(cascade_cfg, cascade_snap, 4000ULL, CORD_FSM_INIT, false, cascade_obs);
    CORD_TEST_CHECK(!r.cascade_fault);
    CORD_TEST_CHECK(r.cmd_inhibit);
}

void test_fault_journal() {
    FaultJournal journal;
    journal.reset();
    CORD_TEST_CHECK(journal.pending_count() == 0u);
    CORD_TEST_CHECK(!journal.has_first_fault());
    CORD_TEST_CHECK(!journal.blackbox_frozen());

    FaultRecord warning{};
    warning.stamp_mono_ns = 1u;
    warning.fault_code = 100u;
    warning.severity = FaultSeverity::kWarning;
    CORD_TEST_CHECK(journal.push(warning));
    CORD_TEST_CHECK(!journal.has_first_fault());

    FaultRecord error_rec{};
    error_rec.stamp_mono_ns = 2u;
    error_rec.fault_code = 7u;
    error_rec.severity = FaultSeverity::kError;
    CORD_TEST_CHECK(journal.push(error_rec));
    CORD_TEST_CHECK(journal.has_first_fault());
    CORD_TEST_CHECK(journal.first_fault().fault_code == 7u);

    FaultRecord fatal_rec{};
    fatal_rec.stamp_mono_ns = 3u;
    fatal_rec.fault_code = 8u;
    fatal_rec.severity = FaultSeverity::kFatal;
    CORD_TEST_CHECK(journal.push(fatal_rec));
    CORD_TEST_CHECK(journal.first_fault().fault_code == 7u);

    /* 填满 128 槽，后续丢新不覆首错。 */
    journal.reset();
    for (uint32_t index = 0u; index < kFaultJournalCapacity; ++index) {
        FaultRecord rec{};
        rec.stamp_mono_ns = static_cast<uint64_t>(index);
        rec.severity = FaultSeverity::kInfo;
        CORD_TEST_CHECK(journal.push(rec));
    }
    CORD_TEST_CHECK(journal.pending_count() == kFaultJournalCapacity);
    FaultRecord overflow{};
    overflow.stamp_mono_ns = 999u;
    CORD_TEST_CHECK(!journal.push(overflow));
    CORD_TEST_CHECK(journal.dropped_count() == 1u);

    FaultRecord popped{};
    CORD_TEST_CHECK(journal.pop(popped));
    CORD_TEST_CHECK(popped.stamp_mono_ns == 0u);
    CORD_TEST_CHECK(journal.pending_count() == kFaultJournalCapacity - 1u);
    FaultRecord extra{};
    extra.stamp_mono_ns = 4321u;
    CORD_TEST_CHECK(journal.push(extra));
    for (uint32_t index = 1u; index < kFaultJournalCapacity; ++index) {
        CORD_TEST_CHECK(journal.pop(popped));
        CORD_TEST_CHECK(popped.stamp_mono_ns == static_cast<uint64_t>(index));
    }
    CORD_TEST_CHECK(journal.pop(popped));
    CORD_TEST_CHECK(popped.stamp_mono_ns == 4321u);
    CORD_TEST_CHECK(!journal.pop(popped));

    /* 急停黑匣子一次性冻结。 */
    FaultRecord trigger1{};
    trigger1.fault_code = 11u;
    FaultRecord trigger2{};
    trigger2.fault_code = 22u;
    journal.freeze_estop_blackbox(trigger1);
    journal.freeze_estop_blackbox(trigger2);
    CORD_TEST_CHECK(journal.blackbox_frozen());
    CORD_TEST_CHECK(journal.estop_trigger().fault_code == 11u);
}

void test_system_fsm() {
    SystemFsm fsm;
    fsm.reset(false);
    CORD_TEST_CHECK(fsm.state() == CORD_FSM_INIT);
    CORD_TEST_CHECK(fsm.cmd_inhibit());
    CORD_TEST_CHECK(fsm.finish_init(true, false, 100ULL) == TransitionReason::kOk);
    CORD_TEST_CHECK(fsm.state() == CORD_FSM_DISABLED);
    CORD_TEST_CHECK(fsm.sub_state() == FsmSubState::kDisablingPending);

    FsmTickInputs in{};
    in.now_mono_ns = 200ULL;
    CORD_TEST_CHECK(fsm.request_state(CORD_FSM_HOLDING, in, false) == TransitionReason::kStateRejected);
    in.all_buses_disable_confirmed = true;
    fsm.tick(in);
    CORD_TEST_CHECK(fsm.sub_state() == FsmSubState::kDisabledConfirmed);

    /* 五步恢复前检逐项。 */
    FsmTickInputs check = in;
    check.now_mono_ns = 300ULL;
    check.cal_tx_busy = true;
    CORD_TEST_CHECK(fsm.request_state(CORD_FSM_HOLDING, check, false) == TransitionReason::kCalBusy);
    check = in;
    check.fault_clear_in_progress = true;
    CORD_TEST_CHECK(fsm.request_state(CORD_FSM_HOLDING, check, false) == TransitionReason::kFaultNotCleared);
    check = in;
    check.limits_settled_for_recovery = false;
    CORD_TEST_CHECK(fsm.request_state(CORD_FSM_HOLDING, check, false) == TransitionReason::kLimitsNotSettled);
    check = in;
    check.effective_estop = true;
    CORD_TEST_CHECK(fsm.request_state(CORD_FSM_HOLDING, check, false) == TransitionReason::kEstopLatched);

    check = in;
    check.now_mono_ns = 400ULL;
    CORD_TEST_CHECK(fsm.request_state(CORD_FSM_HOLDING, check, false) == TransitionReason::kOk);
    CORD_TEST_CHECK(fsm.state() == CORD_FSM_HOLDING);
    CORD_TEST_CHECK(fsm.sub_state() == FsmSubState::kEnablingPending);
    CORD_TEST_CHECK(fsm.active_epoch() == 1u);
    CORD_TEST_CHECK(fsm.domain_revision() == 2u);
    CORD_TEST_CHECK(fsm.cmd_inhibit());

    FsmTickInputs enable{};
    enable.now_mono_ns = 500ULL;
    enable.all_critical_enabled = true;
    fsm.tick(enable);
    CORD_TEST_CHECK(fsm.sub_state() == FsmSubState::kHoldingReady);
    CORD_TEST_CHECK(!fsm.cmd_inhibit());

    check = in;
    check.now_mono_ns = 600ULL;
    CORD_TEST_CHECK(fsm.request_state(CORD_FSM_RUN, check, false) == TransitionReason::kOk);
    CORD_TEST_CHECK(fsm.state() == CORD_FSM_RUN);

    /* 非法边。 */
    CORD_TEST_CHECK(fsm.request_state(CORD_FSM_INIT, check, false) == TransitionReason::kStateRejected);
    CORD_TEST_CHECK(fsm.request_state(CORD_FSM_RUN, check, false) == TransitionReason::kOk);

    /* RUN -> HOLDING 悬停接管。 */
    check.now_mono_ns = 700ULL;
    CORD_TEST_CHECK(fsm.request_state(CORD_FSM_HOLDING, check, false) == TransitionReason::kOk);
    CORD_TEST_CHECK(fsm.state() == CORD_FSM_HOLDING);
    CORD_TEST_CHECK(fsm.sub_state() == FsmSubState::kHoldingReady);
    check.now_mono_ns = 800ULL;
    CORD_TEST_CHECK(fsm.request_state(CORD_FSM_RUN, check, false) == TransitionReason::kOk);

    /* trigger_error 递增纪元并锁存 FAULT。 */
    const uint32_t epoch_before = fsm.active_epoch();
    const uint32_t revision_before = fsm.domain_revision();
    fsm.trigger_error(900ULL);
    CORD_TEST_CHECK(fsm.state() == CORD_FSM_FAULT);
    CORD_TEST_CHECK(fsm.sub_state() == FsmSubState::kFaultDisabling);
    CORD_TEST_CHECK(fsm.active_epoch() == epoch_before + 1u);
    CORD_TEST_CHECK(fsm.domain_revision() == revision_before + 1u);
    CORD_TEST_CHECK(fsm.cmd_inhibit());
    CORD_TEST_CHECK(!fsm.fault_cleared());

    FsmTickInputs fault_in{};
    fault_in.now_mono_ns = 1000ULL;
    fault_in.all_buses_disable_confirmed = true;
    fsm.tick(fault_in);
    CORD_TEST_CHECK(fsm.sub_state() == FsmSubState::kFaultConfirmed);
    CORD_TEST_CHECK(fsm.request_state(CORD_FSM_DISABLED, fault_in, false) ==
                    TransitionReason::kFaultNotCleared);
    fsm.mark_fault_cleared();
    CORD_TEST_CHECK(fsm.fault_cleared());
    fault_in.now_mono_ns = 1100ULL;
    CORD_TEST_CHECK(fsm.request_state(CORD_FSM_HOLDING, fault_in, false) == TransitionReason::kStateRejected);
    CORD_TEST_CHECK(fsm.request_state(CORD_FSM_HOLDING, fault_in, true) == TransitionReason::kOk);
    CORD_TEST_CHECK(fsm.state() == CORD_FSM_HOLDING);
    CORD_TEST_CHECK(fsm.sub_state() == FsmSubState::kEnablingPending);

    /* FAULT -> DISABLED。 */
    SystemFsm fsm2;
    fsm2.reset(false);
    CORD_TEST_CHECK(fsm2.finish_init(false, false, 10ULL) == TransitionReason::kOk);
    CORD_TEST_CHECK(fsm2.state() == CORD_FSM_FAULT);
    CORD_TEST_CHECK(fsm2.sub_state() == FsmSubState::kFaultDisabling);
    FsmTickInputs fi{};
    fi.now_mono_ns = 20ULL;
    fi.all_buses_disable_confirmed = true;
    fsm2.tick(fi);
    CORD_TEST_CHECK(fsm2.sub_state() == FsmSubState::kFaultConfirmed);
    fsm2.mark_fault_cleared();
    fi.now_mono_ns = 30ULL;
    CORD_TEST_CHECK(fsm2.request_state(CORD_FSM_DISABLED, fi, false) == TransitionReason::kOk);
    CORD_TEST_CHECK(fsm2.state() == CORD_FSM_DISABLED);
    CORD_TEST_CHECK(fsm2.sub_state() == FsmSubState::kDisablingPending);

    /* 标定损坏永久锁死 DISABLED。 */
    SystemFsm locked;
    locked.reset(true);
    CORD_TEST_CHECK(locked.calib_locked());
    CORD_TEST_CHECK(locked.finish_init(true, false, 100ULL) == TransitionReason::kOk);
    FsmTickInputs lock_in{};
    lock_in.now_mono_ns = 200ULL;
    lock_in.all_buses_disable_confirmed = true;
    locked.tick(lock_in);
    CORD_TEST_CHECK(locked.state() == CORD_FSM_DISABLED);
    CORD_TEST_CHECK(locked.sub_state() == FsmSubState::kDisabledConfirmed);
    lock_in.now_mono_ns = 300ULL;
    CORD_TEST_CHECK(locked.request_state(CORD_FSM_HOLDING, lock_in, false) == TransitionReason::kCalibLocked);
    CORD_TEST_CHECK(locked.request_state(CORD_FSM_RUN, lock_in, false) == TransitionReason::kCalibLocked);
    CORD_TEST_CHECK(locked.request_state(CORD_FSM_DISABLED, lock_in, false) == TransitionReason::kOk);
    CORD_TEST_CHECK(locked.state() == CORD_FSM_DISABLED);

    /* ESTOP 无出边。 */
    SystemFsm estop_fsm;
    estop_fsm.reset(false);
    CORD_TEST_CHECK(estop_fsm.finish_init(true, false, 100ULL) == TransitionReason::kOk);
    FsmTickInputs estop_in{};
    estop_in.now_mono_ns = 200ULL;
    estop_in.effective_estop = true;
    estop_fsm.tick(estop_in);
    CORD_TEST_CHECK(estop_fsm.state() == CORD_FSM_ESTOP);
    const uint32_t estop_epoch = estop_fsm.active_epoch();
    CORD_TEST_CHECK(estop_fsm.request_state(CORD_FSM_HOLDING, estop_in, false) ==
                    TransitionReason::kEstopLatched);
    CORD_TEST_CHECK(estop_fsm.request_state(CORD_FSM_DISABLED, estop_in, false) ==
                    TransitionReason::kEstopLatched);
    CORD_TEST_CHECK(estop_fsm.request_state(CORD_FSM_ESTOP, estop_in, false) ==
                    TransitionReason::kEstopLatched);
    estop_in.now_mono_ns = 300ULL;
    estop_fsm.tick(estop_in);
    CORD_TEST_CHECK(estop_fsm.active_epoch() == estop_epoch);

    /* INIT 致命错 -> ESTOP；DISABLED 超时 -> FAULT。 */
    SystemFsm fatal_fsm;
    fatal_fsm.reset(false);
    CORD_TEST_CHECK(fatal_fsm.finish_init(false, true, 100ULL) == TransitionReason::kOk);
    CORD_TEST_CHECK(fatal_fsm.state() == CORD_FSM_ESTOP);

    SystemFsm timeout_fsm;
    timeout_fsm.reset(false);
    CORD_TEST_CHECK(timeout_fsm.finish_init(true, false, 100ULL) == TransitionReason::kOk);
    FsmTickInputs timeout_in{};
    timeout_in.now_mono_ns = 200ULL;
    timeout_in.disable_timeout_expired = true;
    timeout_fsm.tick(timeout_in);
    CORD_TEST_CHECK(timeout_fsm.state() == CORD_FSM_FAULT);

    /* domain_error_fault 与 disable_timeout_expired 同拍：停在 FAULT/kFaultDisabling，不得 0 拍穿透。 */
    SystemFsm domain_fsm;
    domain_fsm.reset(false);
    CORD_TEST_CHECK(domain_fsm.finish_init(true, false, 100ULL) == TransitionReason::kOk);
    FsmTickInputs domain_in{};
    domain_in.now_mono_ns = 200ULL;
    domain_in.domain_error_fault = true;
    domain_in.disable_timeout_expired = true;
    domain_fsm.tick(domain_in);
    CORD_TEST_CHECK(domain_fsm.state() == CORD_FSM_FAULT);
    CORD_TEST_CHECK(domain_fsm.sub_state() == FsmSubState::kFaultDisabling);
    CORD_TEST_CHECK(!domain_fsm.fault_cleared());
    domain_in.now_mono_ns = 300ULL;
    domain_in.domain_error_fault = false;
    domain_in.all_buses_disable_confirmed = true;
    domain_fsm.tick(domain_in);
    CORD_TEST_CHECK(domain_fsm.state() == CORD_FSM_FAULT);
    CORD_TEST_CHECK(domain_fsm.sub_state() == FsmSubState::kFaultConfirmed);

    /* 使能超时 -> FAULT。 */
    SystemFsm enable_fsm;
    enable_fsm.reset(false);
    CORD_TEST_CHECK(enable_fsm.finish_init(true, false, 100ULL) == TransitionReason::kOk);
    FsmTickInputs ein{};
    ein.now_mono_ns = 200ULL;
    ein.all_buses_disable_confirmed = true;
    enable_fsm.tick(ein);
    ein.now_mono_ns = 300ULL;
    CORD_TEST_CHECK(enable_fsm.request_state(CORD_FSM_HOLDING, ein, false) == TransitionReason::kOk);
    ein.now_mono_ns = 400ULL;
    ein.enable_timeout_or_hw_fault = true;
    enable_fsm.tick(ein);
    CORD_TEST_CHECK(enable_fsm.state() == CORD_FSM_FAULT);
}

void test_axis_guard() {
    AxisConfig cfg{};
    cfg.pos_min = -1.0;
    cfg.pos_max = 1.0;
    cfg.vel_limit = 10.0;
    cfg.effort_limit = 10.0;
    cfg.kp_max = 500.0;
    cfg.kd_max = 50.0;
    cfg.slow_drift_thresh = 0.01;
    cfg.v_still = 0.05;
    cfg.sign = 1.0;
    cfg.zero_offset = 0.0;
    cfg.torque_trip_ms = 20u;
    cfg.vel_trip_ms = 10u;
    cfg.pos_trip_ms = 5u;
    cfg.has_pos_limits = true;
    cfg.use_sw_mit = true;

    AxisGuardState st;
    axis_guard_init(st, cfg);
    uint32_t code = CORD_FAULT_NONE;
    CORD_TEST_CHECK(!axis_guard_monitor(st, cfg, 0.0, 0.0, 12.0, CORD_ACT_MODE_CSP, 1000000ULL, code));
    CORD_TEST_CHECK(code == CORD_FAULT_NONE);
    CORD_TEST_CHECK(!axis_guard_monitor(st, cfg, 0.0, 0.0, 12.0, CORD_ACT_MODE_CSP, 1500000ULL, code));
    CORD_TEST_CHECK(axis_guard_monitor(st, cfg, 0.0, 0.0, 12.0, CORD_ACT_MODE_CSP, 21000000ULL, code));
    CORD_TEST_CHECK(st.tripped);
    CORD_TEST_CHECK(code == CORD_FAULT_SAFETY_AXIS_TRIP);
    axis_guard_unlock_on_enable(st);
    CORD_TEST_CHECK(!st.tripped);

    /* 速度超限 10ms。 */
    CORD_TEST_CHECK(!axis_guard_monitor(st, cfg, 0.0, 11.0, 0.0, CORD_ACT_MODE_CSP, 1000000ULL, code));
    CORD_TEST_CHECK(axis_guard_monitor(st, cfg, 0.0, 11.0, 0.0, CORD_ACT_MODE_CSP, 11000000ULL, code));
    CORD_TEST_CHECK(st.tripped);
    axis_guard_unlock_on_enable(st);

    /* 位置深越界 (>5% 区间) 满窗 5ms。 */
    CORD_TEST_CHECK(!axis_guard_monitor(st, cfg, 1.5, 0.0, 0.0, CORD_ACT_MODE_CSP, 1000000ULL, code));
    CORD_TEST_CHECK(axis_guard_monitor(st, cfg, 1.5, 0.0, 0.0, CORD_ACT_MODE_CSP, 6000000ULL, code));
    CORD_TEST_CHECK(st.tripped);
    axis_guard_unlock_on_enable(st);

    /* continuous 自动旁路位置保护。 */
    AxisConfig continuous_cfg = cfg;
    continuous_cfg.joint_type = CORD_JOINT_TYPE_CONTINUOUS;
    AxisGuardState continuous_st;
    axis_guard_init(continuous_st, continuous_cfg);
    CORD_TEST_CHECK(!axis_guard_monitor(continuous_st, continuous_cfg, 5.0, 0.0, 0.0, CORD_ACT_MODE_CSP,
                                        1000000ULL, code));
    CORD_TEST_CHECK(!axis_guard_monitor(continuous_st, continuous_cfg, 5.0, 0.0, 0.0, CORD_ACT_MODE_CSP,
                                        20000000ULL, code));
    CORD_TEST_CHECK(!continuous_st.tripped);

    /* 实发 DISABLE 门控位置保护。 */
    AxisGuardState disable_st;
    axis_guard_init(disable_st, cfg);
    CORD_TEST_CHECK(
        !axis_guard_monitor(disable_st, cfg, 5.0, 0.0, 0.0, CORD_ACT_MODE_DISABLE, 1000000ULL, code));
    CORD_TEST_CHECK(
        !axis_guard_monitor(disable_st, cfg, 5.0, 0.0, 0.0, CORD_ACT_MODE_DISABLE, 20000000ULL, code));
    CORD_TEST_CHECK(!disable_st.tripped);

    /* 慢漂：越界仅轻微深度，靠 200ms 指数基线滞后满窗触发。 */
    AxisGuardState drift_st;
    axis_guard_init(drift_st, cfg);
    bool drift_tripped = false;
    for (uint32_t index = 0u; index < 200u; ++index) {
        const double q = 1.001 + 0.0008 * static_cast<double>(index);
        const uint64_t now = 1000000ULL + static_cast<uint64_t>(index) * 1000000ULL;
        if (axis_guard_monitor(drift_st, cfg, q, 0.0, 0.0, CORD_ACT_MODE_CSP, now, code)) {
            drift_tripped = true;
            break;
        }
    }
    CORD_TEST_CHECK(drift_tripped);

    /* 解锁与 effort_limit 截断。 */
    axis_guard_unlock_on_enable(st);
    CORD_TEST_CHECK(axis_guard_set_effort_limit(st, cfg, 20.0));
    CORD_TEST_CHECK(std::fabs(st.runtime_effort_limit - 10.0) < 1e-12);
    CORD_TEST_CHECK(axis_guard_set_effort_limit(st, cfg, 3.0));
    CORD_TEST_CHECK(std::fabs(st.runtime_effort_limit - 3.0) < 1e-12);
    CORD_TEST_CHECK(!axis_guard_set_effort_limit(st, cfg, -1.0));
    CORD_TEST_CHECK(!axis_guard_set_effort_limit(st, cfg, std::nan("")));

    /* 非有限 / 负增益拒帧。 */
    cord_joint_cmd_t cmd{};
    cmd.mode = CORD_ACT_MODE_MIT;
    cmd.cmd_flags = CORD_JCMD_F_VALID;
    cmd.q_des = 0.5;
    cmd.dq_des = 0.0;
    cmd.tau_ff = 0.0;
    cmd.kp = 10.0;
    cmd.kd = 1.0;
    cmd.torque_limit = 5.0;
    cmd.vel_limit = 10.0;

    cord_joint_cmd_t bad_cmd = cmd;
    bad_cmd.q_des = std::nan("");
    AxisEvalResult eval = axis_guard_process_cmd(st, cfg, bad_cmd, 0.0, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(eval.cmd_rejected);
    bad_cmd = cmd;
    bad_cmd.kp = -2.0;
    eval = axis_guard_process_cmd(st, cfg, bad_cmd, 0.0, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(eval.cmd_rejected);

    /* 非 RUN / force_disable / HOLDING 安全输出。 */
    eval = axis_guard_process_cmd(st, cfg, cmd, 0.25, 0.0, CORD_FSM_RUN, true, false);
    CORD_TEST_CHECK(eval.out_mech_cmd.mode == CORD_ACT_MODE_DISABLE);
    eval = axis_guard_process_cmd(st, cfg, cmd, 0.25, 0.0, CORD_FSM_DISABLED, false, false);
    CORD_TEST_CHECK(eval.out_mech_cmd.mode == CORD_ACT_MODE_DISABLE);
    eval = axis_guard_process_cmd(st, cfg, cmd, 0.25, 0.0, CORD_FSM_HOLDING, false, false);
    CORD_TEST_CHECK(eval.out_mech_cmd.mode == CORD_ACT_MODE_HOLD);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.q_des - 0.25) < 1e-12);

    /* Step 8 软件 MIT clamp 与 sign/zero_offset 逆换算。 */
    AxisConfig signed_cfg = cfg;
    signed_cfg.sign = -1.0;
    signed_cfg.zero_offset = 0.25;
    signed_cfg.effort_limit = 5.0;
    AxisGuardState signed_st;
    axis_guard_init(signed_st, signed_cfg);
    CORD_TEST_CHECK(axis_guard_set_effort_limit(signed_st, signed_cfg, 3.0));
    cmd.q_des = 1.0;
    cmd.dq_des = 1.0;
    cmd.tau_ff = 1.0;
    cmd.kp = 10.0;
    cmd.kd = 2.0;
    eval = axis_guard_process_cmd(signed_st, signed_cfg, cmd, 0.0, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(eval.cmd_clamped);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.tau_ff + 3.0) < 1e-12);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.q_des + 1.25) < 1e-12);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.dq_des + 1.0) < 1e-12);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.torque_limit - 3.0) < 1e-12);

    /* 增益上限截断。 */
    cmd.kp = 1000.0;
    cmd.q_des = 0.5;
    cmd.dq_des = 0.0;
    cmd.tau_ff = 0.0;
    cmd.kd = 1.0;
    eval = axis_guard_process_cmd(signed_st, signed_cfg, cmd, 0.0, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(eval.out_mech_cmd.kp == 0.0);
    CORD_TEST_CHECK(eval.out_mech_cmd.kd == 0.0);
    CORD_TEST_CHECK(eval.cmd_clamped);

    /* VALID == 0：CSP/MIT 保 last_valid_q_des 并清零 dq/tau。 */
    AxisConfig plain_cfg = cfg;
    AxisGuardState plain_st;
    axis_guard_init(plain_st, plain_cfg);
    cord_joint_cmd_t valid_cmd{};
    valid_cmd.mode = CORD_ACT_MODE_CSP;
    valid_cmd.cmd_flags = CORD_JCMD_F_VALID;
    valid_cmd.q_des = 0.4;
    valid_cmd.kp = 0.0;
    valid_cmd.kd = 0.0;
    valid_cmd.tau_ff = 0.0;
    valid_cmd.vel_limit = 10.0;
    valid_cmd.torque_limit = 10.0;
    eval = axis_guard_process_cmd(plain_st, plain_cfg, valid_cmd, 0.0, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(eval.limit_state == LimitState::kInside);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.q_des - 0.4) < 1e-12);

    cord_joint_cmd_t invalid_flag_cmd = valid_cmd;
    invalid_flag_cmd.cmd_flags = 0u;
    invalid_flag_cmd.q_des = 0.9;
    invalid_flag_cmd.dq_des = 2.0;
    invalid_flag_cmd.tau_ff = 3.0;
    eval =
        axis_guard_process_cmd(plain_st, plain_cfg, invalid_flag_cmd, 0.0, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.q_des - 0.4) < 1e-12);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.tau_ff) < 1e-12);

    /* HOLD_CURRENT 0->1 上升沿锁存 hold_q_anchor。 */
    AxisGuardState hold_st;
    axis_guard_init(hold_st, plain_cfg);
    cord_joint_cmd_t hold_cmd = valid_cmd;
    hold_cmd.cmd_flags = CORD_JCMD_F_VALID | CORD_JCMD_F_HOLD_CURRENT;
    hold_cmd.q_des = 0.9;
    hold_cmd.kp = 0.0;
    hold_cmd.kd = 0.0;
    eval = axis_guard_process_cmd(hold_st, plain_cfg, hold_cmd, 0.3, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.q_des - 0.3) < 1e-12);
    hold_st.hold_anchor_valid = true;
    eval = axis_guard_process_cmd(hold_st, plain_cfg, hold_cmd, 0.5, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.q_des - 0.3) < 1e-12);
    hold_cmd.cmd_flags = CORD_JCMD_F_VALID;
    hold_cmd.q_des = 0.8;
    eval = axis_guard_process_cmd(hold_st, plain_cfg, hold_cmd, 0.5, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.q_des - 0.8) < 1e-12);

    /* 三态限位与越界回拉放行/外推拒帧。 */
    AxisGuardState limit_st;
    axis_guard_init(limit_st, plain_cfg);
    cord_joint_cmd_t limit_cmd = valid_cmd;
    limit_cmd.q_des = 2.0;
    limit_cmd.kp = 0.0;
    limit_cmd.kd = 0.0;
    eval = axis_guard_process_cmd(limit_st, plain_cfg, limit_cmd, 0.0, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(eval.limit_state == LimitState::kRejected);
    CORD_TEST_CHECK(eval.cmd_rejected);

    limit_cmd.q_des = 1.1;
    eval = axis_guard_process_cmd(limit_st, plain_cfg, limit_cmd, 1.2, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(eval.limit_state == LimitState::kAlreadyOutside);
    CORD_TEST_CHECK(!eval.cmd_rejected);

    limit_cmd.q_des = 1.3;
    eval = axis_guard_process_cmd(limit_st, plain_cfg, limit_cmd, 1.2, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(eval.limit_state == LimitState::kAlreadyOutside);
    CORD_TEST_CHECK(eval.cmd_rejected);

    limit_cmd.q_des = 0.5;
    eval = axis_guard_process_cmd(limit_st, plain_cfg, limit_cmd, 1.2, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(eval.limit_state == LimitState::kInside);
    CORD_TEST_CHECK(!eval.cmd_rejected);
}

void test_axis_guard_mit_and_hold() {
    AxisConfig cfg{};
    cfg.pos_min = -1.0;
    cfg.pos_max = 1.0;
    cfg.vel_limit = 10.0;
    cfg.effort_limit = 10.0;
    cfg.kp_max = 500.0;
    cfg.kd_max = 50.0;
    cfg.slow_drift_thresh = 0.01;
    cfg.v_still = 0.05;
    cfg.sign = 1.0;
    cfg.zero_offset = 0.0;
    cfg.has_pos_limits = true;
    cfg.use_sw_mit = true;

    cord_joint_cmd_t cmd{};
    cmd.mode = CORD_ACT_MODE_MIT;
    cmd.cmd_flags = CORD_JCMD_F_VALID;
    cmd.q_des = 0.5;
    cmd.dq_des = 0.3;
    cmd.tau_ff = 0.5;
    cmd.kp = 10.0;
    cmd.kd = 2.0;
    cmd.torque_limit = 0.0;
    cmd.vel_limit = 10.0;

    /* MIT + use_sw_mit：tau = 10*(0.5-0.2)+2*(0.3-0.1)+0.5 = 3.9；out.kp/kd 必须清零。 */
    AxisGuardState mit_st;
    axis_guard_init(mit_st, cfg);
    AxisEvalResult eval =
        axis_guard_process_cmd(mit_st, cfg, cmd, 0.2, 0.1, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(!eval.cmd_rejected);
    CORD_TEST_CHECK(eval.out_mech_cmd.kp == 0.0);
    CORD_TEST_CHECK(eval.out_mech_cmd.kd == 0.0);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.tau_ff - 3.9) < 1e-12);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.torque_limit - 10.0) < 1e-12);

    /* cmd.torque_limit 收紧有效上限。 */
    cord_joint_cmd_t tight_cmd = cmd;
    tight_cmd.torque_limit = 2.0;
    AxisGuardState tight_st;
    axis_guard_init(tight_st, cfg);
    eval = axis_guard_process_cmd(tight_st, cfg, tight_cmd, 0.2, 0.1, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(eval.cmd_clamped);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.torque_limit - 2.0) < 1e-12);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.tau_ff - 2.0) < 1e-12);

    /* cmd.torque_limit < 0 或非有限拒帧。 */
    cord_joint_cmd_t bad_tl = cmd;
    bad_tl.torque_limit = -0.5;
    eval = axis_guard_process_cmd(mit_st, cfg, bad_tl, 0.2, 0.1, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(eval.cmd_rejected);
    bad_tl.torque_limit = std::nan("");
    eval = axis_guard_process_cmd(mit_st, cfg, bad_tl, 0.2, 0.1, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(eval.cmd_rejected);

    /* MIT + !use_sw_mit：透传校验/限幅后的 kp/kd 与 tau_ff。 */
    AxisConfig passthrough_cfg = cfg;
    passthrough_cfg.use_sw_mit = false;
    AxisGuardState pass_st;
    axis_guard_init(pass_st, passthrough_cfg);
    cord_joint_cmd_t pass_cmd = cmd;
    pass_cmd.kp = 1000.0;
    pass_cmd.kd = 1.0;
    pass_cmd.tau_ff = 12.0;
    eval = axis_guard_process_cmd(pass_st, passthrough_cfg, pass_cmd, 0.2, 0.1, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(eval.cmd_clamped);
    CORD_TEST_CHECK(eval.out_mech_cmd.kp == 500.0);
    CORD_TEST_CHECK(eval.out_mech_cmd.kd == 1.0);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.tau_ff - 10.0) < 1e-12);

    /* 非 MIT 模式：即使输入 kp=10 也不叠加进 tau_ff，out.kp/kd 清零。 */
    const uint32_t non_mit_modes[3] = {CORD_ACT_MODE_CSP, CORD_ACT_MODE_CSV, CORD_ACT_MODE_CST};
    for (uint32_t index = 0u; index < 3u; ++index) {
        AxisGuardState non_st;
        axis_guard_init(non_st, cfg);
        cord_joint_cmd_t non_cmd = cmd;
        non_cmd.mode = non_mit_modes[index];
        non_cmd.cmd_flags = CORD_JCMD_F_VALID | CORD_JCMD_F_USE_TAU_FF;
        non_cmd.kp = 10.0;
        non_cmd.kd = 2.0;
        non_cmd.tau_ff = 0.6;
        non_cmd.q_des = 0.2;
        non_cmd.dq_des = 0.0;
        eval = axis_guard_process_cmd(non_st, cfg, non_cmd, 0.0, 0.0, CORD_FSM_RUN, false, false);
        CORD_TEST_CHECK(!eval.cmd_rejected);
        CORD_TEST_CHECK(eval.out_mech_cmd.kp == 0.0);
        CORD_TEST_CHECK(eval.out_mech_cmd.kd == 0.0);
        CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.tau_ff - 0.6) < 1e-12);
    }

    /* 前馈准入：CSP 未置 USE_VEL_FF/USE_TAU_FF 时忽略 dq_des/tau_ff。 */
    AxisGuardState ff_st;
    axis_guard_init(ff_st, cfg);
    cord_joint_cmd_t ff_cmd = cmd;
    ff_cmd.mode = CORD_ACT_MODE_CSP;
    ff_cmd.cmd_flags = CORD_JCMD_F_VALID;
    ff_cmd.q_des = 0.1;
    ff_cmd.dq_des = 2.0;
    ff_cmd.tau_ff = 1.5;
    ff_cmd.kp = 0.0;
    ff_cmd.kd = 0.0;
    eval = axis_guard_process_cmd(ff_st, cfg, ff_cmd, 0.0, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.dq_des) < 1e-12);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.tau_ff) < 1e-12);

    /* 速度限幅：dq_des 对称夹持到 cfg.vel_limit。 */
    AxisGuardState vel_st;
    axis_guard_init(vel_st, cfg);
    cord_joint_cmd_t vel_cmd = cmd;
    vel_cmd.mode = CORD_ACT_MODE_CSV;
    vel_cmd.cmd_flags = CORD_JCMD_F_VALID;
    vel_cmd.q_des = 0.2;
    vel_cmd.dq_des = 25.0;
    vel_cmd.tau_ff = 0.0;
    vel_cmd.kp = 0.0;
    vel_cmd.kd = 0.0;
    eval = axis_guard_process_cmd(vel_st, cfg, vel_cmd, 0.0, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(eval.cmd_clamped);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.dq_des - 10.0) < 1e-12);
    vel_cmd.dq_des = -25.0;
    eval = axis_guard_process_cmd(vel_st, cfg, vel_cmd, 0.0, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(eval.cmd_clamped);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.dq_des + 10.0) < 1e-12);

    /* HOLD_CURRENT 锚点取消并运动到新位后，再进 HOLDING/force_hold 不跳回旧锚点。 */
    AxisGuardState hold_st;
    axis_guard_init(hold_st, cfg);
    cord_joint_cmd_t hcmd = cmd;
    hcmd.mode = CORD_ACT_MODE_CSP;
    hcmd.cmd_flags = CORD_JCMD_F_VALID | CORD_JCMD_F_HOLD_CURRENT;
    hcmd.q_des = 0.9;
    hcmd.dq_des = 0.0;
    hcmd.tau_ff = 0.0;
    hcmd.kp = 0.0;
    hcmd.kd = 0.0;
    eval = axis_guard_process_cmd(hold_st, cfg, hcmd, 0.2, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.q_des - 0.2) < 1e-12);
    CORD_TEST_CHECK(hold_st.hold_anchor_valid);

    /* 取消 HOLD_CURRENT 并运动到新位置 0.7，锚点必须立刻清除。 */
    hcmd.cmd_flags = CORD_JCMD_F_VALID;
    hcmd.q_des = 0.7;
    eval = axis_guard_process_cmd(hold_st, cfg, hcmd, 0.6, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.q_des - 0.7) < 1e-12);
    CORD_TEST_CHECK(!hold_st.hold_anchor_valid);
    CORD_TEST_CHECK(!hold_st.prev_hold_flag);

    /* 进入 HOLDING：锁存当前 q_fb=0.8，而非旧 HOLD_CURRENT 锚点。 */
    eval = axis_guard_process_cmd(hold_st, cfg, hcmd, 0.8, 0.0, CORD_FSM_HOLDING, false, false);
    CORD_TEST_CHECK(eval.out_mech_cmd.mode == CORD_ACT_MODE_HOLD);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.q_des - 0.8) < 1e-12);
    CORD_TEST_CHECK(hold_st.state_hold_anchor_valid);

    /* 连续悬停期间 q_fb 变化（重力下溜），输出 q_des 必须保持锁存值。 */
    for (uint32_t index = 0u; index < 5u; ++index) {
        const double sag = 0.78 - 0.01 * static_cast<double>(index);
        eval = axis_guard_process_cmd(hold_st, cfg, hcmd, sag, 0.0, CORD_FSM_HOLDING, false, false);
        CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.q_des - 0.8) < 1e-12);
    }

    /* 离开 HOLDING -> 清除状态悬停锚点。 */
    hcmd.q_des = 0.3;
    eval = axis_guard_process_cmd(hold_st, cfg, hcmd, 0.7, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.q_des - 0.3) < 1e-12);
    CORD_TEST_CHECK(!hold_st.prev_state_hold);
    CORD_TEST_CHECK(!hold_st.state_hold_anchor_valid);

    /* force_hold 且 cmd.q_des 有限：用 cmd.q_des 锁存，持续期间不重采 q_fb。 */
    eval = axis_guard_process_cmd(hold_st, cfg, hcmd, 0.5, 0.0, CORD_FSM_RUN, false, true);
    CORD_TEST_CHECK(eval.out_mech_cmd.mode == CORD_ACT_MODE_HOLD);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.q_des - 0.3) < 1e-12);
    eval = axis_guard_process_cmd(hold_st, cfg, hcmd, 0.45, 0.0, CORD_FSM_RUN, false, true);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.q_des - 0.3) < 1e-12);

    /* 失能路径清除全部锚点。 */
    eval = axis_guard_process_cmd(hold_st, cfg, hcmd, 0.45, 0.0, CORD_FSM_RUN, true, false);
    CORD_TEST_CHECK(eval.out_mech_cmd.mode == CORD_ACT_MODE_DISABLE);
    CORD_TEST_CHECK(!hold_st.prev_state_hold);
    CORD_TEST_CHECK(!hold_st.state_hold_anchor_valid);
    CORD_TEST_CHECK(!hold_st.prev_hold_flag);
    CORD_TEST_CHECK(!hold_st.hold_anchor_valid);

    /* 越界 / NaN 帧被拒后 last_valid_q_des 不被污染，下一拍 VALID=0 仍保持旧值。 */
    AxisGuardState lv_st;
    axis_guard_init(lv_st, cfg);
    cord_joint_cmd_t lv_cmd = cmd;
    lv_cmd.mode = CORD_ACT_MODE_CSP;
    lv_cmd.cmd_flags = CORD_JCMD_F_VALID;
    lv_cmd.q_des = 0.4;
    lv_cmd.dq_des = 0.0;
    lv_cmd.tau_ff = 0.0;
    lv_cmd.kp = 0.0;
    lv_cmd.kd = 0.0;
    eval = axis_guard_process_cmd(lv_st, cfg, lv_cmd, 0.0, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(!eval.cmd_rejected);
    CORD_TEST_CHECK(std::fabs(lv_st.last_valid_q_des - 0.4) < 1e-12);

    lv_cmd.q_des = 2.0;
    eval = axis_guard_process_cmd(lv_st, cfg, lv_cmd, 0.0, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(eval.cmd_rejected);
    CORD_TEST_CHECK(std::fabs(lv_st.last_valid_q_des - 0.4) < 1e-12);

    lv_cmd.q_des = std::nan("");
    eval = axis_guard_process_cmd(lv_st, cfg, lv_cmd, 0.0, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(eval.cmd_rejected);
    CORD_TEST_CHECK(std::fabs(lv_st.last_valid_q_des - 0.4) < 1e-12);

    cord_joint_cmd_t invalid_cmd = lv_cmd;
    invalid_cmd.q_des = 0.9;
    invalid_cmd.cmd_flags = 0u;
    eval = axis_guard_process_cmd(lv_st, cfg, invalid_cmd, 0.0, 0.0, CORD_FSM_RUN, false, false);
    CORD_TEST_CHECK(!eval.cmd_rejected);
    CORD_TEST_CHECK(std::fabs(eval.out_mech_cmd.q_des - 0.4) < 1e-12);
    CORD_TEST_CHECK(std::fabs(lv_st.last_valid_q_des - 0.4) < 1e-12);
}

void test_mech_group_guard() {
    uint32_t same_modes[3] = {CORD_ACT_MODE_CSP, CORD_ACT_MODE_CSP, CORD_ACT_MODE_CSP};
    MechGroupCheck check = mech_group_validate_modes(same_modes, 3u);
    CORD_TEST_CHECK(check.ok);
    uint32_t mixed_modes[3] = {CORD_ACT_MODE_CSP, CORD_ACT_MODE_MIT, CORD_ACT_MODE_CSP};
    check = mech_group_validate_modes(mixed_modes, 3u);
    CORD_TEST_CHECK(!check.ok);
    CORD_TEST_CHECK(check.hold_last);
    check = mech_group_validate_modes(nullptr, 2u);
    CORD_TEST_CHECK(!check.ok);

    MechGroupConfig cfg{};
    cfg.min_sigma = 1e-3;
    cfg.sing_limit_ticks = 3u;
    MechGroupState st;
    mech_group_init(st, false);

    cord_hal_transform_diag_t diag{};
    diag.sigma_min = 0.5;
    diag.cond_number = 2.0;
    diag.status = CORD_HAL_TRANSFORM_OK;
    check = mech_group_handle_transform_diag(st, cfg, diag, false);
    CORD_TEST_CHECK(check.ok);
    CORD_TEST_CHECK(st.sing_streak == 0u);

    diag.sigma_min = 1e-5;
    diag.status = CORD_HAL_TRANSFORM_SINGULARITY;
    check = mech_group_handle_transform_diag(st, cfg, diag, false);
    CORD_TEST_CHECK(!check.ok);
    CORD_TEST_CHECK(check.hold_last);
    CORD_TEST_CHECK(!check.cascade_disable);
    CORD_TEST_CHECK(check.fault_code == CORD_FAULT_XFORM_SINGULARITY);
    check = mech_group_handle_transform_diag(st, cfg, diag, false);
    CORD_TEST_CHECK(!check.cascade_disable);
    check = mech_group_handle_transform_diag(st, cfg, diag, false);
    CORD_TEST_CHECK(check.cascade_disable);
    CORD_TEST_CHECK(st.faulted);
    diag.status = CORD_HAL_TRANSFORM_OK;
    diag.sigma_min = 0.5;
    check = mech_group_handle_transform_diag(st, cfg, diag, false);
    CORD_TEST_CHECK(check.cascade_disable);

    /* 输入故障同拍级联失能。 */
    MechGroupState fault_st;
    mech_group_init(fault_st, false);
    check = mech_group_handle_transform_diag(fault_st, cfg, diag, true);
    CORD_TEST_CHECK(check.cascade_disable);
    CORD_TEST_CHECK(fault_st.faulted);

    /* 硬变换错立即级联。 */
    MechGroupState error_st;
    mech_group_init(error_st, false);
    cord_hal_transform_diag_t error_diag{};
    error_diag.status = CORD_HAL_TRANSFORM_NON_FINITE;
    check = mech_group_handle_transform_diag(error_st, cfg, error_diag, false);
    CORD_TEST_CHECK(check.cascade_disable);

    /* bypass 直通跳过代数奇异。 */
    MechGroupState bypass_st;
    mech_group_init(bypass_st, true);
    diag.status = CORD_HAL_TRANSFORM_SINGULARITY;
    check = mech_group_handle_transform_diag(bypass_st, cfg, diag, false);
    CORD_TEST_CHECK(check.ok);
    CORD_TEST_CHECK(!check.cascade_disable);

    /* 形态切换状态门禁。 */
    MechGroupState mode_st;
    mech_group_init(mode_st, false);
    CORD_TEST_CHECK(!mech_group_set_mode(mode_st, true, CORD_FSM_RUN));
    CORD_TEST_CHECK(mech_group_set_mode(mode_st, true, CORD_FSM_DISABLED));
    CORD_TEST_CHECK(mode_st.bypass_mode);
    CORD_TEST_CHECK(mech_group_set_mode(mode_st, false, CORD_FSM_HOLDING));
    mode_st.faulted = true;
    CORD_TEST_CHECK(!mech_group_set_mode(mode_st, true, CORD_FSM_DISABLED));
}

void test_watchdog_hub() {
    WatchdogState st;
    watchdog_init(st, 0ULL);

    for (uint32_t step = 1u; step <= 9u; ++step) {
        watchdog_mark_step(st, step);
    }
    CORD_TEST_CHECK(watchdog_verify_steps(st));
    watchdog_mark_step(st, 1u);
    CORD_TEST_CHECK(!watchdog_verify_steps(st));
    watchdog_mark_step(st, 1u);
    watchdog_mark_step(st, 3u);
    CORD_TEST_CHECK(!watchdog_verify_steps(st));

    WatchdogConfig cfg{};
    cfg.cycle_us = 1000u;
    cfg.wkc_fault_cycles = 3u;
    cfg.bus_hb_stall_ticks = 3u;
    cfg.deadline_fault_streak = 3u;
    cfg.imu_first_frame_timeout_ms = 5000u;
    cfg.imu_stale_timeout_ms = 50u;
    cfg.single_slave_offline_estop = true;

    /* WKC 连续失配 3 拍。 */
    WatchdogState wkc_st;
    watchdog_init(wkc_st, 0ULL);
    cord_hal_bus_rx_meta_t bus{};
    bus.wkc_actual = 5u;
    bus.wkc_expected = 6u;
    bus.bus_heartbeat = 1u;
    bool bus_rt = true;
    WatchdogResult result =
        watchdog_eval(wkc_st, cfg, 1000000ULL, 100000ULL, &bus, &bus_rt, 1u, 0u, false, false);
    CORD_TEST_CHECK(!result.wkc_invalid);
    bus.bus_heartbeat = 2u;
    result = watchdog_eval(wkc_st, cfg, 2000000ULL, 100000ULL, &bus, &bus_rt, 1u, 0u, false, false);
    CORD_TEST_CHECK(!result.wkc_invalid);
    bus.bus_heartbeat = 3u;
    result = watchdog_eval(wkc_st, cfg, 3000000ULL, 100000ULL, &bus, &bus_rt, 1u, 0u, false, false);
    CORD_TEST_CHECK(result.wkc_invalid);
    CORD_TEST_CHECK(result.max_severity == FaultSeverity::kFatal);
    CORD_TEST_CHECK(result.fault_code == CORD_FAULT_BUS_WKC_MISMATCH);

    /* Deadline 75% 预警与连续超周期。 */
    WatchdogState deadline_st;
    watchdog_init(deadline_st, 0ULL);
    result = watchdog_eval(deadline_st, cfg, 1000000ULL, 800000ULL, nullptr, nullptr, 0u, 0u, false, false);
    CORD_TEST_CHECK(result.deadline_warn);
    CORD_TEST_CHECK(result.max_severity == FaultSeverity::kWarning);
    CORD_TEST_CHECK(result.fault_code == CORD_FAULT_SAFETY_DEADLINE_WARN);
    for (uint32_t i = 0u; i < 3u; ++i) {
        result =
            watchdog_eval(deadline_st, cfg, 2000000ULL, 1100000ULL, nullptr, nullptr, 0u, 0u, false, false);
    }
    CORD_TEST_CHECK(result.max_severity == FaultSeverity::kError);

    /* IMU 首帧与断链超时。 */
    WatchdogState imu_st;
    watchdog_init(imu_st, 0ULL);
    result = watchdog_eval(imu_st, cfg, 5000000000ULL, 100000ULL, nullptr, nullptr, 0u, 0u, true, false);
    CORD_TEST_CHECK(result.max_severity == FaultSeverity::kFatal);
    CORD_TEST_CHECK(result.fault_code == CORD_FAULT_DRV_OFFLINE_FATAL);

    watchdog_init(imu_st, 0ULL);
    result = watchdog_eval(imu_st, cfg, 1000000ULL, 100000ULL, nullptr, nullptr, 0u, 0u, true, true);
    CORD_TEST_CHECK(result.max_severity == FaultSeverity::kInfo);
    result = watchdog_eval(imu_st, cfg, 52000000ULL, 100000ULL, nullptr, nullptr, 0u, 0u, true, false);
    CORD_TEST_CHECK(result.max_severity == FaultSeverity::kFatal);
    CORD_TEST_CHECK(result.fault_code == CORD_FAULT_DRV_OFFLINE_FATAL);

    /* 慢总线停摆分级：rt 致命 / peripheral 告警。 */
    WatchdogState rt_st;
    watchdog_init(rt_st, 0ULL);
    cord_hal_bus_rx_meta_t rt_bus{};
    rt_bus.wkc_actual = 1u;
    rt_bus.wkc_expected = 1u;
    rt_bus.bus_heartbeat = 10u;
    bool is_rt = true;
    for (uint32_t i = 0u; i < 5u; ++i) {
        result = watchdog_eval(rt_st, cfg, 1000000ULL * static_cast<uint64_t>(i + 1u), 100000ULL, &rt_bus,
                               &is_rt, 1u, 0u, false, false);
    }
    CORD_TEST_CHECK(result.max_severity == FaultSeverity::kFatal);
    CORD_TEST_CHECK(result.fault_code == CORD_FAULT_BUS_HEARTBEAT_LOST);

    WatchdogState periph_st;
    watchdog_init(periph_st, 0ULL);
    bool is_rt_periph = false;
    for (uint32_t i = 0u; i < 5u; ++i) {
        result = watchdog_eval(periph_st, cfg, 1000000ULL * static_cast<uint64_t>(i + 1u), 100000ULL, &rt_bus,
                               &is_rt_periph, 1u, 0u, false, false);
    }
    CORD_TEST_CHECK(result.max_severity == FaultSeverity::kWarning);
    CORD_TEST_CHECK(result.fault_code == CORD_FAULT_BUS_PERIPH_STALE);

    /* 离线分级。 */
    WatchdogState offline_st;
    watchdog_init(offline_st, 0ULL);
    result = watchdog_eval(offline_st, cfg, 1000000ULL, 100000ULL, nullptr, nullptr, 0u, 1u, false, false);
    CORD_TEST_CHECK(result.max_severity == FaultSeverity::kFatal);
    CORD_TEST_CHECK(result.fault_code == CORD_FAULT_DRV_OFFLINE_FATAL);

    WatchdogConfig fault_only_cfg = cfg;
    fault_only_cfg.single_slave_offline_estop = false;
    result = watchdog_eval(offline_st, fault_only_cfg, 2000000ULL, 100000ULL, nullptr, nullptr, 0u, 1u, false,
                           false);
    CORD_TEST_CHECK(result.max_severity == FaultSeverity::kError);
    CORD_TEST_CHECK(result.fault_code == CORD_FAULT_DRV_OFFLINE);
    result = watchdog_eval(offline_st, fault_only_cfg, 3000000ULL, 100000ULL, nullptr, nullptr, 0u, 2u, false,
                           false);
    CORD_TEST_CHECK(result.max_severity == FaultSeverity::kFatal);
}

void test_calibration_tx() {
    CalibrationTx tx;
    tx.reset();
    CORD_TEST_CHECK(!tx.busy());
    CORD_TEST_CHECK(tx.phase() == CalTxPhase::kIdle);

    CalPrepareRequest req{};
    req.target_axis = 3u;
    req.fsm_state = CORD_FSM_DISABLED;
    req.fsm_sub = FsmSubState::kDisabledConfirmed;
    req.has_rx = true;
    req.rx_age_ns = 10000000ULL;
    req.abs_vel = 0.01;
    req.v_still = 0.05;
    req.axis_error_code = 0u;

    /* 标定损坏锁死态：任何标零请求必须返回 PERM，绝不覆写盘面。 */
    CalPrepareRequest locked_req = req;
    locked_req.calib_corrupt_locked = true;
    CORD_TEST_CHECK(tx.prepare(locked_req, 0.123) == CORD_ERR_PERM);
    CORD_TEST_CHECK(!tx.busy());

    /* 并联单电机孤立标零强制拒绝。 */
    req.is_parallel_member = true;
    req.whole_transform_zero = false;
    CORD_TEST_CHECK(tx.prepare(req, 0.123) == CORD_ERR_PERM);
    req.whole_transform_zero = true;
    CORD_TEST_CHECK(tx.prepare(req, 0.123) == CORD_OK);
    CORD_TEST_CHECK(tx.busy());
    CORD_TEST_CHECK(tx.phase() == CalTxPhase::kPrepared);
    CORD_TEST_CHECK(tx.target_axis() == 3u);
    CORD_TEST_CHECK(tx.prepare(req, 0.456) == CORD_ERR_BUSY);
    CORD_TEST_CHECK(tx.prepare(locked_req, 0.789) == CORD_ERR_PERM);
    double committed = 0.0;
    CORD_TEST_CHECK(tx.commit(committed) == CORD_OK);
    CORD_TEST_CHECK(std::fabs(committed - 0.123) < 1e-12);
    CORD_TEST_CHECK(!tx.busy());
    CORD_TEST_CHECK(tx.commit(committed) != CORD_OK);

    /* 前置条件失败分支。 */
    CalPrepareRequest bad = req;
    bad.is_parallel_member = false;
    bad.fsm_sub = FsmSubState::kDisablingPending;
    CORD_TEST_CHECK(tx.prepare(bad, 0.1) != CORD_OK);
    bad = req;
    bad.is_parallel_member = false;
    bad.has_rx = false;
    CORD_TEST_CHECK(tx.prepare(bad, 0.1) != CORD_OK);
    bad = req;
    bad.is_parallel_member = false;
    bad.rx_age_ns = 60000000ULL;
    CORD_TEST_CHECK(tx.prepare(bad, 0.1) != CORD_OK);
    bad = req;
    bad.is_parallel_member = false;
    bad.abs_vel = 0.06;
    CORD_TEST_CHECK(tx.prepare(bad, 0.1) != CORD_OK);
    bad = req;
    bad.is_parallel_member = false;
    bad.axis_error_code = 5u;
    CORD_TEST_CHECK(tx.prepare(bad, 0.1) != CORD_OK);
    bad = req;
    bad.is_parallel_member = false;
    bad.fsm_state = CORD_FSM_RUN;
    CORD_TEST_CHECK(tx.prepare(bad, 0.1) != CORD_OK);

    bad = req;
    bad.is_parallel_member = false;
    CORD_TEST_CHECK(tx.prepare(bad, 0.2) == CORD_OK);
    tx.abort();
    CORD_TEST_CHECK(!tx.busy());
    CORD_TEST_CHECK(tx.phase() == CalTxPhase::kIdle);
}

}  // namespace

int main() {
    test_interlock();
    test_fault_journal();
    test_system_fsm();
    test_axis_guard();
    test_axis_guard_mit_and_hold();
    test_mech_group_guard();
    test_watchdog_hub();
    test_calibration_tx();
    if (failures != 0) {
        std::fprintf(stderr, "test_safety_core: %d failure(s)\n", failures);
        return 1;
    }
    std::printf("test_safety_core: ALL PASS\n");
    return 0;
}
