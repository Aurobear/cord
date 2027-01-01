/**
 * @file watchdog_hub.cpp
 * @brief 三维健康监控：Alive（WKC/IMU/离线/总线停摆）、Deadline 与 Logical 步序校验。
 */

#include "cord/core/safety.hpp"

namespace cord::core {

namespace {

void raise_fault(WatchdogResult& result, FaultSeverity severity, uint32_t fault_code) noexcept {
    if (static_cast<uint32_t>(severity) > static_cast<uint32_t>(result.max_severity)) {
        result.max_severity = severity;
        result.fault_code = fault_code;
    } else if (severity == result.max_severity && result.fault_code == CORD_FAULT_NONE) {
        result.fault_code = fault_code;
    }
}

}  // namespace

void watchdog_init(WatchdogState& st, uint64_t start_mono_ns) noexcept {
    st = WatchdogState{};
    st.start_mono_ns = start_mono_ns;
}

void watchdog_mark_step(WatchdogState& st, uint32_t step_1_to_9) noexcept {
    if (step_1_to_9 < 1u || step_1_to_9 > 9u) {
        return;
    }
    const uint32_t bit = 1u << (step_1_to_9 - 1u);
    if (step_1_to_9 == 1u) {
        st.step_checkpoint_mask = bit;
        return;
    }
    const uint32_t required = bit - 1u;
    if (st.step_checkpoint_mask == required) {
        st.step_checkpoint_mask |= bit;
    }
}

bool watchdog_verify_steps(WatchdogState& st) noexcept {
    return st.step_checkpoint_mask == 0x1FFu;
}

WatchdogResult watchdog_eval(WatchdogState& st, const WatchdogConfig& cfg, uint64_t now_mono_ns,
                             uint64_t tick_elapsed_ns, const cord_hal_bus_rx_meta_t* buses,
                             const bool* bus_is_rt, uint32_t bus_count, uint32_t offline_critical_slaves,
                             bool imu_required, bool imu_fresh) noexcept {
    WatchdogResult result{};
    uint32_t effective_bus_count = bus_count;
    if (effective_bus_count > kMaxBuses) {
        effective_bus_count = kMaxBuses;
    }

    /* ① Alive：WKC 连续失配。 */
    bool wkc_mismatch = false;
    if (buses != nullptr) {
        for (uint32_t index = 0u; index < effective_bus_count; ++index) {
            if (buses[index].wkc_actual != buses[index].wkc_expected) {
                wkc_mismatch = true;
                break;
            }
        }
    }
    if (wkc_mismatch) {
        if (st.wkc_miss_streak < 0xFFFFFFFFu) {
            ++st.wkc_miss_streak;
        }
        const uint32_t threshold = (cfg.wkc_fault_cycles == 0u) ? 1u : cfg.wkc_fault_cycles;
        if (st.wkc_miss_streak >= threshold) {
            result.wkc_invalid = true;
            raise_fault(result, FaultSeverity::kFatal, CORD_FAULT_BUS_WKC_MISMATCH);
        }
    } else {
        st.wkc_miss_streak = 0u;
    }

    /* ② Deadline：75% 预警与连续超周期保护停机。 */
    const uint64_t cycle_ns = static_cast<uint64_t>(cfg.cycle_us) * 1000ULL;
    if (cycle_ns > 0u) {
        const uint64_t warn_pct = (cfg.deadline_warn_pct > 100u) ? 100u : cfg.deadline_warn_pct;
        const uint64_t warn_ns = (cycle_ns * warn_pct) / 100ULL;
        if (tick_elapsed_ns > warn_ns) {
            result.deadline_warn = true;
            raise_fault(result, FaultSeverity::kWarning, CORD_FAULT_SAFETY_DEADLINE_WARN);
        }
        if (tick_elapsed_ns > cycle_ns) {
            if (st.deadline_over_streak < 0xFFFFFFFFu) {
                ++st.deadline_over_streak;
            }
            const uint32_t threshold = (cfg.deadline_fault_streak == 0u) ? 1u : cfg.deadline_fault_streak;
            if (st.deadline_over_streak >= threshold) {
                result.deadline_warn = true;
                raise_fault(result, FaultSeverity::kError, CORD_FAULT_SAFETY_DEADLINE_WARN);
            }
        } else {
            st.deadline_over_streak = 0u;
        }
    }

    /* ① Alive：IMU 首帧与断链超时。 */
    if (imu_required) {
        if (imu_fresh) {
            st.imu_ever_seen = true;
            st.last_imu_ns = now_mono_ns;
        } else if (!st.imu_ever_seen) {
            const uint64_t timeout_ns = static_cast<uint64_t>(cfg.imu_first_frame_timeout_ms) * 1000000ULL;
            if (now_mono_ns >= st.start_mono_ns && (now_mono_ns - st.start_mono_ns) >= timeout_ns) {
                raise_fault(result, FaultSeverity::kFatal, CORD_FAULT_DRV_OFFLINE_FATAL);
            }
        } else {
            const uint64_t stale_ns = static_cast<uint64_t>(cfg.imu_stale_timeout_ms) * 1000000ULL;
            if (now_mono_ns >= st.last_imu_ns && (now_mono_ns - st.last_imu_ns) >= stale_ns) {
                raise_fault(result, FaultSeverity::kFatal, CORD_FAULT_DRV_OFFLINE_FATAL);
            }
        }
    }

    /* ① Alive：异步总线心跳停摆分级（rt 致命 / peripheral 告警）。 */
    if (buses != nullptr) {
        const uint32_t stall_threshold = (cfg.bus_hb_stall_ticks == 0u) ? 1u : cfg.bus_hb_stall_ticks;
        for (uint32_t index = 0u; index < effective_bus_count; ++index) {
            const uint32_t heartbeat = buses[index].bus_heartbeat;
            if (heartbeat == st.last_bus_hb[index]) {
                if (st.bus_stall_streak[index] < 0xFFFFFFFFu) {
                    ++st.bus_stall_streak[index];
                }
            } else {
                st.last_bus_hb[index] = heartbeat;
                st.bus_stall_streak[index] = 0u;
            }
            if (st.bus_stall_streak[index] >= stall_threshold) {
                const bool is_rt = (bus_is_rt == nullptr) ? true : bus_is_rt[index];
                if (is_rt) {
                    raise_fault(result, FaultSeverity::kFatal, CORD_FAULT_BUS_HEARTBEAT_LOST);
                } else {
                    raise_fault(result, FaultSeverity::kWarning, CORD_FAULT_BUS_PERIPH_STALE);
                }
            }
        }
    }

    /* ① Alive：关键从站离线分级（>=2 强制致命）。 */
    if (offline_critical_slaves >= 2u) {
        raise_fault(result, FaultSeverity::kFatal, CORD_FAULT_DRV_OFFLINE_FATAL);
    } else if (offline_critical_slaves == 1u) {
        if (cfg.single_slave_offline_estop) {
            raise_fault(result, FaultSeverity::kFatal, CORD_FAULT_DRV_OFFLINE_FATAL);
        } else {
            raise_fault(result, FaultSeverity::kError, CORD_FAULT_DRV_OFFLINE);
        }
    }

    return result;
}

}  // namespace cord::core
