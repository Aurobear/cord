/**
 * @file safety_interlock.cpp
 * @brief 两级多域联锁纯函数实现（心跳判活、3 拍 busy 防抖、急停与可恢复故障联锁）。
 */

#include "cord/core/safety.hpp"

namespace cord::core {

namespace {

constexpr uint32_t kDomainCount = CORD_SAFETY_MAX_DOMAINS;

uint32_t busy_debounce_threshold(const InterlockConfig& cfg) noexcept {
    return (cfg.busy_debounce_ticks == 0u) ? 1u : cfg.busy_debounce_ticks;
}

}  // namespace

InterlockResult eval_safety_interlock(const InterlockConfig& cfg, const cord_safety_snapshot_t& snap,
                                      uint64_t now_mono_ns, uint32_t self_fsm_state, bool hw_estop_asserted,
                                      InterlockObserver& obs) noexcept {
    InterlockResult result{};
    const uint32_t debounce_threshold = busy_debounce_threshold(cfg);

    for (uint32_t domain = 0u; domain < kDomainCount; ++domain) {
        const cord_domain_safety_t& slot = snap.domains[domain];
        const uint32_t domain_bit = 1u << domain;
        const bool online = (slot.domain_flags & CORD_DOM_F_ONLINE) != 0u;

        /* 心跳判活：首次见 ONLINE 只记录基准，变化沿刷新，超时才置错。 */
        if (online) {
            if (obs.seen[domain] == 0u) {
                obs.seen[domain] = 1u;
                obs.last_hb[domain] = slot.heartbeat;
                obs.last_change_ns[domain] = now_mono_ns;
            } else if (slot.heartbeat != obs.last_hb[domain]) {
                obs.last_hb[domain] = slot.heartbeat;
                obs.last_change_ns[domain] = now_mono_ns;
            } else if (slot.heartbeat_timeout_ms > 0u && now_mono_ns > obs.last_change_ns[domain]) {
                const uint64_t timeout_ns = static_cast<uint64_t>(slot.heartbeat_timeout_ms) * 1000000ULL;
                if ((now_mono_ns - obs.last_change_ns[domain]) > timeout_ns) {
                    result.heartbeat_timeout_mask |= domain_bit;
                }
            }
        } else {
            obs.seen[domain] = 0u;
        }

        /* slot_busy 连续拍防抖。 */
        if ((snap.slot_busy_mask & domain_bit) != 0u) {
            if (obs.busy_streak[domain] < 255u) {
                obs.busy_streak[domain] = static_cast<uint8_t>(obs.busy_streak[domain] + 1u);
            }
            if (static_cast<uint32_t>(obs.busy_streak[domain]) >= debounce_threshold) {
                result.slot_busy_fault_mask |= domain_bit;
                if (!online) {
                    obs.busy_streak[domain] = 0u;
                }
            }
        } else {
            obs.busy_streak[domain] = 0u;
        }
    }

    bool effective_estop = false;
    uint32_t estop_source_mask = snap.global.estop_source_mask;

    if (snap.global.global_estop_latch != 0u) {
        effective_estop = true;
    }
    if (hw_estop_asserted) {
        effective_estop = true;
    }
    const bool proxy_stale = (snap.global.proxy_flags & CORD_SAFETY_F_PROXY_STALE) != 0u;
    if (proxy_stale) {
        effective_estop = true;
    }

    for (uint32_t domain = 0u; domain < kDomainCount; ++domain) {
        const uint32_t domain_bit = 1u << domain;
        const uint32_t flags = snap.domains[domain].domain_flags;
        const bool estop_asserted = (flags & CORD_DOM_F_ESTOP_ASSERTED) != 0u;

        if ((cfg.global_critical_mask & domain_bit) != 0u) {
            const bool online = (flags & CORD_DOM_F_ONLINE) != 0u;
            const bool timed_or_busy =
                ((result.heartbeat_timeout_mask | result.slot_busy_fault_mask) & domain_bit) != 0u;
            if (estop_asserted || (online && timed_or_busy)) {
                effective_estop = true;
                estop_source_mask |= domain_bit;
            }
        }
        if ((cfg.estop_only_mask & domain_bit) != 0u && estop_asserted) {
            effective_estop = true;
            estop_source_mask |= domain_bit;
        }
    }

    /* 可恢复故障联锁：仅在自身 HOLDING/RUN 时评估，其它态只置 CMD_INHIBIT。 */
    const uint32_t fault_watch_mask = cfg.global_critical_mask | cfg.cascade_from_mask;
    bool fault_active_seen = false;
    for (uint32_t domain = 0u; domain < kDomainCount; ++domain) {
        const uint32_t domain_bit = 1u << domain;
        if ((fault_watch_mask & domain_bit) == 0u) {
            continue;
        }
        if ((snap.domains[domain].domain_flags & CORD_DOM_F_FAULT_ACTIVE) != 0u) {
            fault_active_seen = true;
            break;
        }
    }

    const bool active_fsm = (self_fsm_state == CORD_FSM_HOLDING) || (self_fsm_state == CORD_FSM_RUN);
    if (fault_active_seen && active_fsm) {
        result.cascade_fault = true;
    }

    result.effective_estop = effective_estop;
    result.proxy_stale = proxy_stale;
    result.estop_source_mask = estop_source_mask;
    result.cmd_inhibit = effective_estop || fault_active_seen || result.cascade_fault;
    obs.last_eval_ns = now_mono_ns;
    return result;
}

}  // namespace cord::core
