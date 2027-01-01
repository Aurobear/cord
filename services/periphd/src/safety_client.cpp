/**
 * @file safety_client.cpp
 * @brief cord-periphd 安全页只 open 客户端实现（严禁 create、严禁挂入 global_critical_mask）。
 */

#include "safety_client.hpp"

#include <cord/shm_layout.h>

#include <unistd.h>
#include <utility>

namespace cord::periphd {

namespace {

constexpr uint64_t kOpenRetryBackoffNs = 50ull * 1000ull * 1000ull; /* 50 ms */

}  // namespace

SafetyClient::SafetyClient(std::string page_name, uint32_t domain_slot, uint32_t heartbeat_timeout_ms,
                           bool enable_estop_report) noexcept
    : page_name_(std::move(page_name)),
      domain_slot_(domain_slot),
      heartbeat_timeout_ms_(heartbeat_timeout_ms),
      enable_estop_report_(enable_estop_report) {
    session_id_ = static_cast<uint32_t>(::getpid());
    if (session_id_ == 0u) {
        session_id_ = 1u;
    }
}

SafetyClient::~SafetyClient() noexcept {
    close();
}

void SafetyClient::close() noexcept {
    if (is_open_) {
        cord_safety_close(&handle_);
        is_open_ = false;
    }
    stats_.connected = false;
    stats_.estop_only_verified = false;
}

int32_t SafetyClient::try_open_and_verify() noexcept {
    if (domain_slot_ >= CORD_SAFETY_MAX_DOMAINS) {
        stats_.last_err = CORD_ERR_RANGE;
        return CORD_ERR_RANGE;
    }

    cord_safety_opts_t opts CORD_SAFETY_OPTS_INIT;
    opts.flags = CORD_SAFETY_F_WRITER_DOMAIN;
    opts.domain_id = domain_slot_;

    /* 红线：cord-periphd 只能调用 cord_safety_open，绝不调用 cord_safety_create */
    const int32_t rc = cord_safety_open(&handle_, page_name_.c_str(), &opts);
    if (rc != CORD_OK) {
        stats_.open_retry_count += 1u;
        stats_.last_err = rc;
        stats_.connected = false;
        return rc;
    }

    cord_safety_info_t info CORD_SAFETY_INFO_INIT;
    const int32_t irc = cord_safety_get_info(&handle_, &info);
    if (irc != CORD_OK || domain_slot_ >= info.max_domains) {
        cord_safety_close(&handle_);
        stats_.last_err = (irc != CORD_OK) ? irc : CORD_ERR_RANGE;
        return stats_.last_err;
    }

    const uint32_t slot_bit = 1u << domain_slot_;
    /* 红线：cord-periphd 严禁挂入 global_critical_mask，防止慢外设卡顿连坐 1kHz 运控域 */
    if ((info.global_critical_mask & slot_bit) != 0u) {
        cord_safety_close(&handle_);
        stats_.misconfigured_critical = true;
        stats_.connected = false;
        stats_.last_err = CORD_ERR_INCOMPAT_FLAGS;
        return CORD_ERR_INCOMPAT_FLAGS;
    }

    is_open_ = true;
    stats_.connected = true;
    stats_.misconfigured_critical = false;
    stats_.estop_only_verified = ((info.estop_only_mask & slot_bit) != 0u);
    stats_.last_err = CORD_OK;
    return CORD_OK;
}

int32_t SafetyClient::publish(bool estop_asserted, bool fault_active, uint32_t fault_bits,
                              uint64_t now_mono_ns) noexcept {
    if (!is_open_) {
        if (next_open_retry_ns_ != 0u && now_mono_ns < next_open_retry_ns_) {
            return stats_.last_err;
        }
        const int32_t orc = try_open_and_verify();
        if (orc != CORD_OK) {
            next_open_retry_ns_ = now_mono_ns + kOpenRetryBackoffNs;
            return orc;
        }
        next_open_retry_ns_ = 0u;
    }

    const auto build_payload = [&]() {
        cord_domain_safety_t dom CORD_DOMAIN_SAFETY_INIT;
        dom.domain_session_id = session_id_;
        dom.active_epoch = 1u;
        dom.domain_fsm_state = (enable_estop_report_ && estop_asserted) ? CORD_FSM_ESTOP : CORD_FSM_RUN;
        uint32_t dflags = CORD_DOM_F_ONLINE;
        if (fault_active) {
            dflags |= CORD_DOM_F_FAULT_ACTIVE;
        }
        if (enable_estop_report_ && estop_asserted && stats_.estop_only_verified) {
            dflags |= CORD_DOM_F_ESTOP_ASSERTED;
        }
        dom.domain_flags = dflags;
        dom.fault_scope = CORD_FAULT_SCOPE_LOCAL;
        dom.fault_summary_bits = fault_bits;
        heartbeat_ += 1u;
        revision_ += 1u;
        dom.heartbeat = heartbeat_;
        dom.heartbeat_timeout_ms = heartbeat_timeout_ms_;
        dom.last_update_mono_ns = now_mono_ns;
        dom.domain_revision = revision_;
        return dom;
    };

    cord_domain_safety_t dom = build_payload();
    int32_t wrc = cord_safety_write_domain(&handle_, domain_slot_, &dom);
    if (wrc == CORD_ERR_SESSION_CHANGED) {
        /* 主 cord-hald 重启替换安全页 inode：立即关闭旧句柄并重开新 inode，杜绝孤儿空写 */
        close();
        stats_.rebind_count += 1u;
        const int32_t orc = try_open_and_verify();
        if (orc != CORD_OK) {
            next_open_retry_ns_ = now_mono_ns + kOpenRetryBackoffNs;
            return orc;
        }
        dom = build_payload();
        wrc = cord_safety_write_domain(&handle_, domain_slot_, &dom);
    }

    stats_.last_err = wrc;
    if (wrc == CORD_OK) {
        stats_.write_ok_count += 1u;
    }
    return wrc;
}

}  // namespace cord::periphd
