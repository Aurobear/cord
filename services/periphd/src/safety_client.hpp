/**
 * @file safety_client.hpp
 * @brief cord-periphd 安全页只 open 客户端（estop_only_mask 校验 + SESSION_CHANGED 自动重连）。
 *
 * 唯一职责：遵守 docs/03-modules/periphd.md 红线——绝不调用 cord_safety_create()，
 * 绝不写入属于 global_critical_mask 的槽位，遇 CORD_ERR_SESSION_CHANGED 立即关旧重开。
 */

#pragma once

#include <cord/safety.h>

#include <cstdint>
#include <string>

namespace cord::periphd {

struct SafetyClientStats {
    bool connected = false;
    bool estop_only_verified = false;
    bool misconfigured_critical = false;
    uint32_t rebind_count = 0u;
    uint32_t write_ok_count = 0u;
    uint32_t open_retry_count = 0u;
    int32_t last_err = CORD_OK;
};

class SafetyClient final {
public:
    SafetyClient(std::string page_name, uint32_t domain_slot, uint32_t heartbeat_timeout_ms,
                 bool enable_estop_report) noexcept;
    ~SafetyClient() noexcept;

    SafetyClient(const SafetyClient&) = delete;
    SafetyClient& operator=(const SafetyClient&) = delete;

    /* 发布本域安全状态；未打开时按退避尝试 open，遇 SESSION_CHANGED 立即关旧并重开新 inode。 */
    int32_t publish(bool estop_asserted, bool fault_active, uint32_t fault_bits,
                    uint64_t now_mono_ns) noexcept;

    void close() noexcept;

    [[nodiscard]] SafetyClientStats stats() const noexcept { return stats_; }

private:
    int32_t try_open_and_verify() noexcept;

    std::string page_name_;
    uint32_t domain_slot_ = 11u;
    uint32_t heartbeat_timeout_ms_ = 1000u;
    bool enable_estop_report_ = true;

    cord_safety_t handle_{};
    bool is_open_ = false;
    uint32_t session_id_ = 1u;
    uint32_t heartbeat_ = 0u;
    uint32_t revision_ = 0u;
    uint64_t next_open_retry_ns_ = 0u;
    SafetyClientStats stats_{};
};

}  // namespace cord::periphd
