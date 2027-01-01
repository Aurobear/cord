/**
 * @file periphd_service.hpp
 * @brief cord-periphd 独占控制面服务环（cord/sys/periph/rpc）主机封装。
 *
 * 唯一职责：独占创建并受理 cord/sys/periph/rpc 上的 power_rail 与 diag 低频请求，
 * 绝不争抢 cord/sys/control/rpc，且不直接触碰半双工串口（所有写指令转发给单一 io_thread）。
 */

#pragma once

#include <cord/service.h>

#include <atomic>
#include <cstdint>
#include <functional>
#include <pthread.h>
#include <string>
#include <vector>

namespace cord::periphd {

struct PeriphdDiagSnapshot {
    uint32_t bus_state = 0u;
    uint64_t tx_frames = 0u;
    uint64_t rx_frames = 0u;
    uint64_t rx_errors = 0u;
    uint32_t rail_enable_mask = 0u;
    uint32_t rail_known_mask = 0u;
    uint32_t power_status_flags = 0u;
    uint32_t battery_l_status_flags = 0u;
    uint32_t battery_r_status_flags = 0u;
    uint32_t io_aux_status_flags = 0u;
    bool safety_connected = false;
    uint32_t safety_rebind_count = 0u;
    uint64_t poll_cycles = 0u;
};

struct RailRpcResult {
    int32_t status = CORD_OK;
    uint32_t applied_mask = 0u;
    uint32_t known_mask = 0u;
};

class PeriphdServiceHost final {
public:
    using RailRequestFn = std::function<RailRpcResult(
        bool set_full_mask, uint32_t rail_mask, uint32_t rail_idx, bool rail_enable, uint32_t timeout_ms)>;
    using DiagSnapshotFn = std::function<PeriphdDiagSnapshot()>;

    PeriphdServiceHost(std::string service_name, std::vector<int32_t> housekeeping_cpus,
                       RailRequestFn on_rail_req, DiagSnapshotFn on_diag) noexcept;
    ~PeriphdServiceHost() noexcept;

    PeriphdServiceHost(const PeriphdServiceHost&) = delete;
    PeriphdServiceHost& operator=(const PeriphdServiceHost&) = delete;

    [[nodiscard]] int32_t start() noexcept;
    void stop() noexcept;

private:
    static void* thread_entry(void* arg) noexcept;
    void run_loop() noexcept;
    void handle_request(const cord_svc_token_t& tok, const std::string& req_json) noexcept;

    std::string service_name_;
    std::vector<int32_t> housekeeping_cpus_;
    RailRequestFn on_rail_req_;
    DiagSnapshotFn on_diag_;

    cord_svc_t svc_{};
    bool svc_created_ = false;
    pthread_t thread_{};
    bool thread_started_ = false;
    std::atomic<bool> running_{false};
};

}  // namespace cord::periphd
