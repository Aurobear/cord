/**
 * @file periphd_runtime.hpp
 * @brief cord-periphd 单一 IO 线程运行时（驱动装配 + 半双工分时轮询 + 影子状态 + 通道发布）。
 *
 * 唯一职责：向下复用 cord_device_core、os/core/drivers/periph 与 os/bus/serial，
 * 私有维护无硬件回读电源轨影子状态（rail_known_mask / desired），严格隔离慢串口故障。
 */

#pragma once

#include "cord/bus/serial_bus.hpp"
#include "cord/hal/device.h"
#include "cord/pod/battery.h"
#include "cord/pod/io_bank.h"
#include "cord/pod/power.h"
#include "periphd_config.hpp"
#include "periphd_service.hpp"
#include "safety_client.hpp"

#include <cord/channel.h>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <pthread.h>
#include <string>

namespace cord::periphd {

class PeriphdRuntime final {
public:
    explicit PeriphdRuntime(PeriphdConfig cfg) noexcept;
    ~PeriphdRuntime() noexcept;

    PeriphdRuntime(const PeriphdRuntime&) = delete;
    PeriphdRuntime& operator=(const PeriphdRuntime&) = delete;

    [[nodiscard]] int32_t init(std::string* err_out) noexcept;
    [[nodiscard]] int32_t start(std::string* err_out) noexcept;
    void stop() noexcept;

    [[nodiscard]] PeriphdDiagSnapshot diag_snapshot() const noexcept;
    [[nodiscard]] SafetyClientStats safety_stats() const noexcept;

private:
    /* 直接组合 L1 通用运行时设备对象 cord_hal_device_t，彻底复用驱动绑定/双上下文/健康计数生命周期 */
    struct DeviceSlot {
        bool enabled = false;
        uint32_t kind = 0u;
        uint8_t slave_addr = 0u;
        cord_hal_device_t dev{};
    };

    struct PendingRailOp {
        bool active = false;
        bool in_flight = false;
        uint64_t req_seq = 0u;
        bool set_full_mask = true;
        uint32_t rail_mask = 0u;
        uint32_t rail_idx = 0u;
        bool rail_enable = false;
        bool completed = false;
        RailRpcResult result{};
    };

    static void* io_thread_entry(void* arg) noexcept;
    void io_loop() noexcept;
    void cleanup_init_resources() noexcept;

    int32_t setup_device_slot(DeviceSlot& slot, const char* name, const char* compatible, uint32_t device_id,
                              uint8_t slave_addr, bool has_safety_din) noexcept;
    void destroy_device_slot(DeviceSlot& slot) noexcept;

    int32_t transact_frame(const cord_hal_frame_t& tx_frame, cord_hal_frame_t& out_rx_frame,
                           uint32_t timeout_ms) noexcept;

    void process_pending_rail_op() noexcept;
    void process_io_aux_cmd() noexcept;
    void poll_power_board(uint64_t now_ns) noexcept;
    void poll_battery(DeviceSlot& slot, cord_chan_t& chan, cord_battery_state_t& cached, uint32_t battery_id,
                      uint64_t now_ns) noexcept;
    void poll_io_bank(uint64_t now_ns) noexcept;
    void publish_safety(uint64_t now_ns) noexcept;
    void update_diag_snapshot() noexcept;

    RailRpcResult enqueue_rail_request(bool set_full_mask, uint32_t rail_mask, uint32_t rail_idx,
                                       bool rail_enable, uint32_t timeout_ms) noexcept;

    PeriphdConfig cfg_;
    cord_hal_device_core_t dev_core_{};

    DeviceSlot dev_power_{};
    DeviceSlot dev_bat_l_{};
    DeviceSlot dev_bat_r_{};
    DeviceSlot dev_io_aux_{};

    std::unique_ptr<cord::bus::SerialBusBase> serial_bus_;
    std::unique_ptr<SafetyClient> safety_client_;
    std::unique_ptr<PeriphdServiceHost> rpc_host_;

    /* SNAPSHOT_RING 通道句柄 */
    cord_chan_t ch_power_{};
    cord_chan_t ch_bat_l_{};
    cord_chan_t ch_bat_r_{};
    cord_chan_t ch_io_state_{};
    cord_chan_t ch_io_cmd_{};
    bool ch_power_open_ = false;
    bool ch_bat_l_open_ = false;
    bool ch_bat_r_open_ = false;
    bool ch_io_state_open_ = false;
    bool ch_io_cmd_open_ = false;
    cord_cursor_t io_cmd_cursor_ CORD_CURSOR_INIT;

    /* 单一 io_thread 私有维护的影子状态与最新缓存（零跨线程裸写） */
    uint32_t shadow_rail_desired_mask_ = 0u;
    uint32_t shadow_rail_known_mask_ = 0u;
    bool power_polled_once_ = false;
    cord_power_state_t last_power_{};
    cord_battery_state_t last_bat_l_{};
    cord_battery_state_t last_bat_r_{};
    cord_io_bank_t last_io_{};
    bool last_hw_estop_asserted_ = false;
    uint64_t poll_cycles_ = 0u;

    /* RPC 线程与单一 io_thread 之间的有界低频单槽带序号握手 */
    std::mutex rail_mu_;
    std::condition_variable rail_cv_;
    uint64_t next_rail_req_seq_ = 1u;
    PendingRailOp pending_rail_{};
    uint32_t topo_order_[5]{};
    uint32_t topo_count_ = 0u;

    mutable std::mutex diag_mu_;
    PeriphdDiagSnapshot diag_snap_{};
    SafetyClientStats safety_snap_{};

    pthread_t io_thread_{};
    bool io_thread_started_ = false;
    std::atomic<bool> running_{false};
    bool initialized_ = false;
};

}  // namespace cord::periphd
