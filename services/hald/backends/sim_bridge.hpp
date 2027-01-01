/**
 * @file sim_bridge.hpp
 * @brief SimBridgeBackend：经私有 SimPlantPDI 连接独立进程 cord-simd 的
 *        完整 cord_hal_backend_ops_t 后端与 lockstep cord_clock_t 实现。
 */

#pragma once

#include <cord/error.h>
#include <cord/hald/backend.h>
#include <cord/sim_plant_pdi.h>

#include <cstdint>
#include <string>

namespace cord::hald {

struct SimBridgeConfig {
    std::string plant_id = "default";
    uint32_t actuator_count = 1u;
    uint32_t imu_count = 1u;
    uint64_t step_dt_ns = 1000000ULL;
    uint32_t timeout_ms = 500u;
    bool lockstep = true;
    const cord_clock_t* fallback_clock = nullptr;
};

class SimBridgeBackend {
public:
    SimBridgeBackend();
    ~SimBridgeBackend();
    SimBridgeBackend(const SimBridgeBackend&) = delete;
    SimBridgeBackend& operator=(const SimBridgeBackend&) = delete;

    int32_t init(const SimBridgeConfig& config, std::string* error);

    int32_t start();
    void stop();
    int32_t read_all(cord_hal_si_frame_t* out_frame, cord_hal_bus_rx_meta_t* out_bus_meta,
                     uint32_t bus_count);
    int32_t write_all(const cord_hal_si_cmd_t* cmd, int64_t* out_pll_delta_ns);
    int32_t get_tx_receipts(cord_hal_tx_receipt_t* out_receipts, uint32_t count) const;
    int32_t read_safety_din(cord_hal_safety_din_t* out_din) const;
    int32_t get_bus_diag(cord_hal_bus_diag_t* out_diags, uint32_t bus_count) const;
    int32_t quiesce_tx(uint32_t bus_idx);

    /* cord_clock_t 回调可绑定接口：ctx 必须指向本 SimBridgeBackend 实例 */
    [[nodiscard]] uint64_t now_mono_ns() const noexcept;
    int32_t wait_next_tick(uint64_t target_ns, int64_t pll_delta_ns, uint64_t* out_actual_ns);
    void bind_clock(cord_clock_t* out_clock) const noexcept;
    [[nodiscard]] cord_clock_t clock() const noexcept;

    [[nodiscard]] bool is_started() const noexcept;
    [[nodiscard]] bool is_lockstep() const noexcept;
    [[nodiscard]] uint64_t sim_time_ns() const noexcept;
    [[nodiscard]] uint32_t reset_seq() const noexcept;
    [[nodiscard]] uint32_t quiesce_count(uint32_t bus_idx) const noexcept;

private:
    struct Impl;
    Impl* impl_;
};

/* 完整后端函数表（create 接收 const SimBridgeConfig*） */
const cord_hal_backend_ops_t* get_sim_bridge_backend_ops() noexcept;

/*
 * 锁步时钟模板：返回静态 cord_clock_t 函数表（ctx = nullptr）。
 * 调用方需复制该结构并把 ctx 设为已创建的 SimBridgeBackend*（或直接调用
 * SimBridgeBackend::clock()/bind_clock() 获取已绑定副本）。
 */
const cord_clock_t* get_sim_bridge_clock() noexcept;

}  // namespace cord::hald
