/**
 * @file mock_backend.hpp
 * @brief Mock/离线回放硬件后端（实现 <cord/hal/backend.h> 全函数表）。
 *
 * 唯一职责：以确定性轻量关节动力学模拟物理总线与执行器，并提供可注入的
 * WKC/离线/超限/急停/IMU 断流/死总线/使能超时故障；支持 raw MCAP v0 回放的
 * 会话与纪元锚定重写。不承载安全裁决或状态机（全部经 backend.h 接缝）。
 */

#pragma once

#include "rdt_loader.hpp"

#include <cord/error.h>
#include <cord/hald/backend.h>

#include <cstdint>
#include <string>
#include <vector>

namespace cord::hald {

using MockReplayAnchor = ReplayAnchor;

struct MockAxisConfig {
    std::string name;
    uint32_t bus_index = 0u;
    uint32_t joint_type = 0u;
    double pos_min = -3.141592653589793;
    double pos_max = 3.141592653589793;
    double vel_limit = 10.0;
    double effort_limit = 50.0;
    double slow_drift_thresh = 0.01;
    double v_still = 0.05;
    uint32_t torque_trip_ms = 20u;
    uint32_t vel_trip_ms = 10u;
    uint32_t pos_trip_ms = 5u;
    bool has_pos_limits = true;
    bool safety_critical = true;
    double sign = 1.0;
    double zero_offset = 0.0;
    double init_q = 0.0;
    uint32_t enable_confirm_timeout_ms = 200u;
};

struct MockBusConfig {
    std::string name;
    uint32_t cycle_us = 1000u;
    bool is_rt = true;
    uint32_t wkc_expected = 4u;
};

struct MockBackendConfig {
    std::vector<MockAxisConfig> axes;
    std::vector<MockBusConfig> buses;
    uint32_t imu_count = 0u;
    const cord_clock_t* clock = nullptr;
    uint32_t initial_session_id = 1u;
    std::string replay_path;
    std::vector<std::string> replay_cmd_channels;
    MockReplayAnchor* replay_anchor = nullptr;
};

/* 从 RDT 与标定构造 MockBackend 配置（与 MasterLoop 的轴顺序严格同源） */
int32_t fill_mock_config_from_rdt(const LoadedRdt& rdt, const LoadedCalibration& calibration,
                                  const std::string& domain_name, const cord_clock_t* clock,
                                  MockBackendConfig& out, std::string* error);

const cord_hal_backend_ops_t* mock_backend_ops();
/* Mock 后端执行器能力位汇总（供 MasterLoop 能力门禁，不硬编码） */
[[nodiscard]] uint32_t mock_backend_driver_caps();

class MockBackend {
public:
    MockBackend();
    ~MockBackend();
    MockBackend(const MockBackend&) = delete;
    MockBackend& operator=(const MockBackend&) = delete;

    int32_t init(const MockBackendConfig& config, std::string* error);

    /* backend.h 函数表的 C++ 转发实现（仅由 ops 适配器调用） */
    int32_t start();
    void stop();
    int32_t read_all(cord_hal_si_frame_t* out_frame, cord_hal_bus_rx_meta_t* out_bus_meta,
                     uint32_t bus_count);
    int32_t write_all(const cord_hal_si_cmd_t* cmd, int64_t* out_pll_delta_ns);
    int32_t get_tx_receipts(cord_hal_tx_receipt_t* out_receipts, uint32_t count) const;
    int32_t read_safety_din(cord_hal_safety_din_t* out_din) const;
    int32_t get_bus_diag(cord_hal_bus_diag_t* out_diags, uint32_t bus_count) const;
    int32_t quiesce_tx(uint32_t bus_idx);

    /* 故障注入（测试与离线演示手动触发；运行期确定性） */
    void set_wkc_mismatch(uint32_t bus_index, bool mismatch);
    void set_axis_offline(uint32_t axis, bool offline);
    void set_bus_dead(uint32_t bus_index, bool dead);
    void set_feedback_override(uint32_t axis, bool enabled, double q, double dq, double tau);
    void set_enable_timeout(uint32_t axis, bool stuck_disabled);
    void set_hw_estop(bool asserted);
    void set_sto_active(bool active);
    void set_imu_dropout(bool dropout);
    void set_axis_fault(uint32_t axis, uint32_t fault_code, uint32_t vendor_error);

    [[nodiscard]] bool is_started() const;
    [[nodiscard]] bool is_quiesced(uint32_t bus_index) const;
    [[nodiscard]] uint32_t quiesce_count(uint32_t bus_index) const;
    [[nodiscard]] uint32_t axis_count() const;
    [[nodiscard]] uint32_t bus_count() const;
    [[nodiscard]] cord_hal_mech_cmd_t last_command(uint32_t axis) const;
    [[nodiscard]] cord_hal_tx_receipt_t receipt(uint32_t axis) const;
    [[nodiscard]] double axis_position_mech(uint32_t axis) const;
    [[nodiscard]] double axis_velocity_mech(uint32_t axis) const;
    [[nodiscard]] uint32_t replay_injected_commands() const;
    [[nodiscard]] uint32_t replay_applied_states() const;
    [[nodiscard]] uint32_t initial_hal_session_id() const;

private:
    struct Impl;
    Impl* impl_;
};

MockBackend* mock_backend_create(const MockBackendConfig& config, std::string* error);
void mock_backend_destroy(MockBackend* backend);

}  // namespace cord::hald
