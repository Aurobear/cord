/**
 * @file real_backend.hpp
 * @brief 真机硬件后端装配器（仅依赖冻结纯 C ABI 与 RDT 只读模型）。
 *
 * 唯一职责：按 RDT 域总线/设备清单装配多总线 + L1 驱动工厂、加载 lgpl 动态总线插件、
 * 维护 rx_ctx/tx_ctx/ro_shared 物理隔离与热路径无锁邮箱；不承载安全裁决或状态机。
 */

#pragma once

#include "rdt_loader.hpp"

#include <cord/bus/bus_types.hpp>
#include <cord/bus/mailbox.hpp>
#include <cord/hal/bus.h>
#include <cord/hal/device.h>
#include <cord/hal/driver.h>
#include <cord/hald/backend.h>
#include <cord/shm_layout.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

namespace cord::hald {

using ResolvedRdt = LoadedRdt;

/* ---------- hald 自有插件表与装配配置（纯数据，零 STL 跨 ABI 传递） ---------- */

struct BusPluginEntry {
    std::string kind;
    const cord_hal_bus_ops_t* ops = nullptr;
};

struct DriverPluginEntry {
    std::string compatible;
    uint32_t device_class = 0u;
    const cord_hal_drv_base_ops_t* base_ops = nullptr;
    const cord_hal_actuator_ops_t* actuator_ops = nullptr;
    const cord_hal_imu_ops_t* imu_ops = nullptr;
    const cord_hal_ft_ops_t* ft_ops = nullptr;
    const cord_hal_hand_ops_t* hand_ops = nullptr;
    const cord_hal_periph_ops_t* periph_ops = nullptr;
};

struct RealBackendConfig {
    const ResolvedRdt* rdt = nullptr;
    std::string domain_name;
    const cord_hal_device_core_t* device_core = nullptr;
    const std::vector<BusPluginEntry>* bus_plugins = nullptr;
    const std::vector<DriverPluginEntry>* driver_plugins = nullptr;
    std::string igh_plugin_path = "libcord-bus-igh.so";
    bool enable_dlopen_igh = true;
    const cord_clock_t* clock = nullptr;
};

/* ---------- 装配器与总线插件之间的绑定数据契约 ---------- */

inline constexpr uint32_t kRealMaxTxFramesPerDevice = 8u;
inline constexpr uint32_t kRealCmdFlagFaultClear = (1u << 8);

struct RealDeviceConfig {
    uint32_t struct_size = static_cast<uint32_t>(sizeof(RealDeviceConfig));
    uint32_t device_class = 0u;
    uint32_t device_index = 0u;
    uint32_t class_slot = 0u;
    uint32_t domain_id = 0u;
    uint32_t bus_index = 0u;
    uint32_t direction = 1u;
    uint32_t joint_type = 0u;
    uint32_t safety_critical = 1u;
    uint32_t enable_confirm_timeout_ms = 200u;
    const void* driver_data = nullptr;
    char device_name[64] = {};
    char compatible[64] = {};
    char bus_name[32] = {};
};

struct RealBusRuntime {
    std::string name;
    std::string type;
    uint32_t cycle_us = 1000u;
    uint32_t domain_id = 0u;
    bool dc_enabled = false;
    bool is_sync = false;
    bool started = false;
    bool quiesced = false;
    bool link_up = true;
    const cord_hal_bus_ops_t* ops = nullptr;
    void* ctx = nullptr;
    void* dl_handle = nullptr;
    cord_hal_pdo_map_t pdo_map{};
    uint32_t fallback_hb = 0u;
    uint32_t last_hb = 0u;
};

struct RealDeviceRuntime {
    /* 通用 L1 设备对象（统一管理 ops、rx_ctx/tx_ctx/ro_shared、caps、生命周期与健康遥测） */
    cord_hal_device_t dev{};
    std::string bus_name;
    uint32_t frame_offset = 0u;
    cord::bus::DevRxMailbox rx_mailbox{};
    cord::bus::DevTxMailbox tx_mailbox{};
    cord::bus::BusDeviceBind bind{};
    alignas(64) uint32_t bus_actual_sent_mode = CORD_ACT_MODE_DISABLE;
    alignas(64) uint32_t bus_tx_disable_seq = 0u;
    alignas(64) uint32_t bus_rx_seq = 0u; /* 原始总线收帧计数（区别于 receipt.rx_seq 已解码序号） */
    cord_hal_rx_hint_t rx_hint{};
    cord_hal_mech_state_t actuator_state{};
    cord_imu_t imu_state{};
    cord_ft_sensor_t ft_state{};
    cord_hand_state_t hand_state{};
    cord_hal_tx_receipt_t receipt{};
    uint32_t last_mailbox_seq = 0u;
    bool enable_armed = false;
    uint32_t init_steps_sent = 0u;
    uint32_t last_seen_clear_seq = 0u;
    uint32_t active_clear_req_seq = 0u;
    uint32_t fault_clear_steps_remaining = 0u;
    uint32_t next_clear_token = 0u;
    bool prev_cmd_fault_clear_flag = false;
};

class RealBackend {
public:
    RealBackend() = default;
    ~RealBackend() { destroy_all(); }
    RealBackend(const RealBackend&) = delete;
    RealBackend& operator=(const RealBackend&) = delete;

    int32_t init(const RealBackendConfig& cfg);
    void destroy_all();
    int32_t start();
    void stop();
    int32_t read_all(cord_hal_si_frame_t* out_frame, cord_hal_bus_rx_meta_t* out_bus_meta,
                     uint32_t bus_count);
    int32_t write_all(const cord_hal_si_cmd_t* cmd, int64_t* out_pll_delta_ns);
    int32_t get_tx_receipts(cord_hal_tx_receipt_t* out_receipts, uint32_t count) const;
    int32_t read_safety_din(cord_hal_safety_din_t* out_din) const;
    int32_t get_bus_diag(cord_hal_bus_diag_t* out_diags, uint32_t bus_count) const;
    int32_t quiesce_tx(uint32_t bus_idx);
    int32_t request_fault_clear(uint32_t req_seq);

private:
    [[nodiscard]] uint64_t now_ns() const;
    int32_t build_buses(const std::vector<std::string>& bus_names, uint32_t domain_id,
                        uint32_t domain_cycle_us);
    int32_t build_devices(const std::vector<AxisSpec>& specs, const std::vector<std::string>& bus_names);
    int32_t configure_and_bind();

    LoadedRdt rdt_;
    std::string domain_name_;
    const cord_clock_t* clock_ = nullptr;
    const cord_hal_device_core_t* device_core_ = nullptr;
    std::string igh_plugin_path_;
    bool enable_dlopen_igh_ = true;
    std::vector<BusPluginEntry> bus_plugins_;
    std::vector<DriverPluginEntry> driver_plugins_;
    std::vector<std::unique_ptr<RealBusRuntime>> buses_;
    std::vector<std::unique_ptr<RealDeviceRuntime>> devices_;
    std::vector<RealDeviceRuntime*> actuator_devs_;
    std::vector<RealDeviceRuntime*> hand_devs_;
    std::vector<cord_hal_frame_t> tx_frame_pool_;
    uint32_t actuator_count_ = 0u;
    uint32_t imu_count_ = 0u;
    uint32_t ft_count_ = 0u;
    uint32_t hand_count_ = 0u;
    int32_t primary_sync_bus_ = -1;
    alignas(64) uint32_t fault_clear_req_seq_ = 0u;
    bool initialized_ = false;
    bool started_ = false;
};

/* 真机后端函数表（严格符合 cord_hal_backend_ops_t） */
const cord_hal_backend_ops_t* get_real_backend_ops() noexcept;

}  // namespace cord::hald
