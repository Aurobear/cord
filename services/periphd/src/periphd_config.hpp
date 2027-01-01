/**
 * @file periphd_config.hpp
 * @brief cord-periphd 运行配置结构、轻量 RDT JSON 解析与 housekeeping_cpus 亲和性设置。
 *
 * 唯一职责：冷路径加载 resolved_rdt.json 外设配置与命令行覆写项，无外部 JSON 库依赖。
 */

#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace cord::periphd {

struct PeriphdConfig {
    std::string node_id = "node_main";
    std::string layout_hash_hex = "0x0000000000000000";
    std::string ic_layout_hash_hex = "0x0000000000000000";
    std::string runtime_dir = "/run/cord";

    /* 共享 RS-485 半双工串口配置 */
    std::string serial_device;
    uint32_t baudrate_bps = 115200u;
    uint32_t enable_rs485_ioctl = 0u;
    uint32_t turnaround_delay_us = 200u;
    uint32_t inter_byte_timeout_us = 1000u;
    uint32_t poll_period_ms = 50u;
    uint32_t resp_timeout_ms = 40u;

    /* 从站地址（0 表示该外设未装配） */
    uint8_t power_slave_addr = 1u;
    uint8_t battery_l_slave_addr = 2u;
    uint8_t battery_r_slave_addr = 3u;
    uint8_t io_aux_slave_addr = 4u;
    uint16_t power_rail_count = 4u;

    /* 安全页配置（仅 open，绝不 create；仅可归属 estop_only_mask） */
    bool enable_safety_page = true;
    bool enable_estop_report = true;
    uint32_t periphd_safety_slot = 11u;
    uint32_t safety_heartbeat_timeout_ms = 1000u;
    uint32_t hal_session_id = 1u;

    /* 通道与服务名（测试可加前缀或使用独立运行时目录） */
    std::string safety_page_name = "cord/sys/safety/state";
    std::string rpc_service_name = "cord/sys/periph/rpc";
    std::string ch_power_state = "cord/periph/power_main/state";
    std::string ch_battery_l_state = "cord/periph/battery_l/state";
    std::string ch_battery_r_state = "cord/periph/battery_r/state";
    std::string ch_io_aux_state = "cord/periph/io_aux/state";
    std::string ch_io_aux_cmd = "cord/periph/io_aux/cmd";

    /* 全部线程绑定的非隔离核集合（默认空表示保持系统默认） */
    std::vector<int32_t> housekeeping_cpus;
};

/* 从 resolved_rdt.json 文件解析外设与安全页槽位配置（冷路径，不抛出异常）。 */
[[nodiscard]] bool load_periphd_config_from_rdt(const std::string& rdt_path, PeriphdConfig& cfg,
                                                std::string* err_out) noexcept;

/* 将当前线程设置为 SCHED_OTHER 并绑定到 housekeeping_cpus（无权限时安全降级）。 */
void apply_housekeeping_affinity(const std::vector<int32_t>& cpus) noexcept;

/* 轻量 JSON 字段提取辅助（供配置与 RPC 解析共用，避免重复实现）。 */
[[nodiscard]] bool json_extract_string(const std::string& json, const std::string& key,
                                       std::string& out_val) noexcept;
[[nodiscard]] bool json_extract_uint64(const std::string& json, const std::string& key,
                                       uint64_t& out_val) noexcept;
[[nodiscard]] bool json_extract_bool(const std::string& json, const std::string& key, bool& out_val) noexcept;

}  // namespace cord::periphd
