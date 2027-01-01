/**
 * @file rdt_loader.hpp
 * @brief cord-hald 的只读 RDT 配置与标定盘加载契约（零外部依赖）。
 *
 * 唯一职责：解析 cord-rdtc 产出的 resolved_rdt.json、加载并校验 calibration.json
 * （内置 CRC32C Castagnoli）、提供断电原子标定写与域内物理轴装配规格推导。
 * 不承载实时控制逻辑与安全裁决；文件损坏绝不回退出厂备份或归零。
 */

#pragma once

#include <cord/error.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace cord::hald {

/* ---------- 内部轻量 JSON 读写（冷路径使用，零第三方依赖） ---------- */

namespace json {

enum class Type : uint32_t {
    kNull = 0u,
    kBool = 1u,
    kNumber = 2u,
    kString = 3u,
    kArray = 4u,
    kObject = 5u,
};

struct Value {
    Type type = Type::kNull;
    bool bool_value = false;
    double number_value = 0.0;
    int64_t int_value = 0;
    bool number_is_integer = false;
    std::string raw_number;
    std::string string_value;
    std::vector<Value> array;
    std::vector<std::pair<std::string, Value>> object;

    [[nodiscard]] const Value* find(const std::string& key) const;
    [[nodiscard]] const Value* find(const char* key) const;
    [[nodiscard]] std::string get_string(const char* key, const std::string& fallback = {}) const;
    [[nodiscard]] double get_double(const char* key, double fallback = 0.0) const;
    [[nodiscard]] int64_t get_int(const char* key, int64_t fallback = 0) const;
    [[nodiscard]] bool get_bool(const char* key, bool fallback = false) const;
    [[nodiscard]] uint64_t get_u64(const char* key, uint64_t fallback = 0u) const;
    [[nodiscard]] bool is_object() const noexcept { return type == Type::kObject; }
    [[nodiscard]] bool is_array() const noexcept { return type == Type::kArray; }
    [[nodiscard]] bool is_string() const noexcept { return type == Type::kString; }
    [[nodiscard]] bool is_number() const noexcept { return type == Type::kNumber; }
};

bool parse_text(const std::string& text, Value& out, std::string* error);
bool parse_file(const std::string& path, Value& out, std::string* error);
/* 键序按 UTF-8 字节升序、无多余空白的规范化紧凑 JSON；omit_top_key 仅用于计算 CRC */
std::string serialize_canonical(const Value& value, const std::string& omit_top_key = {});
std::string escape_string(const std::string& input);

}  // namespace json

/* ---------- CRC32C (Castagnoli) ---------- */

uint32_t crc32c(const void* data, std::size_t bytes) noexcept;

/* 离线回放会话/纪元锚点（MasterLoop 每拍写入当前活跃值，MockBackend 注入点重写） */
struct ReplayAnchor {
    uint32_t session_id = 0u;
    uint32_t control_epoch = 0u;
};

/* ---------- resolved_rdt.json 只读模型 ---------- */

inline constexpr uint32_t kHalMaxDomains = 12u;
inline constexpr uint32_t kHalMaxAxes = 64u;
inline constexpr uint32_t kHalMaxGroups = 8u;
inline constexpr uint32_t kHalMaxTransforms = 16u;
inline constexpr uint32_t kHalMaxBuses = 8u;

struct RdtHashes {
    std::string layout_hash_hex;
    std::string ic_layout_hash_hex;
    std::string calibration_hash;
    uint64_t layout_hash = 0u;
    uint64_t ic_layout_hash = 0u;
    uint64_t calibration_hash_u64 = 0u;
};

struct RdtSafetyPage {
    uint32_t active_domain_mask = 0u;
    uint32_t global_critical_mask = 0u;
    uint32_t estop_only_mask = 0u;
    uint32_t periphd_safety_slot = 0u;
    uint32_t domain_slot_count = 0u;
};

struct RdtDomain {
    std::string name;
    uint32_t domain_id = 0u;
    std::string fault_scope = "local";
    uint32_t cycle_us = 1000u;
    uint32_t heartbeat_timeout_ms = 20u;
    std::vector<std::string> cascade_from;
    std::string host_core = "linux";
    std::string process_mode = "shared";
    std::string control_service = "cord/sys/control/rpc";
    std::vector<std::string> bus_names;
    std::vector<std::string> group_names;
};

struct RdtSlot {
    uint32_t slot = 0u;
    std::string joint_name;
    uint32_t joint_type = 0u;
    std::string source = "direct";
    std::string ref;
    int32_t output_index = -1;
    int32_t direction = 1;
    bool ignore = false;
    bool sparse = false;
    bool has_pos_limit = false;
    double pos_min = -3.141592653589793;
    double pos_max = 3.141592653589793;
    bool has_effort_limit = false;
    bool has_velocity_limit = false;
    double effort_limit = 50.0;
    double velocity_limit = 10.0;
};

struct RdtGroup {
    std::string name;
    std::string domain;
    std::string fault_scope = "local";
    uint32_t state_ring_depth = 16u;
    uint32_t cmd_ring_depth = 16u;
    uint32_t cmd_timeout_ms = 30u;
    std::string cmd_timeout_action = "fault";
    std::vector<RdtSlot> slots;
};

struct RdtDevice {
    std::string name;
    std::string channel_instance;
    std::string cls;
    std::string joint_type = "revolute";
    std::string exec_class = "rt";
    std::string compatible;
    std::string bus;
    std::string domain;
    int32_t direction = 1;
    bool safety_critical = true;
    bool required_for_start = true;
    uint32_t enable_confirm_timeout_ms = 200u;
    bool has_pos_limit = false;
    double pos_min = -3.141592653589793;
    double pos_max = 3.141592653589793;
    bool has_effort_limit = false;
    bool has_velocity_limit = false;
    double effort_limit = 50.0;
    double velocity_limit = 10.0;
};

struct RdtTransformInput {
    uint32_t axis = 0u;
    std::string device;
    int32_t direction = 1;
    double fixed_offset = 0.0;
};

struct RdtTransformLimit {
    bool present = false;
    double min_value = 0.0;
    double max_value = 0.0;
};

struct RdtTransform {
    std::string name;
    std::string kind;
    std::string default_mode = "solved";
    bool allow_cross_bus = false;
    json::Value params;
    std::vector<RdtTransformInput> inputs;
    std::vector<std::string> output_types;
    std::vector<RdtTransformLimit> output_limits;
    std::vector<int32_t> output_direction;
};

struct RdtChannel {
    std::string name;
    std::string domain;
    std::string kind;
    std::string slot_type;
    std::string c_struct;
    uint64_t schema_hash = 0u;
    uint32_t stride = 128u;
    uint32_t count = 1u;
    uint32_t ring_depth = 16u;
    std::string shm_path;
    uint64_t total_bytes = 0u;
    bool ic_shm = false;
};

struct RdtService {
    std::string name;
    std::string domain;
    std::string kind;
    uint32_t stride = 128u;
    uint32_t count = 8u;
    uint32_t ring_depth = 8u;
    uint32_t max_payload_bytes = 65536u;
    uint64_t schema_hash = 0u;
};

struct RdtBus {
    std::string name;
    std::string domain;
    std::string type;
    uint32_t cycle_us = 1000u;
    bool dc_enabled = false;
};

struct RdtCalibrationConfig {
    std::string path = "/var/lib/cord/calibration.json";
    std::string factory_backup = "/etc/cord/factory-calib/calibration.json";
    bool allow_missing_or_zero = false;
};

struct LoadedRdt {
    RdtHashes hashes;
    std::string robot_model;
    std::string robot_id;
    std::string node_id;
    std::string backend = "real";
    RdtSafetyPage safety_page;
    std::vector<RdtDomain> domains;
    std::vector<RdtGroup> actuator_groups;
    std::vector<RdtDevice> devices;
    std::vector<RdtTransform> transforms;
    std::vector<RdtChannel> channels;
    std::vector<RdtService> services;
    std::vector<RdtBus> buses;
    RdtCalibrationConfig calibration;
};

int32_t load_resolved_rdt(const std::string& path, LoadedRdt& out, std::string* error);

/* ---------- 标定盘加载、校验与 5 步原子写 ---------- */

struct CalibrationEntry {
    std::string name;
    std::string joint_type = "revolute";
    double zero_offset = 0.0;
};

struct LoadedCalibration {
    bool loaded = false;
    bool corrupt_locked = false;
    bool zero_initialized = false;
    bool used_factory_backup = false;
    std::string path;
    std::string robot_model;
    std::string calibration_hash;
    std::vector<CalibrationEntry> entries;

    [[nodiscard]] double zero_for(const std::string& device_name) const;
};

int32_t load_calibration(const RdtCalibrationConfig& config, const std::string& robot_model,
                         const std::string& calibration_hash, LoadedCalibration& out, std::string* error);

int32_t write_calibration_atomic(const std::string& path, const std::string& robot_model,
                                 const std::string& calibration_hash,
                                 const std::vector<CalibrationEntry>& entries, uint32_t* out_crc32c,
                                 std::string* error);

/* ---------- 域内物理轴规格推导（MasterLoop 与 MockBackend 共用同一真相源） ---------- */

struct AxisSpec {
    std::string device_name;
    std::string bus_name;
    std::string group_name;
    uint32_t joint_type = 0u;
    double pos_min = -3.141592653589793;
    double pos_max = 3.141592653589793;
    bool has_pos_limits = true;
    double vel_limit = 10.0;
    double effort_limit = 50.0;
    double kp_max = 500.0;
    double kd_max = 50.0;
    double slow_drift_thresh = 0.01;
    double v_still = 0.05;
    double sign = 1.0;
    double zero_offset = 0.0;
    uint32_t torque_trip_ms = 20u;
    uint32_t vel_trip_ms = 10u;
    uint32_t pos_trip_ms = 5u;
    uint32_t enable_confirm_timeout_ms = 200u;
    bool safety_critical = true;
    bool in_transform = false;
};

int32_t build_domain_axes(const LoadedRdt& rdt, const std::string& domain_name,
                          const LoadedCalibration& calibration, std::vector<AxisSpec>& out_axes,
                          std::vector<std::string>* out_bus_names, std::string* error);

[[nodiscard]] const RdtDomain* find_domain(const LoadedRdt& rdt, const std::string& name);
[[nodiscard]] const RdtChannel* find_channel(const LoadedRdt& rdt, const std::string& name);
[[nodiscard]] const RdtGroup* find_group(const LoadedRdt& rdt, const std::string& name);
uint32_t parse_joint_type(const std::string& text);

}  // namespace cord::hald
