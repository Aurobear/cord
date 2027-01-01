/**
 * @file pod_decode.cpp
 * @brief 冻结 POD 自动推断与只读格式化实现（零外部库、严格 JSON 合规）。
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "pod_decode.hpp"

#include "rpc_client.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace cord::tools {
namespace {

std::string json_double(double value) {
    if (!std::isfinite(value)) {
        return "null";
    }
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%.15g", value);
    return std::string(buffer);
}

std::string json_float(float value) {
    if (!std::isfinite(value)) {
        return "null";
    }
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%.9g", static_cast<double>(value));
    return std::string(buffer);
}

std::string text_double(double value) {
    if (std::isnan(value)) {
        return "nan";
    }
    if (std::isinf(value)) {
        return value > 0.0 ? "inf" : "-inf";
    }
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%.6g", value);
    return std::string(buffer);
}

std::string text_float(float value) {
    return text_double(static_cast<double>(value));
}

std::string json_double_array(const double* values, size_t count) {
    std::string out = "[";
    for (size_t i = 0u; i < count; ++i) {
        if (i > 0u) {
            out.push_back(',');
        }
        out += json_double(values[i]);
    }
    out.push_back(']');
    return out;
}

std::string json_float_array(const float* values, size_t count) {
    std::string out = "[";
    for (size_t i = 0u; i < count; ++i) {
        if (i > 0u) {
            out.push_back(',');
        }
        out += json_float(values[i]);
    }
    out.push_back(']');
    return out;
}

std::string text_double_array(const double* values, size_t count) {
    std::string out = "[";
    for (size_t i = 0u; i < count; ++i) {
        if (i > 0u) {
            out.push_back(',');
        }
        out += text_double(values[i]);
    }
    out.push_back(']');
    return out;
}

std::string text_float_array(const float* values, size_t count) {
    std::string out = "[";
    for (size_t i = 0u; i < count; ++i) {
        if (i > 0u) {
            out.push_back(',');
        }
        out += text_float(values[i]);
    }
    out.push_back(']');
    return out;
}

class JsonObject final {
public:
    void add_raw(const std::string& key, const std::string& value) {
        if (!first_) {
            body_.push_back(',');
        }
        first_ = false;
        body_ += json_escape_string(key);
        body_.push_back(':');
        body_ += value;
    }
    void add_string(const std::string& key, const std::string& value) {
        add_raw(key, json_escape_string(value));
    }
    void add_u32(const std::string& key, uint32_t value) { add_raw(key, std::to_string(value)); }
    void add_u64(const std::string& key, uint64_t value) { add_raw(key, std::to_string(value)); }
    void add_bool(const std::string& key, bool value) { add_raw(key, value ? "true" : "false"); }
    void add_double(const std::string& key, double value) { add_raw(key, json_double(value)); }
    void add_float(const std::string& key, float value) { add_raw(key, json_float(value)); }
    std::string str() const { return "{" + body_ + "}"; }

private:
    std::string body_;
    bool first_ = true;
};

void tf(std::string& out, const char* key, const std::string& value) {
    out.push_back(' ');
    out += key;
    out.push_back('=');
    out += value;
}

bool ends_with(const std::string& text, const std::string& suffix) {
    return text.size() >= suffix.size() &&
           text.compare(text.size() - suffix.size(), suffix.size(), suffix) == 0u;
}

bool contains(const std::string& text, const char* needle) {
    return text.find(needle) != std::string::npos;
}

PodKind kind_from_slot_type(const std::string& slot_type) {
    if (slot_type == "joint_state" || slot_type == "cord_joint_state_t")
        return PodKind::JointState;
    if (slot_type == "joint_cmd" || slot_type == "cord_joint_cmd_t")
        return PodKind::JointCmd;
    if (slot_type == "imu" || slot_type == "cord_imu_t")
        return PodKind::Imu;
    if (slot_type == "ft_sensor" || slot_type == "ft" || slot_type == "cord_ft_sensor_t")
        return PodKind::Ft;
    if (slot_type == "hand_state" || slot_type == "cord_hand_state_t")
        return PodKind::HandState;
    if (slot_type == "hand_cmd" || slot_type == "cord_hand_cmd_t")
        return PodKind::HandCmd;
    if (slot_type == "power_state" || slot_type == "power" || slot_type == "cord_power_state_t")
        return PodKind::Power;
    if (slot_type == "battery" || slot_type == "cord_battery_state_t")
        return PodKind::Battery;
    if (slot_type == "io_bank" || slot_type == "cord_io_bank_t")
        return PodKind::IoBank;
    if (slot_type == "twist_cmd" || slot_type == "twist" || slot_type == "cord_twist_cmd_t")
        return PodKind::Twist;
    if (slot_type == "action_chunk" || slot_type == "cord_action_chunk_hdr_t")
        return PodKind::ActionChunk;
    if (slot_type == "image_blob" || slot_type == "depth_blob" || slot_type == "pointcloud" ||
        slot_type == "tactile_blob" || slot_type == "blob" || slot_type == "cord_blob_hdr_t")
        return PodKind::Blob;
    return PodKind::Raw;
}

bool stride_matches(PodKind kind, uint32_t stride) {
    switch (kind) {
    case PodKind::JointState:
        return stride == static_cast<uint32_t>(sizeof(cord_joint_state_t));
    case PodKind::JointCmd:
        return stride == static_cast<uint32_t>(sizeof(cord_joint_cmd_t));
    case PodKind::Imu:
        return stride == static_cast<uint32_t>(sizeof(cord_imu_t));
    case PodKind::Ft:
        return stride == static_cast<uint32_t>(sizeof(cord_ft_sensor_t));
    case PodKind::HandState:
        return stride == static_cast<uint32_t>(sizeof(cord_hand_state_t));
    case PodKind::HandCmd:
        return stride == static_cast<uint32_t>(sizeof(cord_hand_cmd_t));
    case PodKind::Power:
        return stride == static_cast<uint32_t>(sizeof(cord_power_state_t));
    case PodKind::Battery:
        return stride == static_cast<uint32_t>(sizeof(cord_battery_state_t));
    case PodKind::IoBank:
        return stride == static_cast<uint32_t>(sizeof(cord_io_bank_t));
    case PodKind::Twist:
        return stride == static_cast<uint32_t>(sizeof(cord_twist_cmd_t));
    case PodKind::ActionChunk:
        return stride >= static_cast<uint32_t>(sizeof(cord_action_chunk_hdr_t)) && (stride % 8u) == 0u;
    case PodKind::Blob:
        return stride >= static_cast<uint32_t>(sizeof(cord_blob_hdr_t));
    case PodKind::Raw:
        return true;
    }
    return false;
}

PodKind detect_from_path(const std::string& name, uint32_t stride) {
    if (name.rfind("cord/actuator/", 0u) == 0u) {
        if (ends_with(name, "/state")) {
            return contains(name, "hand") ? PodKind::HandState : PodKind::JointState;
        }
        if (ends_with(name, "/cmd")) {
            return contains(name, "hand") ? PodKind::HandCmd : PodKind::JointCmd;
        }
    }
    if (name.rfind("cord/sensor/", 0u) == 0u) {
        if (ends_with(name, "/state")) {
            if (contains(name, "imu"))
                return PodKind::Imu;
            if (contains(name, "ft") || contains(name, "force"))
                return PodKind::Ft;
            return PodKind::Raw;
        }
        return PodKind::Blob;
    }
    if (name.rfind("cord/periph/", 0u) == 0u && ends_with(name, "/state")) {
        if (contains(name, "power"))
            return PodKind::Power;
        if (contains(name, "battery") || contains(name, "bat"))
            return PodKind::Battery;
        if (contains(name, "io"))
            return PodKind::IoBank;
        if (stride == static_cast<uint32_t>(sizeof(cord_power_state_t)))
            return PodKind::Power;
        return PodKind::Raw;
    }
    if (name == "cord/motion/locomotion/twist")
        return PodKind::Twist;
    if (name == "cord/motion/policy/action_chunk")
        return PodKind::ActionChunk;
    return PodKind::Raw;
}

void add_slot_identity(JsonObject& obj, uint32_t slot_index, const std::string* slot_name) {
    obj.add_u32("slot", slot_index);
    if (slot_name != nullptr && !slot_name->empty()) {
        obj.add_string("slot_name", *slot_name);
    }
}

std::string slot_json(PodKind kind, const uint8_t* data, uint32_t bytes, uint32_t slot_index,
                      const std::string* slot_name) {
    JsonObject obj;
    add_slot_identity(obj, slot_index, slot_name);
    switch (kind) {
    case PodKind::JointState: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_joint_state_t)))
            break;
        cord_joint_state_t v;
        std::memcpy(&v, data, sizeof(v));
        obj.add_u64("stamp_mono_ns", v.stamp_mono_ns);
        obj.add_double("q", v.q);
        obj.add_double("dq", v.dq);
        obj.add_double("ddq", v.ddq);
        obj.add_double("tau", v.tau);
        obj.add_double("q_motor", v.q_motor);
        obj.add_double("dq_motor", v.dq_motor);
        obj.add_double("tau_motor", v.tau_motor);
        obj.add_u32("update_seq", v.update_seq);
        obj.add_u32("hal_session_id", v.hal_session_id);
        obj.add_u32("control_epoch", v.control_epoch);
        obj.add_u32("joint_id", v.joint_id);
        obj.add_u32("state_flags", v.state_flags);
        obj.add_u32("mode_actual", v.mode_actual);
        obj.add_u32("status_word", v.status_word);
        obj.add_u32("fault_code", v.fault_code);
        obj.add_u32("vendor_error", v.vendor_error);
        obj.add_float("motor_temp_c", v.motor_temp_c);
        obj.add_float("driver_temp_c", v.driver_temp_c);
        obj.add_float("bus_voltage_v", v.bus_voltage_v);
        obj.add_float("phase_current_a", v.phase_current_a);
        obj.add_u32("rx_age_us", v.rx_age_us);
        return obj.str();
    }
    case PodKind::JointCmd: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_joint_cmd_t)))
            break;
        cord_joint_cmd_t v;
        std::memcpy(&v, data, sizeof(v));
        obj.add_u64("stamp_mono_ns", v.stamp_mono_ns);
        obj.add_double("q_des", v.q_des);
        obj.add_double("dq_des", v.dq_des);
        obj.add_double("tau_ff", v.tau_ff);
        obj.add_double("kp", v.kp);
        obj.add_double("kd", v.kd);
        obj.add_double("torque_limit", v.torque_limit);
        obj.add_double("vel_limit", v.vel_limit);
        obj.add_u32("update_seq", v.update_seq);
        obj.add_u32("hal_session_id", v.hal_session_id);
        obj.add_u32("control_epoch", v.control_epoch);
        obj.add_u32("joint_id", v.joint_id);
        obj.add_u32("mode", v.mode);
        obj.add_u32("cmd_flags", v.cmd_flags);
        obj.add_u32("source_id", v.source_id);
        obj.add_u32("priority", v.priority);
        obj.add_float("max_pos_step", v.max_pos_step);
        return obj.str();
    }
    case PodKind::Imu: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_imu_t)))
            break;
        cord_imu_t v;
        std::memcpy(&v, data, sizeof(v));
        obj.add_u64("stamp_mono_ns", v.stamp_mono_ns);
        obj.add_raw("quat", json_double_array(v.quat, 4u));
        obj.add_raw("gyro", json_double_array(v.gyro, 3u));
        obj.add_raw("accel", json_double_array(v.accel, 3u));
        obj.add_u32("update_seq", v.update_seq);
        obj.add_u32("hal_session_id", v.hal_session_id);
        obj.add_u32("sensor_id", v.sensor_id);
        obj.add_u32("status_flags", v.status_flags);
        obj.add_u32("fault_code", v.fault_code);
        obj.add_float("temp_c", v.temp_c);
        obj.add_raw("mag", json_float_array(v.mag, 3u));
        return obj.str();
    }
    case PodKind::Ft: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_ft_sensor_t)))
            break;
        cord_ft_sensor_t v;
        std::memcpy(&v, data, sizeof(v));
        obj.add_u64("stamp_mono_ns", v.stamp_mono_ns);
        obj.add_raw("force", json_double_array(v.force, 3u));
        obj.add_raw("torque", json_double_array(v.torque, 3u));
        obj.add_u64("hw_stamp_ns", v.hw_stamp_ns);
        obj.add_u32("update_seq", v.update_seq);
        obj.add_u32("hal_session_id", v.hal_session_id);
        obj.add_u32("sensor_id", v.sensor_id);
        obj.add_u32("status_flags", v.status_flags);
        obj.add_u32("fault_code", v.fault_code);
        obj.add_float("temp_c", v.temp_c);
        obj.add_raw("raw_bridge", json_float_array(v.raw_bridge, 6u));
        return obj.str();
    }
    case PodKind::HandState: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_hand_state_t)))
            break;
        cord_hand_state_t v;
        std::memcpy(&v, data, sizeof(v));
        obj.add_u64("stamp_mono_ns", v.stamp_mono_ns);
        obj.add_u32("update_seq", v.update_seq);
        obj.add_u32("hal_session_id", v.hal_session_id);
        obj.add_u32("control_epoch", v.control_epoch);
        obj.add_u32("hand_id", v.hand_id);
        obj.add_u32("dof_count", v.dof_count);
        obj.add_u32("status_flags", v.status_flags);
        obj.add_u32("fault_code", v.fault_code);
        obj.add_u32("vendor_error", v.vendor_error);
        obj.add_float("bus_voltage_v", v.bus_voltage_v);
        obj.add_float("max_temp_c", v.max_temp_c);
        obj.add_raw("q", json_float_array(v.q, 16u));
        obj.add_raw("dq", json_float_array(v.dq, 16u));
        obj.add_raw("force", json_float_array(v.force, 16u));
        return obj.str();
    }
    case PodKind::HandCmd: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_hand_cmd_t)))
            break;
        cord_hand_cmd_t v;
        std::memcpy(&v, data, sizeof(v));
        obj.add_u64("stamp_mono_ns", v.stamp_mono_ns);
        obj.add_u32("update_seq", v.update_seq);
        obj.add_u32("hal_session_id", v.hal_session_id);
        obj.add_u32("control_epoch", v.control_epoch);
        obj.add_u32("hand_id", v.hand_id);
        obj.add_u32("dof_count", v.dof_count);
        obj.add_u32("mode", v.mode);
        obj.add_u32("cmd_flags", v.cmd_flags);
        obj.add_u32("gesture_id", v.gesture_id);
        obj.add_u32("active_mask", v.active_mask);
        obj.add_raw("q_des", json_float_array(v.q_des, 16u));
        obj.add_raw("vel_limit", json_float_array(v.vel_limit, 16u));
        obj.add_raw("force_limit", json_float_array(v.force_limit, 16u));
        return obj.str();
    }
    case PodKind::Power: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_power_state_t)))
            break;
        cord_power_state_t v;
        std::memcpy(&v, data, sizeof(v));
        obj.add_u64("stamp_mono_ns", v.stamp_mono_ns);
        obj.add_float("bus_v", v.bus_v);
        obj.add_float("bus_i", v.bus_i);
        obj.add_float("bus_w", v.bus_w);
        obj.add_u32("update_seq", v.update_seq);
        obj.add_u32("hal_session_id", v.hal_session_id);
        obj.add_u32("board_id", v.board_id);
        obj.add_u32("status_flags", v.status_flags);
        obj.add_u32("fault_code", v.fault_code);
        obj.add_u32("rail_enable_mask", v.rail_enable_mask);
        obj.add_u32("rail_known_mask", v.rail_known_mask);
        obj.add_u32("rail_fault_mask", v.rail_fault_mask);
        obj.add_u32("estop_source_mask", v.estop_source_mask);
        obj.add_u32("rail_count", v.rail_count);
        obj.add_u32("temp_count", v.temp_count);
        obj.add_u32("fan_rpm_0", v.fan_rpm_0);
        obj.add_u32("fan_rpm_1", v.fan_rpm_1);
        obj.add_raw("rail_v", json_float_array(v.rail_v, 8u));
        obj.add_raw("rail_i", json_float_array(v.rail_i, 8u));
        obj.add_raw("temp_c", json_float_array(v.temp_c, 8u));
        return obj.str();
    }
    case PodKind::Battery: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_battery_state_t)))
            break;
        cord_battery_state_t v;
        std::memcpy(&v, data, sizeof(v));
        obj.add_u64("stamp_mono_ns", v.stamp_mono_ns);
        obj.add_float("pack_v", v.pack_v);
        obj.add_float("pack_i", v.pack_i);
        obj.add_float("pack_w", v.pack_w);
        obj.add_float("soc_pct", v.soc_pct);
        obj.add_float("soh_pct", v.soh_pct);
        obj.add_float("rem_wh", v.rem_wh);
        obj.add_float("full_wh", v.full_wh);
        obj.add_float("cell_min_v", v.cell_min_v);
        obj.add_float("cell_max_v", v.cell_max_v);
        obj.add_float("temp_min_c", v.temp_min_c);
        obj.add_float("temp_max_c", v.temp_max_c);
        obj.add_float("mos_temp_c", v.mos_temp_c);
        obj.add_u32("update_seq", v.update_seq);
        obj.add_u32("hal_session_id", v.hal_session_id);
        obj.add_u32("battery_id", v.battery_id);
        obj.add_u32("presence_state", v.presence_state);
        obj.add_u32("status_flags", v.status_flags);
        obj.add_u32("fault_code", v.fault_code);
        obj.add_u32("cycle_count", v.cycle_count);
        obj.add_u32("cell_count", v.cell_count);
        obj.add_u32("bms_uptime_s", v.bms_uptime_s);
        obj.add_u32("rx_age_us", v.rx_age_us);
        return obj.str();
    }
    case PodKind::IoBank: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_io_bank_t)))
            break;
        cord_io_bank_t v;
        std::memcpy(&v, data, sizeof(v));
        obj.add_u64("stamp_mono_ns", v.stamp_mono_ns);
        obj.add_u64("digital_bits", v.digital_bits);
        obj.add_u64("digital_valid_mask", v.digital_valid_mask);
        obj.add_u32("update_seq", v.update_seq);
        obj.add_u32("hal_session_id", v.hal_session_id);
        obj.add_u32("bank_id", v.bank_id);
        obj.add_u32("status_flags", v.status_flags);
        obj.add_u32("fault_code", v.fault_code);
        obj.add_u32("digital_count", v.digital_count);
        obj.add_u32("analog_count", v.analog_count);
        obj.add_raw("analog", json_float_array(v.analog, 16u));
        return obj.str();
    }
    case PodKind::Twist: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_twist_cmd_t)))
            break;
        cord_twist_cmd_t v;
        std::memcpy(&v, data, sizeof(v));
        obj.add_u64("stamp_mono_ns", v.stamp_mono_ns);
        obj.add_raw("linear_mps", json_double_array(v.linear_mps, 3u));
        obj.add_raw("angular_rad_s", json_double_array(v.angular_rad_s, 3u));
        obj.add_u32("update_seq", v.update_seq);
        obj.add_u32("hal_session_id", v.hal_session_id);
        obj.add_u32("control_epoch", v.control_epoch);
        obj.add_u32("source_id", v.source_id);
        obj.add_u32("priority", v.priority);
        obj.add_u32("cmd_flags", v.cmd_flags);
        obj.add_u32("timeout_ms", v.timeout_ms);
        obj.add_u32("frame_id_hash_lo", v.frame_id_hash_lo);
        obj.add_u32("frame_id_hash_hi", v.frame_id_hash_hi);
        obj.add_u32("reserved0", v.reserved0);
        return obj.str();
    }
    case PodKind::ActionChunk: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_action_chunk_hdr_t)))
            break;
        cord_action_chunk_hdr_t v;
        std::memcpy(&v, data, sizeof(v));
        obj.add_u64("stamp_mono_ns", v.stamp_mono_ns);
        obj.add_u64("target_start_mono_ns", v.target_start_mono_ns);
        obj.add_u32("update_seq", v.update_seq);
        obj.add_u32("hal_session_id", v.hal_session_id);
        obj.add_u32("control_epoch", v.control_epoch);
        obj.add_u32("source_id", v.source_id);
        obj.add_u32("horizon_len", v.horizon_len);
        obj.add_u32("max_horizon", v.max_horizon);
        obj.add_u32("dof_count", v.dof_count);
        obj.add_u32("step_dt_us", v.step_dt_us);
        obj.add_u32("step_format", v.step_format);
        obj.add_u32("step_stride_bytes", v.step_stride_bytes);
        obj.add_u32("cmd_flags", v.cmd_flags);
        obj.add_u32("start_offset_us", v.start_offset_us);
        obj.add_u32("ref_state_seq", v.ref_state_seq);
        return obj.str();
    }
    case PodKind::Blob:
    case PodKind::Raw:
        break;
    }
    obj.add_string("error", "truncated");
    return obj.str();
}

const char* blob_encoding_name(uint32_t media_kind) {
    switch (media_kind) {
    case CORD_MEDIA_IMAGE:
        return "image";
    case CORD_MEDIA_DEPTH:
        return "depth";
    case CORD_MEDIA_POINTCLOUD:
        return "pointcloud";
    case CORD_MEDIA_TACTILE:
        return "tactile";
    case CORD_MEDIA_AUDIO:
        return "audio";
    case CORD_MEDIA_UNKNOWN:
        return "unknown";
    default:
        return "unknown";
    }
}

std::string blob_json(const uint8_t* data, uint32_t bytes) {
    JsonObject root;
    root.add_string("kind", "blob");
    if (bytes < static_cast<uint32_t>(sizeof(cord_blob_hdr_t))) {
        root.add_string("error", "truncated");
        return root.str();
    }
    cord_blob_hdr_t v;
    std::memcpy(&v, data, sizeof(v));
    JsonObject blob;
    blob.add_u64("stamp_mono_ns", v.stamp_mono_ns);
    blob.add_u64("hw_stamp_ns", v.hw_stamp_ns);
    blob.add_u32("frame_seq", v.frame_seq);
    blob.add_u32("hal_session_id", v.hal_session_id);
    blob.add_u32("payload_bytes", v.payload_bytes);
    blob.add_u32("payload_crc32c", v.payload_crc32c);
    blob.add_u32("media_kind", v.media_kind);
    blob.add_string("encoding", blob_encoding_name(v.media_kind));
    blob.add_u32("format", v.format);
    blob.add_u32("width", v.width);
    blob.add_u32("height", v.height);
    blob.add_u32("stride_bytes", v.stride_bytes);
    blob.add_u32("sensor_id", v.sensor_id);
    blob.add_u32("flags", v.flags);
    blob.add_u32("frame_id_hash_lo", v.frame_id_hash_lo);
    blob.add_u32("frame_id_hash_hi", v.frame_id_hash_hi);
    root.add_raw("blob", blob.str());
    return root.str();
}

std::string blob_text(const uint8_t* data, uint32_t bytes) {
    if (bytes < static_cast<uint32_t>(sizeof(cord_blob_hdr_t))) {
        return "kind=blob error=truncated";
    }
    cord_blob_hdr_t v;
    std::memcpy(&v, data, sizeof(v));
    std::string out = "kind=blob";
    tf(out, "seq", std::to_string(v.frame_seq));
    tf(out, "stamp_ns", std::to_string(v.stamp_mono_ns));
    tf(out, "session", std::to_string(v.hal_session_id));
    tf(out, "width", std::to_string(v.width));
    tf(out, "height", std::to_string(v.height));
    tf(out, "encoding", blob_encoding_name(v.media_kind));
    tf(out, "media_kind", std::to_string(v.media_kind));
    tf(out, "format", std::to_string(v.format));
    tf(out, "stride_bytes", std::to_string(v.stride_bytes));
    tf(out, "payload_bytes", std::to_string(v.payload_bytes));
    tf(out, "crc32c", std::to_string(v.payload_crc32c));
    tf(out, "sensor_id", std::to_string(v.sensor_id));
    return out;
}

uint64_t fnv1a64(const uint8_t* data, uint32_t bytes) {
    uint64_t hash = 1469598103934665603ULL;
    for (uint32_t i = 0u; i < bytes; ++i) {
        hash ^= static_cast<uint64_t>(data[i]);
        hash *= 1099511628211ULL;
    }
    return hash;
}

std::string hex_u64(uint64_t value) {
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%016llx", static_cast<unsigned long long>(value));
    return std::string(buffer);
}

std::string raw_json(const uint8_t* data, uint32_t bytes) {
    JsonObject root;
    root.add_string("kind", "raw");
    root.add_u32("bytes", bytes);
    root.add_string("hash", hex_u64(fnv1a64(data, bytes)));
    return root.str();
}

std::string raw_text(const uint8_t* data, uint32_t bytes) {
    std::string out = "kind=raw";
    tf(out, "bytes", std::to_string(bytes));
    tf(out, "hash", hex_u64(fnv1a64(data, bytes)));
    return out;
}

const std::string* slot_name_at(const PodDecodeRequest& request, uint32_t slot_index) {
    if (request.slot_names == nullptr || static_cast<size_t>(slot_index) >= request.slot_names->size()) {
        return nullptr;
    }
    const std::string& name = (*request.slot_names)[static_cast<size_t>(slot_index)];
    return name.empty() ? nullptr : &name;
}

std::string slot_text(PodKind kind, const uint8_t* data, uint32_t bytes, uint32_t slot_index,
                      const std::string* slot_name) {
    std::string out = "slot=" + std::to_string(slot_index);
    if (slot_name != nullptr && !slot_name->empty())
        tf(out, "name", *slot_name);
    tf(out, "kind", pod_kind_name(kind));
    switch (kind) {
    case PodKind::JointState: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_joint_state_t)))
            break;
        cord_joint_state_t v;
        std::memcpy(&v, data, sizeof(v));
        tf(out, "stamp_ns", std::to_string(v.stamp_mono_ns));
        tf(out, "q", text_double(v.q));
        tf(out, "dq", text_double(v.dq));
        tf(out, "ddq", text_double(v.ddq));
        tf(out, "tau", text_double(v.tau));
        tf(out, "q_motor", text_double(v.q_motor));
        tf(out, "dq_motor", text_double(v.dq_motor));
        tf(out, "tau_motor", text_double(v.tau_motor));
        tf(out, "seq", std::to_string(v.update_seq));
        tf(out, "session", std::to_string(v.hal_session_id));
        tf(out, "joint_id", std::to_string(v.joint_id));
        tf(out, "flags", std::to_string(v.state_flags));
        tf(out, "mode", std::to_string(v.mode_actual));
        tf(out, "fault", std::to_string(v.fault_code));
        tf(out, "motor_temp_c", text_float(v.motor_temp_c));
        tf(out, "bus_voltage_v", text_float(v.bus_voltage_v));
        tf(out, "phase_current_a", text_float(v.phase_current_a));
        return out;
    }
    case PodKind::JointCmd: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_joint_cmd_t)))
            break;
        cord_joint_cmd_t v;
        std::memcpy(&v, data, sizeof(v));
        tf(out, "stamp_ns", std::to_string(v.stamp_mono_ns));
        tf(out, "q_des", text_double(v.q_des));
        tf(out, "dq_des", text_double(v.dq_des));
        tf(out, "tau_ff", text_double(v.tau_ff));
        tf(out, "kp", text_double(v.kp));
        tf(out, "kd", text_double(v.kd));
        tf(out, "torque_limit", text_double(v.torque_limit));
        tf(out, "vel_limit", text_double(v.vel_limit));
        tf(out, "seq", std::to_string(v.update_seq));
        tf(out, "session", std::to_string(v.hal_session_id));
        tf(out, "joint_id", std::to_string(v.joint_id));
        tf(out, "mode", std::to_string(v.mode));
        tf(out, "flags", std::to_string(v.cmd_flags));
        tf(out, "max_pos_step", text_float(v.max_pos_step));
        return out;
    }
    case PodKind::Imu: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_imu_t)))
            break;
        cord_imu_t v;
        std::memcpy(&v, data, sizeof(v));
        tf(out, "stamp_ns", std::to_string(v.stamp_mono_ns));
        tf(out, "quat", text_double_array(v.quat, 4u));
        tf(out, "gyro", text_double_array(v.gyro, 3u));
        tf(out, "accel", text_double_array(v.accel, 3u));
        tf(out, "seq", std::to_string(v.update_seq));
        tf(out, "session", std::to_string(v.hal_session_id));
        tf(out, "sensor_id", std::to_string(v.sensor_id));
        tf(out, "flags", std::to_string(v.status_flags));
        tf(out, "temp_c", text_float(v.temp_c));
        tf(out, "mag", text_float_array(v.mag, 3u));
        return out;
    }
    case PodKind::Ft: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_ft_sensor_t)))
            break;
        cord_ft_sensor_t v;
        std::memcpy(&v, data, sizeof(v));
        tf(out, "stamp_ns", std::to_string(v.stamp_mono_ns));
        tf(out, "force", text_double_array(v.force, 3u));
        tf(out, "torque", text_double_array(v.torque, 3u));
        tf(out, "hw_stamp_ns", std::to_string(v.hw_stamp_ns));
        tf(out, "seq", std::to_string(v.update_seq));
        tf(out, "session", std::to_string(v.hal_session_id));
        tf(out, "sensor_id", std::to_string(v.sensor_id));
        tf(out, "flags", std::to_string(v.status_flags));
        tf(out, "temp_c", text_float(v.temp_c));
        tf(out, "raw_bridge", text_float_array(v.raw_bridge, 6u));
        return out;
    }
    case PodKind::HandState: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_hand_state_t)))
            break;
        cord_hand_state_t v;
        std::memcpy(&v, data, sizeof(v));
        tf(out, "stamp_ns", std::to_string(v.stamp_mono_ns));
        tf(out, "seq", std::to_string(v.update_seq));
        tf(out, "session", std::to_string(v.hal_session_id));
        tf(out, "hand_id", std::to_string(v.hand_id));
        tf(out, "dof", std::to_string(v.dof_count));
        tf(out, "flags", std::to_string(v.status_flags));
        tf(out, "fault", std::to_string(v.fault_code));
        tf(out, "bus_voltage_v", text_float(v.bus_voltage_v));
        tf(out, "max_temp_c", text_float(v.max_temp_c));
        tf(out, "q", text_float_array(v.q, 16u));
        tf(out, "dq", text_float_array(v.dq, 16u));
        tf(out, "force", text_float_array(v.force, 16u));
        return out;
    }
    case PodKind::HandCmd: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_hand_cmd_t)))
            break;
        cord_hand_cmd_t v;
        std::memcpy(&v, data, sizeof(v));
        tf(out, "stamp_ns", std::to_string(v.stamp_mono_ns));
        tf(out, "seq", std::to_string(v.update_seq));
        tf(out, "session", std::to_string(v.hal_session_id));
        tf(out, "hand_id", std::to_string(v.hand_id));
        tf(out, "dof", std::to_string(v.dof_count));
        tf(out, "mode", std::to_string(v.mode));
        tf(out, "flags", std::to_string(v.cmd_flags));
        tf(out, "gesture_id", std::to_string(v.gesture_id));
        tf(out, "active_mask", std::to_string(v.active_mask));
        tf(out, "q_des", text_float_array(v.q_des, 16u));
        tf(out, "vel_limit", text_float_array(v.vel_limit, 16u));
        tf(out, "force_limit", text_float_array(v.force_limit, 16u));
        return out;
    }
    case PodKind::Power: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_power_state_t)))
            break;
        cord_power_state_t v;
        std::memcpy(&v, data, sizeof(v));
        tf(out, "stamp_ns", std::to_string(v.stamp_mono_ns));
        tf(out, "bus_v", text_float(v.bus_v));
        tf(out, "bus_i", text_float(v.bus_i));
        tf(out, "bus_w", text_float(v.bus_w));
        tf(out, "seq", std::to_string(v.update_seq));
        tf(out, "session", std::to_string(v.hal_session_id));
        tf(out, "board_id", std::to_string(v.board_id));
        tf(out, "flags", std::to_string(v.status_flags));
        tf(out, "fault", std::to_string(v.fault_code));
        tf(out, "rail_enable_mask", std::to_string(v.rail_enable_mask));
        tf(out, "rail_fault_mask", std::to_string(v.rail_fault_mask));
        tf(out, "fan_rpm", std::to_string(v.fan_rpm_0) + "/" + std::to_string(v.fan_rpm_1));
        tf(out, "rail_v", text_float_array(v.rail_v, 8u));
        tf(out, "rail_i", text_float_array(v.rail_i, 8u));
        tf(out, "temp_c", text_float_array(v.temp_c, 8u));
        return out;
    }
    case PodKind::Battery: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_battery_state_t)))
            break;
        cord_battery_state_t v;
        std::memcpy(&v, data, sizeof(v));
        tf(out, "stamp_ns", std::to_string(v.stamp_mono_ns));
        tf(out, "pack_v", text_float(v.pack_v));
        tf(out, "pack_i", text_float(v.pack_i));
        tf(out, "pack_w", text_float(v.pack_w));
        tf(out, "soc_pct", text_float(v.soc_pct));
        tf(out, "soh_pct", text_float(v.soh_pct));
        tf(out, "rem_wh", text_float(v.rem_wh));
        tf(out, "full_wh", text_float(v.full_wh));
        tf(out, "cell_min_v", text_float(v.cell_min_v));
        tf(out, "cell_max_v", text_float(v.cell_max_v));
        tf(out, "temp_min_c", text_float(v.temp_min_c));
        tf(out, "temp_max_c", text_float(v.temp_max_c));
        tf(out, "mos_temp_c", text_float(v.mos_temp_c));
        tf(out, "seq", std::to_string(v.update_seq));
        tf(out, "session", std::to_string(v.hal_session_id));
        tf(out, "battery_id", std::to_string(v.battery_id));
        tf(out, "flags", std::to_string(v.status_flags));
        tf(out, "fault", std::to_string(v.fault_code));
        return out;
    }
    case PodKind::IoBank: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_io_bank_t)))
            break;
        cord_io_bank_t v;
        std::memcpy(&v, data, sizeof(v));
        tf(out, "stamp_ns", std::to_string(v.stamp_mono_ns));
        tf(out, "digital_bits", std::to_string(v.digital_bits));
        tf(out, "digital_valid_mask", std::to_string(v.digital_valid_mask));
        tf(out, "seq", std::to_string(v.update_seq));
        tf(out, "session", std::to_string(v.hal_session_id));
        tf(out, "bank_id", std::to_string(v.bank_id));
        tf(out, "flags", std::to_string(v.status_flags));
        tf(out, "fault", std::to_string(v.fault_code));
        tf(out, "analog", text_float_array(v.analog, 16u));
        return out;
    }
    case PodKind::Twist: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_twist_cmd_t)))
            break;
        cord_twist_cmd_t v;
        std::memcpy(&v, data, sizeof(v));
        tf(out, "stamp_ns", std::to_string(v.stamp_mono_ns));
        tf(out, "linear_mps", text_double_array(v.linear_mps, 3u));
        tf(out, "angular_rad_s", text_double_array(v.angular_rad_s, 3u));
        tf(out, "seq", std::to_string(v.update_seq));
        tf(out, "session", std::to_string(v.hal_session_id));
        tf(out, "source_id", std::to_string(v.source_id));
        tf(out, "flags", std::to_string(v.cmd_flags));
        return out;
    }
    case PodKind::ActionChunk: {
        if (bytes < static_cast<uint32_t>(sizeof(cord_action_chunk_hdr_t)))
            break;
        cord_action_chunk_hdr_t v;
        std::memcpy(&v, data, sizeof(v));
        tf(out, "stamp_ns", std::to_string(v.stamp_mono_ns));
        tf(out, "target_start_ns", std::to_string(v.target_start_mono_ns));
        tf(out, "seq", std::to_string(v.update_seq));
        tf(out, "session", std::to_string(v.hal_session_id));
        tf(out, "horizon_len", std::to_string(v.horizon_len));
        tf(out, "max_horizon", std::to_string(v.max_horizon));
        tf(out, "dof_count", std::to_string(v.dof_count));
        tf(out, "step_dt_us", std::to_string(v.step_dt_us));
        tf(out, "step_format", std::to_string(v.step_format));
        tf(out, "step_stride_bytes", std::to_string(v.step_stride_bytes));
        return out;
    }
    case PodKind::Blob:
    case PodKind::Raw:
        break;
    }
    tf(out, "error", "truncated");
    return out;
}

}  // namespace

PodKind detect_pod_kind(const std::string& channel_name, uint32_t slot_stride_bytes,
                        const std::string& slot_type) {
    if (!slot_type.empty()) {
        const PodKind hinted = kind_from_slot_type(slot_type);
        if (hinted != PodKind::Raw && stride_matches(hinted, slot_stride_bytes)) {
            return hinted;
        }
    }
    const PodKind from_path = detect_from_path(channel_name, slot_stride_bytes);
    if (from_path != PodKind::Raw && stride_matches(from_path, slot_stride_bytes)) {
        return from_path;
    }
    return PodKind::Raw;
}

const char* pod_kind_name(PodKind kind) {
    switch (kind) {
    case PodKind::JointState:
        return "joint_state";
    case PodKind::JointCmd:
        return "joint_cmd";
    case PodKind::Imu:
        return "imu";
    case PodKind::Ft:
        return "ft";
    case PodKind::HandState:
        return "hand_state";
    case PodKind::HandCmd:
        return "hand_cmd";
    case PodKind::Power:
        return "power";
    case PodKind::Battery:
        return "battery";
    case PodKind::IoBank:
        return "io_bank";
    case PodKind::Twist:
        return "twist";
    case PodKind::ActionChunk:
        return "action_chunk";
    case PodKind::Blob:
        return "blob";
    case PodKind::Raw:
    default:
        return "raw";
    }
}

bool parse_pod_kind(const std::string& text, PodKind& out) {
    if (text == "raw") {
        out = PodKind::Raw;
        return true;
    }
    if (text == "joint_state" || text == "cord_joint_state_t") {
        out = PodKind::JointState;
        return true;
    }
    if (text == "joint_cmd" || text == "cord_joint_cmd_t") {
        out = PodKind::JointCmd;
        return true;
    }
    if (text == "imu" || text == "cord_imu_t") {
        out = PodKind::Imu;
        return true;
    }
    if (text == "ft" || text == "ft_sensor" || text == "cord_ft_sensor_t") {
        out = PodKind::Ft;
        return true;
    }
    if (text == "hand_state" || text == "cord_hand_state_t") {
        out = PodKind::HandState;
        return true;
    }
    if (text == "hand_cmd" || text == "cord_hand_cmd_t") {
        out = PodKind::HandCmd;
        return true;
    }
    if (text == "power" || text == "power_state" || text == "cord_power_state_t") {
        out = PodKind::Power;
        return true;
    }
    if (text == "battery" || text == "cord_battery_state_t") {
        out = PodKind::Battery;
        return true;
    }
    if (text == "io_bank" || text == "cord_io_bank_t") {
        out = PodKind::IoBank;
        return true;
    }
    if (text == "twist" || text == "twist_cmd" || text == "cord_twist_cmd_t") {
        out = PodKind::Twist;
        return true;
    }
    if (text == "action_chunk" || text == "cord_action_chunk_hdr_t") {
        out = PodKind::ActionChunk;
        return true;
    }
    if (text == "blob" || text == "image_blob" || text == "cord_blob_hdr_t") {
        out = PodKind::Blob;
        return true;
    }
    return false;
}

uint32_t pod_kind_min_bytes(PodKind kind) {
    switch (kind) {
    case PodKind::JointState:
        return static_cast<uint32_t>(sizeof(cord_joint_state_t));
    case PodKind::JointCmd:
        return static_cast<uint32_t>(sizeof(cord_joint_cmd_t));
    case PodKind::Imu:
        return static_cast<uint32_t>(sizeof(cord_imu_t));
    case PodKind::Ft:
        return static_cast<uint32_t>(sizeof(cord_ft_sensor_t));
    case PodKind::HandState:
        return static_cast<uint32_t>(sizeof(cord_hand_state_t));
    case PodKind::HandCmd:
        return static_cast<uint32_t>(sizeof(cord_hand_cmd_t));
    case PodKind::Power:
        return static_cast<uint32_t>(sizeof(cord_power_state_t));
    case PodKind::Battery:
        return static_cast<uint32_t>(sizeof(cord_battery_state_t));
    case PodKind::IoBank:
        return static_cast<uint32_t>(sizeof(cord_io_bank_t));
    case PodKind::Twist:
        return static_cast<uint32_t>(sizeof(cord_twist_cmd_t));
    case PodKind::ActionChunk:
        return static_cast<uint32_t>(sizeof(cord_action_chunk_hdr_t));
    case PodKind::Blob:
        return static_cast<uint32_t>(sizeof(cord_blob_hdr_t));
    case PodKind::Raw:
    default:
        return 0u;
    }
}

std::string format_pod_json(const PodDecodeRequest& request, const uint8_t* data, uint32_t bytes) {
    if (request.kind == PodKind::Raw)
        return raw_json(data, bytes);
    if (request.kind == PodKind::Blob)
        return blob_json(data, bytes);
    uint32_t stride = request.slot_stride_bytes;
    if (stride == 0u)
        stride = pod_kind_min_bytes(request.kind);
    uint32_t slot_count = request.slot_count;
    if (slot_count == 0u && stride > 0u)
        slot_count = bytes / stride;
    if (request.slot_filter >= 0 && static_cast<uint64_t>(request.slot_filter) >= slot_count) {
        JsonObject root;
        root.add_string("kind", pod_kind_name(request.kind));
        root.add_string("error", "slot_out_of_range");
        return root.str();
    }
    std::string slots_body;
    uint32_t first = 0u;
    uint32_t last = slot_count;
    if (request.slot_filter >= 0) {
        first = static_cast<uint32_t>(request.slot_filter);
        last = first + 1u;
    }
    for (uint32_t slot = first; slot < last; ++slot) {
        if (slot > first)
            slots_body.push_back(',');
        const uint64_t offset = static_cast<uint64_t>(slot) * static_cast<uint64_t>(stride);
        if (offset >= bytes || static_cast<uint64_t>(bytes) - offset < pod_kind_min_bytes(request.kind)) {
            JsonObject slot_obj;
            add_slot_identity(slot_obj, slot, slot_name_at(request, slot));
            slot_obj.add_string("error", "truncated");
            slots_body += slot_obj.str();
            continue;
        }
        slots_body += slot_json(request.kind, data + offset,
                                static_cast<uint32_t>(static_cast<uint64_t>(bytes) - offset), slot,
                                slot_name_at(request, slot));
    }
    JsonObject root;
    root.add_string("kind", pod_kind_name(request.kind));
    root.add_u32("slot_count", slot_count);
    root.add_raw("slots", "[" + slots_body + "]");
    return root.str();
}

std::string format_pod_text(const PodDecodeRequest& request, const uint8_t* data, uint32_t bytes) {
    if (request.kind == PodKind::Raw)
        return raw_text(data, bytes);
    if (request.kind == PodKind::Blob)
        return blob_text(data, bytes);
    uint32_t stride = request.slot_stride_bytes;
    if (stride == 0u)
        stride = pod_kind_min_bytes(request.kind);
    uint32_t slot_count = request.slot_count;
    if (slot_count == 0u && stride > 0u)
        slot_count = bytes / stride;
    if (request.slot_filter >= 0 && static_cast<uint64_t>(request.slot_filter) >= slot_count) {
        return "kind=" + std::string(pod_kind_name(request.kind)) + " error=slot_out_of_range";
    }
    std::string out;
    uint32_t first = 0u;
    uint32_t last = slot_count;
    if (request.slot_filter >= 0) {
        first = static_cast<uint32_t>(request.slot_filter);
        last = first + 1u;
    }
    for (uint32_t slot = first; slot < last; ++slot) {
        if (slot > first)
            out.push_back('\n');
        const uint64_t offset = static_cast<uint64_t>(slot) * static_cast<uint64_t>(stride);
        if (offset >= bytes || static_cast<uint64_t>(bytes) - offset < pod_kind_min_bytes(request.kind)) {
            out += "slot=" + std::to_string(slot);
            tf(out, "kind", pod_kind_name(request.kind));
            tf(out, "error", "truncated");
            continue;
        }
        out += slot_text(request.kind, data + offset,
                         static_cast<uint32_t>(static_cast<uint64_t>(bytes) - offset), slot,
                         slot_name_at(request, slot));
    }
    return out;
}

}  // namespace cord::tools
