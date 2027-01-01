/**
 * @file rdt_loader.cpp
 * @brief resolved_rdt.json、calibration.json 解析校验与 CRC32C 原子落盘实现。
 *
 * 唯一职责：内部自包含轻量 JSON 解析/规范化序列化、CRC32C Castagnoli 校验、
 * 标定损坏封锁判定、5 步断电原子写，以及域内物理轴规格推导。
 * 不链接任何第三方库，不承载控制循环与安全裁决。
 */

#include "rdt_loader.hpp"

#include "fs_atomic.hpp"

#include <cord/hal/driver.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <limits>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <fcntl.h>
#include <unistd.h>
#include <vector>

namespace cord::hald {

using json::Type;
using json::Value;

namespace {

constexpr std::size_t kMaxJsonFileBytes = 16u * 1024u * 1024u;
constexpr std::size_t kMaxCalibrationFileBytes = 4u * 1024u * 1024u;
constexpr uint32_t kMaxJsonDepth = 32u;

/* ---------- JSON 解析器（冷路径递归下降，严格深度与长度上界） ---------- */

class JsonParser {
public:
    JsonParser(const std::string& text, std::string* error) : text_(text), error_(error) {}

    bool parse(Value& out) {
        skip_ws();
        if (!parse_value(out, 0u)) {
            return false;
        }
        skip_ws();
        if (pos_ != text_.size()) {
            set_error("JSON 尾部存在多余字节");
            return false;
        }
        return true;
    }

private:
    void set_error(const char* msg) {
        if (error_ != nullptr && error_->empty()) {
            *error_ = msg;
        }
    }

    void skip_ws() {
        while (pos_ < text_.size()) {
            const char c = text_[pos_];
            if (c == ' ' || c == '\t' || c == '\n' || c == '\r') {
                ++pos_;
            } else {
                break;
            }
        }
    }

    bool parse_value(Value& out, uint32_t depth) {
        if (depth > kMaxJsonDepth) {
            set_error("JSON 嵌套超过上限");
            return false;
        }
        skip_ws();
        if (pos_ >= text_.size()) {
            set_error("JSON 意外提前结束");
            return false;
        }
        const char c = text_[pos_];
        if (c == '{') {
            return parse_object(out, depth);
        }
        if (c == '[') {
            return parse_array(out, depth);
        }
        if (c == '"') {
            out.type = Type::kString;
            return parse_string(out.string_value);
        }
        if (c == 't' && text_.compare(pos_, 4u, "true") == 0) {
            pos_ += 4u;
            out.type = Type::kBool;
            out.bool_value = true;
            return true;
        }
        if (c == 'f' && text_.compare(pos_, 5u, "false") == 0) {
            pos_ += 5u;
            out.type = Type::kBool;
            out.bool_value = false;
            return true;
        }
        if (c == 'n' && text_.compare(pos_, 4u, "null") == 0) {
            pos_ += 4u;
            out.type = Type::kNull;
            return true;
        }
        if (c == '-' || (c >= '0' && c <= '9')) {
            return parse_number(out);
        }
        set_error("JSON 遇到非法字符");
        return false;
    }

    bool parse_object(Value& out, uint32_t depth) {
        out.type = Type::kObject;
        out.object.clear();
        ++pos_;
        skip_ws();
        if (pos_ < text_.size() && text_[pos_] == '}') {
            ++pos_;
            return true;
        }
        for (;;) {
            skip_ws();
            if (pos_ >= text_.size() || text_[pos_] != '"') {
                set_error("JSON 对象键必须为字符串");
                return false;
            }
            std::string key;
            if (!parse_string(key)) {
                return false;
            }
            skip_ws();
            if (pos_ >= text_.size() || text_[pos_] != ':') {
                set_error("JSON 对象缺少冒号");
                return false;
            }
            ++pos_;
            Value child;
            if (!parse_value(child, depth + 1u)) {
                return false;
            }
            out.object.emplace_back(std::move(key), std::move(child));
            skip_ws();
            if (pos_ >= text_.size()) {
                set_error("JSON 对象未闭合");
                return false;
            }
            if (text_[pos_] == ',') {
                ++pos_;
                continue;
            }
            if (text_[pos_] == '}') {
                ++pos_;
                return true;
            }
            set_error("JSON 对象缺少逗号或右花括号");
            return false;
        }
    }

    bool parse_array(Value& out, uint32_t depth) {
        out.type = Type::kArray;
        out.array.clear();
        ++pos_;
        skip_ws();
        if (pos_ < text_.size() && text_[pos_] == ']') {
            ++pos_;
            return true;
        }
        for (;;) {
            Value child;
            if (!parse_value(child, depth + 1u)) {
                return false;
            }
            out.array.push_back(std::move(child));
            skip_ws();
            if (pos_ >= text_.size()) {
                set_error("JSON 数组未闭合");
                return false;
            }
            if (text_[pos_] == ',') {
                ++pos_;
                continue;
            }
            if (text_[pos_] == ']') {
                ++pos_;
                return true;
            }
            set_error("JSON 数组缺少逗号或右方括号");
            return false;
        }
    }

    static int hex_digit(char c) {
        if (c >= '0' && c <= '9') {
            return c - '0';
        }
        if (c >= 'a' && c <= 'f') {
            return 10 + (c - 'a');
        }
        if (c >= 'A' && c <= 'F') {
            return 10 + (c - 'A');
        }
        return -1;
    }

    bool parse_string(std::string& out) {
        if (pos_ >= text_.size() || text_[pos_] != '"') {
            set_error("JSON 期望字符串");
            return false;
        }
        ++pos_;
        out.clear();
        while (pos_ < text_.size()) {
            char c = text_[pos_++];
            if (c == '"') {
                return true;
            }
            if (static_cast<unsigned char>(c) < 0x20u) {
                set_error("JSON 字符串含未转义控制字符");
                return false;
            }
            if (c != '\\') {
                out.push_back(c);
                continue;
            }
            if (pos_ >= text_.size()) {
                set_error("JSON 转义不完整");
                return false;
            }
            char esc = text_[pos_++];
            switch (esc) {
                case '"': out.push_back('"'); break;
                case '\\': out.push_back('\\'); break;
                case '/': out.push_back('/'); break;
                case 'b': out.push_back('\b'); break;
                case 'f': out.push_back('\f'); break;
                case 'n': out.push_back('\n'); break;
                case 'r': out.push_back('\r'); break;
                case 't': out.push_back('\t'); break;
                case 'u': {
                    if (pos_ + 4u > text_.size()) {
                        set_error("JSON \\u 转义长度不足");
                        return false;
                    }
                    uint32_t code = 0u;
                    for (uint32_t i = 0u; i < 4u; ++i) {
                        const int hv = hex_digit(text_[pos_ + i]);
                        if (hv < 0) {
                            set_error("JSON \\u 转义含非法十六进制");
                            return false;
                        }
                        code = (code << 4) | static_cast<uint32_t>(hv);
                    }
                    pos_ += 4u;
                    if (code <= 0x7Fu) {
                        out.push_back(static_cast<char>(code));
                    } else if (code <= 0x7FFu) {
                        out.push_back(static_cast<char>(0xC0u | (code >> 6)));
                        out.push_back(static_cast<char>(0x80u | (code & 0x3Fu)));
                    } else {
                        out.push_back(static_cast<char>(0xE0u | (code >> 12)));
                        out.push_back(static_cast<char>(0x80u | ((code >> 6) & 0x3Fu)));
                        out.push_back(static_cast<char>(0x80u | (code & 0x3Fu)));
                    }
                    break;
                }
                default: set_error("JSON 未知转义序列"); return false;
            }
        }
        set_error("JSON 字符串未闭合");
        return false;
    }

    bool parse_number(Value& out) {
        const std::size_t start = pos_;
        if (text_[pos_] == '-') {
            ++pos_;
        }
        if (pos_ >= text_.size()) {
            set_error("JSON 数字非法");
            return false;
        }
        if (text_[pos_] == '0') {
            ++pos_;
        } else if (text_[pos_] >= '1' && text_[pos_] <= '9') {
            while (pos_ < text_.size() && text_[pos_] >= '0' && text_[pos_] <= '9') {
                ++pos_;
            }
        } else {
            set_error("JSON 数字无有效数字部分");
            return false;
        }
        bool is_integer_text = true;
        if (pos_ < text_.size() && text_[pos_] == '.') {
            is_integer_text = false;
            ++pos_;
            if (pos_ >= text_.size() || text_[pos_] < '0' || text_[pos_] > '9') {
                set_error("JSON 小数部分非法");
                return false;
            }
            while (pos_ < text_.size() && text_[pos_] >= '0' && text_[pos_] <= '9') {
                ++pos_;
            }
        }
        if (pos_ < text_.size() && (text_[pos_] == 'e' || text_[pos_] == 'E')) {
            is_integer_text = false;
            ++pos_;
            if (pos_ < text_.size() && (text_[pos_] == '+' || text_[pos_] == '-')) {
                ++pos_;
            }
            if (pos_ >= text_.size() || text_[pos_] < '0' || text_[pos_] > '9') {
                set_error("JSON 指数部分非法");
                return false;
            }
            while (pos_ < text_.size() && text_[pos_] >= '0' && text_[pos_] <= '9') {
                ++pos_;
            }
        }
        out.type = Type::kNumber;
        out.raw_number = text_.substr(start, pos_ - start);
        char* end_ptr = nullptr;
        errno = 0;
        out.number_value = std::strtod(out.raw_number.c_str(), &end_ptr);
        if (end_ptr == nullptr || *end_ptr != '\0') {
            set_error("JSON 数字解析失败");
            return false;
        }
        out.number_is_integer = false;
        if (is_integer_text) {
            errno = 0;
            char* int_end = nullptr;
            const long long parsed = std::strtoll(out.raw_number.c_str(), &int_end, 10);
            if (errno == 0 && int_end != nullptr && *int_end == '\0') {
                out.int_value = static_cast<int64_t>(parsed);
                out.number_is_integer = true;
            }
        }
        return true;
    }

    const std::string& text_;
    std::string* error_;
    std::size_t pos_ = 0u;
};

std::string format_double(double value) {
    if (value == 0.0) {
        return "0";
    }
    char buf[64];
    const int n = std::snprintf(buf, sizeof(buf), "%.17g", value);
    if (n <= 0) {
        return "0";
    }
    return std::string(buf);
}

std::string serialize_value(const Value& value, const std::string& omit_top_key, bool is_top) {
    switch (value.type) {
        case Type::kNull:
            return "null";
        case Type::kBool:
            return value.bool_value ? "true" : "false";
        case Type::kNumber:
            if (!value.raw_number.empty()) {
                return value.raw_number;
            }
            if (value.number_is_integer) {
                return std::to_string(value.int_value);
            }
            return format_double(value.number_value);
        case Type::kString:
            return "\"" + json::escape_string(value.string_value) + "\"";
        case Type::kArray: {
            std::string out = "[";
            for (std::size_t i = 0u; i < value.array.size(); ++i) {
                if (i != 0u) {
                    out.push_back(',');
                }
                out += serialize_value(value.array[i], {}, false);
            }
            out.push_back(']');
            return out;
        }
        case Type::kObject: {
            std::vector<const std::pair<std::string, Value>*> ordered;
            ordered.reserve(value.object.size());
            for (const auto& kv : value.object) {
                if (is_top && !omit_top_key.empty() && kv.first == omit_top_key) {
                    continue;
                }
                ordered.push_back(&kv);
            }
            for (std::size_t i = 1u; i < ordered.size(); ++i) {
                std::size_t j = i;
                while (j > 0u && ordered[j - 1u]->first > ordered[j]->first) {
                    const auto* tmp = ordered[j - 1u];
                    ordered[j - 1u] = ordered[j];
                    ordered[j] = tmp;
                    --j;
                }
            }
            std::string out = "{";
            for (std::size_t i = 0u; i < ordered.size(); ++i) {
                if (i != 0u) {
                    out.push_back(',');
                }
                out += "\"" + json::escape_string(ordered[i]->first) + "\":";
                out += serialize_value(ordered[i]->second, {}, false);
            }
            out.push_back('}');
            return out;
        }
    }
    return "null";
}

uint64_t parse_u64_text(const std::string& raw, uint64_t fallback) {
    if (raw.empty()) {
        return fallback;
    }
    errno = 0;
    char* end_ptr = nullptr;
    const unsigned long long parsed = std::strtoull(raw.c_str(), &end_ptr, 10);
    if (errno != 0 || end_ptr == nullptr || *end_ptr != '\0') {
        return fallback;
    }
    return static_cast<uint64_t>(parsed);
}

uint64_t hex_to_u64(const std::string& text, uint64_t fallback) {
    if (text.empty()) {
        return fallback;
    }
    errno = 0;
    char* end_ptr = nullptr;
    const unsigned long long parsed = std::strtoull(text.c_str(), &end_ptr, 16);
    if (errno != 0 || end_ptr == nullptr || *end_ptr != '\0') {
        return fallback;
    }
    return static_cast<uint64_t>(parsed);
}

/* ---------- 标定文件读取与校验 ---------- */

bool read_file_limited(const std::string& path, std::size_t max_bytes, std::string& out, std::string* error) {
    std::ifstream file(path, std::ios::binary);
    if (!file.is_open()) {
        if (error != nullptr) {
            *error = "无法打开文件: " + path;
        }
        return false;
    }
    out.clear();
    char buffer[8192];
    while (file.good()) {
        file.read(buffer, static_cast<std::streamsize>(sizeof(buffer)));
        const std::streamsize got = file.gcount();
        if (got > 0) {
            if (out.size() + static_cast<std::size_t>(got) > max_bytes) {
                if (error != nullptr) {
                    *error = "文件超过大小上限: " + path;
                }
                return false;
            }
            out.append(buffer, static_cast<std::size_t>(got));
        }
    }
    if (file.bad()) {
        if (error != nullptr) {
            *error = "读取文件失败: " + path;
        }
        return false;
    }
    return true;
}

bool load_calibration_from_file(const std::string& path,
                                const std::string& robot_model,
                                const std::string& calibration_hash,
                                LoadedCalibration& out,
                                std::string* error) {
    std::string text;
    if (!read_file_limited(path, kMaxCalibrationFileBytes, text, error)) {
        return false;
    }
    Value root;
    if (!json::parse_text(text, root, error) || !root.is_object()) {
        return false;
    }
    const Value* crc_node = root.find("crc32c");
    if (crc_node == nullptr) {
        if (error != nullptr) {
            *error = "calibration.json 缺少 crc32c";
        }
        return false;
    }
    uint32_t declared_crc = 0u;
    if (crc_node->type == Type::kString) {
        declared_crc = static_cast<uint32_t>(hex_to_u64(crc_node->string_value, 0xFFFFFFFFu));
    } else if (crc_node->type == Type::kNumber) {
        declared_crc = static_cast<uint32_t>(parse_u64_text(crc_node->raw_number, 0xFFFFFFFFu));
    } else {
        if (error != nullptr) {
            *error = "calibration.json crc32c 类型非法";
        }
        return false;
    }
    const std::string canonical = json::serialize_canonical(root, "crc32c");
    const uint32_t actual_crc = crc32c(canonical.data(), canonical.size());
    if (actual_crc != declared_crc) {
        if (error != nullptr) {
            *error = "calibration.json CRC32C 校验失败";
        }
        return false;
    }
    if (root.get_string("schema_version") != "1.0") {
        if (error != nullptr) {
            *error = "calibration.json schema_version 非法";
        }
        return false;
    }
    if (!robot_model.empty() && root.get_string("robot_model") != robot_model) {
        if (error != nullptr) {
            *error = "calibration.json robot_model 与 RDT 不一致";
        }
        return false;
    }
    if (!calibration_hash.empty() && root.get_string("calibration_hash") != calibration_hash) {
        if (error != nullptr) {
            *error = "calibration.json calibration_hash 与 RDT 不一致";
        }
        return false;
    }
    const Value* actuators = root.find("actuators");
    if (actuators == nullptr || !actuators->is_array()) {
        if (error != nullptr) {
            *error = "calibration.json 缺少 actuators 数组";
        }
        return false;
    }
    out.entries.clear();
    for (const Value& item : actuators->array) {
        if (!item.is_object()) {
            if (error != nullptr) {
                *error = "calibration.json actuators 元素非对象";
            }
            return false;
        }
        const Value* name_node = item.find("name");
        const Value* zero_node = item.find("zero_offset");
        if (name_node == nullptr || name_node->type != Type::kString || name_node->string_value.empty() ||
            zero_node == nullptr || zero_node->type != Type::kNumber || !std::isfinite(zero_node->number_value)) {
            if (error != nullptr) {
                *error = "calibration.json actuators 条目字段非法";
            }
            return false;
        }
        CalibrationEntry entry;
        entry.name = name_node->string_value;
        entry.joint_type = item.get_string("joint_type", "revolute");
        entry.zero_offset = zero_node->number_value;
        out.entries.push_back(std::move(entry));
    }
    out.loaded = true;
    out.corrupt_locked = false;
    out.zero_initialized = false;
    out.path = path;
    out.robot_model = robot_model;
    out.calibration_hash = calibration_hash;
    return true;
}

bool parse_array_strings(const Value* node, std::vector<std::string>& out) {
    if (node == nullptr || !node->is_array()) {
        return false;
    }
    out.clear();
    for (const Value& item : node->array) {
        if (item.type == Type::kString) {
            out.push_back(item.string_value);
        }
    }
    return true;
}

bool parse_pair_limits(const Value* node, double& min_out, double& max_out) {
    if (node == nullptr || !node->is_array() || node->array.size() < 2u) {
        return false;
    }
    if (node->array[0].type != Type::kNumber || node->array[1].type != Type::kNumber) {
        return false;
    }
    min_out = node->array[0].number_value;
    max_out = node->array[1].number_value;
    return std::isfinite(min_out) && std::isfinite(max_out);
}

}  // namespace

/* ---------- json::Value 便捷方法 ---------- */

namespace json {

const Value* Value::find(const std::string& key) const {
    for (const auto& kv : object) {
        if (kv.first == key) {
            return &kv.second;
        }
    }
    return nullptr;
}

const Value* Value::find(const char* key) const {
    return find(std::string(key));
}

std::string Value::get_string(const char* key, const std::string& fallback) const {
    const Value* node = find(key);
    if (node != nullptr && node->type == Type::kString) {
        return node->string_value;
    }
    return fallback;
}

double Value::get_double(const char* key, double fallback) const {
    const Value* node = find(key);
    if (node != nullptr && node->type == Type::kNumber) {
        return node->number_value;
    }
    return fallback;
}

int64_t Value::get_int(const char* key, int64_t fallback) const {
    const Value* node = find(key);
    if (node != nullptr && node->type == Type::kNumber) {
        if (node->number_is_integer) {
            return node->int_value;
        }
        return static_cast<int64_t>(node->number_value);
    }
    return fallback;
}

uint64_t Value::get_u64(const char* key, uint64_t fallback) const {
    const Value* node = find(key);
    if (node != nullptr && node->type == Type::kNumber) {
        if (!node->raw_number.empty()) {
            return parse_u64_text(node->raw_number, fallback);
        }
        if (node->number_value >= 0.0) {
            return static_cast<uint64_t>(node->number_value);
        }
    }
    return fallback;
}

bool Value::get_bool(const char* key, bool fallback) const {
    const Value* node = find(key);
    if (node != nullptr && node->type == Type::kBool) {
        return node->bool_value;
    }
    return fallback;
}

bool parse_text(const std::string& text, Value& out, std::string* error) {
    if (text.size() > kMaxJsonFileBytes) {
        if (error != nullptr) {
            *error = "JSON 超过大小上限";
        }
        return false;
    }
    JsonParser parser(text, error);
    out = Value{};
    return parser.parse(out);
}

bool parse_file(const std::string& path, Value& out, std::string* error) {
    std::string text;
    if (!read_file_limited(path, kMaxJsonFileBytes, text, error)) {
        return false;
    }
    return parse_text(text, out, error);
}

std::string escape_string(const std::string& input) {
    std::string out;
    out.reserve(input.size() + 8u);
    for (const char ch : input) {
        const unsigned char uc = static_cast<unsigned char>(ch);
        switch (ch) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (uc < 0x20u) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned int>(uc));
                    out += buf;
                } else {
                    out.push_back(ch);
                }
                break;
        }
    }
    return out;
}

std::string serialize_canonical(const Value& value, const std::string& omit_top_key) {
    return serialize_value(value, omit_top_key, true);
}

}  // namespace json

/* ---------- CRC32C Castagnoli ---------- */

uint32_t crc32c(const void* data, std::size_t bytes) noexcept {
    const uint8_t* ptr = static_cast<const uint8_t*>(data);
    uint32_t crc = 0xFFFFFFFFu;
    for (std::size_t i = 0u; i < bytes; ++i) {
        crc ^= static_cast<uint32_t>(ptr[i]);
        for (uint32_t bit = 0u; bit < 8u; ++bit) {
            if ((crc & 1u) != 0u) {
                crc = (crc >> 1) ^ 0x82F63B78u;
            } else {
                crc >>= 1;
            }
        }
    }
    return ~crc;
}

/* ---------- RDT 加载 ---------- */

uint32_t parse_joint_type(const std::string& text) {
    if (text == "prismatic") {
        return CORD_JOINT_TYPE_PRISMATIC;
    }
    if (text == "continuous") {
        return CORD_JOINT_TYPE_CONTINUOUS;
    }
    return CORD_JOINT_TYPE_REVOLUTE;
}

const RdtDomain* find_domain(const LoadedRdt& rdt, const std::string& name) {
    for (const RdtDomain& domain : rdt.domains) {
        if (domain.name == name) {
            return &domain;
        }
    }
    return nullptr;
}

const RdtChannel* find_channel(const LoadedRdt& rdt, const std::string& name) {
    for (const RdtChannel& channel : rdt.channels) {
        if (channel.name == name) {
            return &channel;
        }
    }
    return nullptr;
}

const RdtGroup* find_group(const LoadedRdt& rdt, const std::string& name) {
    for (const RdtGroup& group : rdt.actuator_groups) {
        if (group.name == name) {
            return &group;
        }
    }
    return nullptr;
}

int32_t load_resolved_rdt(const std::string& path, LoadedRdt& out, std::string* error) {
    json::Value root;
    if (!json::parse_file(path, root, error) || !root.is_object()) {
        if (error != nullptr && error->empty()) {
            *error = "resolved_rdt.json 顶层必须为对象";
        }
        return CORD_ERR_CORRUPT;
    }
    out = LoadedRdt{};
    const json::Value* hashes = root.find("hashes");
    if (hashes == nullptr || !hashes->is_object()) {
        if (error != nullptr) {
            *error = "resolved_rdt.json 缺少 hashes";
        }
        return CORD_ERR_CORRUPT;
    }
    out.hashes.layout_hash_hex = hashes->get_string("layout_hash");
    out.hashes.ic_layout_hash_hex = hashes->get_string("ic_layout_hash");
    out.hashes.calibration_hash = hashes->get_string("calibration_hash");
    out.hashes.layout_hash = hashes->get_u64("layout_hash_u64", hex_to_u64(out.hashes.layout_hash_hex, 0u));
    out.hashes.ic_layout_hash =
        hashes->get_u64("ic_layout_hash_u64", hex_to_u64(out.hashes.ic_layout_hash_hex, 0u));
    out.hashes.calibration_hash_u64 = hashes->get_u64("calibration_hash_u64", 0u);

    const json::Value* robot = root.find("robot");
    if (robot != nullptr && robot->is_object()) {
        out.robot_model = robot->get_string("model");
    }
    const json::Value* deploy = root.find("deploy");
    if (deploy != nullptr && deploy->is_object()) {
        out.robot_id = deploy->get_string("robot_id");
        out.node_id = deploy->get_string("node_id");
        out.backend = deploy->get_string("backend", "real");
        if (out.robot_model.empty()) {
            out.robot_model = deploy->get_string("robot_model");
        }
    }

    const json::Value* safety = root.find("safety_page");
    if (safety != nullptr && safety->is_object()) {
        out.safety_page.active_domain_mask = static_cast<uint32_t>(safety->get_int("active_domain_mask", 0));
        out.safety_page.global_critical_mask = static_cast<uint32_t>(safety->get_int("global_critical_mask", 0));
        out.safety_page.estop_only_mask = static_cast<uint32_t>(safety->get_int("estop_only_mask", 0));
        const int64_t periphd = safety->get_int("periphd_safety_slot", -1);
        out.safety_page.periphd_safety_slot = (periphd >= 0) ? static_cast<uint32_t>(periphd) : 0u;
        out.safety_page.domain_slot_count = static_cast<uint32_t>(safety->get_int("domain_slot_count", 0));
    }

    const json::Value* domains = root.find("domains");
    if (domains != nullptr && domains->is_array()) {
        for (const json::Value& item : domains->array) {
            if (!item.is_object()) {
                continue;
            }
            RdtDomain domain;
            domain.name = item.get_string("name");
            if (domain.name.empty()) {
                continue;
            }
            domain.domain_id = static_cast<uint32_t>(item.get_int("domain_id", 0));
            domain.fault_scope = item.get_string("fault_scope", "local");
            domain.cycle_us = static_cast<uint32_t>(item.get_int("cycle_us", 1000));
            domain.heartbeat_timeout_ms = static_cast<uint32_t>(item.get_int("heartbeat_timeout_ms", 20));
            parse_array_strings(item.find("cascade_from"), domain.cascade_from);
            domain.host_core = item.get_string("host_core", "linux");
            domain.process_mode = item.get_string("process_mode", "shared");
            domain.control_service = item.get_string("control_service", "cord/sys/control/rpc");
            parse_array_strings(item.find("bus_names"), domain.bus_names);
            parse_array_strings(item.find("group_names"), domain.group_names);
            out.domains.push_back(std::move(domain));
        }
    }
    if (out.domains.empty()) {
        RdtDomain main_domain;
        main_domain.name = "main";
        main_domain.domain_id = 0u;
        main_domain.fault_scope = "global";
        out.domains.push_back(std::move(main_domain));
    }

    const json::Value* groups = root.find("actuator_groups");
    if (groups != nullptr && groups->is_array()) {
        for (const json::Value& item : groups->array) {
            if (!item.is_object()) {
                continue;
            }
            RdtGroup group;
            group.name = item.get_string("name");
            if (group.name.empty()) {
                continue;
            }
            group.domain = item.get_string("domain", out.domains[0].name);
            group.fault_scope = item.get_string("fault_scope", "local");
            group.state_ring_depth = static_cast<uint32_t>(item.get_int("state_ring_depth", 16));
            group.cmd_ring_depth = static_cast<uint32_t>(item.get_int("cmd_ring_depth", 16));
            group.cmd_timeout_ms = static_cast<uint32_t>(item.get_int("cmd_timeout_ms", 30));
            group.cmd_timeout_action = item.get_string("cmd_timeout_action", "fault");
            const json::Value* slots = item.find("slots");
            if (slots != nullptr && slots->is_array()) {
                for (const json::Value& slot_value : slots->array) {
                    if (!slot_value.is_object()) {
                        continue;
                    }
                    RdtSlot slot;
                    slot.slot = static_cast<uint32_t>(slot_value.get_int("slot", 0));
                    slot.joint_name = slot_value.get_string("joint_name");
                    slot.joint_type = parse_joint_type(slot_value.get_string("joint_type", "revolute"));
                    slot.source = slot_value.get_string("source", "direct");
                    slot.ref = slot_value.get_string("ref");
                    const int64_t out_index = slot_value.get_int("output_index", -1);
                    slot.output_index = static_cast<int32_t>(out_index);
                    slot.direction = static_cast<int32_t>(slot_value.get_int("direction", 1));
                    slot.ignore = slot_value.get_bool("ignore", false);
                    slot.sparse = slot_value.get_bool("sparse", false);
                    double pmin = 0.0;
                    double pmax = 0.0;
                    if (parse_pair_limits(slot_value.find("pos_limit"), pmin, pmax)) {
                        slot.has_pos_limit = true;
                        slot.pos_min = pmin;
                        slot.pos_max = pmax;
                    }
                    if (slot_value.find("effort_limit") != nullptr) {
                        slot.has_effort_limit = true;
                        slot.effort_limit = slot_value.get_double("effort_limit", 50.0);
                    }
                    if (slot_value.find("velocity_limit") != nullptr) {
                        slot.has_velocity_limit = true;
                        slot.velocity_limit = slot_value.get_double("velocity_limit", 10.0);
                    }
                    group.slots.push_back(std::move(slot));
                }
            }
            out.actuator_groups.push_back(std::move(group));
        }
    }

    const json::Value* devices = root.find("devices");
    if (devices != nullptr && devices->is_array()) {
        for (const json::Value& item : devices->array) {
            if (!item.is_object()) {
                continue;
            }
            RdtDevice device;
            device.name = item.get_string("name");
            if (device.name.empty()) {
                continue;
            }
            device.channel_instance = item.get_string("channel_instance");
            device.cls = item.get_string("class");
            device.joint_type = item.get_string("joint_type", "revolute");
            device.exec_class = item.get_string("exec_class", "rt");
            device.compatible = item.get_string("compatible");
            device.bus = item.get_string("bus");
            device.domain = item.get_string("domain");
            device.direction = static_cast<int32_t>(item.get_int("direction", 1));
            device.safety_critical = item.get_bool("safety_critical", true);
            device.required_for_start = item.get_bool("required_for_start", true);
            device.enable_confirm_timeout_ms =
                static_cast<uint32_t>(item.get_int("enable_confirm_timeout_ms", 200));
            double pmin = 0.0;
            double pmax = 0.0;
            const json::Value* limits = item.find("limits");
            if (limits != nullptr && limits->is_object()) {
                if (parse_pair_limits(limits->find("pos_limit"), pmin, pmax)) {
                    device.has_pos_limit = true;
                    device.pos_min = pmin;
                    device.pos_max = pmax;
                }
                if (limits->find("effort_limit") != nullptr) {
                    device.has_effort_limit = true;
                    device.effort_limit = limits->get_double("effort_limit", 50.0);
                }
                if (limits->find("velocity_limit") != nullptr) {
                    device.has_velocity_limit = true;
                    device.velocity_limit = limits->get_double("velocity_limit", 10.0);
                }
            } else if (parse_pair_limits(item.find("pos_limit"), pmin, pmax)) {
                device.has_pos_limit = true;
                device.pos_min = pmin;
                device.pos_max = pmax;
            }
            out.devices.push_back(std::move(device));
        }
    }

    const json::Value* transforms = root.find("transforms");
    if (transforms != nullptr && transforms->is_array()) {
        for (const json::Value& item : transforms->array) {
            if (!item.is_object()) {
                continue;
            }
            RdtTransform transform;
            transform.name = item.get_string("name");
            if (transform.name.empty()) {
                continue;
            }
            transform.kind = item.get_string("kind");
            transform.default_mode = item.get_string("default_mode", "solved");
            transform.allow_cross_bus = item.get_bool("allow_cross_bus", false);
            if (const json::Value* params = item.find("params"); params != nullptr) {
                transform.params = *params;
            }
            const json::Value* inputs = item.find("inputs");
            if (inputs != nullptr && inputs->is_array()) {
                for (const json::Value& in : inputs->array) {
                    if (!in.is_object()) {
                        continue;
                    }
                    RdtTransformInput tf_input;
                    tf_input.axis = static_cast<uint32_t>(in.get_int("axis", 0));
                    tf_input.device = in.get_string("device");
                    tf_input.direction = static_cast<int32_t>(in.get_int("direction", 1));
                    tf_input.fixed_offset = in.get_double("fixed_offset", 0.0);
                    transform.inputs.push_back(std::move(tf_input));
                }
            }
            parse_array_strings(item.find("output_types"), transform.output_types);
            const json::Value* out_limits = item.find("solved_output_limits");
            if (out_limits != nullptr && out_limits->is_array()) {
                for (const json::Value& lim : out_limits->array) {
                    RdtTransformLimit entry;
                    if (lim.is_object()) {
                        entry.present = true;
                        entry.min_value = lim.get_double("min", 0.0);
                        entry.max_value = lim.get_double("max", 0.0);
                    }
                    transform.output_limits.push_back(entry);
                }
            }
            const json::Value* out_dir = item.find("solved_output_direction");
            if (out_dir != nullptr && out_dir->is_array()) {
                for (const json::Value& dir : out_dir->array) {
                    if (dir.type == json::Type::kNumber) {
                        transform.output_direction.push_back(static_cast<int32_t>(dir.int_value));
                    }
                }
            }
            out.transforms.push_back(std::move(transform));
        }
    }

    const json::Value* channels = root.find("channels");
    if (channels != nullptr && channels->is_array()) {
        for (const json::Value& item : channels->array) {
            if (!item.is_object()) {
                continue;
            }
            RdtChannel channel;
            channel.name = item.get_string("name");
            if (channel.name.empty()) {
                continue;
            }
            channel.domain = item.get_string("domain");
            channel.kind = item.get_string("kind");
            channel.slot_type = item.get_string("slot_type");
            channel.c_struct = item.get_string("c_struct");
            channel.schema_hash = item.get_u64("schema_hash", 0u);
            channel.stride = static_cast<uint32_t>(item.get_int("stride", 128));
            channel.count = static_cast<uint32_t>(item.get_int("count", 1));
            channel.ring_depth = static_cast<uint32_t>(item.get_int("ring_depth", 16));
            channel.shm_path = item.get_string("shm_path");
            channel.total_bytes = item.get_u64("total_bytes", 0u);
            channel.ic_shm = item.get_bool("ic_shm", false);
            out.channels.push_back(std::move(channel));
        }
    }

    const json::Value* services = root.find("services");
    if (services != nullptr && services->is_array()) {
        for (const json::Value& item : services->array) {
            if (!item.is_object()) {
                continue;
            }
            RdtService service;
            service.name = item.get_string("name");
            if (service.name.empty()) {
                continue;
            }
            service.domain = item.get_string("domain");
            service.kind = item.get_string("kind");
            service.stride = static_cast<uint32_t>(item.get_int("stride", 128));
            service.count = static_cast<uint32_t>(item.get_int("count", 8));
            service.ring_depth = static_cast<uint32_t>(item.get_int("ring_depth", 8));
            service.max_payload_bytes = static_cast<uint32_t>(item.get_int("max_payload_bytes", 65536));
            service.schema_hash = item.get_u64("schema_hash", 0u);
            out.services.push_back(std::move(service));
        }
    }

    const json::Value* buses = root.find("buses");
    if (buses != nullptr && buses->is_array()) {
        for (const json::Value& item : buses->array) {
            if (!item.is_object()) {
                continue;
            }
            RdtBus bus;
            bus.name = item.get_string("name");
            if (bus.name.empty()) {
                continue;
            }
            bus.domain = item.get_string("domain");
            bus.type = item.get_string("type");
            bus.cycle_us = static_cast<uint32_t>(item.get_int("cycle_us", 1000));
            bus.dc_enabled = item.get_bool("dc_enabled", false);
            out.buses.push_back(std::move(bus));
        }
    }

    /* 标定路径：优先 deploy.calibration，其次顶层 calibration，缺省按后端保守取值 */
    const json::Value* calib = nullptr;
    if (deploy != nullptr && deploy->is_object()) {
        calib = deploy->find("calibration");
    }
    if (calib == nullptr) {
        calib = root.find("calibration");
    }
    if (calib != nullptr && calib->is_object()) {
        out.calibration.path = calib->get_string("path", "/var/lib/cord/calibration.json");
        out.calibration.factory_backup =
            calib->get_string("factory_backup", "/etc/cord/factory-calib/calibration.json");
        out.calibration.allow_missing_or_zero = calib->get_bool("allow_missing_or_zero", false);
    } else {
        out.calibration.allow_missing_or_zero = (out.backend == "mock");
    }

    /* 推导域掩码与组/总线归属缺省 */
    if (out.safety_page.active_domain_mask == 0u) {
        for (const RdtDomain& domain : out.domains) {
            if (domain.domain_id < kHalMaxDomains) {
                out.safety_page.active_domain_mask |= (1u << domain.domain_id);
            }
        }
    }
    if (out.safety_page.global_critical_mask == 0u) {
        for (const RdtDomain& domain : out.domains) {
            if (domain.fault_scope == "global" && domain.domain_id < kHalMaxDomains) {
                out.safety_page.global_critical_mask |= (1u << domain.domain_id);
            }
        }
    }
    out.safety_page.global_critical_mask &= out.safety_page.active_domain_mask;
    out.safety_page.estop_only_mask &= out.safety_page.active_domain_mask;
    for (RdtDomain& domain : out.domains) {
        if (domain.group_names.empty()) {
            for (const RdtGroup& group : out.actuator_groups) {
                if (group.domain == domain.name) {
                    domain.group_names.push_back(group.name);
                }
            }
        }
        if (domain.bus_names.empty()) {
            for (const RdtBus& bus : out.buses) {
                if (bus.domain == domain.name) {
                    domain.bus_names.push_back(bus.name);
                }
            }
        }
    }
    return CORD_OK;
}

/* ---------- 标定加载与原子写入 ---------- */

double LoadedCalibration::zero_for(const std::string& device_name) const {
    for (const CalibrationEntry& entry : entries) {
        if (entry.name == device_name) {
            return entry.zero_offset;
        }
    }
    return 0.0;
}

int32_t load_calibration(const RdtCalibrationConfig& config,
                         const std::string& robot_model,
                         const std::string& calibration_hash,
                         LoadedCalibration& out,
                         std::string* error) {
    out = LoadedCalibration{};
    out.path = config.path;
    out.robot_model = robot_model;
    out.calibration_hash = calibration_hash;
    if (fs::path_exists(config.path)) {
        std::string detail;
        if (load_calibration_from_file(config.path, robot_model, calibration_hash, out, &detail)) {
            return CORD_OK;
        }
        /* 文件存在但校验失败：永久锁死，绝不回退出厂备份或归零 */
        out.loaded = false;
        out.corrupt_locked = true;
        out.zero_initialized = false;
        out.entries.clear();
        if (error != nullptr) {
            *error = detail.empty() ? "calibration.json 校验失败" : detail;
        }
        return CORD_OK;
    }
    if (config.allow_missing_or_zero) {
        out.loaded = true;
        out.zero_initialized = true;
        out.corrupt_locked = false;
        return CORD_OK;
    }
    if (!config.factory_backup.empty() && fs::path_exists(config.factory_backup)) {
        std::string detail;
        LoadedCalibration factory;
        if (load_calibration_from_file(config.factory_backup, robot_model, calibration_hash, factory, &detail)) {
            factory.path = config.path;
            factory.used_factory_backup = true;
            out = std::move(factory);
            return CORD_OK;
        }
        out.corrupt_locked = true;
        if (error != nullptr) {
            *error = detail.empty() ? "factory calibration 校验失败" : detail;
        }
        return CORD_OK;
    }
    if (error != nullptr) {
        *error = "缺少标定文件且未允许零偏初始化: " + config.path;
    }
    return CORD_ERR_NOENT;
}

int32_t write_calibration_atomic(const std::string& path,
                                 const std::string& robot_model,
                                 const std::string& calibration_hash,
                                 const std::vector<CalibrationEntry>& entries,
                                 uint32_t* out_crc32c,
                                 std::string* error) {
    if (path.empty()) {
        if (error != nullptr) {
            *error = "标定写入路径为空";
        }
        return CORD_ERR_INVAL;
    }
    std::vector<CalibrationEntry> sorted = entries;
    for (std::size_t i = 1u; i < sorted.size(); ++i) {
        std::size_t j = i;
        while (j > 0u && sorted[j - 1u].name > sorted[j].name) {
            const CalibrationEntry tmp = sorted[j - 1u];
            sorted[j - 1u] = sorted[j];
            sorted[j] = tmp;
            --j;
        }
    }
    json::Value root;
    root.type = json::Type::kObject;
    auto add_string = [&root](const char* key, const std::string& val) {
        json::Value v;
        v.type = json::Type::kString;
        v.string_value = val;
        root.object.emplace_back(key, std::move(v));
    };
    add_string("schema_version", "1.0");
    add_string("robot_model", robot_model);
    add_string("calibration_hash", calibration_hash);
    {
        const std::time_t now = std::time(nullptr);
        struct tm utc {};
        char buf[32];
        if (::gmtime_r(&now, &utc) != nullptr &&
            std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &utc) > 0u) {
            add_string("updated_at_utc", std::string(buf));
        } else {
            add_string("updated_at_utc", "1970-01-01T00:00:00Z");
        }
    }
    json::Value actuators;
    actuators.type = json::Type::kArray;
    for (const CalibrationEntry& entry : sorted) {
        json::Value item;
        item.type = json::Type::kObject;
        json::Value name_v;
        name_v.type = json::Type::kString;
        name_v.string_value = entry.name;
        item.object.emplace_back("name", std::move(name_v));
        json::Value type_v;
        type_v.type = json::Type::kString;
        type_v.string_value = entry.joint_type;
        item.object.emplace_back("joint_type", std::move(type_v));
        json::Value zero_v;
        zero_v.type = json::Type::kNumber;
        zero_v.number_value = entry.zero_offset;
        zero_v.raw_number = format_double(entry.zero_offset);
        item.object.emplace_back("zero_offset", std::move(zero_v));
        actuators.array.push_back(std::move(item));
    }
    root.object.emplace_back("actuators", std::move(actuators));

    const std::string canonical_without_crc = json::serialize_canonical(root, "crc32c");
    const uint32_t crc = crc32c(canonical_without_crc.data(), canonical_without_crc.size());
    if (out_crc32c != nullptr) {
        *out_crc32c = crc;
    }
    char crc_hex[16];
    std::snprintf(crc_hex, sizeof(crc_hex), "%08x", static_cast<unsigned int>(crc));
    std::string full_json;
    full_json.reserve(canonical_without_crc.size() + 32u);
    full_json.push_back('{');
    bool first = true;
    for (const auto& kv : root.object) {
        if (!first) {
            full_json.push_back(',');
        }
        first = false;
        full_json += "\"" + json::escape_string(kv.first) + "\":";
        full_json += json::serialize_canonical(kv.second, {});
    }
    if (!first) {
        full_json.push_back(',');
    }
    full_json += "\"crc32c\":\"";
    full_json += crc_hex;
    full_json += "\"}";

    if (!fs::write_file_atomic(path, full_json, true, error)) {
        return CORD_ERR_IO;
    }
    return CORD_OK;
}

/* ---------- 域内物理轴规格推导 ---------- */

int32_t build_domain_axes(const LoadedRdt& rdt,
                          const std::string& domain_name,
                          const LoadedCalibration& calibration,
                          std::vector<AxisSpec>& out_axes,
                          std::vector<std::string>* out_bus_names,
                          std::string* error) {
    const RdtDomain* domain = find_domain(rdt, domain_name);
    if (domain == nullptr) {
        if (error != nullptr) {
            *error = "未找到 Domain: " + domain_name;
        }
        return CORD_ERR_NOENT;
    }
    std::vector<std::string> bus_names;
    if (out_bus_names != nullptr && !out_bus_names->empty()) {
        bus_names = *out_bus_names;
    } else {
        bus_names = domain->bus_names;
        if (bus_names.empty()) {
            for (const RdtBus& bus : rdt.buses) {
                if (bus.domain == domain_name) {
                    bus_names.push_back(bus.name);
                }
            }
        }
        if (bus_names.empty()) {
            bus_names.push_back("main");
        }
    }

    std::vector<const RdtGroup*> domain_groups;
    for (const RdtGroup& group : rdt.actuator_groups) {
        if (group.domain == domain_name) {
            domain_groups.push_back(&group);
        }
    }
    auto referenced = [&](const std::string& device_name, bool& in_transform, std::string& group_name) {
        in_transform = false;
        for (const RdtGroup* group : domain_groups) {
            for (const RdtSlot& slot : group->slots) {
                if (slot.sparse || slot.ignore) {
                    continue;
                }
                if (slot.source == "direct" && slot.ref == device_name) {
                    group_name = group->name;
                    return true;
                }
                if (slot.source == "transform") {
                    for (const RdtTransform& transform : rdt.transforms) {
                        if (transform.name != slot.ref) {
                            continue;
                        }
                        for (const RdtTransformInput& input : transform.inputs) {
                            if (input.device == device_name) {
                                in_transform = true;
                                group_name = group->name;
                                return true;
                            }
                        }
                    }
                }
            }
        }
        return false;
    };

    out_axes.clear();
    for (const RdtDevice& device : rdt.devices) {
        bool in_transform = false;
        std::string group_name;
        const bool is_ref = referenced(device.name, in_transform, group_name);
        const bool is_actuator_class = (device.cls == "rotary_actuator" || device.cls == "linear_actuator");
        if (!is_ref && !(is_actuator_class && (device.domain == domain_name || device.domain.empty()))) {
            continue;
        }
        if (!device.domain.empty() && device.domain != domain_name) {
            continue;
        }
        AxisSpec spec;
        spec.device_name = device.name;
        spec.bus_name = device.bus.empty() ? bus_names[0] : device.bus;
        spec.group_name = group_name;
        spec.joint_type = parse_joint_type(device.joint_type);
        spec.has_pos_limits = device.has_pos_limit;
        spec.pos_min = device.pos_min;
        spec.pos_max = device.pos_max;
        spec.effort_limit = device.has_effort_limit ? device.effort_limit : 50.0;
        spec.vel_limit = device.has_velocity_limit ? device.velocity_limit : 10.0;
        spec.safety_critical = device.safety_critical;
        spec.enable_confirm_timeout_ms = device.enable_confirm_timeout_ms;
        spec.sign = (device.direction < 0) ? -1.0 : 1.0;
        spec.zero_offset = calibration.zero_for(device.name);
        spec.in_transform = in_transform;

        bool found_direct = false;
        for (const RdtGroup* group : domain_groups) {
            for (const RdtSlot& slot : group->slots) {
                if (slot.sparse || slot.ignore) {
                    continue;
                }
                if (slot.source == "direct" && slot.ref == device.name) {
                    found_direct = true;
                    spec.group_name = group->name;
                    spec.joint_type = slot.joint_type;
                    if (slot.has_pos_limit) {
                        spec.has_pos_limits = true;
                        spec.pos_min = slot.pos_min;
                        spec.pos_max = slot.pos_max;
                    }
                    if (slot.has_effort_limit) {
                        spec.effort_limit = slot.effort_limit;
                    }
                    if (slot.has_velocity_limit) {
                        spec.vel_limit = slot.velocity_limit;
                    }
                    break;
                }
            }
            if (found_direct) {
                break;
            }
        }
        if (!found_direct && in_transform) {
            double eff = std::numeric_limits<double>::infinity();
            double vel = std::numeric_limits<double>::infinity();
            for (const RdtGroup* group : domain_groups) {
                for (const RdtSlot& slot : group->slots) {
                    if (slot.sparse || slot.ignore || slot.source != "transform") {
                        continue;
                    }
                    bool belongs = false;
                    for (const RdtTransform& transform : rdt.transforms) {
                        if (transform.name != slot.ref) {
                            continue;
                        }
                        for (const RdtTransformInput& input : transform.inputs) {
                            if (input.device == device.name) {
                                belongs = true;
                                break;
                            }
                        }
                    }
                    if (!belongs) {
                        continue;
                    }
                    if (slot.has_effort_limit) {
                        eff = std::min(eff, slot.effort_limit);
                    }
                    if (slot.has_velocity_limit) {
                        vel = std::min(vel, slot.velocity_limit);
                    }
                }
            }
            if (std::isfinite(eff)) {
                spec.effort_limit = eff;
            }
            if (std::isfinite(vel)) {
                spec.vel_limit = vel;
            }
            if (spec.joint_type != CORD_JOINT_TYPE_CONTINUOUS) {
                spec.has_pos_limits = device.has_pos_limit;
            }
        }
        if (spec.joint_type == CORD_JOINT_TYPE_CONTINUOUS) {
            spec.has_pos_limits = false;
        }
        if (spec.joint_type == CORD_JOINT_TYPE_PRISMATIC) {
            spec.slow_drift_thresh = 0.001;
        } else {
            spec.slow_drift_thresh = 0.01;
        }
        spec.v_still = 0.05;
        spec.torque_trip_ms = 20u;
        spec.vel_trip_ms = 10u;
        spec.pos_trip_ms = 5u;
        spec.kp_max = 500.0;
        spec.kd_max = 50.0;
        out_axes.push_back(std::move(spec));
    }
    if (out_bus_names != nullptr) {
        *out_bus_names = bus_names;
    }
    if (out_axes.empty()) {
        return CORD_ERR_NOENT;
    }
    return CORD_OK;
}

}  // namespace cord::hald
