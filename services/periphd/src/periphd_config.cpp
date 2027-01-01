/**
 * @file periphd_config.cpp
 * @brief cord-periphd 递归下降冷路径 JSON 解析器与 housekeeping_cpus 亲和性实现。
 *
 * 唯一职责：严格按 JSON 语法树解析 resolved_rdt.json 分层节点与 RPC 顶层字段，
 * 拒绝负数绕回、尾随垃圾字符、字符串内误匹配与多总线跨层误抓取。
 */

#include "periphd_config.hpp"

#include <cctype>
#include <cerrno>
#include <cstdlib>
#include <fstream>
#include <pthread.h>
#include <sched.h>
#include <sstream>
#include <utility>

namespace cord::periphd {

namespace {

enum class JsonType : uint32_t {
    kNull = 0u,
    kBool = 1u,
    kUint = 2u,
    kInt = 3u,
    kFloat = 4u,
    kString = 5u,
    kArray = 6u,
    kObject = 7u,
};

struct JsonVal {
    JsonType type = JsonType::kNull;
    bool b = false;
    uint64_t u = 0u;
    int64_t i = 0;
    double d = 0.0;
    std::string s;
    std::vector<JsonVal> arr;
    std::vector<std::pair<std::string, JsonVal>> obj;

    const JsonVal* find(const std::string& key) const noexcept {
        if (type != JsonType::kObject) {
            return nullptr;
        }
        for (const auto& kv : obj) {
            if (kv.first == key) {
                return &kv.second;
            }
        }
        return nullptr;
    }
};

class JsonParser {
public:
    explicit JsonParser(const std::string& src) noexcept : s_(src) {}
    JsonParser(const std::string&&) = delete;

    bool parse_root(JsonVal& out) {
        skip_ws();
        if (!parse_value(out, 0u)) {
            return false;
        }
        skip_ws();
        return pos_ == s_.size();
    }

private:
    static constexpr uint32_t kMaxDepth = 32u;

    void skip_ws() noexcept {
        while (pos_ < s_.size() && std::isspace(static_cast<unsigned char>(s_[pos_])) != 0) {
            ++pos_;
        }
    }

    bool parse_string(std::string& out) {
        if (pos_ >= s_.size() || s_[pos_] != '"') {
            return false;
        }
        ++pos_;
        std::string res;
        while (pos_ < s_.size()) {
            const char ch = s_[pos_++];
            if (ch == '"') {
                out = std::move(res);
                return true;
            }
            if (ch == '\\') {
                if (pos_ >= s_.size()) {
                    return false;
                }
                const char esc = s_[pos_++];
                switch (esc) {
                case '"':
                case '\\':
                case '/':
                    res.push_back(esc);
                    break;
                case 'n':
                    res.push_back('\n');
                    break;
                case 'r':
                    res.push_back('\r');
                    break;
                case 't':
                    res.push_back('\t');
                    break;
                default:
                    res.push_back(esc);
                    break;
                }
            } else {
                res.push_back(ch);
            }
        }
        return false;
    }

    bool parse_number(JsonVal& out) {
        const std::size_t start = pos_;
        bool neg = false;
        if (pos_ < s_.size() && s_[pos_] == '-') {
            neg = true;
            ++pos_;
        }
        if (pos_ >= s_.size() || std::isdigit(static_cast<unsigned char>(s_[pos_])) == 0) {
            return false;
        }
        while (pos_ < s_.size() && std::isdigit(static_cast<unsigned char>(s_[pos_])) != 0) {
            ++pos_;
        }
        bool is_float = false;
        if (pos_ < s_.size() && s_[pos_] == '.') {
            is_float = true;
            ++pos_;
            if (pos_ >= s_.size() || std::isdigit(static_cast<unsigned char>(s_[pos_])) == 0) {
                return false;
            }
            while (pos_ < s_.size() && std::isdigit(static_cast<unsigned char>(s_[pos_])) != 0) {
                ++pos_;
            }
        }
        if (pos_ < s_.size() && (s_[pos_] == 'e' || s_[pos_] == 'E')) {
            is_float = true;
            ++pos_;
            if (pos_ < s_.size() && (s_[pos_] == '+' || s_[pos_] == '-')) {
                ++pos_;
            }
            if (pos_ >= s_.size() || std::isdigit(static_cast<unsigned char>(s_[pos_])) == 0) {
                return false;
            }
            while (pos_ < s_.size() && std::isdigit(static_cast<unsigned char>(s_[pos_])) != 0) {
                ++pos_;
            }
        }

        const std::string token = s_.substr(start, pos_ - start);
        errno = 0;
        char* endp = nullptr;
        if (is_float) {
            out.type = JsonType::kFloat;
            out.d = std::strtod(token.c_str(), &endp);
            return endp == token.c_str() + token.size() && errno == 0;
        }
        if (neg) {
            out.type = JsonType::kInt;
            out.i = std::strtoll(token.c_str(), &endp, 10);
            return endp == token.c_str() + token.size() && errno == 0;
        }
        out.type = JsonType::kUint;
        out.u = std::strtoull(token.c_str(), &endp, 10);
        return endp == token.c_str() + token.size() && errno == 0;
    }

    bool parse_array(JsonVal& out, uint32_t depth) {
        if (pos_ >= s_.size() || s_[pos_] != '[') {
            return false;
        }
        ++pos_;
        out.type = JsonType::kArray;
        skip_ws();
        if (pos_ < s_.size() && s_[pos_] == ']') {
            ++pos_;
            return true;
        }
        for (;;) {
            skip_ws();
            JsonVal elem;
            if (!parse_value(elem, depth + 1u)) {
                return false;
            }
            out.arr.push_back(std::move(elem));
            skip_ws();
            if (pos_ >= s_.size()) {
                return false;
            }
            if (s_[pos_] == ']') {
                ++pos_;
                return true;
            }
            if (s_[pos_] != ',') {
                return false;
            }
            ++pos_;
        }
    }

    bool parse_object(JsonVal& out, uint32_t depth) {
        if (pos_ >= s_.size() || s_[pos_] != '{') {
            return false;
        }
        ++pos_;
        out.type = JsonType::kObject;
        skip_ws();
        if (pos_ < s_.size() && s_[pos_] == '}') {
            ++pos_;
            return true;
        }
        for (;;) {
            skip_ws();
            std::string key;
            if (!parse_string(key)) {
                return false;
            }
            skip_ws();
            if (pos_ >= s_.size() || s_[pos_] != ':') {
                return false;
            }
            ++pos_;
            skip_ws();
            JsonVal val;
            if (!parse_value(val, depth + 1u)) {
                return false;
            }
            out.obj.emplace_back(std::move(key), std::move(val));
            skip_ws();
            if (pos_ >= s_.size()) {
                return false;
            }
            if (s_[pos_] == '}') {
                ++pos_;
                return true;
            }
            if (s_[pos_] != ',') {
                return false;
            }
            ++pos_;
        }
    }

    bool parse_value(JsonVal& out, uint32_t depth) {
        if (depth > kMaxDepth || pos_ >= s_.size()) {
            return false;
        }
        const char ch = s_[pos_];
        if (ch == '{') {
            return parse_object(out, depth);
        }
        if (ch == '[') {
            return parse_array(out, depth);
        }
        if (ch == '"') {
            out.type = JsonType::kString;
            return parse_string(out.s);
        }
        if (ch == 't' && s_.compare(pos_, 4u, "true") == 0) {
            pos_ += 4u;
            out.type = JsonType::kBool;
            out.b = true;
            return true;
        }
        if (ch == 'f' && s_.compare(pos_, 5u, "false") == 0) {
            pos_ += 5u;
            out.type = JsonType::kBool;
            out.b = false;
            return true;
        }
        if (ch == 'n' && s_.compare(pos_, 4u, "null") == 0) {
            pos_ += 4u;
            out.type = JsonType::kNull;
            return true;
        }
        if (ch == '-' || std::isdigit(static_cast<unsigned char>(ch)) != 0) {
            return parse_number(out);
        }
        return false;
    }

    const std::string& s_;
    std::size_t pos_ = 0u;
};

bool strict_parse_uint64_str(const std::string& str, uint64_t& out_val) noexcept {
    if (str.empty()) {
        return false;
    }
    /* 严禁负号绕回 UINT64_MAX，也严禁前导空白或尾随垃圾字符 */
    if (str[0] == '-' || str[0] == '+' || std::isspace(static_cast<unsigned char>(str[0])) != 0) {
        return false;
    }
    errno = 0;
    char* endp = nullptr;
    const unsigned long long val = std::strtoull(str.c_str(), &endp, 0);
    if (errno != 0 || endp != str.c_str() + str.size()) {
        return false;
    }
    out_val = static_cast<uint64_t>(val);
    return true;
}

bool read_uint64_from_node(const JsonVal* node, uint64_t& out_val) noexcept {
    if (node == nullptr) {
        return false;
    }
    if (node->type == JsonType::kUint) {
        out_val = node->u;
        return true;
    }
    if (node->type == JsonType::kString) {
        return strict_parse_uint64_str(node->s, out_val);
    }
    return false;
}

bool read_string_from_node(const JsonVal* node, std::string& out_val) {
    if (node == nullptr || node->type != JsonType::kString) {
        return false;
    }
    out_val = node->s;
    return true;
}

bool read_bool_from_node(const JsonVal* node, bool& out_val) noexcept {
    if (node == nullptr || node->type != JsonType::kBool) {
        return false;
    }
    out_val = node->b;
    return true;
}

bool read_cpu_array(const JsonVal* node, std::vector<int32_t>& out_cpus) {
    if (node == nullptr || node->type != JsonType::kArray) {
        return false;
    }
    std::vector<int32_t> parsed;
    for (const JsonVal& elem : node->arr) {
        if (elem.type != JsonType::kUint || elem.u >= 1024u) {
            return false;
        }
        parsed.push_back(static_cast<int32_t>(elem.u));
    }
    out_cpus = std::move(parsed);
    return true;
}

}  // namespace

bool json_extract_string(const std::string& json, const std::string& key, std::string& out_val) noexcept {
    try {
        JsonVal root;
        JsonParser parser(json);
        if (!parser.parse_root(root)) {
            return false;
        }
        return read_string_from_node(root.find(key), out_val);
    } catch (...) {
        return false;
    }
}

bool json_extract_uint64(const std::string& json, const std::string& key, uint64_t& out_val) noexcept {
    try {
        JsonVal root;
        JsonParser parser(json);
        if (!parser.parse_root(root)) {
            return false;
        }
        return read_uint64_from_node(root.find(key), out_val);
    } catch (...) {
        return false;
    }
}

bool json_extract_bool(const std::string& json, const std::string& key, bool& out_val) noexcept {
    try {
        JsonVal root;
        JsonParser parser(json);
        if (!parser.parse_root(root)) {
            return false;
        }
        return read_bool_from_node(root.find(key), out_val);
    } catch (...) {
        return false;
    }
}

bool load_periphd_config_from_rdt(const std::string& rdt_path, PeriphdConfig& cfg,
                                  std::string* err_out) noexcept {
    try {
        std::ifstream ifs(rdt_path);
        if (!ifs.is_open()) {
            if (err_out != nullptr) {
                *err_out = "failed to open RDT json: " + rdt_path;
            }
            return false;
        }
        std::ostringstream oss;
        oss << ifs.rdbuf();
        const std::string content = oss.str();
        JsonVal root;
        JsonParser parser(content);
        if (!parser.parse_root(root) || root.type != JsonType::kObject) {
            if (err_out != nullptr) {
                *err_out = "invalid RDT json syntax: " + rdt_path;
            }
            return false;
        }

        std::string s_val;
        uint64_t u_val = 0u;
        bool b_val = false;

        if (read_string_from_node(root.find("node_id"), s_val)) {
            cfg.node_id = s_val;
        }
        const JsonVal* hashes = root.find("hashes");
        if (read_string_from_node(hashes != nullptr ? hashes->find("layout_hash") : root.find("layout_hash"),
                                  s_val)) {
            cfg.layout_hash_hex = s_val;
        }
        if (read_string_from_node(
                hashes != nullptr ? hashes->find("ic_layout_hash") : root.find("ic_layout_hash"), s_val)) {
            cfg.ic_layout_hash_hex = s_val;
        }

        /* 按作用域读取 safety_page.periphd_safety_slot，绝不跨层盲搜 */
        const JsonVal* safety_node = root.find("safety_page");
        if (read_uint64_from_node(safety_node != nullptr ? safety_node->find("periphd_safety_slot")
                                                         : root.find("periphd_safety_slot"),
                                  u_val) &&
            u_val < 12u) {
            cfg.periphd_safety_slot = static_cast<uint32_t>(u_val);
        }

        /* 按作用域读取 cpu_layout.housekeeping_cpus */
        const JsonVal* cpu_node = root.find("cpu_layout");
        std::vector<int32_t> cpus;
        if (read_cpu_array(
                cpu_node != nullptr ? cpu_node->find("housekeeping_cpus") : root.find("housekeeping_cpus"),
                cpus) &&
            !cpus.empty()) {
            cfg.housekeeping_cpus = std::move(cpus);
        }

        /* 严格限定在 periph / peripheral 子对象读取串口与从站配置，绝不误抓 IMU/灵巧手总线 */
        const JsonVal* periph_node = root.find("periph");
        if (periph_node == nullptr) {
            periph_node = root.find("peripheral");
        }
        if (periph_node != nullptr && periph_node->type == JsonType::kObject) {
            if (read_string_from_node(periph_node->find("serial_device"), s_val)) {
                cfg.serial_device = s_val;
            }
            if (read_uint64_from_node(periph_node->find("baudrate_bps"), u_val) && u_val >= 9600u &&
                u_val <= 4000000u) {
                cfg.baudrate_bps = static_cast<uint32_t>(u_val);
            }
            if (read_uint64_from_node(periph_node->find("poll_period_ms"), u_val) && u_val >= 5u &&
                u_val <= 5000u) {
                cfg.poll_period_ms = static_cast<uint32_t>(u_val);
            }
            if (read_uint64_from_node(periph_node->find("power_slave_addr"), u_val) && u_val <= 247u) {
                cfg.power_slave_addr = static_cast<uint8_t>(u_val);
            }
            if (read_uint64_from_node(periph_node->find("power_rail_count"), u_val) && u_val >= 1u &&
                u_val <= 16u) {
                cfg.power_rail_count = static_cast<uint16_t>(u_val);
            }
            if (read_uint64_from_node(periph_node->find("battery_l_slave_addr"), u_val) && u_val <= 247u) {
                cfg.battery_l_slave_addr = static_cast<uint8_t>(u_val);
            }
            if (read_uint64_from_node(periph_node->find("battery_r_slave_addr"), u_val) && u_val <= 247u) {
                cfg.battery_r_slave_addr = static_cast<uint8_t>(u_val);
            }
            if (read_uint64_from_node(periph_node->find("io_aux_slave_addr"), u_val) && u_val <= 247u) {
                cfg.io_aux_slave_addr = static_cast<uint8_t>(u_val);
            }
            if (read_bool_from_node(periph_node->find("enable_estop_report"), b_val)) {
                cfg.enable_estop_report = b_val;
            }
        }
        return true;
    } catch (...) {
        if (err_out != nullptr) {
            *err_out = "unexpected error while parsing RDT json";
        }
        return false;
    }
}

void apply_housekeeping_affinity(const std::vector<int32_t>& cpus) noexcept {
    /* 强制切为 SCHED_OTHER，避免意外继承实时策略干扰运动域 */
    struct sched_param sp{};
    sp.sched_priority = 0;
    (void)::pthread_setschedparam(::pthread_self(), SCHED_OTHER, &sp);

    if (cpus.empty()) {
        return;
    }
    cpu_set_t set;
    CPU_ZERO(&set);
    for (int32_t cpu : cpus) {
        if (cpu >= 0 && cpu < CPU_SETSIZE) {
            CPU_SET(static_cast<std::size_t>(cpu), &set);
        }
    }
    (void)::pthread_setaffinity_np(::pthread_self(), sizeof(set), &set);
}

}  // namespace cord::periphd
