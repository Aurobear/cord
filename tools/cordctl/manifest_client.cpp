/**
 * @file manifest_client.cpp
 * @brief manifest.d 扫描与聚合实现（自包含极简 JSON 解析 + F_OFD_GETLK 活体探测）。
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "manifest_client.hpp"

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <utility>
#include <vector>

namespace cord::tools {
namespace {

struct JsonValue {
    enum class Type { Null, Bool, Number, String, Array, Object };
    Type type = Type::Null;
    bool bool_value = false;
    std::string text;
    std::vector<JsonValue> items;
    std::vector<std::pair<std::string, JsonValue>> members;

    const JsonValue* find(const std::string& key) const {
        for (const auto& member : members) {
            if (member.first == key) {
                return &member.second;
            }
        }
        return nullptr;
    }
};

class JsonParser final {
public:
    explicit JsonParser(const std::string& input) : input_(input) {}

    bool parse(JsonValue& out) {
        skip_ws();
        if (!parse_value(out, 0)) {
            return false;
        }
        skip_ws();
        return pos_ == input_.size();
    }

private:
    void skip_ws() {
        while (pos_ < input_.size()) {
            const char ch = input_[pos_];
            if (ch == ' ' || ch == '\t' || ch == '\n' || ch == '\r') {
                ++pos_;
            } else {
                break;
            }
        }
    }

    bool parse_value(JsonValue& out, int depth) {
        if (depth > 64 || pos_ >= input_.size()) {
            return false;
        }
        const char ch = input_[pos_];
        if (ch == '{') {
            return parse_object(out, depth);
        }
        if (ch == '[') {
            return parse_array(out, depth);
        }
        if (ch == '"') {
            out.type = JsonValue::Type::String;
            return parse_string(out.text);
        }
        if (ch == 't') {
            return parse_literal("true", out, true);
        }
        if (ch == 'f') {
            return parse_literal("false", out, false);
        }
        if (ch == 'n') {
            return parse_literal("null", out, false);
        }
        return parse_number(out);
    }

    bool parse_literal(const char* literal, JsonValue& out, bool bool_value) {
        const size_t length = std::strlen(literal);
        if (input_.compare(pos_, length, literal) != 0) {
            return false;
        }
        pos_ += length;
        if (std::strcmp(literal, "null") == 0) {
            out.type = JsonValue::Type::Null;
        } else {
            out.type = JsonValue::Type::Bool;
            out.bool_value = bool_value;
        }
        return true;
    }

    bool parse_number(JsonValue& out) {
        const size_t start = pos_;
        if (pos_ < input_.size() && input_[pos_] == '-') {
            ++pos_;
        }
        if (pos_ >= input_.size()) {
            return false;
        }
        if (input_[pos_] == '0') {
            ++pos_;
        } else if (input_[pos_] >= '1' && input_[pos_] <= '9') {
            ++pos_;
            while (pos_ < input_.size() && input_[pos_] >= '0' && input_[pos_] <= '9') {
                ++pos_;
            }
        } else {
            return false;
        }
        if (pos_ < input_.size() && input_[pos_] == '.') {
            ++pos_;
            if (pos_ >= input_.size() || input_[pos_] < '0' || input_[pos_] > '9') {
                return false;
            }
            while (pos_ < input_.size() && input_[pos_] >= '0' && input_[pos_] <= '9') {
                ++pos_;
            }
        }
        if (pos_ < input_.size() && (input_[pos_] == 'e' || input_[pos_] == 'E')) {
            ++pos_;
            if (pos_ < input_.size() && (input_[pos_] == '+' || input_[pos_] == '-')) {
                ++pos_;
            }
            if (pos_ >= input_.size() || input_[pos_] < '0' || input_[pos_] > '9') {
                return false;
            }
            while (pos_ < input_.size() && input_[pos_] >= '0' && input_[pos_] <= '9') {
                ++pos_;
            }
        }
        out.type = JsonValue::Type::Number;
        out.text = input_.substr(start, pos_ - start);
        return true;
    }

    bool parse_string(std::string& out) {
        if (pos_ >= input_.size() || input_[pos_] != '"') {
            return false;
        }
        ++pos_;
        out.clear();
        while (pos_ < input_.size()) {
            const char ch = input_[pos_++];
            if (ch == '"') {
                return true;
            }
            if (ch != '\\') {
                out.push_back(ch);
                continue;
            }
            if (pos_ >= input_.size()) {
                return false;
            }
            const char esc = input_[pos_++];
            switch (esc) {
            case '"':
                out.push_back('"');
                break;
            case '\\':
                out.push_back('\\');
                break;
            case '/':
                out.push_back('/');
                break;
            case 'b':
                out.push_back('\b');
                break;
            case 'f':
                out.push_back('\f');
                break;
            case 'n':
                out.push_back('\n');
                break;
            case 'r':
                out.push_back('\r');
                break;
            case 't':
                out.push_back('\t');
                break;
            case 'u': {
                if (pos_ + 4u > input_.size()) {
                    return false;
                }
                uint32_t code = 0u;
                for (int i = 0; i < 4; ++i) {
                    const char h = input_[pos_++];
                    code <<= 4;
                    if (h >= '0' && h <= '9') {
                        code |= static_cast<uint32_t>(h - '0');
                    } else if (h >= 'a' && h <= 'f') {
                        code |= static_cast<uint32_t>(h - 'a' + 10);
                    } else if (h >= 'A' && h <= 'F') {
                        code |= static_cast<uint32_t>(h - 'A' + 10);
                    } else {
                        return false;
                    }
                }
                if (code <= 0x7Fu) {
                    out.push_back(static_cast<char>(code));
                } else if (code <= 0x7FFu) {
                    out.push_back(static_cast<char>(0xC0u | ((code >> 6) & 0x1Fu)));
                    out.push_back(static_cast<char>(0x80u | (code & 0x3Fu)));
                } else {
                    out.push_back(static_cast<char>(0xE0u | ((code >> 12) & 0x0Fu)));
                    out.push_back(static_cast<char>(0x80u | ((code >> 6) & 0x3Fu)));
                    out.push_back(static_cast<char>(0x80u | (code & 0x3Fu)));
                }
                break;
            }
            default:
                return false;
            }
        }
        return false;
    }

    bool parse_array(JsonValue& out, int depth) {
        ++pos_;
        out.type = JsonValue::Type::Array;
        skip_ws();
        if (pos_ < input_.size() && input_[pos_] == ']') {
            ++pos_;
            return true;
        }
        while (pos_ < input_.size()) {
            skip_ws();
            JsonValue item;
            if (!parse_value(item, depth + 1)) {
                return false;
            }
            out.items.push_back(std::move(item));
            skip_ws();
            if (pos_ >= input_.size()) {
                return false;
            }
            if (input_[pos_] == ',') {
                ++pos_;
                continue;
            }
            if (input_[pos_] == ']') {
                ++pos_;
                return true;
            }
            return false;
        }
        return false;
    }

    bool parse_object(JsonValue& out, int depth) {
        ++pos_;
        out.type = JsonValue::Type::Object;
        skip_ws();
        if (pos_ < input_.size() && input_[pos_] == '}') {
            ++pos_;
            return true;
        }
        while (pos_ < input_.size()) {
            skip_ws();
            std::string key;
            if (!parse_string(key)) {
                return false;
            }
            skip_ws();
            if (pos_ >= input_.size() || input_[pos_] != ':') {
                return false;
            }
            ++pos_;
            skip_ws();
            JsonValue value;
            if (!parse_value(value, depth + 1)) {
                return false;
            }
            out.members.emplace_back(std::move(key), std::move(value));
            skip_ws();
            if (pos_ >= input_.size()) {
                return false;
            }
            if (input_[pos_] == ',') {
                ++pos_;
                continue;
            }
            if (input_[pos_] == '}') {
                ++pos_;
                return true;
            }
            return false;
        }
        return false;
    }

    const std::string& input_;
    size_t pos_ = 0u;
};

bool parse_json_text(const std::string& text, JsonValue& out) {
    JsonParser parser(text);
    return parser.parse(out);
}

bool get_string(const JsonValue* obj, const char* key, std::string& out) {
    if (obj == nullptr || obj->type != JsonValue::Type::Object) {
        return false;
    }
    const JsonValue* value = obj->find(key);
    if (value == nullptr || value->type != JsonValue::Type::String) {
        return false;
    }
    out = value->text;
    return true;
}

bool parse_uint_text(const std::string& text, uint64_t& out) {
    if (text.empty() || text[0] == '-') {
        return false;
    }
    int base = 10;
    size_t digits_start = 0u;
    if (text.size() > 2u && text[0] == '0' && (text[1] == 'x' || text[1] == 'X')) {
        base = 16;
        digits_start = 2u;
    }
    if (digits_start >= text.size()) {
        return false;
    }
    if (base == 10 && text.size() > 1u && text[0] == '0') {
        return false;
    }
    for (size_t i = digits_start; i < text.size(); ++i) {
        const char ch = text[i];
        const bool is_digit = (ch >= '0' && ch <= '9');
        const bool is_hex = (ch >= 'a' && ch <= 'f') || (ch >= 'A' && ch <= 'F');
        if (base == 10) {
            if (!is_digit) {
                return false;
            }
        } else if (!is_digit && !is_hex) {
            return false;
        }
    }
    errno = 0;
    char* end = nullptr;
    const unsigned long long value = std::strtoull(text.c_str(), &end, base);
    if (errno != 0 || end == text.c_str() || end == nullptr || *end != '\0') {
        return false;
    }
    out = static_cast<uint64_t>(value);
    return true;
}

bool get_uint(const JsonValue* obj, const char* key, uint64_t& out) {
    if (obj == nullptr || obj->type != JsonValue::Type::Object) {
        return false;
    }
    const JsonValue* value = obj->find(key);
    if (value == nullptr) {
        return false;
    }
    if (value->type != JsonValue::Type::Number && value->type != JsonValue::Type::String) {
        return false;
    }
    return parse_uint_text(value->text, out);
}

std::string json_quote(const std::string& text) {
    std::string out;
    out.reserve(text.size() + 2u);
    out.push_back('"');
    for (char ch : text) {
        switch (ch) {
        case '"':
            out += "\\\"";
            break;
        case '\\':
            out += "\\\\";
            break;
        case '\n':
            out += "\\n";
            break;
        case '\r':
            out += "\\r";
            break;
        case '\t':
            out += "\\t";
            break;
        default:
            if (static_cast<unsigned char>(ch) < 0x20u) {
                char buf[8];
                std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned int>(ch));
                out += buf;
            } else {
                out.push_back(ch);
            }
            break;
        }
    }
    out.push_back('"');
    return out;
}

bool read_file(const std::string& path, std::string& out) {
    int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }
    out.clear();
    char buffer[4096];
    for (;;) {
        const ssize_t got = ::read(fd, buffer, sizeof(buffer));
        if (got < 0) {
            if (errno == EINTR) {
                continue;
            }
            ::close(fd);
            return false;
        }
        if (got == 0) {
            break;
        }
        out.append(buffer, static_cast<size_t>(got));
    }
    ::close(fd);
    return true;
}

bool ends_with(const std::string& text, const std::string& suffix) {
    return text.size() >= suffix.size() &&
           text.compare(text.size() - suffix.size(), suffix.size(), suffix) == 0;
}

std::string trim_copy(const std::string& text) {
    size_t begin = 0u;
    size_t end = text.size();
    while (begin < end &&
           (text[begin] == ' ' || text[begin] == '\t' || text[begin] == '\n' || text[begin] == '\r')) {
        ++begin;
    }
    while (end > begin && (text[end - 1u] == ' ' || text[end - 1u] == '\t' || text[end - 1u] == '\n' ||
                           text[end - 1u] == '\r')) {
        --end;
    }
    return text.substr(begin, end - begin);
}

void add_unique(std::vector<std::string>& list, const std::string& value) {
    if (value.empty()) {
        return;
    }
    for (const std::string& existing : list) {
        if (existing == value) {
            return;
        }
    }
    list.push_back(value);
}

}  // namespace

bool manifest_lock_alive_in(const std::string& root, const std::string& producer);

std::string runtime_dir() {
    const char* env = std::getenv("CORD_RUNTIME_DIR");
    if (env != nullptr && env[0] != '\0') {
        return std::string(env);
    }
    return std::string("/run/cord");
}

bool manifest_lock_alive(const std::string& producer) {
    return manifest_lock_alive_in(runtime_dir(), producer);
}

bool manifest_lock_alive_in(const std::string& root, const std::string& producer) {
    if (producer.empty()) {
        return false;
    }
    const std::string lock_path = root + "/locks/manifest." + producer + ".lock";
    int fd = ::open(lock_path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }
    struct flock lock;
    std::memset(&lock, 0, sizeof(lock));
    lock.l_type = F_WRLCK;
    lock.l_whence = SEEK_SET;
    lock.l_start = 0;
    lock.l_len = 1;
    const int rc = ::fcntl(fd, F_OFD_GETLK, &lock);
    ::close(fd);
    if (rc != 0) {
        return false;
    }
    return lock.l_type != F_UNLCK;
}

ManifestSnapshot scan_manifest_dir() {
    return scan_manifest_dir_in(runtime_dir());
}

ManifestSnapshot scan_manifest_dir_in(const std::string& root) {
    ManifestSnapshot snapshot;
    const std::string dir_path = root + "/manifest.d";
    DIR* dir = ::opendir(dir_path.c_str());
    if (dir == nullptr) {
        return snapshot;
    }
    std::vector<std::string> file_names;
    struct dirent* entry = nullptr;
    while ((entry = ::readdir(dir)) != nullptr) {
        const std::string name(entry->d_name);
        if (ends_with(name, ".json")) {
            file_names.push_back(name);
        }
    }
    ::closedir(dir);
    std::sort(file_names.begin(), file_names.end());

    for (const std::string& file_name : file_names) {
        const std::string path = dir_path + "/" + file_name;
        std::string content;
        if (!read_file(path, content)) {
            snapshot.diagnostics.push_back("cannot read manifest shard: " + path);
            continue;
        }
        JsonValue root_value;
        if (!parse_json_text(content, root_value) || root_value.type != JsonValue::Type::Object) {
            snapshot.diagnostics.push_back("invalid manifest json: " + path);
            continue;
        }
        std::string producer;
        if (!get_string(&root_value, "producer", producer) || producer.empty()) {
            producer = file_name.substr(0u, file_name.size() - 5u);
        }
        if (!manifest_lock_alive_in(root, producer)) {
            continue; /* 死进程残留分片直接跳过 */
        }
        bool duplicate = false;
        for (const ManifestShard& existing : snapshot.shards) {
            if (existing.producer == producer) {
                duplicate = true;
                break;
            }
        }
        if (duplicate) {
            snapshot.duplicate_producer = true;
            snapshot.diagnostics.push_back("CORD_ERR_SCHEMA_MISMATCH: duplicate manifest producer " +
                                           producer);
            continue;
        }
        ManifestShard shard;
        shard.producer = producer;
        shard.path = path;
        shard.raw_json = content;
        (void)get_string(&root_value, "control_service", shard.control_service);
        (void)get_string(&root_value, "origin_node_id", shard.origin_node_id);
        (void)get_string(&root_value, "layout_hash", shard.layout_hash);
        add_unique(snapshot.control_services, shard.control_service);

        const JsonValue* domains = root_value.find("domains");
        if (domains != nullptr && domains->type == JsonValue::Type::Array) {
            for (const JsonValue& item : domains->items) {
                if (item.type != JsonValue::Type::Object) {
                    continue;
                }
                ManifestDomain domain;
                domain.producer = producer;
                domain.control_service = shard.control_service;
                (void)get_string(&item, "name", domain.name);
                uint64_t number = 0u;
                if (get_uint(&item, "domain_id", number)) {
                    domain.domain_id = static_cast<uint32_t>(number);
                }
                if (get_uint(&item, "domain_session_id", number)) {
                    domain.domain_session_id = static_cast<uint32_t>(number);
                }
                if (get_uint(&item, "global_session_id", number)) {
                    domain.global_session_id = static_cast<uint32_t>(number);
                }
                if (get_uint(&item, "state_revision", number)) {
                    domain.state_revision = static_cast<uint32_t>(number);
                }
                if (get_uint(&item, "domain_revision", number)) {
                    domain.domain_revision = static_cast<uint32_t>(number);
                }
                std::string domain_service;
                if (get_string(&item, "control_service", domain_service) && !domain_service.empty()) {
                    domain.control_service = domain_service;
                }
                add_unique(snapshot.control_services, domain.control_service);
                snapshot.domains.push_back(domain);
            }
        }
        const JsonValue* channels = root_value.find("channels");
        if (channels != nullptr && channels->type == JsonValue::Type::Array) {
            for (const JsonValue& item : channels->items) {
                ManifestChannel channel;
                channel.producer = producer;
                if (item.type == JsonValue::Type::String) {
                    channel.name = item.text;
                } else if (item.type == JsonValue::Type::Object) {
                    (void)get_string(&item, "name", channel.name);
                    (void)get_string(&item, "domain", channel.domain);
                    (void)get_string(&item, "kind", channel.kind);
                    (void)get_string(&item, "slot_type", channel.slot_type);
                    uint64_t number = 0u;
                    if (get_uint(&item, "schema_hash", number)) {
                        channel.schema_hash = number;
                    }
                    if (get_uint(&item, "stride", number)) {
                        channel.stride = static_cast<uint32_t>(number);
                    }
                    if (get_uint(&item, "count", number)) {
                        channel.count = static_cast<uint32_t>(number);
                    }
                    if (get_uint(&item, "ring_depth", number)) {
                        channel.ring_depth = static_cast<uint32_t>(number);
                    }
                }
                if (channel.name.empty()) {
                    continue;
                }
                for (const ManifestChannel& existing : snapshot.channels) {
                    if (existing.name == channel.name && existing.producer == channel.producer) {
                        continue;
                    }
                    if (existing.name == channel.name && existing.schema_hash != channel.schema_hash) {
                        snapshot.schema_conflict = true;
                        snapshot.diagnostics.push_back("CORD_ERR_SCHEMA_MISMATCH: channel " + channel.name +
                                                       " schema_hash mismatch");
                    }
                }
                snapshot.channels.push_back(channel);
            }
        }
        snapshot.shards.push_back(shard);
    }
    return snapshot;
}

const ManifestDomain* find_domain_by_name(const ManifestSnapshot& snapshot, const std::string& name) {
    for (const ManifestDomain& domain : snapshot.domains) {
        if (domain.name == name) {
            return &domain;
        }
    }
    return nullptr;
}

const ManifestChannel* find_channel_by_name(const ManifestSnapshot& snapshot, const std::string& name) {
    for (const ManifestChannel& channel : snapshot.channels) {
        if (channel.name == name) {
            return &channel;
        }
    }
    return nullptr;
}

std::string resolve_control_service(const ManifestSnapshot& snapshot, const std::string& domain) {
    if (!domain.empty() && domain != "all") {
        const ManifestDomain* entry = find_domain_by_name(snapshot, domain);
        if (entry != nullptr && !entry->control_service.empty()) {
            return entry->control_service;
        }
        return std::string();
    }
    for (const std::string& service : snapshot.control_services) {
        if (service == "cord/sys/control/rpc") {
            return service;
        }
    }
    if (!snapshot.control_services.empty()) {
        return snapshot.control_services[0];
    }
    return std::string();
}

std::string render_manifest_json(const ManifestSnapshot& snapshot) {
    std::string out = "{";
    out += "\"schema_version\":\"1.0\",";
    out += "\"duplicate_producer\":";
    out += snapshot.duplicate_producer ? "true" : "false";
    out += ",\"schema_conflict\":";
    out += snapshot.schema_conflict ? "true" : "false";
    out += ",\"shards\":[";
    for (size_t i = 0u; i < snapshot.shards.size(); ++i) {
        const ManifestShard& shard = snapshot.shards[i];
        if (i > 0u) {
            out += ",";
        }
        out += "{\"producer\":" + json_quote(shard.producer) +
               ",\"origin_node_id\":" + json_quote(shard.origin_node_id) +
               ",\"layout_hash\":" + json_quote(shard.layout_hash) +
               ",\"control_service\":" + json_quote(shard.control_service) +
               ",\"path\":" + json_quote(shard.path) + ",\"manifest\":" + trim_copy(shard.raw_json) + "}";
    }
    out += "],\"domains\":[";
    for (size_t i = 0u; i < snapshot.domains.size(); ++i) {
        const ManifestDomain& domain = snapshot.domains[i];
        if (i > 0u) {
            out += ",";
        }
        out += "{\"name\":" + json_quote(domain.name) + ",\"producer\":" + json_quote(domain.producer) +
               ",\"domain_id\":" + std::to_string(domain.domain_id) +
               ",\"domain_session_id\":" + std::to_string(domain.domain_session_id) +
               ",\"global_session_id\":" + std::to_string(domain.global_session_id) +
               ",\"state_revision\":" + std::to_string(domain.state_revision) +
               ",\"domain_revision\":" + std::to_string(domain.domain_revision) +
               ",\"control_service\":" + json_quote(domain.control_service) + "}";
    }
    out += "],\"channels\":[";
    for (size_t i = 0u; i < snapshot.channels.size(); ++i) {
        const ManifestChannel& channel = snapshot.channels[i];
        if (i > 0u) {
            out += ",";
        }
        out += "{\"name\":" + json_quote(channel.name) + ",\"producer\":" + json_quote(channel.producer) +
               ",\"domain\":" + json_quote(channel.domain) + ",\"kind\":" + json_quote(channel.kind) +
               ",\"slot_type\":" + json_quote(channel.slot_type) +
               ",\"schema_hash\":" + std::to_string(channel.schema_hash) +
               ",\"stride\":" + std::to_string(channel.stride) +
               ",\"count\":" + std::to_string(channel.count) +
               ",\"ring_depth\":" + std::to_string(channel.ring_depth) + "}";
    }
    out += "],\"control_services\":[";
    for (size_t i = 0u; i < snapshot.control_services.size(); ++i) {
        if (i > 0u) {
            out += ",";
        }
        out += json_quote(snapshot.control_services[i]);
    }
    out += "],\"diagnostics\":[";
    for (size_t i = 0u; i < snapshot.diagnostics.size(); ++i) {
        if (i > 0u) {
            out += ",";
        }
        out += json_quote(snapshot.diagnostics[i]);
    }
    out += "]}";
    return out;
}

std::string render_manifest_table(const ManifestSnapshot& snapshot) {
    std::string out;
    out += "producer\tcontrol_service\tlayout_hash\torigin_node_id\n";
    for (const ManifestShard& shard : snapshot.shards) {
        out += shard.producer + "\t" + shard.control_service + "\t" + shard.layout_hash + "\t" +
               shard.origin_node_id + "\n";
    }
    out += "\ndomains:\nname\tdomain_id\tsession\trevision\tcontrol_service\n";
    for (const ManifestDomain& domain : snapshot.domains) {
        out += domain.name + "\t" + std::to_string(domain.domain_id) + "\t" +
               std::to_string(domain.domain_session_id) + "\t" + std::to_string(domain.domain_revision) +
               "\t" + domain.control_service + "\n";
    }
    out += "\nchannels:\nname\tproducer\tkind\tslot_type\tstride\tcount\tring_depth\n";
    for (const ManifestChannel& channel : snapshot.channels) {
        out += channel.name + "\t" + channel.producer + "\t" + channel.kind + "\t" + channel.slot_type +
               "\t" + std::to_string(channel.stride) + "\t" + std::to_string(channel.count) + "\t" +
               std::to_string(channel.ring_depth) + "\n";
    }
    return out;
}

}  // namespace cord::tools
