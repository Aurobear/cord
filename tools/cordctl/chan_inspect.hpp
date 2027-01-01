/**
 * @file chan_inspect.hpp
 * @brief cordctl 实时通信观测（chan list/info/hz 与 watch）入口与只读探针辅助。
 *
 * 唯一职责：以只读方式融合 manifest.d、libcord 共享内存头与 F_OFD_GETLK
 * 写者锁主 PID，提供零 DDS/零 Zenoh 的现场排障观测。
 */

#ifndef CORD_TOOLS_CHAN_INSPECT_HPP
#define CORD_TOOLS_CHAN_INSPECT_HPP

#include "manifest_client.hpp"
#include "rpc_client.hpp"

#include <cord/cord.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <string>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>
#include <vector>

namespace cord::tools {

[[nodiscard]] int run_chan_command(bool json, const std::vector<std::string>& args);
[[nodiscard]] int run_watch_command(bool json, const std::vector<std::string>& args);

namespace detail {

inline bool parse_u32_text(const std::string& text, uint32_t& out) {
    if (text.empty() || text[0] == '-')
        return false;
    errno = 0;
    char* end = nullptr;
    const unsigned long value = std::strtoul(text.c_str(), &end, 10);
    if (errno != 0 || end == text.c_str() || end == nullptr || *end != '\0' || value > 0xFFFFFFFFUL)
        return false;
    out = static_cast<uint32_t>(value);
    return true;
}

inline bool parse_u64_text(const std::string& text, uint64_t& out) {
    if (text.empty() || text[0] == '-')
        return false;
    errno = 0;
    char* end = nullptr;
    const unsigned long long value = std::strtoull(text.c_str(), &end, 10);
    if (errno != 0 || end == text.c_str() || end == nullptr || *end != '\0')
        return false;
    out = static_cast<uint64_t>(value);
    return true;
}

inline bool parse_double_text(const std::string& text, double& out) {
    if (text.empty())
        return false;
    errno = 0;
    char* end = nullptr;
    const double value = std::strtod(text.c_str(), &end);
    if (errno != 0 || end == text.c_str() || end == nullptr || *end != '\0' || !std::isfinite(value))
        return false;
    out = value;
    return true;
}

inline void sleep_ms(uint32_t ms) {
    struct timespec ts;
    ts.tv_sec = static_cast<time_t>(ms / 1000u);
    ts.tv_nsec = static_cast<long>((ms % 1000u) * 1000000u);
    (void)::nanosleep(&ts, nullptr);
}

inline std::string env_or(const char* name, const std::string& fallback) {
    const char* value = std::getenv(name);
    return (value != nullptr && value[0] != '\0') ? std::string(value) : fallback;
}

inline std::string shm_dir_path() {
    return env_or("CORD_SHM_DIR", runtime_dir() + "/shm");
}
inline std::string lock_dir_path() {
    return env_or("CORD_LOCK_DIR", runtime_dir() + "/locks");
}

inline std::string shm_filename(const std::string& channel_name) {
    if (channel_name.size() <= 5u)
        return channel_name;
    std::string rel = channel_name.substr(5u);
    for (char& ch : rel)
        if (ch == '/')
            ch = '.';
    return rel;
}

inline std::string channel_from_filename(const std::string& filename) {
    std::string out = "cord/";
    for (char ch : filename)
        out.push_back(ch == '.' ? '/' : ch);
    return out;
}

enum class Protocol : uint32_t { Unknown = 0, SnapshotRing = 1, BlobPool = 2, SvcRing = 3, SafetyPage = 4 };

inline const char* protocol_name(Protocol protocol) {
    switch (protocol) {
    case Protocol::SnapshotRing:
        return "SNAPSHOT_RING";
    case Protocol::BlobPool:
        return "BLOB_POOL";
    case Protocol::SvcRing:
        return "SVC_RING";
    case Protocol::SafetyPage:
        return "SAFETY_PAGE";
    case Protocol::Unknown:
    default:
        return "UNKNOWN";
    }
}

inline Protocol protocol_from_kind(uint32_t kind) {
    if (kind == CORD_CH_SNAPSHOT_RING)
        return Protocol::SnapshotRing;
    if (kind == CORD_CH_BLOB_POOL)
        return Protocol::BlobPool;
    if (kind == CORD_CH_SVC_RING)
        return Protocol::SvcRing;
    return Protocol::Unknown;
}

inline Protocol protocol_from_manifest_kind(const std::string& kind) {
    if (kind == "snapshot_ring")
        return Protocol::SnapshotRing;
    if (kind == "blob_pool")
        return Protocol::BlobPool;
    if (kind == "svc_ring")
        return Protocol::SvcRing;
    return Protocol::Unknown;
}

inline uint32_t kind_from_protocol(Protocol protocol) {
    if (protocol == Protocol::SnapshotRing)
        return CORD_CH_SNAPSHOT_RING;
    if (protocol == Protocol::BlobPool)
        return CORD_CH_BLOB_POOL;
    if (protocol == Protocol::SvcRing)
        return CORD_CH_SVC_RING;
    return 0u;
}

inline std::string hex64(uint64_t value) {
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%016llx", static_cast<unsigned long long>(value));
    return std::string(buffer);
}

inline std::string json_double(double value) {
    if (!std::isfinite(value))
        return "null";
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%.15g", value);
    return std::string(buffer);
}

class JsonObj final {
public:
    void add_raw(const std::string& key, const std::string& value) {
        if (!first_)
            body_.push_back(',');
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
    std::string str() const { return "{" + body_ + "}"; }

private:
    std::string body_;
    bool first_ = true;
};

inline bool probe_lock_byte(const std::string& lock_path, off_t offset, pid_t& out_pid) {
    const int fd = ::open(lock_path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0)
        return false;
    struct flock lock;
    std::memset(&lock, 0, sizeof(lock));
    lock.l_type = F_WRLCK;
    lock.l_whence = SEEK_SET;
    lock.l_start = offset;
    lock.l_len = 1;
    const int rc = ::fcntl(fd, F_OFD_GETLK, &lock);
    ::close(fd);
    if (rc != 0 || lock.l_type == F_UNLCK)
        return false;
    out_pid = lock.l_pid;
    return true;
}

inline std::string read_proc_comm(uint32_t pid) {
    if (pid == 0u)
        return "stale";
    char path[64];
    std::snprintf(path, sizeof(path), "/proc/%u/comm", pid);
    FILE* file = std::fopen(path, "r");
    if (file == nullptr)
        return "unknown";
    char buffer[128];
    if (std::fgets(buffer, sizeof(buffer), file) == nullptr) {
        std::fclose(file);
        return "unknown";
    }
    std::fclose(file);
    std::string name(buffer);
    while (!name.empty() && (name.back() == '\n' || name.back() == '\r'))
        name.pop_back();
    return name.empty() ? std::string("unknown") : name;
}

inline uint32_t find_lock_holder_pid(const std::string& lock_path) {
    DIR* proc = ::opendir("/proc");
    if (proc == nullptr)
        return 0u;
    uint32_t holder = 0u;
    struct dirent* entry = nullptr;
    while (holder == 0u && (entry = ::readdir(proc)) != nullptr) {
        const char* name = entry->d_name;
        if (name[0] < '0' || name[0] > '9')
            continue;
        const unsigned long pid_value = std::strtoul(name, nullptr, 10);
        char fd_dir[64];
        std::snprintf(fd_dir, sizeof(fd_dir), "/proc/%lu/fd", pid_value);
        DIR* fds = ::opendir(fd_dir);
        if (fds == nullptr)
            continue;
        struct dirent* fd_entry = nullptr;
        while ((fd_entry = ::readdir(fds)) != nullptr) {
            if (fd_entry->d_name[0] == '.')
                continue;
            char link_path[512];
            std::snprintf(link_path, sizeof(link_path), "%s/%s", fd_dir, fd_entry->d_name);
            char target[512];
            const ssize_t got = ::readlink(link_path, target, sizeof(target) - 1u);
            if (got <= 0)
                continue;
            target[got] = '\0';
            if (lock_path == target) {
                holder = static_cast<uint32_t>(pid_value);
                break;
            }
        }
        ::closedir(fds);
    }
    ::closedir(proc);
    return holder;
}

struct WriterInfo {
    bool active = false;
    uint32_t pid = 0u;
    std::string comm = "stale";
};

inline WriterInfo probe_writer(const std::string& channel_name, Protocol protocol,
                               uint32_t fallback_pid = 0u) {
    WriterInfo info;
    const std::string lock_path = lock_dir_path() + "/" + shm_filename(channel_name) + ".lock";
    std::vector<off_t> offsets;
    if (protocol == Protocol::SnapshotRing)
        offsets = {0};
    else if (protocol == Protocol::BlobPool)
        offsets = {0};
    else if (protocol == Protocol::SvcRing)
        offsets = {8};
    else if (protocol == Protocol::SafetyPage) {
        for (off_t i = 0; i < 13; ++i)
            offsets.push_back(i);
    }
    for (off_t offset : offsets) {
        pid_t pid = 0;
        if (probe_lock_byte(lock_path, offset, pid)) {
            info.active = true;
            if (pid > 0)
                info.pid = static_cast<uint32_t>(pid);
            else if (fallback_pid != 0u)
                info.pid = fallback_pid;
            else
                info.pid = find_lock_holder_pid(lock_path);
            info.comm = read_proc_comm(info.pid);
            return info;
        }
    }
    return info;
}

inline void skip_ws(const std::string& text, size_t& pos) {
    while (pos < text.size() &&
           (text[pos] == ' ' || text[pos] == '\t' || text[pos] == '\n' || text[pos] == '\r'))
        ++pos;
}

inline bool parse_json_string_at(const std::string& text, size_t& pos, std::string& out) {
    if (pos >= text.size() || text[pos] != '"')
        return false;
    ++pos;
    out.clear();
    while (pos < text.size()) {
        const char ch = text[pos++];
        if (ch == '"')
            return true;
        if (ch != '\\') {
            out.push_back(ch);
            continue;
        }
        if (pos >= text.size())
            return false;
        const char esc = text[pos++];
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
        default:
            out.push_back(esc);
            break;
        }
    }
    return false;
}

inline bool skip_json_value(const std::string& text, size_t& pos) {
    skip_ws(text, pos);
    if (pos >= text.size())
        return false;
    const char ch = text[pos];
    if (ch == '"') {
        std::string tmp;
        return parse_json_string_at(text, pos, tmp);
    }
    if (ch == '{' || ch == '[') {
        const char open = ch;
        const char close = (ch == '{') ? '}' : ']';
        int depth = 0;
        while (pos < text.size()) {
            const char cur = text[pos];
            if (cur == '"') {
                std::string tmp;
                if (!parse_json_string_at(text, pos, tmp))
                    return false;
                continue;
            }
            ++pos;
            if (cur == open)
                ++depth;
            else if (cur == close && --depth == 0)
                return true;
        }
        return false;
    }
    while (pos < text.size() && text[pos] != ',' && text[pos] != '}' && text[pos] != ']' &&
           text[pos] != ' ' && text[pos] != '\t' && text[pos] != '\n' && text[pos] != '\r')
        ++pos;
    return true;
}

inline bool find_member(const std::string& text, size_t obj_start, const std::string& key,
                        size_t& value_pos) {
    if (obj_start >= text.size() || text[obj_start] != '{')
        return false;
    size_t pos = obj_start + 1u;
    for (;;) {
        skip_ws(text, pos);
        if (pos >= text.size() || text[pos] == '}' || text[pos] != '"')
            return false;
        std::string name;
        if (!parse_json_string_at(text, pos, name))
            return false;
        skip_ws(text, pos);
        if (pos >= text.size() || text[pos] != ':')
            return false;
        ++pos;
        skip_ws(text, pos);
        if (name == key) {
            value_pos = pos;
            return true;
        }
        if (!skip_json_value(text, pos))
            return false;
        skip_ws(text, pos);
        if (pos < text.size() && text[pos] == ',') {
            ++pos;
            continue;
        }
        return false;
    }
}

inline std::vector<std::string> extract_slot_names(const std::string& json, const std::string& channel_name) {
    std::vector<std::string> names;
    const size_t root = json.find('{');
    if (root == std::string::npos)
        return names;
    size_t channels_pos = 0;
    if (!find_member(json, root, "channels", channels_pos) || channels_pos >= json.size() ||
        json[channels_pos] != '[')
        return names;
    size_t pos = channels_pos + 1u;
    for (;;) {
        skip_ws(json, pos);
        if (pos >= json.size() || json[pos] == ']')
            break;
        if (json[pos] != '{') {
            if (!skip_json_value(json, pos))
                break;
        } else {
            const size_t obj_start = pos;
            size_t name_pos = 0;
            if (find_member(json, obj_start, "name", name_pos)) {
                size_t name_cursor = name_pos;
                std::string cname;
                if (parse_json_string_at(json, name_cursor, cname) && cname == channel_name) {
                    size_t slots_pos = 0;
                    if (!find_member(json, obj_start, "slots", slots_pos) || slots_pos >= json.size() ||
                        json[slots_pos] != '[')
                        return names;
                    size_t sp = slots_pos + 1u;
                    for (;;) {
                        skip_ws(json, sp);
                        if (sp >= json.size() || json[sp] == ']')
                            break;
                        if (json[sp] == '{') {
                            const size_t slot_obj = sp;
                            size_t vpos = 0;
                            std::string slot_name;
                            if (find_member(json, slot_obj, "name", vpos) ||
                                find_member(json, slot_obj, "joint_name", vpos) ||
                                find_member(json, slot_obj, "ref", vpos)) {
                                size_t sq = vpos;
                                (void)parse_json_string_at(json, sq, slot_name);
                            }
                            names.push_back(slot_name);
                            if (!skip_json_value(json, sp))
                                break;
                        } else if (json[sp] == '"') {
                            std::string slot_name;
                            if (!parse_json_string_at(json, sp, slot_name))
                                break;
                            names.push_back(slot_name);
                        } else if (!skip_json_value(json, sp)) {
                            break;
                        }
                        skip_ws(json, sp);
                        if (sp < json.size() && json[sp] == ',') {
                            ++sp;
                            continue;
                        }
                        break;
                    }
                    return names;
                }
            }
            if (!skip_json_value(json, pos))
                break;
        }
        skip_ws(json, pos);
        if (pos < json.size() && json[pos] == ',') {
            ++pos;
            continue;
        }
        break;
    }
    return names;
}

inline std::vector<std::string> collect_slot_names(const ManifestSnapshot& snapshot,
                                                   const std::string& channel_name) {
    for (const ManifestShard& shard : snapshot.shards) {
        std::vector<std::string> names = extract_slot_names(shard.raw_json, channel_name);
        if (!names.empty())
            return names;
    }
    return std::vector<std::string>();
}

struct ManifestInfo {
    bool found = false;
    std::string domain;
    std::string producer;
    std::string slot_type;
    uint64_t schema_hash = 0u;
    uint32_t stride = 0u;
    uint32_t count = 0u;
    uint32_t ring_depth = 0u;
    std::vector<std::string> slot_names;
};

inline ManifestInfo lookup_manifest(const ManifestSnapshot& snapshot, const std::string& name) {
    ManifestInfo out;
    for (const ManifestChannel& channel : snapshot.channels) {
        if (channel.name == name) {
            out.found = true;
            out.domain = channel.domain;
            out.producer = channel.producer;
            out.slot_type = channel.slot_type;
            out.schema_hash = channel.schema_hash;
            out.stride = channel.stride;
            out.count = channel.count;
            out.ring_depth = channel.ring_depth;
            break;
        }
    }
    if (out.found)
        out.slot_names = collect_slot_names(snapshot, name);
    return out;
}

struct ShmNode {
    std::string name;
    Protocol protocol = Protocol::Unknown;
    uint32_t kind = 0u;
    uint32_t abi_version = 0u;
    uint32_t shm_instance_id = 0u;
    uint64_t layout_hash = 0u;
    uint64_t schema_hash = 0u;
    uint32_t slot_count = 0u;
    uint32_t slot_stride_bytes = 0u;
    uint32_t ring_depth = 0u;
    uint32_t max_readers = 0u;
    uint32_t lease_timeout_ms = 0u;
    uint32_t total_size_bytes = 0u;
    uint32_t header_writer_pid = 0u;
    std::string filename;
};

inline bool read_shm_node(const std::string& path, const std::string& filename, ShmNode& out) {
    const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0)
        return false;
    uint8_t buffer[1024];
    std::memset(buffer, 0, sizeof(buffer));
    size_t got = 0u;
    while (got < sizeof(buffer)) {
        const ssize_t n = ::read(fd, buffer + got, sizeof(buffer) - got);
        if (n <= 0)
            break;
        got += static_cast<size_t>(n);
    }
    ::close(fd);
    if (got < 4u)
        return false;
    uint32_t magic = 0u;
    std::memcpy(&magic, buffer, sizeof(magic));
    out = ShmNode();
    out.filename = filename;
    if (magic == CORD_SHM_MAGIC) {
        if (got < sizeof(cord_shm_hdr_t))
            return false;
        cord_shm_hdr_t hdr;
        std::memcpy(&hdr, buffer, sizeof(hdr));
        if (hdr.hdr_size != sizeof(cord_shm_hdr_t) || hdr.total_size_bytes < sizeof(cord_shm_hdr_t))
            return false;
        out.protocol = protocol_from_kind(hdr.kind);
        if (out.protocol == Protocol::Unknown)
            return false;
        char name_buf[CORD_NAME_MAX_BYTES];
        std::memcpy(name_buf, hdr.name, CORD_NAME_MAX_BYTES);
        name_buf[CORD_NAME_MAX_BYTES - 1u] = '\0';
        out.name = name_buf[0] != '\0' ? std::string(name_buf) : channel_from_filename(filename);
        out.kind = hdr.kind;
        out.abi_version = hdr.abi_version;
        out.shm_instance_id = hdr.shm_instance_id;
        out.layout_hash = hdr.layout_hash;
        out.schema_hash = hdr.schema_hash;
        out.slot_count = hdr.slot_count;
        out.slot_stride_bytes = hdr.slot_stride_bytes;
        out.ring_depth = hdr.ring_depth;
        out.max_readers = hdr.max_readers;
        out.lease_timeout_ms = hdr.lease_timeout_ms;
        out.total_size_bytes = hdr.total_size_bytes;
        out.header_writer_pid = hdr.writer_pid;
        return true;
    }
    if (magic == CORD_SAFETY_MAGIC) {
        if (got < sizeof(cord_safety_page_t))
            return false;
        cord_safety_page_t page;
        std::memcpy(&page, buffer, sizeof(page));
        if (page.page_size != CORD_SAFETY_PAGE_BYTES || page.max_domains == 0u ||
            page.max_domains > CORD_SAFETY_MAX_DOMAINS)
            return false;
        out.protocol = Protocol::SafetyPage;
        out.kind = 0u;
        out.name = channel_from_filename(filename);
        out.abi_version = page.abi_version;
        out.shm_instance_id = page.shm_instance_id;
        out.layout_hash = page.layout_hash;
        out.slot_count = page.max_domains;
        out.slot_stride_bytes = 64u;
        out.total_size_bytes = CORD_SAFETY_PAGE_BYTES;
        return true;
    }
    return false;
}

inline std::string geometry_string(const ShmNode& node) {
    if (node.protocol == Protocol::BlobPool)
        return std::to_string(node.ring_depth) + "x" + std::to_string(node.slot_stride_bytes);
    return std::to_string(node.slot_count) + "x" + std::to_string(node.slot_stride_bytes);
}

}  // namespace detail

}  // namespace cord::tools

#endif /* CORD_TOOLS_CHAN_INSPECT_HPP */
