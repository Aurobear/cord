/**
 * @file manifest_writer.cpp
 * @brief manifest 分片 JSON 构造、独立持久 OFD 锁与原子替换实现。
 *
 * 唯一职责：构造只读拓扑自省 JSON（domains/actuator_groups/channels/calibration_summary），
 * 持锁后通过同目录 .tmp + fsync + rename 更新分片；严禁在改名 inode 上加锁。
 */

#include "manifest_writer.hpp"

#include "fs_atomic.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

namespace cord::hald {

namespace {

bool valid_producer(const std::string& producer) {
    if (producer.empty() || producer.size() > 48u) {
        return false;
    }
    for (const char ch : producer) {
        if (!((ch >= 'a' && ch <= 'z') || (ch >= '0' && ch <= '9') || ch == '_')) {
            return false;
        }
    }
    return true;
}

std::string runtime_root() {
    const char* env = ::getenv("CORD_RUNTIME_DIR");
    if (env != nullptr && env[0] != '\0') {
        return std::string(env);
    }
    return "/run/cord";
}

json::Value make_string(const std::string& value) {
    json::Value v;
    v.type = json::Type::kString;
    v.string_value = value;
    return v;
}

json::Value make_number(double value) {
    json::Value v;
    v.type = json::Type::kNumber;
    v.number_value = value;
    return v;
}

json::Value make_integer(int64_t value) {
    json::Value v;
    v.type = json::Type::kNumber;
    v.number_is_integer = true;
    v.int_value = value;
    v.number_value = static_cast<double>(value);
    return v;
}

json::Value make_uint64(uint64_t value) {
    json::Value v;
    v.type = json::Type::kNumber;
    v.number_is_integer = true;
    v.int_value = 0;
    v.number_value = static_cast<double>(value);
    v.raw_number = std::to_string(value);
    return v;
}

json::Value make_bool(bool value) {
    json::Value v;
    v.type = json::Type::kBool;
    v.bool_value = value;
    return v;
}

json::Value make_array() {
    json::Value v;
    v.type = json::Type::kArray;
    return v;
}

json::Value make_object() {
    json::Value v;
    v.type = json::Type::kObject;
    return v;
}

void add_field(json::Value& object, const char* key, json::Value value) {
    object.object.emplace_back(key, std::move(value));
}

}  // namespace

std::string build_manifest_json(const LoadedRdt& rdt, const LoadedCalibration& calibration,
                                const std::string& producer, const std::string& domain_name,
                                const std::string& control_service) {
    json::Value root = make_object();
    add_field(root, "schema_version", make_string("1.0"));
    add_field(root, "producer", make_string(producer));
    add_field(root, "origin_node_id", make_string(rdt.node_id));
    add_field(root, "layout_hash", make_string(rdt.hashes.layout_hash_hex));
    add_field(root, "layout_hash_u64", make_string(rdt.hashes.layout_hash_hex));
    add_field(root, "ic_layout_hash", make_string(rdt.hashes.ic_layout_hash_hex));
    add_field(root, "control_service", make_string(control_service));
    add_field(root, "pid", make_integer(static_cast<int64_t>(::getpid())));

    json::Value domains = make_array();
    for (const RdtDomain& domain : rdt.domains) {
        if (!domain_name.empty() && domain.name != domain_name) {
            continue;
        }
        json::Value item = make_object();
        add_field(item, "name", make_string(domain.name));
        add_field(item, "domain_id", make_integer(static_cast<int64_t>(domain.domain_id)));
        add_field(item, "fault_scope", make_string(domain.fault_scope));
        add_field(item, "cycle_us", make_integer(static_cast<int64_t>(domain.cycle_us)));
        add_field(item, "heartbeat_timeout_ms",
                  make_integer(static_cast<int64_t>(domain.heartbeat_timeout_ms)));
        add_field(item, "host_core", make_string(domain.host_core));
        add_field(item, "process_mode", make_string(domain.process_mode));
        add_field(item, "control_service", make_string(domain.control_service));
        domains.array.push_back(std::move(item));
    }
    add_field(root, "domains", std::move(domains));

    json::Value groups = make_array();
    for (const RdtGroup& group : rdt.actuator_groups) {
        if (!domain_name.empty()) {
            const RdtDomain* owning = nullptr;
            for (const RdtDomain& domain : rdt.domains) {
                if (domain.name == domain_name) {
                    owning = &domain;
                    break;
                }
            }
            if (owning == nullptr || group.domain != owning->name) {
                continue;
            }
        }
        json::Value item = make_object();
        add_field(item, "name", make_string(group.name));
        add_field(item, "domain", make_string(group.domain));
        add_field(item, "fault_scope", make_string(group.fault_scope));
        add_field(item, "state_ring_depth", make_integer(static_cast<int64_t>(group.state_ring_depth)));
        add_field(item, "cmd_ring_depth", make_integer(static_cast<int64_t>(group.cmd_ring_depth)));
        add_field(item, "cmd_timeout_ms", make_integer(static_cast<int64_t>(group.cmd_timeout_ms)));
        add_field(item, "cmd_timeout_action", make_string(group.cmd_timeout_action));
        json::Value slots = make_array();
        for (const RdtSlot& slot : group.slots) {
            json::Value sv = make_object();
            add_field(sv, "slot", make_integer(static_cast<int64_t>(slot.slot)));
            add_field(sv, "joint_name", make_string(slot.joint_name));
            add_field(sv, "source", make_string(slot.source));
            add_field(sv, "ref", make_string(slot.ref));
            add_field(sv, "direction", make_integer(static_cast<int64_t>(slot.direction)));
            add_field(sv, "ignore", make_bool(slot.ignore));
            add_field(sv, "sparse", make_bool(slot.sparse));
            if (slot.has_pos_limit) {
                json::Value lim = make_array();
                lim.array.push_back(make_number(slot.pos_min));
                lim.array.push_back(make_number(slot.pos_max));
                add_field(sv, "pos_limit", std::move(lim));
            }
            if (slot.has_effort_limit) {
                add_field(sv, "effort_limit", make_number(slot.effort_limit));
            }
            if (slot.has_velocity_limit) {
                add_field(sv, "velocity_limit", make_number(slot.velocity_limit));
            }
            slots.array.push_back(std::move(sv));
        }
        add_field(item, "slots", std::move(slots));
        groups.array.push_back(std::move(item));
    }
    add_field(root, "actuator_groups", std::move(groups));

    json::Value channels = make_array();
    for (const RdtChannel& channel : rdt.channels) {
        if (!domain_name.empty() && !channel.domain.empty() && channel.domain != domain_name) {
            continue;
        }
        json::Value item = make_object();
        add_field(item, "name", make_string(channel.name));
        add_field(item, "domain", make_string(channel.domain));
        add_field(item, "kind", make_string(channel.kind));
        add_field(item, "slot_type", make_string(channel.slot_type));
        add_field(item, "c_struct", make_string(channel.c_struct));
        add_field(item, "schema_hash", make_uint64(channel.schema_hash));
        add_field(item, "stride", make_integer(static_cast<int64_t>(channel.stride)));
        add_field(item, "count", make_integer(static_cast<int64_t>(channel.count)));
        add_field(item, "ring_depth", make_integer(static_cast<int64_t>(channel.ring_depth)));
        add_field(item, "shm_path", make_string(channel.shm_path));
        channels.array.push_back(std::move(item));
    }
    add_field(root, "channels", std::move(channels));

    json::Value calibration_summary = make_object();
    add_field(calibration_summary, "path", make_string(calibration.path));
    add_field(calibration_summary, "loaded", make_bool(calibration.loaded));
    add_field(calibration_summary, "corrupt_locked", make_bool(calibration.corrupt_locked));
    add_field(calibration_summary, "zero_initialized", make_bool(calibration.zero_initialized));
    add_field(calibration_summary, "calibration_hash", make_string(calibration.calibration_hash));
    add_field(root, "calibration_summary", std::move(calibration_summary));

    return json::serialize_canonical(root, {});
}

ManifestWriter::~ManifestWriter() {
    release();
}

int32_t ManifestWriter::open_and_write(const LoadedRdt& rdt, const LoadedCalibration& calibration,
                                       const std::string& producer, const std::string& domain_name,
                                       const std::string& control_service, std::string* error) {
    if (!valid_producer(producer)) {
        if (error != nullptr) {
            *error = "manifest producer 非法";
        }
        return CORD_ERR_INVAL;
    }
    const std::string root = runtime_root();
    const std::string locks_dir = root + "/locks";
    const std::string manifest_dir = root + "/manifest.d";
    if (!fs::ensure_dir_recursive(locks_dir) || !fs::ensure_dir_recursive(manifest_dir)) {
        if (error != nullptr) {
            *error = "无法创建 manifest 目录";
        }
        return CORD_ERR_IO;
    }
    lock_path_ = locks_dir + "/manifest." + producer + ".lock";
    manifest_path_ = manifest_dir + "/" + producer + ".json";
    if (lock_fd_ < 0) {
        const int fd = ::open(lock_path_.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0644);
        if (fd < 0) {
            if (error != nullptr) {
                *error = "无法打开 manifest 锁文件";
            }
            return CORD_ERR_IO;
        }
        struct flock fl;
        std::memset(&fl, 0, sizeof(fl));
        fl.l_type = F_WRLCK;
        fl.l_whence = SEEK_SET;
        fl.l_start = 0;
        fl.l_len = 1;
        if (::fcntl(fd, F_OFD_SETLK, &fl) != 0) {
            const int err = errno;
            ::close(fd);
            if (error != nullptr) {
                *error = "manifest 锁被占用";
            }
            return (err == EACCES || err == EAGAIN) ? CORD_ERR_BUSY : CORD_ERR_IO;
        }
        lock_fd_ = fd;
    }
    const std::string json_text =
        build_manifest_json(rdt, calibration, producer, domain_name, control_service);
    const int32_t rewrite_rc = rewrite(json_text, error);
    if (rewrite_rc != CORD_OK) {
        release();
    }
    return rewrite_rc;
}

int32_t ManifestWriter::rewrite(const std::string& json_text, std::string* error) {
    if (manifest_path_.empty()) {
        if (error != nullptr) {
            *error = "manifest 尚未初始化";
        }
        return CORD_ERR_INVAL;
    }
    if (!fs::write_file_atomic(manifest_path_, json_text, false, error)) {
        return CORD_ERR_IO;
    }
    return CORD_OK;
}

void ManifestWriter::release() noexcept {
    if (lock_fd_ >= 0) {
        struct flock fl;
        std::memset(&fl, 0, sizeof(fl));
        fl.l_type = F_UNLCK;
        fl.l_whence = SEEK_SET;
        fl.l_start = 0;
        fl.l_len = 1;
        (void)::fcntl(lock_fd_, F_OFD_SETLK, &fl);
        ::close(lock_fd_);
        lock_fd_ = -1;
    }
}

}  // namespace cord::hald
