/**
 * @file manifest_writer.cpp
 * @brief cord-periphd 独占 manifest 分片持久锁与断电原子写入实现。
 */

#include "manifest_writer.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sstream>
#include <sys/stat.h>
#include <unistd.h>

namespace cord::periphd {

namespace {

bool mkdir_p(const std::string& path) noexcept {
    if (path.empty()) {
        return false;
    }
    std::string cur;
    std::size_t start = 0u;
    if (path[0] == '/') {
        cur = "/";
        start = 1u;
    }
    while (start < path.size()) {
        const std::size_t slash = path.find('/', start);
        const std::string part =
            (slash == std::string::npos) ? path.substr(start) : path.substr(start, slash - start);
        if (!part.empty()) {
            if (cur.size() > 1u && cur.back() != '/') {
                cur.push_back('/');
            }
            cur += part;
            if (::mkdir(cur.c_str(), 0755) != 0 && errno != EEXIST) {
                return false;
            }
        }
        if (slash == std::string::npos) {
            break;
        }
        start = slash + 1u;
    }
    return true;
}

std::string json_escape(const std::string& in) {
    std::string out;
    out.reserve(in.size() + 8u);
    for (char ch : in) {
        if (ch == '"' || ch == '\\') {
            out.push_back('\\');
        }
        out.push_back(ch);
    }
    return out;
}

bool write_all(int fd, const char* data, std::size_t len) noexcept {
    std::size_t done = 0u;
    while (done < len) {
        const ssize_t n = ::write(fd, data + done, len - done);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        done += static_cast<std::size_t>(n);
    }
    return true;
}

bool lock_file_exclusive(int fd) noexcept {
    struct flock fl{};
    fl.l_type = F_WRLCK;
    fl.l_whence = SEEK_SET;
    fl.l_start = 0;
    fl.l_len = 0;
#ifdef F_OFD_SETLKW
    for (;;) {
        if (::fcntl(fd, F_OFD_SETLKW, &fl) == 0) {
            return true;
        }
        const int err = errno;
        if (err == EINTR) {
            continue;
        }
        if (err == EINVAL) {
            break; /* 仅当内核不支持 OFD 锁时回退到 F_SETLKW */
        }
        return false;
    }
#endif
    while (::fcntl(fd, F_SETLKW, &fl) != 0) {
        if (errno == EINTR) {
            continue;
        }
        return false;
    }
    return true;
}

void unlock_file(int fd) noexcept {
    struct flock fl{};
    fl.l_type = F_UNLCK;
    fl.l_whence = SEEK_SET;
    fl.l_start = 0;
    fl.l_len = 0;
#ifdef F_OFD_SETLK
    if (::fcntl(fd, F_OFD_SETLK, &fl) == 0) {
        return;
    }
#endif
    (void)::fcntl(fd, F_SETLK, &fl);
}

}  // namespace

std::string build_periphd_manifest_json(const PeriphdConfig& cfg) {
    std::ostringstream oss;
    oss << "{\n"
        << "  \"schema_version\": \"1.0\",\n"
        << "  \"producer\": \"periphd\",\n"
        << "  \"origin_node_id\": \"" << json_escape(cfg.node_id) << "\",\n"
        << "  \"layout_hash\": \"" << json_escape(cfg.layout_hash_hex) << "\",\n"
        << "  \"ic_layout_hash\": \"" << json_escape(cfg.ic_layout_hash_hex) << "\",\n"
        << "  \"control_service\": \"" << json_escape(cfg.rpc_service_name) << "\",\n"
        << "  \"pid\": " << static_cast<long>(::getpid()) << ",\n"
        << "  \"periphd_safety_slot\": " << cfg.periphd_safety_slot << ",\n"
        << "  \"channels\": [\n"
        << "    {\"name\": \"" << json_escape(cfg.ch_power_state)
        << "\", \"kind\": \"SNAPSHOT_RING\", \"role\": \"writer\"},\n"
        << "    {\"name\": \"" << json_escape(cfg.ch_battery_l_state)
        << "\", \"kind\": \"SNAPSHOT_RING\", \"role\": \"writer\"},\n"
        << "    {\"name\": \"" << json_escape(cfg.ch_battery_r_state)
        << "\", \"kind\": \"SNAPSHOT_RING\", \"role\": \"writer\"},\n"
        << "    {\"name\": \"" << json_escape(cfg.ch_io_aux_state)
        << "\", \"kind\": \"SNAPSHOT_RING\", \"role\": \"writer\"},\n"
        << "    {\"name\": \"" << json_escape(cfg.ch_io_aux_cmd)
        << "\", \"kind\": \"SNAPSHOT_RING\", \"role\": \"reader\"}\n"
        << "  ]\n"
        << "}\n";
    return oss.str();
}

bool write_periphd_manifest_atomic(const PeriphdConfig& cfg, std::string* err_out) noexcept {
    try {
        std::string root = cfg.runtime_dir;
        if (root.empty()) {
            const char* env = ::getenv("CORD_RUNTIME_DIR");
            root = (env != nullptr && env[0] != '\0') ? std::string(env) : std::string("/run/cord");
        }
        const std::string locks_dir = root + "/locks";
        const std::string manifest_dir = root + "/manifest.d";
        if (!mkdir_p(locks_dir) || !mkdir_p(manifest_dir)) {
            if (err_out != nullptr) {
                *err_out = "failed to create manifest directories under " + root;
            }
            return false;
        }

        const std::string lock_path = locks_dir + "/manifest.periphd.lock";
        const int lock_fd = ::open(lock_path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0644);
        if (lock_fd < 0) {
            if (err_out != nullptr) {
                *err_out = "failed to open manifest lock: " + lock_path;
            }
            return false;
        }
        if (!lock_file_exclusive(lock_fd)) {
            ::close(lock_fd);
            if (err_out != nullptr) {
                *err_out = "failed to acquire manifest lock";
            }
            return false;
        }

        const std::string payload = build_periphd_manifest_json(cfg);
        const std::string tmp_path =
            manifest_dir + "/.periphd.json.tmp." + std::to_string(static_cast<long>(::getpid()));
        const std::string dst_path = manifest_dir + "/periphd.json";

        bool ok = false;
        const int tmp_fd = ::open(tmp_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
        if (tmp_fd >= 0) {
            if (write_all(tmp_fd, payload.data(), payload.size()) && ::fsync(tmp_fd) == 0) {
                ::close(tmp_fd);
                if (::rename(tmp_path.c_str(), dst_path.c_str()) == 0) {
                    const int dir_fd = ::open(manifest_dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
                    if (dir_fd >= 0) {
                        (void)::fsync(dir_fd);
                        ::close(dir_fd);
                    }
                    ok = true;
                }
            } else {
                ::close(tmp_fd);
            }
            if (!ok) {
                (void)::unlink(tmp_path.c_str());
            }
        }

        unlock_file(lock_fd);
        ::close(lock_fd);
        if (!ok && err_out != nullptr) {
            *err_out = "failed to atomically write " + dst_path;
        }
        return ok;
    } catch (...) {
        if (err_out != nullptr) {
            *err_out = "exception while writing periphd manifest";
        }
        return false;
    }
}

}  // namespace cord::periphd
