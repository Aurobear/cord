/**
 * @file fs_atomic.cpp
 * @brief 共用原子文件 I/O 工具实现（mkdir/fsync/rename/备份）。
 */

#include "fs_atomic.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

namespace cord::hald::fs {

bool ensure_dir_recursive(const std::string& dir) {
    if (dir.empty() || dir == "." || dir == "/") {
        return true;
    }
    std::string current;
    if (dir[0] == '/') {
        current = "/";
    }
    std::size_t start = 0u;
    while (start < dir.size()) {
        const std::size_t slash = dir.find('/', start);
        const std::size_t end = (slash == std::string::npos) ? dir.size() : slash;
        const std::string part = dir.substr(start, end - start);
        if (!part.empty()) {
            if (!current.empty() && current.back() != '/') {
                current.push_back('/');
            }
            current += part;
            if (::mkdir(current.c_str(), 0755) != 0 && errno != EEXIST) {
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

std::string dirname_of(const std::string& path) {
    const std::size_t slash = path.find_last_of('/');
    if (slash == std::string::npos) {
        return ".";
    }
    if (slash == 0u) {
        return "/";
    }
    return path.substr(0u, slash);
}

bool path_exists(const std::string& path) {
    struct stat st;
    return ::stat(path.c_str(), &st) == 0;
}

bool write_all_fd(int fd, const void* data, std::size_t bytes) {
    const char* ptr = static_cast<const char*>(data);
    std::size_t offset = 0u;
    while (offset < bytes) {
        const ssize_t written = ::write(fd, ptr + offset, bytes - offset);
        if (written < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        offset += static_cast<std::size_t>(written);
    }
    return true;
}

bool write_all_fd(int fd, const std::string& data) {
    return write_all_fd(fd, data.data(), data.size());
}

bool fsync_dir(const std::string& dir) {
    const int fd = ::open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }
    const bool ok = (::fsync(fd) == 0);
    ::close(fd);
    return ok;
}

namespace {

bool copy_file_synced(const std::string& src_path, const std::string& dst_path) {
    const int in_fd = ::open(src_path.c_str(), O_RDONLY | O_CLOEXEC);
    if (in_fd < 0) {
        return false;
    }
    const int out_fd = ::open(dst_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (out_fd < 0) {
        ::close(in_fd);
        return false;
    }
    bool ok = true;
    char buf[16384];
    for (;;) {
        const ssize_t got = ::read(in_fd, buf, sizeof(buf));
        if (got < 0) {
            if (errno == EINTR) {
                continue;
            }
            ok = false;
            break;
        }
        if (got == 0) {
            break;
        }
        if (!write_all_fd(out_fd, buf, static_cast<std::size_t>(got))) {
            ok = false;
            break;
        }
    }
    if (ok && ::fsync(out_fd) != 0) {
        ok = false;
    }
    ::close(in_fd);
    ::close(out_fd);
    if (!ok) {
        ::unlink(dst_path.c_str());
    }
    return ok;
}

}  // namespace

bool write_file_atomic(const std::string& path, const std::string& content, bool backup_existing,
                       std::string* error) {
    if (path.empty()) {
        if (error != nullptr) {
            *error = "原子写入路径为空";
        }
        return false;
    }
    const std::string dir = dirname_of(path);
    if (!ensure_dir_recursive(dir)) {
        if (error != nullptr) {
            *error = "无法创建目录: " + dir;
        }
        return false;
    }
    const std::string tmp_path = path + ".tmp";
    const int fd = ::open(tmp_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) {
        if (error != nullptr) {
            *error = "无法创建临时文件: " + tmp_path;
        }
        return false;
    }
    bool ok = write_all_fd(fd, content);
    if (ok && ::fsync(fd) != 0) {
        ok = false;
    }
    if (::close(fd) != 0) {
        ok = false;
    }
    if (!ok) {
        ::unlink(tmp_path.c_str());
        if (error != nullptr) {
            *error = "临时文件写入或 fsync 失败: " + tmp_path;
        }
        return false;
    }
    if (backup_existing && path_exists(path)) {
        const std::string bak_path = path + ".bak";
        const std::string bak_tmp = bak_path + ".tmp";
        if (!copy_file_synced(path, bak_tmp) || ::rename(bak_tmp.c_str(), bak_path.c_str()) != 0) {
            ::unlink(bak_tmp.c_str());
            ::unlink(tmp_path.c_str());
            if (error != nullptr) {
                *error = "备份原文件失败: " + path;
            }
            return false;
        }
        (void)fsync_dir(dir);
    }
    if (::rename(tmp_path.c_str(), path.c_str()) != 0) {
        ::unlink(tmp_path.c_str());
        if (error != nullptr) {
            *error = "原子替换失败: " + path;
        }
        return false;
    }
    (void)fsync_dir(dir);
    return true;
}

}  // namespace cord::hald::fs
