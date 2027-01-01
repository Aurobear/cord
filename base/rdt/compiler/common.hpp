// CordOS RDT 编译器公共工具：诊断收集、字符串校验、文件原子读写、FNV-1a 64。
#pragma once

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <vector>

namespace cord::rdt {

struct Diag {
    std::string code;
    std::string path;
    std::string message;
};

struct Diagnostics {
    std::vector<Diag> items;

    void add(const std::string& code, const std::string& path, const std::string& message) {
        items.push_back(Diag{code, path, message});
    }
    bool empty() const { return items.empty(); }
    std::size_t count() const { return items.size(); }
    void print() const {
        for (const Diag& d : items) {
            std::fprintf(stderr, "[%s] %s: %s\n", d.code.c_str(), d.path.c_str(), d.message.c_str());
        }
    }
};

constexpr std::size_t kMaxInputBytes = 4u * 1024u * 1024u;

inline bool read_file_limited(const std::string& path, std::string& out, Diagnostics& diag,
                              const std::string& size_code) {
    int fd = ::open(path.c_str(), O_RDONLY);
    if (fd < 0) {
        diag.add("RDT_E100", path, std::string("无法打开文件: ") + std::strerror(errno));
        return false;
    }
    struct stat st;
    if (::fstat(fd, &st) != 0) {
        diag.add("RDT_E100", path, std::string("无法读取文件元信息: ") + std::strerror(errno));
        ::close(fd);
        return false;
    }
    if (st.st_size < 0 || static_cast<uint64_t>(st.st_size) > kMaxInputBytes) {
        diag.add(size_code, path, "文件大小超过 4 MiB 上限");
        ::close(fd);
        return false;
    }
    out.clear();
    out.reserve(static_cast<std::size_t>(st.st_size));
    char buf[8192];
    for (;;) {
        ssize_t n = ::read(fd, buf, sizeof(buf));
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            diag.add("RDT_E100", path, std::string("读取文件失败: ") + std::strerror(errno));
            ::close(fd);
            return false;
        }
        if (n == 0) {
            break;
        }
        out.append(buf, static_cast<std::size_t>(n));
        if (out.size() > kMaxInputBytes) {
            diag.add(size_code, path, "文件大小超过 4 MiB 上限");
            ::close(fd);
            return false;
        }
    }
    ::close(fd);
    return true;
}

inline bool write_file_atomic(const std::string& path, const std::string& content, Diagnostics& diag) {
    std::string dir = ".";
    std::size_t slash = path.find_last_of('/');
    if (slash != std::string::npos) {
        dir = (slash == 0) ? "/" : path.substr(0, slash);
    }
    std::string tmpl = path + ".tmp.XXXXXX";
    std::vector<char> tmpbuf(tmpl.begin(), tmpl.end());
    tmpbuf.push_back('\0');
    int fd = ::mkstemp(tmpbuf.data());
    if (fd < 0) {
        diag.add("RDT_E501", path, std::string("无法创建临时文件: ") + std::strerror(errno));
        return false;
    }
    std::string tmp(tmpbuf.data());
    (void)::fchmod(fd, 0644);
    std::size_t off = 0;
    while (off < content.size()) {
        ssize_t n = ::write(fd, content.data() + off, content.size() - off);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            diag.add("RDT_E502", path, std::string("写入临时文件失败: ") + std::strerror(errno));
            ::close(fd);
            ::unlink(tmp.c_str());
            return false;
        }
        off += static_cast<std::size_t>(n);
    }
    if (::fsync(fd) != 0) {
        diag.add("RDT_E503", path, std::string("fsync 临时文件失败: ") + std::strerror(errno));
        ::close(fd);
        ::unlink(tmp.c_str());
        return false;
    }
    if (::close(fd) != 0) {
        diag.add("RDT_E503", path, std::string("关闭临时文件失败: ") + std::strerror(errno));
        ::unlink(tmp.c_str());
        return false;
    }
    if (::rename(tmp.c_str(), path.c_str()) != 0) {
        diag.add("RDT_E504", path, std::string("rename 原子替换失败: ") + std::strerror(errno));
        ::unlink(tmp.c_str());
        return false;
    }
    int dfd = ::open(dir.c_str(), O_RDONLY | O_DIRECTORY);
    if (dfd < 0) {
        diag.add("RDT_E505", path, std::string("无法打开输出目录以 fsync: ") + std::strerror(errno));
        return false;
    }
    if (::fsync(dfd) != 0) {
        int e = errno;
        ::close(dfd);
        if (e != EINVAL && e != EROFS) {
            diag.add("RDT_E506", path, std::string("fsync 目录失败: ") + std::strerror(e));
            return false;
        }
        return true;
    }
    ::close(dfd);
    return true;
}

inline bool is_lower_alpha(char c) {
    return c >= 'a' && c <= 'z';
}
inline bool is_digit(char c) {
    return c >= '0' && c <= '9';
}
inline bool is_lower_alnum_us(char c) {
    return is_lower_alpha(c) || is_digit(c) || c == '_';
}

// ^[a-z][a-z0-9_]{0,15}$
inline bool is_ident16(const std::string& s) {
    if (s.empty() || s.size() > 16) {
        return false;
    }
    if (!is_lower_alpha(s[0])) {
        return false;
    }
    for (std::size_t i = 1; i < s.size(); ++i) {
        if (!is_lower_alnum_us(s[i])) {
            return false;
        }
    }
    return true;
}

// 非空且仅含 [a-z0-9_-]
inline bool is_frame_id(const std::string& s) {
    if (s.empty()) {
        return false;
    }
    for (char c : s) {
        if (!(is_lower_alpha(c) || is_digit(c) || c == '_' || c == '-')) {
            return false;
        }
    }
    return true;
}

// ^cord/(sys|actuator|sensor|periph|motion|app)/[a-z][a-z0-9_]{0,19}/[a-z][a-z0-9_]{0,15}$
inline bool is_channel_name(const std::string& s) {
    if (s.size() > 47) {
        return false;
    }
    const std::string prefix = "cord/";
    if (s.compare(0, prefix.size(), prefix) != 0) {
        return false;
    }
    std::size_t p = prefix.size();
    std::size_t slash1 = s.find('/', p);
    if (slash1 == std::string::npos) {
        return false;
    }
    std::string cat = s.substr(p, slash1 - p);
    if (!(cat == "sys" || cat == "actuator" || cat == "sensor" || cat == "periph" || cat == "motion" ||
          cat == "app")) {
        return false;
    }
    std::size_t p2 = slash1 + 1;
    std::size_t slash2 = s.find('/', p2);
    if (slash2 == std::string::npos) {
        return false;
    }
    std::string inst = s.substr(p2, slash2 - p2);
    std::string ep = s.substr(slash2 + 1);
    if (inst.empty() || inst.size() > 20) {
        return false;
    }
    if (!is_lower_alpha(inst[0])) {
        return false;
    }
    for (std::size_t i = 1; i < inst.size(); ++i) {
        if (!is_lower_alnum_us(inst[i])) {
            return false;
        }
    }
    if (ep.empty() || ep.size() > 16) {
        return false;
    }
    if (!is_lower_alpha(ep[0])) {
        return false;
    }
    for (std::size_t i = 1; i < ep.size(); ++i) {
        if (!is_lower_alnum_us(ep[i])) {
            return false;
        }
    }
    return true;
}

inline uint64_t fnv1a_64(const std::string& s) {
    uint64_t h = 14695981039346656037ULL;
    for (unsigned char c : s) {
        h ^= static_cast<uint64_t>(c);
        h *= 1099511628211ULL;
    }
    return h;
}

inline std::string hex_encode(const uint8_t* data, std::size_t n) {
    static const char* kHex = "0123456789abcdef";
    std::string out;
    out.reserve(n * 2);
    for (std::size_t i = 0; i < n; ++i) {
        out.push_back(kHex[(data[i] >> 4) & 0x0Fu]);
        out.push_back(kHex[data[i] & 0x0Fu]);
    }
    return out;
}

inline uint64_t le_u64_from_bytes(const uint8_t* p) {
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i) {
        v |= static_cast<uint64_t>(p[i]) << (8 * i);
    }
    return v;
}

}  // namespace cord::rdt
