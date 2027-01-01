// 类型安全的 Value 访问与构造、通用小工具与确定性哈希编码器。
#pragma once

#include "common.hpp"
#include "sha256.hpp"
#include "yaml_parser.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace cord::rdt::detail {

inline Value make_bool(bool b) {
    Value v;
    v.type = VType::Bool;
    v.b = b;
    return v;
}
inline Value make_int(int64_t i) {
    Value v;
    v.type = VType::Int;
    v.i = i;
    return v;
}
inline Value make_uint(uint64_t u) {
    Value v;
    v.type = VType::Uint;
    v.u = u;
    return v;
}
inline Value make_double(double d) {
    Value v;
    v.type = VType::Double;
    v.d = d;
    return v;
}
inline Value make_string(const std::string& s) {
    Value v;
    v.type = VType::Str;
    v.s = s;
    return v;
}
inline Value make_map() {
    Value v;
    v.type = VType::Map;
    return v;
}
inline Value make_seq() {
    Value v;
    v.type = VType::Seq;
    return v;
}

inline std::string get_string(const Value& v, const std::string& k, const std::string& def = std::string()) {
    const Value* p = v.find(k);
    if (p == nullptr) {
        return def;
    }
    if (p->is_str()) {
        return p->s;
    }
    if (p->is_int()) {
        return std::to_string(p->i);
    }
    return def;
}

inline bool get_bool(const Value& v, const std::string& k, bool def = false) {
    const Value* p = v.find(k);
    if (p != nullptr && p->is_bool()) {
        return p->b;
    }
    return def;
}

inline int64_t get_int(const Value& v, const std::string& k, int64_t def = 0) {
    const Value* p = v.find(k);
    if (p == nullptr) {
        return def;
    }
    if (p->is_int()) {
        return p->i;
    }
    // 整数字段必须是 VType::Int；浮点数不得静默截断
    return def;
}

inline double get_double(const Value& v, const std::string& k, double def = 0.0) {
    const Value* p = v.find(k);
    if (p == nullptr) {
        return def;
    }
    if (p->is_double()) {
        return p->d;
    }
    if (p->is_int()) {
        return static_cast<double>(p->i);
    }
    return def;
}

inline int as_int32(int64_t v) {
    if (v < static_cast<int64_t>(std::numeric_limits<int>::min())) {
        return std::numeric_limits<int>::min();
    }
    if (v > static_cast<int64_t>(std::numeric_limits<int>::max())) {
        return std::numeric_limits<int>::max();
    }
    return static_cast<int>(v);
}

inline bool int32_in_range(int64_t v) {
    return v >= static_cast<int64_t>(std::numeric_limits<int>::min()) &&
           v <= static_cast<int64_t>(std::numeric_limits<int>::max());
}

inline Value deep_merge(const Value& base, const Value& over) {
    if (base.is_map() && over.is_map()) {
        Value out = base;
        for (const auto& kv : over.map) {
            Value* existing = out.find_mut(kv.first);
            if (existing != nullptr && existing->is_map() && kv.second.is_map()) {
                *existing = deep_merge(*existing, kv.second);
            } else {
                out.set(kv.first, kv.second);
            }
        }
        return out;
    }
    return over;
}


inline uint64_t align_up(uint64_t v, uint64_t a) {
    if (a == 0) {
        return v;
    }
    return ((v + a - 1u) / a) * a;
}

inline std::string shm_path_from_name(const std::string& name) {
    std::string rest = name;
    if (rest.compare(0, 5, "cord/") == 0) {
        rest = rest.substr(5);
    }
    for (char& c : rest) {
        if (c == '/') {
            c = '.';
        }
    }
    return "/run/cord/shm/" + rest;
}

inline bool get_pair(const Value& v, double& lo, double& hi) {
    if (!v.is_seq() || v.seq.size() != 2) {
        return false;
    }
    if (!v.seq[0].is_number() || !v.seq[1].is_number()) {
        return false;
    }
    lo = v.seq[0].as_double();
    hi = v.seq[1].as_double();
    return std::isfinite(lo) && std::isfinite(hi);
}

// ------------------------- 哈希编码器 -------------------------

class HashEncoder {
public:
    void u32(uint32_t v) {
        for (int i = 0; i < 4; ++i) {
            buf_.push_back(static_cast<char>((v >> (8 * i)) & 0xFFu));
        }
    }
    void u64(uint64_t v) {
        for (int i = 0; i < 8; ++i) {
            buf_.push_back(static_cast<char>((v >> (8 * i)) & 0xFFu));
        }
    }
    void i64(int64_t v) { u64(static_cast<uint64_t>(v)); }
    void boolean(bool b) { u32(b ? 1u : 0u); }
    void str(const std::string& s) {
        u32(static_cast<uint32_t>(s.size()));
        buf_ += s;
    }
    void dbl(double d) {
        if (d == 0.0) {
            d = 0.0;  // -0.0 归零为 +0.0
        }
        uint64_t bits = 0;
        std::memcpy(&bits, &d, sizeof(bits));
        u64(bits);
    }
    void raw(const std::string& s) { buf_ += s; }
    const std::string& bytes() const { return buf_; }

private:
    std::string buf_;
};

struct HashDigest {
    std::array<uint8_t, 32> bytes{};
    uint64_t u64 = 0;
    std::string hex8;
    std::string hex32;
};

inline HashDigest finish_hash(const HashEncoder& enc) {
    HashDigest h;
    h.bytes = Sha256::digest(enc.bytes());
    h.u64 = le_u64_from_bytes(h.bytes.data());
    h.hex8 = hex_encode(h.bytes.data(), 8);
    h.hex32 = Sha256::hex(h.bytes);
    return h;
}

}  // namespace cord::rdt::detail
