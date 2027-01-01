// 内置纯 C++20 SHA-256（零外部库依赖，跨架构逐位一致）。
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace cord::rdt {

class Sha256 {
public:
    Sha256() { reset(); }
    void reset();
    void update(const void* data, std::size_t len);
    void update(const std::string& s) { update(s.data(), s.size()); }
    std::array<uint8_t, 32> finish();

    static std::array<uint8_t, 32> digest(const std::string& data) {
        Sha256 h;
        h.update(data);
        return h.finish();
    }
    static std::string hex(const std::array<uint8_t, 32>& d);

private:
    void transform(const uint8_t block[64]);
    uint32_t state_[8];
    uint64_t total_bits_;
    uint8_t buffer_[64];
    std::size_t buffer_len_;
};

}  // namespace cord::rdt
