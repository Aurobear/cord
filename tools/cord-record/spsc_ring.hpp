/**
 * @file spsc_ring.hpp
 * @brief 预分配固定容量无锁单写单读字节环（用于隔离 1kHz Reader 与写盘线程）。
 *
 * 唯一职责：在构造时一次性预分配内存，提供定长帧边界保留的 push/pop，
 * 严禁运行期扩容；环满直接拒绝并累计 dropped 计数，绝不阻塞写者。
 */

#ifndef CORD_TOOLS_SPSC_RING_HPP
#define CORD_TOOLS_SPSC_RING_HPP

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

namespace cord::tools {

class SpscByteRing final {
public:
    explicit SpscByteRing(size_t capacity_bytes) {
        capacity_ = 4096u;
        while (capacity_ < capacity_bytes) {
            capacity_ <<= 1u;
        }
        mask_ = capacity_ - 1u;
        buffer_ = std::make_unique<uint8_t[]>(capacity_);
        head_.store(0u, std::memory_order_relaxed);
        tail_.store(0u, std::memory_order_relaxed);
        dropped_.store(0u, std::memory_order_relaxed);
        closed_.store(false, std::memory_order_relaxed);
    }

    ~SpscByteRing() = default;
    SpscByteRing(const SpscByteRing&) = delete;
    SpscByteRing& operator=(const SpscByteRing&) = delete;

    [[nodiscard]] bool push(const void* data, size_t size) {
        if (size > 0x7FFFFFFFu || size > capacity_ || buffer_ == nullptr) {
            dropped_.fetch_add(1u, std::memory_order_relaxed);
            return false;
        }
        if (data == nullptr && size > 0u) {
            dropped_.fetch_add(1u, std::memory_order_relaxed);
            return false;
        }
        const size_t head = head_.load(std::memory_order_relaxed);
        const size_t tail = tail_.load(std::memory_order_acquire);
        const size_t used = head - tail;
        const size_t need = 4u + size;
        if (need > capacity_ - used) {
            dropped_.fetch_add(1u, std::memory_order_relaxed);
            return false;
        }
        const size_t pos = head & mask_;
        uint8_t len_bytes[4];
        const uint32_t len32 = static_cast<uint32_t>(size);
        len_bytes[0] = static_cast<uint8_t>(len32 & 0xFFu);
        len_bytes[1] = static_cast<uint8_t>((len32 >> 8) & 0xFFu);
        len_bytes[2] = static_cast<uint8_t>((len32 >> 16) & 0xFFu);
        len_bytes[3] = static_cast<uint8_t>((len32 >> 24) & 0xFFu);
        copy_in(pos, len_bytes, 4u);
        copy_in((pos + 4u) & mask_, static_cast<const uint8_t*>(data), size);
        head_.store(head + need, std::memory_order_release);
        return true;
    }

    [[nodiscard]] bool pop(std::vector<uint8_t>& out) {
        const size_t tail = tail_.load(std::memory_order_relaxed);
        const size_t head = head_.load(std::memory_order_acquire);
        const size_t avail = head - tail;
        if (avail < 4u || buffer_ == nullptr) {
            return false;
        }
        const size_t pos = tail & mask_;
        uint8_t len_bytes[4];
        copy_out(pos, len_bytes, 4u);
        const uint32_t len32 =
            static_cast<uint32_t>(len_bytes[0]) | (static_cast<uint32_t>(len_bytes[1]) << 8) |
            (static_cast<uint32_t>(len_bytes[2]) << 16) | (static_cast<uint32_t>(len_bytes[3]) << 24);
        const size_t frame_size = static_cast<size_t>(len32);
        if (avail < 4u + frame_size) {
            return false;
        }
        out.resize(frame_size);
        if (frame_size > 0u) {
            copy_out((pos + 4u) & mask_, out.data(), frame_size);
        }
        tail_.store(tail + 4u + frame_size, std::memory_order_release);
        return true;
    }

    void close() { closed_.store(true, std::memory_order_release); }
    [[nodiscard]] bool closed() const { return closed_.load(std::memory_order_acquire); }
    [[nodiscard]] size_t capacity() const { return capacity_; }
    [[nodiscard]] uint64_t dropped() const { return dropped_.load(std::memory_order_acquire); }

private:
    void copy_in(size_t pos, const uint8_t* src, size_t bytes) {
        if (bytes == 0u) {
            return;
        }
        const size_t first = (capacity_ - pos < bytes) ? (capacity_ - pos) : bytes;
        std::memcpy(buffer_.get() + pos, src, first);
        if (first < bytes) {
            std::memcpy(buffer_.get(), src + first, bytes - first);
        }
    }

    void copy_out(size_t pos, uint8_t* dst, size_t bytes) const {
        if (bytes == 0u) {
            return;
        }
        const size_t first = (capacity_ - pos < bytes) ? (capacity_ - pos) : bytes;
        std::memcpy(dst, buffer_.get() + pos, first);
        if (first < bytes) {
            std::memcpy(dst + first, buffer_.get(), bytes - first);
        }
    }

    std::unique_ptr<uint8_t[]> buffer_;
    size_t capacity_ = 0u;
    size_t mask_ = 0u;
    std::atomic<size_t> head_;
    std::atomic<size_t> tail_;
    std::atomic<uint64_t> dropped_;
    std::atomic<bool> closed_;
};

}  // namespace cord::tools

#endif /* CORD_TOOLS_SPSC_RING_HPP */
