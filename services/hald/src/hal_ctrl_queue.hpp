/**
 * @file hal_ctrl_queue.hpp
 * @brief 控制面到 1kHz 主拍线程的 16 槽无锁 SPSC 定长二进制队列与反向应答槽。
 *
 * 唯一职责：承载非 RT ControlServiceHost 与所属 MasterLoop 之间的异步控制请求/应答，
 * 队列内固定 POD 值拷贝、零堆分配、零互斥锁；主拍线程排空时执行二次门禁复查。
 * 不承载任何业务安全裁决（裁决唯一归属 SafetyCage）。
 */

#pragma once

#include <array>
#include <atomic>
#include <cstdint>

namespace cord::hald {

/* 控制队列操作码（内部 ABI 固定编号） */
enum class CtrlOp : uint32_t {
    kNone = 0u,
    kStateSet = 1u,
    kFaultClear = 2u,
    kCalPrepare = 3u,
    kCalCommit = 4u,
    kCalAbort = 5u,
    kEffortLimitSet = 6u,
    kMechModeSet = 7u,
    kEstopFast = 8u,
};

/* 控制应答固定原因码词表（与 safety-cage.md §2.3 完全一致） */
enum class CtrlReason : uint32_t {
    kOk = 0u,
    kInvalidArgument = 1u,
    kStateRejected = 2u,
    kRevisionConflict = 3u,
    kSessionMismatch = 4u,
    kNotSupported = 5u,
    kBusy = 6u,
    kHardwareFault = 7u,
};

/* CAL_PREPARE 请求辅助标志位 */
inline constexpr uint32_t kCalFlagZeroCurrent = (1u << 0);
inline constexpr uint32_t kCalFlagWholeTransform = (1u << 1);
inline constexpr uint32_t kCalFlagParallelMember = (1u << 2);

struct CtrlRequest {
    uint32_t request_id = 0u;
    uint32_t op = 0u;
    uint32_t arg_u32 = 0u;
    uint32_t aux_u32 = 0u;
    uint32_t arg2_u32 = 0u;
    uint32_t reserved = 0u;
    double value_f64 = 0.0;
};

inline constexpr uint32_t kCtrlReplyMaxValues = 8u;

struct CtrlReply {
    uint32_t request_id = 0u;
    uint32_t op = 0u;
    int32_t status = 0;
    uint32_t reason = 0u;
    uint32_t current_revision = 0u;
    uint32_t active_epoch = 0u;
    uint32_t value_count = 0u;
    uint32_t value_u32 = 0u;
    double value_f64 = 0.0;
    std::array<double, kCtrlReplyMaxValues> values{};
    std::array<uint32_t, kCtrlReplyMaxValues> value_axes{};
};

/* 16 槽单生产者单消费者无锁环：读写索引分占独立缓存行防伪共享 */
template <typename Item>
class SpscRing {
public:
    static constexpr uint32_t kDepth = 16u;
    static constexpr uint32_t kMask = kDepth - 1u;

    SpscRing() = default;
    SpscRing(const SpscRing&) = delete;
    SpscRing& operator=(const SpscRing&) = delete;

    /* 单生产者调用：成功返回 true；满返回 false（不阻塞） */
    bool try_push(const Item& item) noexcept {
        const uint32_t head = head_.load(std::memory_order_relaxed);
        const uint32_t next = (head + 1u) & kMask;
        const uint32_t tail = tail_.load(std::memory_order_acquire);
        if (next == tail) {
            return false;
        }
        slots_[head] = item;
        head_.store(next, std::memory_order_release);
        return true;
    }

    /* 单消费者调用：有数据返回 true；空返回 false（不阻塞） */
    bool try_pop(Item& out) noexcept {
        const uint32_t tail = tail_.load(std::memory_order_relaxed);
        const uint32_t head = head_.load(std::memory_order_acquire);
        if (tail == head) {
            return false;
        }
        out = slots_[tail];
        tail_.store((tail + 1u) & kMask, std::memory_order_release);
        return true;
    }

    [[nodiscard]] bool empty() const noexcept {
        return head_.load(std::memory_order_acquire) == tail_.load(std::memory_order_acquire);
    }

private:
    alignas(64) std::atomic<uint32_t> head_{0u};
    alignas(64) std::atomic<uint32_t> tail_{0u};
    alignas(64) std::array<Item, kDepth> slots_{};
};

/* 请求队列：ControlServiceHost 写 / MasterLoop 读；应答队列方向相反 */
using CtrlRequestQueue = SpscRing<CtrlRequest>;
using CtrlReplyQueue = SpscRing<CtrlReply>;

}  // namespace cord::hald
