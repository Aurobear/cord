#pragma once

// CordOS L2 物理总线层 4 槽无锁收发邮箱（DevRxMailbox / DevTxMailbox）。
// 职责：为异步总线的 RX/TX 线程与上游 MasterLoop 提供零堆分配、零互斥锁、缓存行隔离、
// 抗套圈撕裂的单写单读最新帧交换原语；写前后采用奇偶 seqlock + 32 位原子字搬运，
// 杜绝高速连写超过 4 槽时的撕裂读与 C++20 数据竞争。

#include <cord/barrier.h>
#include <cord/hal/driver.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace cord::bus {

inline constexpr uint32_t kMailboxSlots = 4u;

/* 单条总线帧邮箱槽载荷（纯平凡定长 POD，必须为 4 字节整数倍以便 32 位原子字搬运） */
struct MailboxEntry {
    cord_hal_frame_t frame;
    uint32_t mode_hint;
    uint32_t is_disable_frame;
    uint32_t flags;
    uint32_t reserved;
};

static_assert(std::is_trivially_copyable_v<MailboxEntry>, "MailboxEntry must be trivially copyable");
static_assert((sizeof(MailboxEntry) % sizeof(uint32_t)) == 0u,
              "MailboxEntry size must be a multiple of 4 bytes");

namespace detail {

inline constexpr std::size_t kMailboxEntryWords = sizeof(MailboxEntry) / sizeof(uint32_t);

/* 32 位原子字搬运，保证与 C++20 内存模型及 TSan 无数据竞争。 */
inline void atomic_write_entry(uint32_t (&dst_words)[kMailboxEntryWords], const MailboxEntry& src) noexcept {
    uint32_t tmp[kMailboxEntryWords]{};
    std::memcpy(tmp, &src, sizeof(src));
    for (std::size_t i = 0u; i < kMailboxEntryWords; ++i) {
        __atomic_store_n(&dst_words[i], tmp[i], __ATOMIC_RELAXED);
    }
}

inline void atomic_read_entry(const uint32_t (&src_words)[kMailboxEntryWords], MailboxEntry& dst) noexcept {
    uint32_t tmp[kMailboxEntryWords]{};
    for (std::size_t i = 0u; i < kMailboxEntryWords; ++i) {
        tmp[i] = __atomic_load_n(&src_words[i], __ATOMIC_RELAXED);
    }
    std::memcpy(&dst, tmp, sizeof(dst));
}

}  // namespace detail

// 4 槽单写单读无锁最新值邮箱。
// ⚠ 不要省略写入前的奇数 seqlock 标记 — 否则写端套圈覆盖 4 槽前的旧数据时，
//   读端可能读出半旧半新撕裂帧且前后版本号误判一致。
class LockFreeFrameMailbox final {
public:
    LockFreeFrameMailbox() noexcept = default;
    ~LockFreeFrameMailbox() noexcept = default;

    LockFreeFrameMailbox(const LockFreeFrameMailbox&) = delete;
    LockFreeFrameMailbox& operator=(const LockFreeFrameMailbox&) = delete;
    LockFreeFrameMailbox(LockFreeFrameMailbox&&) = delete;
    LockFreeFrameMailbox& operator=(LockFreeFrameMailbox&&) = delete;

    /* 写者线程独占：奇偶 seqlock 写入下一槽并发布单调非零序号。 */
    uint32_t publish(const MailboxEntry& entry) noexcept {
        uint32_t next_seq = cord_load_u32(&write_seq_) + 1u;
        if (next_seq == 0u) {
            next_seq = 1u;
        }
        const uint32_t slot_idx = next_seq % kMailboxSlots;
        Slot& slot = slots_[slot_idx];

        const uint32_t seq_odd = cord_load_u32(&slot.seqlock) + 1u;
        cord_store_u32(&slot.seqlock, seq_odd);
        cord_barrier_local_store();

        detail::atomic_write_entry(slot.words, entry);
        cord_store_u32(&slot.frame_seq, next_seq);

        cord_barrier_local_store();
        cord_store_u32(&slot.seqlock, seq_odd + 1u);
        cord_barrier_local_store();
        cord_store_u32(&write_seq_, next_seq);
        return next_seq;
    }

    /* 读者线程调用：无锁读取最新完整发布条目；若撞写或为空返回 false（绝不阻塞）。 */
    [[nodiscard]] bool try_read_latest(MailboxEntry& out_entry, uint32_t* out_seq) const noexcept {
        const uint32_t latest_seq = cord_load_u32(&write_seq_);
        if (latest_seq == 0u) {
            return false;
        }
        cord_barrier_local_load();
        const uint32_t slot_idx = latest_seq % kMailboxSlots;
        const Slot& slot = slots_[slot_idx];

        const uint32_t s1 = cord_load_u32(&slot.seqlock);
        if ((s1 & 1u) != 0u) {
            return false;
        }
        cord_barrier_local_load();

        MailboxEntry copy{};
        detail::atomic_read_entry(slot.words, copy);
        const uint32_t fseq = cord_load_u32(&slot.frame_seq);

        cord_barrier_local_load();
        const uint32_t s2 = cord_load_u32(&slot.seqlock);
        if (s1 != s2 || fseq != latest_seq) {
            return false;
        }
        out_entry = copy;
        if (out_seq != nullptr) {
            *out_seq = latest_seq;
        }
        return true;
    }

    [[nodiscard]] uint32_t latest_seq() const noexcept { return cord_load_u32(&write_seq_); }

    void reset() noexcept {
        const MailboxEntry zero{};
        for (Slot& slot : slots_) {
            const uint32_t odd = cord_load_u32(&slot.seqlock) + 1u;
            cord_store_u32(&slot.seqlock, odd);
            cord_barrier_local_store();
            detail::atomic_write_entry(slot.words, zero);
            cord_store_u32(&slot.frame_seq, 0u);
            cord_barrier_local_store();
            cord_store_u32(&slot.seqlock, odd + 1u);
        }
        cord_barrier_local_store();
        cord_store_u32(&write_seq_, 0u);
    }

private:
    struct alignas(64) Slot {
        uint32_t seqlock = 0u;   /* 写: 单一写者; 读: 读者; 同步: 奇偶 seqlock + barrier */
        uint32_t frame_seq = 0u; /* 写: 单一写者; 读: 读者; 同步: seqlock 覆盖保护 */
        uint32_t words[detail::kMailboxEntryWords]{};
    };

    alignas(64) uint32_t write_seq_ = 0u; /* 写: 单一写者; 读: 读者; 同步: barrier release/acquire */
    std::array<Slot, kMailboxSlots> slots_{};
};

/* 语义强类型包装，防止装配期把 RX 与 TX 邮箱接反 */
class DevRxMailbox final {
public:
    DevRxMailbox() noexcept = default;
    ~DevRxMailbox() noexcept = default;

    DevRxMailbox(const DevRxMailbox&) = delete;
    DevRxMailbox& operator=(const DevRxMailbox&) = delete;

    uint32_t publish(const cord_hal_frame_t& frame, uint32_t rx_flags = CORD_RX_F_COMMIT) noexcept {
        MailboxEntry entry{};
        entry.frame = frame;
        entry.flags = rx_flags;
        return inner_.publish(entry);
    }

    [[nodiscard]] bool try_read_latest(cord_hal_frame_t& out_frame, uint32_t* out_seq = nullptr,
                                       uint32_t* out_flags = nullptr) const noexcept {
        MailboxEntry entry{};
        if (!inner_.try_read_latest(entry, out_seq)) {
            return false;
        }
        out_frame = entry.frame;
        if (out_flags != nullptr) {
            *out_flags = entry.flags;
        }
        return true;
    }

    [[nodiscard]] uint32_t latest_seq() const noexcept { return inner_.latest_seq(); }

    void reset() noexcept { inner_.reset(); }

private:
    LockFreeFrameMailbox inner_{};
};

class DevTxMailbox final {
public:
    DevTxMailbox() noexcept = default;
    ~DevTxMailbox() noexcept = default;

    DevTxMailbox(const DevTxMailbox&) = delete;
    DevTxMailbox& operator=(const DevTxMailbox&) = delete;

    uint32_t publish(const cord_hal_frame_t& frame, uint32_t mode_hint = 0u,
                     bool is_disable_frame = false) noexcept {
        MailboxEntry entry{};
        entry.frame = frame;
        entry.mode_hint = mode_hint;
        entry.is_disable_frame = is_disable_frame ? 1u : 0u;
        return inner_.publish(entry);
    }

    [[nodiscard]] bool try_read_latest(MailboxEntry& out_entry, uint32_t* out_seq = nullptr) const noexcept {
        return inner_.try_read_latest(out_entry, out_seq);
    }

    [[nodiscard]] uint32_t latest_seq() const noexcept { return inner_.latest_seq(); }

    void reset() noexcept { inner_.reset(); }

private:
    LockFreeFrameMailbox inner_{};
};

}  // namespace cord::bus
