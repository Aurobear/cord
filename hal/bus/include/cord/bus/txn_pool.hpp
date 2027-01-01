#pragma once

// CordOS L2 物理总线层 RT 无锁非阻塞事务池（TxnPool）。
// 职责：统一承载 EtherCAT SDO 与 CAN/Serial 参数读写的 submit_req / poll_req 生命周期。
// 线程边界：冷路径 submit()/poll() 之间以 cold_mutex_ 互斥；L0 总线线程侧的
// try_take_next() 与 complete() 全程无锁（仅使用 <cord/barrier.h> 状态机跃迁），
// 彻底杜绝非实时线程抢占导致的实时核优先级反转。

#include "cord/bus/bus_types.hpp"

#include <cord/barrier.h>
#include <cord/error.h>

#include <array>
#include <cstdint>
#include <mutex>

namespace cord::bus {

inline constexpr uint32_t kDefaultTxnPoolSlots = 16u;

class TxnPool final {
public:
    TxnPool() noexcept = default;
    ~TxnPool() noexcept = default;

    TxnPool(const TxnPool&) = delete;
    TxnPool& operator=(const TxnPool&) = delete;

    /* ── 冷路径接口（非 RT 控制面调用方，cold_mutex_ 仅在冷路径线程间互斥） ── */

    [[nodiscard]] int32_t submit(const BusTxnReq& req, uint64_t now_mono_ns, uint32_t& out_req_id) noexcept {
        if (req.struct_size != sizeof(BusTxnReq) || req.data_bytes > kMaxTxnPayloadBytes) {
            return CORD_ERR_INVAL;
        }
        std::lock_guard<std::mutex> lock(cold_mutex_);

        for (Slot& slot : slots_) {
            if (cord_load_u32(&slot.state) != kStateFree) {
                continue;
            }
            const uint32_t id = next_req_id_++;
            if (next_req_id_ == 0u) {
                next_req_id_ = 1u;
            }
            slot.req_id = id;
            slot.req = req;
            slot.resp = BusTxnResp{};
            slot.resp.status = TxnStatus::kPending;
            const uint64_t timeout_ns =
                static_cast<uint64_t>(req.timeout_ms == 0u ? 500u : req.timeout_ms) * 1000000ull;
            slot.deadline_ns = now_mono_ns + timeout_ns;
            cord_barrier_local_store();
            cord_store_u32(&slot.state, kStateQueued);
            out_req_id = id;
            return CORD_OK;
        }
        return CORD_ERR_BUSY;
    }

    /* 轮询事务结果：未完成返 CORD_ERR_AGAIN；终态或超时后回收槽位（仅对已脱离 RT 的槽回收）。 */
    [[nodiscard]] int32_t poll(uint32_t req_id, uint64_t now_mono_ns, BusTxnResp& out_resp) noexcept {
        if (req_id == 0u) {
            return CORD_ERR_INVAL;
        }
        std::lock_guard<std::mutex> lock(cold_mutex_);

        for (Slot& slot : slots_) {
            const uint32_t st = cord_load_u32(&slot.state);
            if (st == kStateFree) {
                continue;
            }
            cord_barrier_local_load();
            if (slot.req_id != req_id) {
                continue;
            }
            if (st == kStateDone) {
                out_resp = slot.resp;
                slot.req_id = 0u;
                cord_barrier_local_store();
                cord_store_u32(&slot.state, kStateFree);
                return CORD_OK;
            }
            if (now_mono_ns >= slot.deadline_ns) {
                if (st == kStateQueued) {
                    /* 尝试用 CAS 从 kStateQueued 抢回未开工槽位，避免与 RT 线程并发接管。 */
                    uint32_t expected = kStateQueued;
                    if (__atomic_compare_exchange_n(&slot.state, &expected, kStateFree, false,
                                                    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                        slot.req_id = 0u;
                        out_resp = BusTxnResp{};
                        out_resp.status = TxnStatus::kTimedOut;
                        out_resp.err_code = CORD_ERR_TIMEOUT;
                        return CORD_OK;
                    }
                    /* 若已被 RT 线程抢先转为 kStateInFlight/kStateDone，顺延走下述分支。 */
                    const uint32_t after = cord_load_u32(&slot.state);
                    if (after == kStateDone) {
                        cord_barrier_local_load();
                        out_resp = slot.resp;
                        slot.req_id = 0u;
                        cord_barrier_local_store();
                        cord_store_u32(&slot.state, kStateFree);
                        return CORD_OK;
                    }
                }
                /* 在途超时：标记 kStateTimedOut 等待 RT 侧完结后统一释放，防止 UAF/竞写。 */
                uint32_t expected = kStateInFlight;
                if (__atomic_compare_exchange_n(&slot.state, &expected, kStateAbandoned, false,
                                                __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                    out_resp = BusTxnResp{};
                    out_resp.status = TxnStatus::kTimedOut;
                    out_resp.err_code = CORD_ERR_TIMEOUT;
                    return CORD_OK;
                }
                if (cord_load_u32(&slot.state) == kStateDone) {
                    cord_barrier_local_load();
                    out_resp = slot.resp;
                    slot.req_id = 0u;
                    cord_barrier_local_store();
                    cord_store_u32(&slot.state, kStateFree);
                    return CORD_OK;
                }
            }
            return CORD_ERR_AGAIN;
        }
        return CORD_ERR_NOENT;
    }

    /* ── L0 总线线程独占接口（严格零锁、零分配） ── */

    [[nodiscard]] bool try_take_next(uint64_t now_mono_ns, uint32_t& out_req_id,
                                     BusTxnReq& out_req) noexcept {
        for (Slot& slot : slots_) {
            if (cord_load_u32(&slot.state) != kStateQueued) {
                continue;
            }
            uint32_t expected = kStateQueued;
            if (!__atomic_compare_exchange_n(&slot.state, &expected, kStateInFlight, false, __ATOMIC_ACQ_REL,
                                             __ATOMIC_ACQUIRE)) {
                continue;
            }
            if (now_mono_ns >= slot.deadline_ns) {
                slot.resp = BusTxnResp{};
                slot.resp.status = TxnStatus::kTimedOut;
                slot.resp.err_code = CORD_ERR_TIMEOUT;
                cord_barrier_local_store();
                /* 与 complete() 对称双 CAS：避免冷路径并发标记 kStateAbandoned 后发生永久槽泄漏。 */
                uint32_t exp_inflight = kStateInFlight;
                if (!__atomic_compare_exchange_n(&slot.state, &exp_inflight, kStateDone, false,
                                                 __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                    uint32_t exp_abandoned = kStateAbandoned;
                    (void)__atomic_compare_exchange_n(&slot.state, &exp_abandoned, kStateFree, false,
                                                      __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
                }
                continue;
            }
            out_req_id = slot.req_id;
            out_req = slot.req;
            return true;
        }
        return false;
    }

    /* L0 总线线程无锁完结在途事务：若冷路径已放弃（超时）则直接归还 kStateFree。 */
    void complete(uint32_t req_id, const BusTxnResp& resp) noexcept {
        for (Slot& slot : slots_) {
            const uint32_t st = cord_load_u32(&slot.state);
            if (st != kStateInFlight && st != kStateAbandoned) {
                continue;
            }
            cord_barrier_local_load();
            if (slot.req_id != req_id) {
                continue;
            }
            slot.resp = resp;
            slot.resp.struct_size = sizeof(BusTxnResp);
            cord_barrier_local_store();

            uint32_t expected = kStateInFlight;
            if (__atomic_compare_exchange_n(&slot.state, &expected, kStateDone, false, __ATOMIC_ACQ_REL,
                                            __ATOMIC_ACQUIRE)) {
                return;
            }
            /* 若在途期间已被 poll() 标记 kStateAbandoned，则由此处回收为空闲槽。 */
            expected = kStateAbandoned;
            if (__atomic_compare_exchange_n(&slot.state, &expected, kStateFree, false, __ATOMIC_ACQ_REL,
                                            __ATOMIC_ACQUIRE)) {
                return;
            }
            return;
        }
    }

    /* 停机路径调用（在总线线程已全部 join 后调用，确保无并发写者）。 */
    void cancel_all(int32_t err_code) noexcept {
        std::lock_guard<std::mutex> lock(cold_mutex_);
        for (Slot& slot : slots_) {
            const uint32_t st = cord_load_u32(&slot.state);
            if (st == kStateQueued || st == kStateInFlight) {
                slot.resp = BusTxnResp{};
                slot.resp.status = TxnStatus::kFailed;
                slot.resp.err_code = err_code;
                cord_barrier_local_store();
                cord_store_u32(&slot.state, kStateDone);
            } else if (st == kStateAbandoned) {
                slot.req_id = 0u;
                cord_barrier_local_store();
                cord_store_u32(&slot.state, kStateFree);
            }
        }
    }

    void reset() noexcept {
        std::lock_guard<std::mutex> lock(cold_mutex_);
        for (Slot& slot : slots_) {
            slot.req_id = 0u;
            cord_barrier_local_store();
            cord_store_u32(&slot.state, kStateFree);
        }
    }

private:
    static constexpr uint32_t kStateFree = 0u;
    static constexpr uint32_t kStateQueued = 1u;
    static constexpr uint32_t kStateInFlight = 2u;
    static constexpr uint32_t kStateDone = 3u;
    static constexpr uint32_t kStateAbandoned = 4u;

    struct alignas(64) Slot {
        uint32_t state = kStateFree; /* 写/读: 冷路径与 RT 线程; 同步: atomic CAS + barrier */
        uint32_t req_id = 0u;
        uint64_t deadline_ns = 0u;
        BusTxnReq req{};
        BusTxnResp resp{};
    };

    /* 仅保护冷路径多个并发 submit()/poll() 之间不互相抢槽；L0 总线线程绝不获取此锁。 */
    std::mutex cold_mutex_{};
    uint32_t next_req_id_ = 1u;
    std::array<Slot, kDefaultTxnPoolSlots> slots_{};
};

}  // namespace cord::bus
