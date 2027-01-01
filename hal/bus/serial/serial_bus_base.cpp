// CordOS L2 Serial 总线族通用基类（SerialBusBase）与纯 C ABI 桥接实现。
// 职责：统一承载全双工双线程（ASYNC_DUAL）与 RS-485 半双工单 IO 线程停等轮询（ASYNC_HALF_DUPLEX）、
// 有界环形发送背压、基于实刷字节游标的安全回执推进、RT 无锁事务池、quiesce_tx 与断链检测。

#include "cord/bus/serial_bus.hpp"
#include "thread_rt.hpp"

#include <cord/barrier.h>
#include <cord/error.h>
#include <cord/hal/bus.h>
#include <cord/hal/driver.h>

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <new>
#include <pthread.h>
#include <string>
#include <utility>

namespace cord::bus {

namespace {

constexpr uint32_t kMinBacklogCapBytes = 64u;
constexpr uint64_t kNsPerUs = 1000ull;
constexpr uint64_t kNsPerMs = 1000000ull;
constexpr uint64_t kMaxSleepChunkNs = 1000000ull;

int32_t map_pthread_error(int rc) noexcept {
    return rc == ENOMEM ? CORD_ERR_NOMEM : CORD_ERR_BUSY;
}

std::string format_rt_warning(const char* thread_name, const RtSetupReport& report) {
    char buf[160]{};
    (void)std::snprintf(buf, sizeof(buf), "%s RT 降级: affinity=%d fifo=%d mlockall=%d errno=%d", thread_name,
                        report.affinity_ok ? 1 : 0, report.sched_fifo_ok ? 1 : 0, report.mlockall_ok ? 1 : 0,
                        report.last_errno);
    return std::string(buf);
}

void sleep_chunked_until(uint64_t target_ns, const uint32_t* running_flag) noexcept {
    while (cord_load_u32(running_flag) != 0u) {
        const uint64_t now = cord_now_mono_ns();
        if (now >= target_ns) {
            break;
        }
        const uint64_t remain = target_ns - now;
        sleep_until_mono_ns(now + (remain > kMaxSleepChunkNs ? kMaxSleepChunkNs : remain));
    }
}

}  // namespace

SerialBusBase::SerialBusBase(const SerialBusConfig& cfg, std::unique_ptr<ISerialTransport> transport) noexcept
    : cfg_(cfg), transport_(std::move(transport)) {
    uint32_t cap = cfg_.tx_backlog_cap_bytes;
    if (cap < kMinBacklogCapBytes) {
        cap = kMinBacklogCapBytes;
    }
    if (cap > kMaxBacklogCapBytes) {
        cap = kMaxBacklogCapBytes;
    }
    tx_backlog_cap_ = cap;
    try {
        tx_backlog_.assign(static_cast<std::size_t>(cap), static_cast<uint8_t>(0u));
    } catch (...) {
        tx_backlog_.clear();
        tx_backlog_cap_ = 0u;
    }
}

SerialBusBase::~SerialBusBase() noexcept {
    stop();
}

int32_t SerialBusBase::attach(const BusDeviceBind& bind) noexcept {
    if (cord_load_u32(&running_) != 0u) {
        return CORD_ERR_BUSY;
    }
    if (bind.struct_size != sizeof(BusDeviceBind)) {
        return CORD_ERR_INVAL;
    }
    if (device_binds_.size() >= static_cast<std::size_t>(kMaxBusDevices)) {
        return CORD_ERR_RANGE;
    }
    for (const BusDeviceBind& existing : device_binds_) {
        if (existing.device_index == bind.device_index) {
            return CORD_ERR_INVAL;
        }
    }
    try {
        device_binds_.push_back(bind);
    } catch (...) {
        return CORD_ERR_NOMEM;
    }
    return CORD_OK;
}

int32_t SerialBusBase::configure(cord_hal_pdo_map_t* out_pdo_map) noexcept {
    if (transport_ == nullptr || tx_backlog_cap_ == 0u) {
        return CORD_ERR_INVAL;
    }
    if (cord_load_u32(&running_) != 0u) {
        return CORD_ERR_BUSY;
    }
    std::string diag;
    const int32_t rc = transport_->open(cfg_, &diag);
    record_startup_diag(diag);
    if (rc != CORD_OK) {
        configured_ = false;
        return rc;
    }
    if (out_pdo_map != nullptr) {
        std::memset(out_pdo_map, 0, sizeof(*out_pdo_map));
        out_pdo_map->struct_size = static_cast<uint32_t>(sizeof(cord_hal_pdo_map_t));
    }
    configured_ = true;
    return CORD_OK;
}

int32_t SerialBusBase::start() noexcept {
    if (!configured_) {
        return CORD_ERR_INVAL;
    }
    if (cord_load_u32(&running_) != 0u) {
        return CORD_ERR_BUSY;
    }

    cord_store_u32(&tx_quiesced_, 0u);
    cord_store_u32(&running_, 1u);
    cord_store_u32(&bus_state_, CORD_HAL_BUS_STATE_ERROR_ACTIVE);
    cord_barrier_local_store();

    if (cfg_.duplex_mode == SerialDuplexMode::kHalfDuplex) {
        const int rc = pthread_create(&io_thread_, nullptr, &SerialBusBase::half_duplex_thread_entry, this);
        if (rc != 0) {
            cord_store_u32(&running_, 0u);
            cord_store_u32(&bus_state_, CORD_HAL_BUS_STATE_STOPPED);
            cord_barrier_local_store();
            return map_pthread_error(rc);
        }
        io_thread_started_ = true;
        return CORD_OK;
    }

    int rc = pthread_create(&rx_thread_, nullptr, &SerialBusBase::rx_thread_entry, this);
    if (rc != 0) {
        cord_store_u32(&running_, 0u);
        cord_store_u32(&bus_state_, CORD_HAL_BUS_STATE_STOPPED);
        cord_barrier_local_store();
        return map_pthread_error(rc);
    }
    rx_thread_started_ = true;

    rc = pthread_create(&io_thread_, nullptr, &SerialBusBase::tx_thread_entry, this);
    if (rc != 0) {
        cord_store_u32(&running_, 0u);
        cord_barrier_local_store();
        if (transport_ != nullptr) {
            transport_->wake_io();
        }
        (void)pthread_join(rx_thread_, nullptr);
        rx_thread_started_ = false;
        cord_store_u32(&bus_state_, CORD_HAL_BUS_STATE_STOPPED);
        cord_barrier_local_store();
        return map_pthread_error(rc);
    }
    io_thread_started_ = true;
    return CORD_OK;
}

int32_t SerialBusBase::quiesce_tx() noexcept {
    cord_store_u32(&tx_quiesced_, 1u);
    cord_barrier_local_store();
    return CORD_OK;
}

void SerialBusBase::stop() noexcept {
    cord_store_u32(&running_, 0u);
    cord_barrier_local_store();
    if (transport_ != nullptr) {
        transport_->wake_io();
    }
    if (io_thread_started_) {
        (void)pthread_join(io_thread_, nullptr);
        io_thread_started_ = false;
    }
    if (rx_thread_started_) {
        (void)pthread_join(rx_thread_, nullptr);
        rx_thread_started_ = false;
    }
    if (transport_ != nullptr) {
        transport_->close();
    }
    configured_ = false;
    reset_tx_backlog();
    txn_pool_.cancel_all(CORD_ERR_IO);
    cord_store_u32(&bus_state_, CORD_HAL_BUS_STATE_STOPPED);
    cord_barrier_local_store();
}

int32_t SerialBusBase::submit_req(const BusTxnReq& req, uint32_t& out_req_id) noexcept {
    return txn_pool_.submit(req, cord_now_mono_ns(), out_req_id);
}

int32_t SerialBusBase::poll_req(uint32_t req_id, BusTxnResp& out_resp) noexcept {
    return txn_pool_.poll(req_id, cord_now_mono_ns(), out_resp);
}

int32_t SerialBusBase::get_diag(cord_hal_bus_diag_t& out_diag) const noexcept {
    cord_barrier_local_load();
    out_diag = cord_hal_bus_diag_t{};
    out_diag.struct_size = static_cast<uint32_t>(sizeof(cord_hal_bus_diag_t));
    out_diag.bus_state = cord_load_u32(&bus_state_);
    out_diag.bus_heartbeat = cord_load_u32(&rx_heartbeat_) + cord_load_u32(&tx_heartbeat_);
    out_diag.cap_flags = CORD_HAL_BUS_CAP_ASYNC_TXN;
    out_diag.tx_frames = cord_load_u64(&tx_frames_);
    out_diag.rx_frames = cord_load_u64(&rx_frames_);
    out_diag.tx_errors = cord_load_u64(&tx_errors_);
    out_diag.rx_errors = cord_load_u64(&rx_errors_);
    out_diag.dropped_frames = cord_load_u32(&dropped_frames_);
    out_diag.hw_watchdog_verified = 0u;
    return CORD_OK;
}

int32_t SerialBusBase::collect_startup_diag(char* out_buf, uint32_t buf_cap) const noexcept {
    if (out_buf == nullptr || buf_cap == 0u) {
        return CORD_ERR_INVAL;
    }
    std::lock_guard<std::mutex> lock(diag_mutex_);
    const std::size_t max_copy = static_cast<std::size_t>(buf_cap - 1u);
    const std::size_t copy_len = startup_diag_.size() < max_copy ? startup_diag_.size() : max_copy;
    if (copy_len > 0u) {
        std::memcpy(out_buf, startup_diag_.data(), copy_len);
    }
    out_buf[copy_len] = '\0';
    return CORD_OK;
}

int32_t SerialBusBase::pump_rx_once(uint32_t timeout_ms) noexcept {
    cord_store_u32(&rx_heartbeat_, cord_load_u32(&rx_heartbeat_) + 1u);
    cord_barrier_local_store();

    if (transport_ == nullptr) {
        return CORD_ERR_IO;
    }
    uint8_t chunk[kMaxChunkBytes]{};
    uint32_t n = 0u;
    const int32_t rc = transport_->read_bytes(chunk, kMaxChunkBytes, timeout_ms, n);
    if (rc == CORD_OK && n > 0u) {
        cord_hal_frame_t frame{};
        frame.stamp_mono_ns = cord_now_mono_ns();
        frame.len = n;
        frame.bus_kind = CORD_HAL_BUS_ASYNC_DUAL;
        std::memcpy(frame.data, chunk, static_cast<std::size_t>(n));

        const std::size_t count = device_binds_.size();
        for (std::size_t i = 0u; i < count; ++i) {
            const BusDeviceBind& bind = device_binds_[i];
            if (bind.rx_mailbox == nullptr) {
                continue;
            }
            const uint32_t seq = bind.rx_mailbox->publish(frame, CORD_RX_F_COMMIT);
            rx_states_[i].rx_seq = seq;
            if (bind.rx_seq_out != nullptr) {
                cord_store_u32(bind.rx_seq_out, seq);
                cord_barrier_local_store();
            }
        }
        cord_store_u64(&rx_frames_, cord_load_u64(&rx_frames_) + 1u);
        cord_barrier_local_store();
        return CORD_OK;
    }
    if (rc == CORD_OK || rc == CORD_ERR_AGAIN) {
        return CORD_ERR_AGAIN;
    }
    cord_store_u64(&rx_errors_, cord_load_u64(&rx_errors_) + 1u);
    if (rc == CORD_ERR_IO) {
        cord_store_u32(&bus_state_, CORD_HAL_BUS_STATE_BUS_OFF);
    }
    cord_barrier_local_store();
    return rc;
}

void SerialBusBase::enqueue_full_duplex_txns() noexcept {
    for (;;) {
        uint32_t req_id = 0u;
        BusTxnReq req{};
        if (!txn_pool_.try_take_next(cord_now_mono_ns(), req_id, req)) {
            break;
        }
        BusTxnResp resp{};
        if (req.op != TxnOp::kRawFrame && req.op != TxnOp::kWrite) {
            resp.status = TxnStatus::kFailed;
            resp.err_code = CORD_ERR_UNSUPPORTED;
            txn_pool_.complete(req_id, resp);
            continue;
        }
        if (req.data_bytes == 0u || req.data_bytes > kMaxTxnPayloadBytes) {
            resp.status = TxnStatus::kFailed;
            resp.err_code = CORD_ERR_INVAL;
            txn_pool_.complete(req_id, resp);
            continue;
        }
        if (pending_receipt_count_ >= kMaxPendingReceipts) {
            resp.status = TxnStatus::kFailed;
            resp.err_code = CORD_ERR_BUSY;
            txn_pool_.complete(req_id, resp);
            continue;
        }
        const int32_t enq = enqueue_tx_bytes(req.data, req.data_bytes);
        if (enq != CORD_OK) {
            resp.status = TxnStatus::kFailed;
            resp.err_code = enq;
            txn_pool_.complete(req_id, resp);
            continue;
        }
        const uint32_t tail = (pending_receipt_head_ + pending_receipt_count_) % kMaxPendingReceipts;
        pending_receipts_[tail] = PendingFlushReceipt{
            enqueued_total_bytes_, 0u, 0u, 0u, req_id,
        };
        ++pending_receipt_count_;
    }
}

void SerialBusBase::enqueue_full_duplex_devices() noexcept {
    const std::size_t count = device_binds_.size();
    for (std::size_t i = 0u; i < count; ++i) {
        const BusDeviceBind& bind = device_binds_[i];
        if (bind.tx_mailbox == nullptr) {
            continue;
        }
        MailboxEntry entry{};
        uint32_t seq = 0u;
        if (!bind.tx_mailbox->try_read_latest(entry, &seq) || seq == 0u || seq == tx_states_[i].last_tx_seq) {
            continue;
        }
        tx_states_[i].last_tx_seq = seq;
        const uint32_t len = entry.frame.len;
        if (len == 0u || len > sizeof(entry.frame.data) || pending_receipt_count_ >= kMaxPendingReceipts) {
            if (len != 0u) {
                cord_store_u32(&dropped_frames_, cord_load_u32(&dropped_frames_) + 1u);
                cord_barrier_local_store();
            }
            continue;
        }
        if (enqueue_tx_bytes(entry.frame.data, len) != CORD_OK) {
            continue;
        }
        const uint32_t tail = (pending_receipt_head_ + pending_receipt_count_) % kMaxPendingReceipts;
        pending_receipts_[tail] = PendingFlushReceipt{
            enqueued_total_bytes_, static_cast<uint32_t>(i), entry.mode_hint, entry.is_disable_frame, 0u,
        };
        ++pending_receipt_count_;
    }
}

/* 仅当对应帧的最后一个字节已实际刷入内核 fd 后才推进回执，杜绝内存积压时伪造失能确认。 */
void SerialBusBase::settle_flushed_receipts() noexcept {
    while (pending_receipt_count_ > 0u) {
        const PendingFlushReceipt& item = pending_receipts_[pending_receipt_head_];
        if (flushed_total_bytes_ < item.end_byte_offset) {
            break;
        }
        pending_receipt_head_ = (pending_receipt_head_ + 1u) % kMaxPendingReceipts;
        --pending_receipt_count_;

        if (item.txn_req_id != 0u) {
            BusTxnResp resp{};
            resp.status = TxnStatus::kCompleted;
            resp.err_code = CORD_OK;
            txn_pool_.complete(item.txn_req_id, resp);
            cord_store_u64(&tx_frames_, cord_load_u64(&tx_frames_) + 1u);
            continue;
        }
        const std::size_t idx = static_cast<std::size_t>(item.device_idx);
        if (idx < device_binds_.size()) {
            const BusDeviceBind& bind = device_binds_[idx];
            /* 先递增 tx_frames_，再按“先 actual_sent_mode 后 tx_disable_seq”顺序发布，与 CanBusBase /
             * RealBackend 对齐 */
            cord_store_u64(&tx_frames_, cord_load_u64(&tx_frames_) + 1u);
            cord_barrier_local_store();
            if (bind.actual_sent_mode_out != nullptr) {
                cord_store_u32(bind.actual_sent_mode_out, item.mode_hint);
                cord_barrier_local_store();
            }
            if (item.is_disable != 0u) {
                ++tx_states_[idx].disable_seq;
                if (bind.tx_disable_seq_out != nullptr) {
                    cord_store_u32(bind.tx_disable_seq_out, tx_states_[idx].disable_seq);
                    cord_barrier_local_store();
                }
            }
        }
    }
    cord_barrier_local_store();
}

void SerialBusBase::fail_pending_txns(int32_t err_code) noexcept {
    while (pending_receipt_count_ > 0u) {
        const PendingFlushReceipt& item = pending_receipts_[pending_receipt_head_];
        pending_receipt_head_ = (pending_receipt_head_ + 1u) % kMaxPendingReceipts;
        --pending_receipt_count_;
        if (item.txn_req_id != 0u) {
            BusTxnResp resp{};
            resp.status = TxnStatus::kFailed;
            resp.err_code = err_code;
            txn_pool_.complete(item.txn_req_id, resp);
        }
    }
}

void SerialBusBase::reset_tx_backlog() noexcept {
    tx_backlog_head_ = 0u;
    tx_backlog_size_ = 0u;
    enqueued_total_bytes_ = 0u;
    flushed_total_bytes_ = 0u;
    pending_receipt_head_ = 0u;
    pending_receipt_count_ = 0u;
    cord_store_u32(&backlog_bytes_snapshot_, 0u);
    cord_barrier_local_store();
}

int32_t SerialBusBase::pump_tx_once() noexcept {
    cord_store_u32(&tx_heartbeat_, cord_load_u32(&tx_heartbeat_) + 1u);
    cord_barrier_local_store();

    if (cord_load_u32(&tx_quiesced_) != 0u) {
        return CORD_OK;
    }

    enqueue_full_duplex_txns();
    enqueue_full_duplex_devices();

    const int32_t flush_rc = flush_tx_backlog();
    settle_flushed_receipts();
    if (flush_rc != CORD_OK) {
        fail_pending_txns(flush_rc);
        if (flush_rc == CORD_ERR_IO) {
            cord_store_u32(&bus_state_, CORD_HAL_BUS_STATE_BUS_OFF);
            cord_barrier_local_store();
        }
        return flush_rc;
    }
    return CORD_OK;
}

int32_t SerialBusBase::write_half_duplex_frame(const uint8_t* data, uint32_t len_bytes,
                                               uint32_t timeout_ms) noexcept {
    if (transport_ == nullptr || data == nullptr || len_bytes == 0u) {
        return CORD_ERR_INVAL;
    }
    /* 半双工发帧前排空发送积压与内核 RX FIFO，防止晚到包/回显串包污染下一从站。 */
    reset_tx_backlog();
    (void)transport_->flush_rx();
    const uint64_t deadline = cord_now_mono_ns() + static_cast<uint64_t>(timeout_ms) * kNsPerMs;
    uint32_t off = 0u;
    while (off < len_bytes) {
        uint32_t written = 0u;
        const int32_t rc = transport_->write_bytes(data + off, len_bytes - off, written);
        if (rc == CORD_ERR_IO) {
            cord_store_u64(&tx_errors_, cord_load_u64(&tx_errors_) + 1u);
            cord_store_u32(&bus_state_, CORD_HAL_BUS_STATE_BUS_OFF);
            cord_barrier_local_store();
            return CORD_ERR_IO;
        }
        if (rc != CORD_OK && rc != CORD_ERR_AGAIN) {
            cord_store_u64(&tx_errors_, cord_load_u64(&tx_errors_) + 1u);
            return rc;
        }
        if (written > 0u) {
            off += written > (len_bytes - off) ? (len_bytes - off) : written;
            continue;
        }
        if (cord_now_mono_ns() >= deadline) {
            cord_store_u64(&tx_errors_, cord_load_u64(&tx_errors_) + 1u);
            return CORD_ERR_TIMEOUT;
        }
        sleep_until_mono_ns(cord_now_mono_ns() + 200ull * kNsPerUs);
    }

    const int32_t drain_rc = transport_->drain_tx();
    if (drain_rc != CORD_OK) {
        cord_store_u64(&tx_errors_, cord_load_u64(&tx_errors_) + 1u);
        if (drain_rc == CORD_ERR_IO) {
            cord_store_u32(&bus_state_, CORD_HAL_BUS_STATE_BUS_OFF);
            cord_barrier_local_store();
        }
        return drain_rc;
    }
    if (cfg_.turnaround_delay_us > 0u) {
        sleep_until_mono_ns(cord_now_mono_ns() + static_cast<uint64_t>(cfg_.turnaround_delay_us) * kNsPerUs);
    }
    return CORD_OK;
}

/* 收到首字节后按 inter_byte_timeout_us 续读直至帧尾静默，避免真实 UART 拆包引发半双工碰撞。 */
int32_t SerialBusBase::read_half_duplex_reply(uint8_t* out_buf, uint32_t cap_bytes,
                                              uint32_t first_byte_timeout_ms, uint32_t& out_len) noexcept {
    out_len = 0u;
    uint32_t got = 0u;
    const int32_t first_rc = transport_->read_bytes(out_buf, cap_bytes, first_byte_timeout_ms, got);
    if (first_rc != CORD_OK || got == 0u) {
        return first_rc;
    }
    out_len = got;
    if (cfg_.inter_byte_timeout_us == 0u || out_len >= cap_bytes) {
        return CORD_OK;
    }

    const uint32_t inter_ms = (cfg_.inter_byte_timeout_us + 999u) / 1000u;
    while (out_len < cap_bytes) {
        uint32_t more = 0u;
        const int32_t rc = transport_->read_bytes(out_buf + out_len, cap_bytes - out_len, inter_ms, more);
        if (rc == CORD_OK && more > 0u) {
            out_len += more;
            continue;
        }
        if (rc == CORD_ERR_IO) {
            return CORD_ERR_IO;
        }
        break;
    }
    return CORD_OK;
}

int32_t SerialBusBase::poll_half_duplex_device(std::size_t idx, uint64_t now_mono_ns) noexcept {
    const BusDeviceBind& bind = device_binds_[idx];
    TxDeviceState& tx_state = tx_states_[idx];
    if (tx_state.next_poll_mono_ns != 0u && tx_state.next_poll_mono_ns > now_mono_ns) {
        return CORD_OK;
    }
    const uint32_t period_ms = bind.serial_poll_period_ms == 0u ? 20u : bind.serial_poll_period_ms;
    tx_state.next_poll_mono_ns = now_mono_ns + static_cast<uint64_t>(period_ms) * kNsPerMs;
    if (cord_load_u32(&tx_quiesced_) != 0u || bind.tx_mailbox == nullptr) {
        return CORD_OK;
    }

    MailboxEntry entry{};
    uint32_t seq = 0u;
    if (!bind.tx_mailbox->try_read_latest(entry, &seq) || seq == 0u || seq == tx_state.last_tx_seq) {
        return CORD_OK;
    }
    tx_state.last_tx_seq = seq;
    if (entry.frame.len == 0u || entry.frame.len > sizeof(entry.frame.data)) {
        if (entry.frame.len != 0u) {
            cord_store_u32(&dropped_frames_, cord_load_u32(&dropped_frames_) + 1u);
        }
        return CORD_OK;
    }

    const uint32_t resp_timeout_ms = bind.serial_resp_timeout_ms == 0u ? 15u : bind.serial_resp_timeout_ms;
    const int32_t wrc = write_half_duplex_frame(entry.frame.data, entry.frame.len, resp_timeout_ms);
    if (wrc != CORD_OK) {
        return wrc;
    }
    cord_store_u64(&tx_frames_, cord_load_u64(&tx_frames_) + 1u);
    cord_barrier_local_store();
    if (bind.actual_sent_mode_out != nullptr) {
        cord_store_u32(bind.actual_sent_mode_out, entry.mode_hint);
        cord_barrier_local_store();
    }
    if (entry.is_disable_frame != 0u) {
        ++tx_state.disable_seq;
        if (bind.tx_disable_seq_out != nullptr) {
            cord_store_u32(bind.tx_disable_seq_out, tx_state.disable_seq);
            cord_barrier_local_store();
        }
    }

    uint8_t chunk[kMaxChunkBytes]{};
    uint32_t n = 0u;
    const int32_t read_rc = read_half_duplex_reply(chunk, kMaxChunkBytes, resp_timeout_ms, n);
    if (read_rc == CORD_OK && n > 0u) {
        cord_hal_frame_t frame{};
        frame.stamp_mono_ns = cord_now_mono_ns();
        frame.id = bind.serial_addr;
        frame.len = n;
        frame.bus_kind = CORD_HAL_BUS_ASYNC_HALF_DUPLEX;
        std::memcpy(frame.data, chunk, static_cast<std::size_t>(n));
        uint32_t rx_seq = rx_states_[idx].rx_seq + 1u;
        if (bind.rx_mailbox != nullptr) {
            rx_seq = bind.rx_mailbox->publish(frame, CORD_RX_F_COMMIT);
        }
        rx_states_[idx].rx_seq = rx_seq;
        if (bind.rx_seq_out != nullptr) {
            cord_store_u32(bind.rx_seq_out, rx_seq);
        }
        cord_store_u64(&rx_frames_, cord_load_u64(&rx_frames_) + 1u);
        cord_barrier_local_store();
        return CORD_OK;
    }
    cord_store_u64(&rx_errors_, cord_load_u64(&rx_errors_) + 1u);
    if (read_rc == CORD_ERR_IO) {
        cord_store_u32(&bus_state_, CORD_HAL_BUS_STATE_BUS_OFF);
        cord_barrier_local_store();
        return CORD_ERR_IO;
    }
    cord_barrier_local_store();
    return CORD_OK;
}

int32_t SerialBusBase::pump_half_duplex_once() noexcept {
    cord_store_u32(&tx_heartbeat_, cord_load_u32(&tx_heartbeat_) + 1u);
    cord_store_u32(&rx_heartbeat_, cord_load_u32(&rx_heartbeat_) + 1u);
    cord_barrier_local_store();

    if (transport_ == nullptr) {
        return CORD_ERR_IO;
    }
    process_half_duplex_txn();
    if (cord_load_u32(&bus_state_) == CORD_HAL_BUS_STATE_BUS_OFF) {
        return CORD_ERR_IO;
    }

    const std::size_t count = device_binds_.size();
    for (std::size_t i = 0u; i < count; ++i) {
        if (poll_half_duplex_device(i, cord_now_mono_ns()) == CORD_ERR_IO) {
            return CORD_ERR_IO;
        }
    }
    return CORD_OK;
}

uint32_t SerialBusBase::tx_backlog_bytes() const noexcept {
    cord_barrier_local_load();
    return cord_load_u32(&backlog_bytes_snapshot_);
}

void* SerialBusBase::rx_thread_entry(void* arg) noexcept {
    auto* self = static_cast<SerialBusBase*>(arg);
    if (self != nullptr) {
        const RtSetupReport rep = apply_current_thread_rt(self->cfg_.rx_thread, "cord-serial-rx");
        if (!rep.affinity_ok || !rep.sched_fifo_ok || !rep.mlockall_ok) {
            try {
                self->record_startup_diag(format_rt_warning("cord-serial-rx", rep));
            } catch (...) {
                /* 诊断格式化失败不阻断线程 */
            }
        }
        self->rx_loop();
    }
    return nullptr;
}

void* SerialBusBase::tx_thread_entry(void* arg) noexcept {
    auto* self = static_cast<SerialBusBase*>(arg);
    if (self != nullptr) {
        const RtSetupReport rep = apply_current_thread_rt(self->cfg_.io_thread, "cord-serial-tx");
        if (!rep.affinity_ok || !rep.sched_fifo_ok || !rep.mlockall_ok) {
            try {
                self->record_startup_diag(format_rt_warning("cord-serial-tx", rep));
            } catch (...) {
                /* 诊断格式化失败不阻断线程 */
            }
        }
        self->tx_loop();
    }
    return nullptr;
}

void* SerialBusBase::half_duplex_thread_entry(void* arg) noexcept {
    auto* self = static_cast<SerialBusBase*>(arg);
    if (self != nullptr) {
        const RtSetupReport rep = apply_current_thread_rt(self->cfg_.io_thread, "cord-serial-io");
        if (!rep.affinity_ok || !rep.sched_fifo_ok || !rep.mlockall_ok) {
            try {
                self->record_startup_diag(format_rt_warning("cord-serial-io", rep));
            } catch (...) {
                /* 诊断格式化失败不阻断线程 */
            }
        }
        self->half_duplex_loop();
    }
    return nullptr;
}

void SerialBusBase::rx_loop() noexcept {
    while (cord_load_u32(&running_) != 0u) {
        if (pump_rx_once(cfg_.rx_poll_timeout_ms) == CORD_ERR_IO) {
            break;
        }
    }
}

void SerialBusBase::tx_loop() noexcept {
    const uint32_t cycle_us = cfg_.cycle_us == 0u ? 1000u : cfg_.cycle_us;
    const uint64_t period_ns = static_cast<uint64_t>(cycle_us) * kNsPerUs;
    while (cord_load_u32(&running_) != 0u) {
        const uint64_t target = cord_now_mono_ns() + period_ns;
        if (pump_tx_once() == CORD_ERR_IO) {
            break;
        }
        sleep_chunked_until(target, &running_);
    }
}

void SerialBusBase::half_duplex_loop() noexcept {
    const uint32_t cycle_us = cfg_.cycle_us == 0u ? 1000u : cfg_.cycle_us;
    const uint64_t period_ns = static_cast<uint64_t>(cycle_us) * kNsPerUs;
    while (cord_load_u32(&running_) != 0u) {
        const uint64_t target = cord_now_mono_ns() + period_ns;
        if (pump_half_duplex_once() == CORD_ERR_IO) {
            break;
        }
        sleep_chunked_until(target, &running_);
    }
}

int32_t SerialBusBase::enqueue_tx_bytes(const uint8_t* data, uint32_t len_bytes) noexcept {
    if (data == nullptr || len_bytes == 0u || tx_backlog_cap_ == 0u) {
        return CORD_ERR_INVAL;
    }
    const uint32_t free_bytes = tx_backlog_cap_ - tx_backlog_size_;
    if (len_bytes > free_bytes) {
        cord_store_u32(&dropped_frames_, cord_load_u32(&dropped_frames_) + 1u);
        cord_barrier_local_store();
        return CORD_ERR_BUSY;
    }
    const uint32_t tail = (tx_backlog_head_ + tx_backlog_size_) % tx_backlog_cap_;
    const uint32_t first = tx_backlog_cap_ - tail;
    const uint32_t chunk1 = len_bytes < first ? len_bytes : first;
    std::memcpy(tx_backlog_.data() + tail, data, static_cast<std::size_t>(chunk1));
    if (len_bytes > chunk1) {
        std::memcpy(tx_backlog_.data(), data + chunk1, static_cast<std::size_t>(len_bytes - chunk1));
    }
    tx_backlog_size_ += len_bytes;
    enqueued_total_bytes_ += static_cast<uint64_t>(len_bytes);
    cord_store_u32(&backlog_bytes_snapshot_, tx_backlog_size_);
    cord_barrier_local_store();
    return CORD_OK;
}

int32_t SerialBusBase::flush_tx_backlog() noexcept {
    if (transport_ == nullptr) {
        return CORD_ERR_IO;
    }
    while (tx_backlog_size_ > 0u) {
        const uint32_t head = tx_backlog_head_;
        const uint32_t contig = tx_backlog_cap_ - head;
        const uint32_t chunk = tx_backlog_size_ < contig ? tx_backlog_size_ : contig;
        uint32_t written = 0u;
        const int32_t rc = transport_->write_bytes(tx_backlog_.data() + head, chunk, written);
        if (rc == CORD_ERR_AGAIN) {
            break;
        }
        if (rc != CORD_OK) {
            cord_store_u64(&tx_errors_, cord_load_u64(&tx_errors_) + 1u);
            cord_store_u32(&backlog_bytes_snapshot_, tx_backlog_size_);
            cord_barrier_local_store();
            return rc;
        }
        if (written == 0u) {
            break;
        }
        if (written > chunk) {
            written = chunk;
        }
        tx_backlog_head_ = (head + written) % tx_backlog_cap_;
        tx_backlog_size_ -= written;
        flushed_total_bytes_ += static_cast<uint64_t>(written);
        cord_store_u32(&backlog_bytes_snapshot_, tx_backlog_size_);
        cord_barrier_local_store();
    }
    cord_store_u32(&backlog_bytes_snapshot_, tx_backlog_size_);
    cord_barrier_local_store();
    return CORD_OK;
}

void SerialBusBase::process_half_duplex_txn() noexcept {
    if (transport_ == nullptr || cord_load_u32(&tx_quiesced_) != 0u) {
        return;
    }
    uint32_t req_id = 0u;
    BusTxnReq req{};
    if (!txn_pool_.try_take_next(cord_now_mono_ns(), req_id, req)) {
        return;
    }

    BusTxnResp resp{};
    const uint32_t timeout_ms = req.timeout_ms == 0u ? 500u : req.timeout_ms;
    if (req.data_bytes > kMaxTxnPayloadBytes) {
        resp.status = TxnStatus::kFailed;
        resp.err_code = CORD_ERR_INVAL;
        txn_pool_.complete(req_id, resp);
        return;
    }
    if (req.data_bytes > 0u) {
        const int32_t wrc = write_half_duplex_frame(req.data, req.data_bytes, timeout_ms);
        if (wrc != CORD_OK) {
            resp.status = (wrc == CORD_ERR_TIMEOUT) ? TxnStatus::kTimedOut : TxnStatus::kFailed;
            resp.err_code = wrc;
            txn_pool_.complete(req_id, resp);
            return;
        }
        cord_store_u64(&tx_frames_, cord_load_u64(&tx_frames_) + 1u);
    }

    uint8_t chunk[kMaxChunkBytes]{};
    uint32_t n = 0u;
    const int32_t read_rc = read_half_duplex_reply(chunk, kMaxChunkBytes, timeout_ms, n);
    if (read_rc == CORD_OK && n > 0u) {
        const uint32_t copy_bytes = n > kMaxTxnPayloadBytes ? kMaxTxnPayloadBytes : n;
        resp.status = TxnStatus::kCompleted;
        resp.err_code = CORD_OK;
        resp.data_bytes = copy_bytes;
        std::memcpy(resp.data, chunk, static_cast<std::size_t>(copy_bytes));
        cord_store_u64(&rx_frames_, cord_load_u64(&rx_frames_) + 1u);
        cord_barrier_local_store();
        txn_pool_.complete(req_id, resp);
        return;
    }

    cord_store_u64(&rx_errors_, cord_load_u64(&rx_errors_) + 1u);
    if (read_rc == CORD_ERR_IO) {
        cord_store_u32(&bus_state_, CORD_HAL_BUS_STATE_BUS_OFF);
        resp.status = TxnStatus::kFailed;
        resp.err_code = CORD_ERR_IO;
    } else {
        resp.status = TxnStatus::kTimedOut;
        resp.err_code = CORD_ERR_TIMEOUT;
    }
    cord_barrier_local_store();
    txn_pool_.complete(req_id, resp);
}

void SerialBusBase::record_startup_diag(const std::string& text) noexcept {
    if (text.empty()) {
        return;
    }
    try {
        std::lock_guard<std::mutex> lock(diag_mutex_);
        if (!startup_diag_.empty()) {
            startup_diag_.push_back('\n');
        }
        startup_diag_ += text;
    } catch (...) {
        /* 冷路径诊断写入失败不影响控制面返回码 */
    }
}

namespace {

int32_t serial_ops_create(const void* cfg, void** out_bus) {
    if (cfg == nullptr || out_bus == nullptr) {
        return CORD_ERR_INVAL;
    }
    *out_bus = nullptr;
    const auto* serial_cfg = static_cast<const SerialBusConfig*>(cfg);
    if (serial_cfg->struct_size != sizeof(SerialBusConfig)) {
        return CORD_ERR_INVAL;
    }
    std::unique_ptr<ISerialTransport> transport = make_posix_serial_transport();
    if (transport == nullptr) {
        return CORD_ERR_NOMEM;
    }
    auto* bus = new (std::nothrow) SerialBusBase(*serial_cfg, std::move(transport));
    if (bus == nullptr) {
        return CORD_ERR_NOMEM;
    }
    *out_bus = bus;
    return CORD_OK;
}

void serial_ops_destroy(void* bus) {
    delete static_cast<SerialBusBase*>(bus);
}

int32_t serial_ops_attach(void* bus, const void* bind_cfg) {
    if (bus == nullptr || bind_cfg == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<SerialBusBase*>(bus)->attach(*static_cast<const BusDeviceBind*>(bind_cfg));
}

int32_t serial_ops_configure(void* bus, cord_hal_pdo_map_t* out_pdo_map) {
    if (bus == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<SerialBusBase*>(bus)->configure(out_pdo_map);
}

int32_t serial_ops_start(void* bus) {
    if (bus == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<SerialBusBase*>(bus)->start();
}

int32_t serial_ops_quiesce_tx(void* bus) {
    if (bus == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<SerialBusBase*>(bus)->quiesce_tx();
}

void serial_ops_stop(void* bus) {
    if (bus != nullptr) {
        static_cast<SerialBusBase*>(bus)->stop();
    }
}

int32_t serial_ops_submit_req(void* bus, const void* req, uint32_t* out_req_id) {
    if (bus == nullptr || req == nullptr || out_req_id == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<SerialBusBase*>(bus)->submit_req(*static_cast<const BusTxnReq*>(req), *out_req_id);
}

int32_t serial_ops_poll_req(void* bus, uint32_t req_id, void* out_resp) {
    if (bus == nullptr || out_resp == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<SerialBusBase*>(bus)->poll_req(req_id, *static_cast<BusTxnResp*>(out_resp));
}

int32_t serial_ops_get_diag(const void* bus, cord_hal_bus_diag_t* out_diag) {
    if (bus == nullptr || out_diag == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<const SerialBusBase*>(bus)->get_diag(*out_diag);
}

int32_t serial_ops_collect_startup_diag(const void* bus, char* out_buf, uint32_t buf_cap) {
    if (bus == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<const SerialBusBase*>(bus)->collect_startup_diag(out_buf, buf_cap);
}

const cord_hal_bus_ops_t kSerialBusOps = {
    CORD_HAL_ABI_VERSION,
    static_cast<uint32_t>(sizeof(cord_hal_bus_ops_t)),
    serial_ops_create,
    serial_ops_destroy,
    serial_ops_attach,
    serial_ops_configure,
    serial_ops_start,
    serial_ops_quiesce_tx,
    serial_ops_stop,
    nullptr,
    nullptr,
    serial_ops_submit_req,
    serial_ops_poll_req,
    serial_ops_get_diag,
    serial_ops_collect_startup_diag,
};

}  // namespace

const cord_hal_bus_ops_t* posix_serial_bus_ops() noexcept {
    return &kSerialBusOps;
}

}  // namespace cord::bus
