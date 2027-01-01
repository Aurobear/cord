// CordOS L2 CAN 总线族通用基类（CanBusBase）与纯 C ABI 桥接实现。
// 职责：承载双线程编排、CAN ID 掩码路由、错误帧状态迁移、RT 无锁事务派发与诊断快照；
// 传输层仅实现 ICanTransport，RX/TX 可变状态按缓存行物理隔离。

#include "cord/bus/can_bus.hpp"
#include "thread_rt.hpp"

#include <cord/barrier.h>
#include <cord/error.h>
#include <cord/hal/bus.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <new>
#include <pthread.h>
#include <string>

namespace cord::bus {

namespace {

int32_t bridge_create(const void* cfg, void** out_bus) {
    if (cfg == nullptr || out_bus == nullptr) {
        return CORD_ERR_INVAL;
    }
    *out_bus = nullptr;
    const auto* in = static_cast<const CanBusConfig*>(cfg);
    if (in->struct_size != sizeof(CanBusConfig)) {
        return CORD_ERR_INVAL;
    }
    std::unique_ptr<ICanTransport> transport = make_socketcan_transport();
    if (transport == nullptr) {
        return CORD_ERR_NOMEM;
    }
    auto* bus = new (std::nothrow) CanBusBase(*in, std::move(transport));
    if (bus == nullptr) {
        return CORD_ERR_NOMEM;
    }
    *out_bus = bus;
    return CORD_OK;
}

void bridge_destroy(void* bus) {
    delete static_cast<CanBusBase*>(bus);
}

int32_t bridge_attach(void* bus, const void* bind_cfg) {
    if (bus == nullptr || bind_cfg == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<CanBusBase*>(bus)->attach(*static_cast<const BusDeviceBind*>(bind_cfg));
}

int32_t bridge_configure(void* bus, cord_hal_pdo_map_t* out_pdo_map) {
    if (bus == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<CanBusBase*>(bus)->configure(out_pdo_map);
}

int32_t bridge_start(void* bus) {
    if (bus == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<CanBusBase*>(bus)->start();
}

int32_t bridge_quiesce_tx(void* bus) {
    if (bus == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<CanBusBase*>(bus)->quiesce_tx();
}

void bridge_stop(void* bus) {
    if (bus != nullptr) {
        static_cast<CanBusBase*>(bus)->stop();
    }
}

int32_t bridge_submit_req(void* bus, const void* req, uint32_t* out_req_id) {
    if (bus == nullptr || req == nullptr || out_req_id == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<CanBusBase*>(bus)->submit_req(*static_cast<const BusTxnReq*>(req), *out_req_id);
}

int32_t bridge_poll_req(void* bus, uint32_t req_id, void* out_resp) {
    if (bus == nullptr || out_resp == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<CanBusBase*>(bus)->poll_req(req_id, *static_cast<BusTxnResp*>(out_resp));
}

int32_t bridge_get_diag(const void* bus, cord_hal_bus_diag_t* out_diag) {
    if (bus == nullptr || out_diag == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<const CanBusBase*>(bus)->get_diag(*out_diag);
}

int32_t bridge_collect_startup_diag(const void* bus, char* out_buf, uint32_t buf_cap) {
    if (bus == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<const CanBusBase*>(bus)->collect_startup_diag(out_buf, buf_cap);
}

std::string format_rt_warning(const char* thread_name, const RtSetupReport& report) {
    char buf[160]{};
    (void)std::snprintf(buf, sizeof(buf), "%s RT 降级: affinity=%d fifo=%d mlockall=%d errno=%d", thread_name,
                        report.affinity_ok ? 1 : 0, report.sched_fifo_ok ? 1 : 0, report.mlockall_ok ? 1 : 0,
                        report.last_errno);
    return std::string(buf);
}

}  // namespace

CanBusBase::CanBusBase(const CanBusConfig& cfg, std::unique_ptr<ICanTransport> transport) noexcept
    : cfg_(cfg), transport_(std::move(transport)) {
}

CanBusBase::~CanBusBase() noexcept {
    stop();
}

int32_t CanBusBase::attach(const BusDeviceBind& bind) noexcept {
    if (cord_load_u32(&running_) != 0u) {
        return CORD_ERR_BUSY;
    }
    if (bind.struct_size != static_cast<uint32_t>(sizeof(BusDeviceBind))) {
        return CORD_ERR_INVAL;
    }
    if (device_binds_.size() >= static_cast<std::size_t>(kMaxBusDevices)) {
        return CORD_ERR_POOL_EXHAUSTED;
    }
    for (const BusDeviceBind& existing : device_binds_) {
        if (existing.device_index == bind.device_index) {
            return CORD_ERR_BUSY;
        }
        if (existing.can_rx_id == bind.can_rx_id && existing.can_rx_mask == bind.can_rx_mask) {
            return CORD_ERR_BUSY;
        }
    }
    try {
        device_binds_.push_back(bind);
    } catch (...) {
        return CORD_ERR_NOMEM;
    }
    return CORD_OK;
}

int32_t CanBusBase::configure(cord_hal_pdo_map_t* out_pdo_map) noexcept {
    if (out_pdo_map != nullptr) {
        std::memset(out_pdo_map, 0, sizeof(*out_pdo_map));
        out_pdo_map->struct_size = static_cast<uint32_t>(sizeof(cord_hal_pdo_map_t));
    }
    if (cfg_.struct_size != sizeof(CanBusConfig) || transport_ == nullptr) {
        record_startup_diag("CAN 配置或传输后端非法");
        configured_ = false;
        return CORD_ERR_INVAL;
    }
    if (cord_load_u32(&running_) != 0u) {
        return CORD_ERR_BUSY;
    }

    std::string diag;
    const int32_t rc = transport_->open(cfg_, &diag);
    if (!diag.empty()) {
        record_startup_diag(diag);
    }
    if (rc != CORD_OK) {
        if (diag.empty()) {
            record_startup_diag("CAN 传输后端打开失败");
        }
        configured_ = false;
        return rc;
    }
    configured_ = true;
    return CORD_OK;
}

int32_t CanBusBase::start() noexcept {
    if (!configured_) {
        return CORD_ERR_INVAL;
    }
    if (cord_load_u32(&running_) != 0u) {
        return CORD_ERR_BUSY;
    }

    cord_store_u32(&running_, 1u);
    cord_store_u32(&tx_quiesced_, 0u);
    cord_store_u32(&bus_state_, CORD_HAL_BUS_STATE_ERROR_ACTIVE);
    cord_barrier_local_store();

    if (pthread_create(&rx_thread_, nullptr, &CanBusBase::rx_thread_entry, this) != 0) {
        cord_store_u32(&running_, 0u);
        cord_store_u32(&bus_state_, CORD_HAL_BUS_STATE_STOPPED);
        cord_barrier_local_store();
        return CORD_ERR_IO;
    }
    rx_thread_started_ = true;

    if (pthread_create(&tx_thread_, nullptr, &CanBusBase::tx_thread_entry, this) != 0) {
        cord_store_u32(&running_, 0u);
        cord_barrier_local_store();
        if (transport_ != nullptr) {
            transport_->wake_rx();
        }
        (void)pthread_join(rx_thread_, nullptr);
        rx_thread_started_ = false;
        cord_store_u32(&bus_state_, CORD_HAL_BUS_STATE_STOPPED);
        cord_barrier_local_store();
        return CORD_ERR_IO;
    }
    tx_thread_started_ = true;
    return CORD_OK;
}

int32_t CanBusBase::quiesce_tx() noexcept {
    cord_store_u32(&tx_quiesced_, 1u);
    cord_barrier_local_store();
    return CORD_OK;
}

void CanBusBase::stop() noexcept {
    cord_store_u32(&running_, 0u);
    cord_barrier_local_store();
    if (transport_ != nullptr) {
        transport_->wake_rx();
    }
    if (tx_thread_started_) {
        (void)pthread_join(tx_thread_, nullptr);
        tx_thread_started_ = false;
    }
    if (rx_thread_started_) {
        (void)pthread_join(rx_thread_, nullptr);
        rx_thread_started_ = false;
    }
    if (transport_ != nullptr) {
        transport_->close();
    }
    configured_ = false;
    txn_pool_.cancel_all(CORD_ERR_IO);
    cord_store_u32(&bus_state_, CORD_HAL_BUS_STATE_STOPPED);
    cord_barrier_local_store();
}

int32_t CanBusBase::submit_req(const BusTxnReq& req, uint32_t& out_req_id) noexcept {
    if (req.struct_size != sizeof(BusTxnReq) || req.data_bytes > kMaxTxnPayloadBytes) {
        return CORD_ERR_INVAL;
    }
    if (req.op == TxnOp::kRead) {
        /* 无应答匹配协议前显式拒绝 kRead，避免发空帧假报成功。 */
        return CORD_ERR_UNSUPPORTED;
    }
    return txn_pool_.submit(req, cord_now_mono_ns(), out_req_id);
}

int32_t CanBusBase::poll_req(uint32_t req_id, BusTxnResp& out_resp) noexcept {
    return txn_pool_.poll(req_id, cord_now_mono_ns(), out_resp);
}

int32_t CanBusBase::get_diag(cord_hal_bus_diag_t& out_diag) const noexcept {
    std::memset(&out_diag, 0, sizeof(out_diag));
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

int32_t CanBusBase::collect_startup_diag(char* out_buf, uint32_t buf_cap) const noexcept {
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

void* CanBusBase::rx_thread_entry(void* arg) noexcept {
    auto* self = static_cast<CanBusBase*>(arg);
    const RtSetupReport rep = apply_current_thread_rt(self->cfg_.rx_thread, "cord-can-rx");
    if (!rep.affinity_ok || !rep.sched_fifo_ok || !rep.mlockall_ok) {
        try {
            self->record_startup_diag(format_rt_warning("cord-can-rx", rep));
        } catch (...) {
            /* 诊断格式化失败不阻断总线线程启动 */
        }
    }
    self->rx_loop();
    return nullptr;
}

void* CanBusBase::tx_thread_entry(void* arg) noexcept {
    auto* self = static_cast<CanBusBase*>(arg);
    const RtSetupReport rep = apply_current_thread_rt(self->cfg_.tx_thread, "cord-can-tx");
    if (!rep.affinity_ok || !rep.sched_fifo_ok || !rep.mlockall_ok) {
        try {
            self->record_startup_diag(format_rt_warning("cord-can-tx", rep));
        } catch (...) {
            /* 诊断格式化失败不阻断总线线程启动 */
        }
    }
    self->tx_loop();
    return nullptr;
}

void CanBusBase::rx_loop() noexcept {
    while (cord_load_u32(&running_) != 0u) {
        if (pump_rx_once(cfg_.rx_poll_timeout_ms) == CORD_ERR_IO) {
            break;
        }
    }
}

void CanBusBase::tx_loop() noexcept {
    const uint32_t cycle_us = cfg_.cycle_us == 0u ? 1000u : cfg_.cycle_us;
    const uint64_t period_ns = static_cast<uint64_t>(cycle_us) * 1000ull;
    constexpr uint64_t kMaxSleepChunkNs = 1000000ull;
    while (cord_load_u32(&running_) != 0u) {
        const uint64_t deadline_ns = cord_now_mono_ns() + period_ns;
        (void)dispatch_tx_cycle();
        while (cord_load_u32(&running_) != 0u) {
            const uint64_t now_ns = cord_now_mono_ns();
            if (now_ns >= deadline_ns) {
                break;
            }
            const uint64_t remain_ns = deadline_ns - now_ns;
            sleep_until_mono_ns(now_ns + (remain_ns > kMaxSleepChunkNs ? kMaxSleepChunkNs : remain_ns));
        }
    }
}

int32_t CanBusBase::pump_rx_once(uint32_t timeout_ms) noexcept {
    cord_store_u32(&rx_heartbeat_, cord_load_u32(&rx_heartbeat_) + 1u);
    cord_barrier_local_store();

    if (transport_ == nullptr) {
        return CORD_ERR_INVAL;
    }
    CanRxPacket pkt{};
    const int32_t rc = transport_->recv_frame(pkt, timeout_ms);
    if (rc == CORD_ERR_IO) {
        cord_store_u32(&bus_state_, CORD_HAL_BUS_STATE_BUS_OFF);
        cord_store_u64(&rx_errors_, cord_load_u64(&rx_errors_) + 1ull);
        cord_barrier_local_store();
        return CORD_ERR_IO;
    }
    if (rc != CORD_OK) {
        return rc;
    }
    return handle_rx_packet(pkt);
}

int32_t CanBusBase::handle_rx_packet(const CanRxPacket& pkt) noexcept {
    if (pkt.rxq_overflow_delta > 0u) {
        cord_store_u32(&dropped_frames_, cord_load_u32(&dropped_frames_) + pkt.rxq_overflow_delta);
    }

    if (pkt.is_error_frame) {
        /* 仅当错误帧携带控制器状态位时迁移 bus_state_，避免非相关错误帧洗白故障态。 */
        if (pkt.has_state_change) {
            cord_store_u32(&bus_state_, pkt.error_bus_state);
        }
        cord_store_u64(&rx_errors_, cord_load_u64(&rx_errors_) + 1ull);
        cord_barrier_local_store();
        return CORD_OK;
    }

    cord_store_u64(&rx_frames_, cord_load_u64(&rx_frames_) + 1ull);
    const std::size_t count = device_binds_.size();
    for (std::size_t i = 0u; i < count; ++i) {
        const BusDeviceBind& bind = device_binds_[i];
        if ((pkt.frame.id & bind.can_rx_mask) != (bind.can_rx_id & bind.can_rx_mask)) {
            continue;
        }
        if (bind.rx_mailbox != nullptr) {
            (void)bind.rx_mailbox->publish(pkt.frame, CORD_RX_F_COMMIT);
        }
        ++rx_states_[i].rx_seq;
        if (bind.rx_seq_out != nullptr) {
            cord_store_u32(bind.rx_seq_out, rx_states_[i].rx_seq);
            cord_barrier_local_store();
        }
    }
    return CORD_OK;
}

void CanBusBase::dispatch_device_tx_mailboxes() noexcept {
    const std::size_t count = device_binds_.size();
    for (std::size_t i = 0u; i < count; ++i) {
        const BusDeviceBind& bind = device_binds_[i];
        if (bind.tx_mailbox == nullptr) {
            continue;
        }
        MailboxEntry entry{};
        uint32_t seq = 0u;
        if (!bind.tx_mailbox->try_read_latest(entry, &seq) || seq == tx_states_[i].last_tx_seq) {
            continue;
        }
        tx_states_[i].last_tx_seq = seq;
        enforce_min_frame_gap(cord_now_mono_ns());
        if (transport_->send_frame(entry.frame) != CORD_OK) {
            cord_store_u64(&tx_errors_, cord_load_u64(&tx_errors_) + 1ull);
            continue;
        }
        cord_store_u64(&tx_frames_, cord_load_u64(&tx_frames_) + 1ull);
        if (bind.actual_sent_mode_out != nullptr) {
            cord_store_u32(bind.actual_sent_mode_out, entry.mode_hint);
            cord_barrier_local_store();
        }
        if (entry.is_disable_frame != 0u) {
            ++tx_states_[i].disable_seq;
            if (bind.tx_disable_seq_out != nullptr) {
                cord_store_u32(bind.tx_disable_seq_out, tx_states_[i].disable_seq);
                cord_barrier_local_store();
            }
        }
    }
}

void CanBusBase::dispatch_pending_txn() noexcept {
    uint32_t req_id = 0u;
    BusTxnReq req{};
    if (!txn_pool_.try_take_next(cord_now_mono_ns(), req_id, req)) {
        return;
    }

    BusTxnResp resp{};
    if ((req.op != TxnOp::kRawFrame && req.op != TxnOp::kWrite) || req.data_bytes > kMaxTxnPayloadBytes) {
        resp.status = TxnStatus::kFailed;
        resp.err_code = (req.op == TxnOp::kRead) ? CORD_ERR_UNSUPPORTED : CORD_ERR_INVAL;
        txn_pool_.complete(req_id, resp);
        return;
    }

    cord_hal_frame_t frame{};
    frame.stamp_mono_ns = cord_now_mono_ns();
    frame.id = req.can_id;
    frame.len = req.data_bytes;
    frame.bus_kind = CORD_HAL_BUS_ASYNC_DUAL;
    if (req.data_bytes > 0u) {
        std::memcpy(frame.data, req.data, req.data_bytes);
    }

    enforce_min_frame_gap(cord_now_mono_ns());
    const int32_t send_rc = transport_->send_frame(frame);
    if (send_rc == CORD_OK) {
        cord_store_u64(&tx_frames_, cord_load_u64(&tx_frames_) + 1ull);
        resp.status = TxnStatus::kCompleted;
        resp.err_code = CORD_OK;
        resp.data_bytes = req.data_bytes;
        if (req.data_bytes > 0u) {
            std::memcpy(resp.data, req.data, req.data_bytes);
        }
    } else {
        cord_store_u64(&tx_errors_, cord_load_u64(&tx_errors_) + 1ull);
        resp.status = TxnStatus::kFailed;
        resp.err_code = send_rc;
    }
    txn_pool_.complete(req_id, resp);
}

int32_t CanBusBase::dispatch_tx_cycle() noexcept {
    cord_store_u32(&tx_heartbeat_, cord_load_u32(&tx_heartbeat_) + 1u);
    cord_barrier_local_store();

    cord_barrier_local_load();
    if (cord_load_u32(&tx_quiesced_) != 0u) {
        return CORD_OK;
    }
    if (transport_ == nullptr) {
        return CORD_ERR_INVAL;
    }
    dispatch_device_tx_mailboxes();
    dispatch_pending_txn();
    return CORD_OK;
}

void CanBusBase::enforce_min_frame_gap(uint64_t now_mono_ns) noexcept {
    if (cfg_.min_frame_gap_us == 0u) {
        last_tx_mono_ns_ = now_mono_ns;
        return;
    }
    const uint64_t gap_ns = static_cast<uint64_t>(cfg_.min_frame_gap_us) * 1000ull;
    if (last_tx_mono_ns_ != 0u && now_mono_ns < last_tx_mono_ns_ + gap_ns) {
        const uint64_t target_ns = last_tx_mono_ns_ + gap_ns;
        sleep_until_mono_ns(target_ns);
        last_tx_mono_ns_ = target_ns;
        return;
    }
    last_tx_mono_ns_ = now_mono_ns;
}

int32_t CanBusBase::pump_tx_once() noexcept {
    return dispatch_tx_cycle();
}

void CanBusBase::record_startup_diag(const std::string& text) noexcept {
    if (text.empty()) {
        return;
    }
    try {
        std::lock_guard<std::mutex> lock(diag_mutex_);
        if (!startup_diag_.empty()) {
            startup_diag_.append("\n");
        }
        startup_diag_.append(text);
    } catch (...) {
        /* 冷路径诊断写入失败不影响控制面返回码 */
    }
}

const cord_hal_bus_ops_t* socketcan_bus_ops() noexcept {
    static const cord_hal_bus_ops_t kOps = {
        CORD_HAL_ABI_VERSION,
        static_cast<uint32_t>(sizeof(cord_hal_bus_ops_t)),
        &bridge_create,
        &bridge_destroy,
        &bridge_attach,
        &bridge_configure,
        &bridge_start,
        &bridge_quiesce_tx,
        &bridge_stop,
        nullptr,
        nullptr,
        &bridge_submit_req,
        &bridge_poll_req,
        &bridge_get_diag,
        &bridge_collect_startup_diag,
    };
    return &kOps;
}

}  // namespace cord::bus
