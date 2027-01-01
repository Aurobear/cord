// CordOS L2 EtherCAT 主站族通用基类（EcBusBase）实现。
// 职责：管理 SYNC_MASTER 状态机、IEC 61158-12 WKC 与 wc_state 退化判断、PDO 映射表组织、
// 绑定邮箱切片同步、RT 无锁非阻塞 SDO 事务推进、硬件看门狗核验与 quiesce_tx；
// 不依赖特定主站栈（IgH / SOEM / Acontis 仅实现 IEcMaster）。

#include "cord/bus/ethercat_bus.hpp"

#include <cord/barrier.h>
#include <cord/error.h>
#include <cord/hal/bus.h>

#include <cstdint>
#include <cstring>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace cord::bus {
namespace {

inline constexpr uint32_t kSdoSlot = 0u;
inline constexpr uint64_t kNsPerMs = 1000000ull;

inline void bump_u64(uint64_t* ptr) noexcept {
    cord_store_u64(ptr, cord_load_u64(ptr) + 1u);
}

inline void bump_u32(uint32_t* ptr) noexcept {
    cord_store_u32(ptr, cord_load_u32(ptr) + 1u);
}

inline uint32_t clamp_payload(uint32_t bytes) noexcept {
    return bytes > kMaxTxnPayloadBytes ? kMaxTxnPayloadBytes : bytes;
}

bool validate_config(const EcBusConfig& cfg, bool has_master) noexcept {
    if (cfg.struct_size != sizeof(EcBusConfig) || !has_master) {
        return false;
    }
    if (cfg.slave_count > kMaxEcSlaves || cfg.pdo_entry_count > kMaxPdoEntries ||
        cfg.startup_sdo_count > kMaxStartupSdos) {
        return false;
    }
    if ((cfg.slave_count > 0u && cfg.slaves == nullptr) ||
        (cfg.pdo_entry_count > 0u && cfg.pdo_entries == nullptr) ||
        (cfg.startup_sdo_count > 0u && cfg.startup_sdos == nullptr)) {
        return false;
    }
    for (uint32_t i = 0u; i < cfg.startup_sdo_count; ++i) {
        const uint8_t n = cfg.startup_sdos[i].data_bytes;
        if (n == 0u || n > sizeof(cfg.startup_sdos[i].data)) {
            return false;
        }
    }
    return true;
}

}  // namespace

EcBusBase::EcBusBase(const EcBusConfig& cfg, std::unique_ptr<IEcMaster> master) noexcept
    : master_(std::move(master)) {
    if (!validate_config(cfg, master_ != nullptr)) {
        cfg_ = EcBusConfig{};
        cfg_.struct_size = 0u;
        record_startup_diag("EtherCAT 配置非法：主站为空、数组超上限或启动 SDO 长度越界");
        return;
    }

    try {
        if (cfg.slave_count > 0u) {
            slaves_copy_.assign(cfg.slaves, cfg.slaves + cfg.slave_count);
        }
        if (cfg.pdo_entry_count > 0u) {
            pdo_specs_copy_.assign(cfg.pdo_entries, cfg.pdo_entries + cfg.pdo_entry_count);
        }
        if (cfg.startup_sdo_count > 0u) {
            startup_sdos_copy_.assign(cfg.startup_sdos, cfg.startup_sdos + cfg.startup_sdo_count);
        }
        devices_.reserve(kMaxBusDevices);
    } catch (...) {
        slaves_copy_.clear();
        pdo_specs_copy_.clear();
        startup_sdos_copy_.clear();
        cfg_ = EcBusConfig{};
        cfg_.struct_size = 0u;
        record_startup_diag("EtherCAT 配置深拷贝失败：内存不足");
        return;
    }

    cfg_ = cfg;
    cfg_.slaves = slaves_copy_.empty() ? nullptr : slaves_copy_.data();
    cfg_.pdo_entries = pdo_specs_copy_.empty() ? nullptr : pdo_specs_copy_.data();
    cfg_.startup_sdos = startup_sdos_copy_.empty() ? nullptr : startup_sdos_copy_.data();
    cfg_.slave_count = static_cast<uint32_t>(slaves_copy_.size());
    cfg_.pdo_entry_count = static_cast<uint32_t>(pdo_specs_copy_.size());
    cfg_.startup_sdo_count = static_cast<uint32_t>(startup_sdos_copy_.size());
}

EcBusBase::~EcBusBase() noexcept {
    stop();
}

int32_t EcBusBase::attach(const BusDeviceBind& bind) noexcept {
    if (cfg_.struct_size != sizeof(EcBusConfig) || bind.struct_size != sizeof(BusDeviceBind)) {
        return CORD_ERR_INVAL;
    }
    if (active_) {
        return CORD_ERR_BUSY;
    }
    for (DeviceSlot& slot : devices_) {
        if (slot.bind.device_index == bind.device_index) {
            slot.bind = bind;
            return CORD_OK;
        }
    }
    if (devices_.size() >= kMaxBusDevices) {
        return CORD_ERR_POOL_EXHAUSTED;
    }
    try {
        DeviceSlot slot{};
        slot.bind = bind;
        devices_.push_back(slot);
    } catch (...) {
        return CORD_ERR_NOMEM;
    }
    return CORD_OK;
}

int32_t EcBusBase::configure(cord_hal_pdo_map_t* out_pdo_map) noexcept {
    if (cfg_.struct_size != sizeof(EcBusConfig) || master_ == nullptr) {
        return CORD_ERR_INVAL;
    }
    if (active_) {
        return CORD_ERR_BUSY;
    }
    try {
        if (!configured_) {
            if (!opened_) {
                std::string diag;
                const int32_t rc = master_->open(cfg_, &diag);
                record_startup_diag(diag);
                if (rc != CORD_OK) {
                    return rc;
                }
                opened_ = true;
            }

            std::vector<EcPdoMapEntry> entries;
            uint32_t domain_bytes = 0u;
            uint32_t expected_wkc = 0u;
            bool hw_capable = false;
            std::string diag;
            const int32_t rc =
                master_->configure(cfg_, entries, domain_bytes, expected_wkc, hw_capable, &diag);
            record_startup_diag(diag);
            if (rc != CORD_OK) {
                return rc;
            }

            pdo_map_entries_ = std::move(entries);
            domain_bytes_ = domain_bytes;
            expected_wkc_ = expected_wkc;
            hw_watchdog_capable_ = hw_capable;
            hw_watchdog_verified_ = hw_capable && (cfg_.hw_watchdog_verified_by_config != 0u);
            configured_ = true;
        }
    } catch (...) {
        return CORD_ERR_NOMEM;
    }

    if (out_pdo_map != nullptr) {
        *out_pdo_map = cord_hal_pdo_map_t{};
        out_pdo_map->struct_size = sizeof(cord_hal_pdo_map_t);
        out_pdo_map->entry_count = static_cast<uint32_t>(pdo_map_entries_.size());
        out_pdo_map->domain_offset = 0u;
        out_pdo_map->entries = pdo_map_entries_.empty() ? nullptr : pdo_map_entries_.data();
    }
    return CORD_OK;
}

int32_t EcBusBase::start() noexcept {
    if (cfg_.struct_size != sizeof(EcBusConfig) || master_ == nullptr || !configured_) {
        return CORD_ERR_INVAL;
    }
    if (active_) {
        return CORD_OK;
    }
    try {
        std::string diag;
        const int32_t rc = master_->activate(&diag);
        record_startup_diag(diag);
        if (rc != CORD_OK) {
            return rc;
        }
    } catch (...) {
        return CORD_ERR_NOMEM;
    }

    active_ = true;
    uint8_t* dom = master_->domain_data();
    for (DeviceSlot& slot : devices_) {
        if (slot.bind.ec_domain_data_out != nullptr) {
            *slot.bind.ec_domain_data_out = dom;
        }
    }
    cord_store_u32(&tx_quiesced_, 0u);
    wkc_mismatch_streak_ = 0u;
    sdo_in_flight_ = false;
    sdo_draining_abandoned_ = false;
    active_sdo_req_id_ = 0u;
    active_sdo_deadline_ns_ = 0u;
    cord_store_u32(&bus_state_, CORD_HAL_BUS_STATE_ERROR_ACTIVE);
    cord_barrier_local_store();
    return CORD_OK;
}

void EcBusBase::sync_rx_pdo_mailboxes(uint64_t now_mono_ns) noexcept {
    uint8_t* dom = master_->domain_data();
    if (dom == nullptr || domain_bytes_ == 0u) {
        return;
    }
    for (DeviceSlot& slot : devices_) {
        const uint32_t len = slot.bind.ec_tx_pdo_bytes;
        const uint32_t off = slot.bind.ec_tx_pdo_offset_bytes;
        if (slot.bind.rx_mailbox == nullptr || len == 0u || len > sizeof(cord_hal_frame_t::data)) {
            continue;
        }
        if (off > domain_bytes_ || len > domain_bytes_ - off) {
            continue;
        }
        cord_hal_frame_t frame{};
        frame.stamp_mono_ns = now_mono_ns;
        frame.id = slot.bind.device_index;
        frame.len = len;
        frame.bus_kind = CORD_HAL_BUS_SYNC_MASTER;
        std::memcpy(frame.data, dom + off, static_cast<std::size_t>(len));
        (void)slot.bind.rx_mailbox->publish(frame, CORD_RX_F_COMMIT);
        ++slot.rx_seq;
        if (slot.bind.rx_seq_out != nullptr) {
            cord_store_u32(slot.bind.rx_seq_out, slot.rx_seq);
            cord_barrier_local_store();
        }
    }
}

void EcBusBase::sync_tx_pdo_mailboxes() noexcept {
    uint8_t* dom = master_->domain_data();
    if (dom == nullptr || domain_bytes_ == 0u) {
        return;
    }
    for (DeviceSlot& slot : devices_) {
        const uint32_t len = slot.bind.ec_rx_pdo_bytes;
        const uint32_t off = slot.bind.ec_rx_pdo_offset_bytes;
        if (slot.bind.tx_mailbox == nullptr || len == 0u || len > sizeof(cord_hal_frame_t::data)) {
            continue;
        }
        if (off > domain_bytes_ || len > domain_bytes_ - off) {
            continue;
        }
        MailboxEntry entry{};
        uint32_t seq = 0u;
        if (!slot.bind.tx_mailbox->try_read_latest(entry, &seq) || seq == slot.last_tx_seq) {
            continue;
        }
        if (entry.frame.len < len) {
            continue;
        }
        slot.last_tx_seq = seq;
        std::memcpy(dom + off, entry.frame.data, static_cast<std::size_t>(len));
        if (slot.bind.actual_sent_mode_out != nullptr) {
            cord_store_u32(slot.bind.actual_sent_mode_out, entry.mode_hint);
        }
        if (entry.is_disable_frame != 0u) {
            ++slot.disable_seq;
            if (slot.bind.tx_disable_seq_out != nullptr) {
                cord_store_u32(slot.bind.tx_disable_seq_out, slot.disable_seq);
            }
        }
        cord_barrier_local_store();
    }
}

int32_t EcBusBase::cycle_rx(cord_hal_bus_rx_meta_t& out_meta) noexcept {
    if (!active_ || master_ == nullptr) {
        return CORD_ERR_INVAL;
    }
    const uint64_t now_ns = cord_now_mono_ns();
    EcCycleRxResult res{};
    const int32_t rc = master_->cycle_rx(now_ns, res);
    if (rc != CORD_OK) {
        bump_u64(&rx_errors_);
        return rc;
    }
    bump_u64(&rx_frames_);
    bump_u32(&bus_heartbeat_);

    const uint32_t exp_wkc = (res.wkc_expected != 0u) ? res.wkc_expected : expected_wkc_;
    const bool wc_complete = (res.flags & kEcRxFlagWcComplete) != 0u;
    const uint32_t fault_cycles = cfg_.wkc_fault_cycles == 0u ? 1u : cfg_.wkc_fault_cycles;
    if (exp_wkc > 0u && (res.wkc_actual < exp_wkc || !wc_complete)) {
        ++wkc_mismatch_streak_;
        bump_u64(&rx_errors_);
        if (wkc_mismatch_streak_ >= fault_cycles) {
            const uint32_t degraded = (res.slaves_responding == 0u || res.wkc_actual == 0u)
                                          ? CORD_HAL_BUS_STATE_BUS_OFF
                                          : CORD_HAL_BUS_STATE_WARNING;
            cord_store_u32(&bus_state_, degraded);
        }
    } else {
        wkc_mismatch_streak_ = 0u;
        cord_store_u32(&bus_state_, CORD_HAL_BUS_STATE_ERROR_ACTIVE);
    }

    sync_rx_pdo_mailboxes(now_ns);

    out_meta = cord_hal_bus_rx_meta_t{};
    out_meta.stamp_mono_ns = now_ns;
    out_meta.dc_offset_ns = res.dc_offset_ns;
    out_meta.wkc_actual = res.wkc_actual;
    out_meta.wkc_expected = exp_wkc;
    out_meta.slaves_responding = res.slaves_responding;
    out_meta.al_states = res.al_states;
    out_meta.bus_heartbeat = cord_load_u32(&bus_heartbeat_);
    out_meta.flags = res.flags;

    step_sdo_state_machine(now_ns);
    return CORD_OK;
}

int32_t EcBusBase::cycle_tx(int64_t& out_pll_delta_ns) noexcept {
    out_pll_delta_ns = 0;
    if (cord_load_u32(&tx_quiesced_) != 0u) {
        return CORD_OK;
    }
    if (!active_ || master_ == nullptr) {
        return CORD_ERR_INVAL;
    }
    sync_tx_pdo_mailboxes();
    const uint64_t now_ns = cord_now_mono_ns();
    int64_t pll_delta = 0;
    const int32_t rc = master_->cycle_tx(now_ns, pll_delta);
    if (rc != CORD_OK) {
        bump_u64(&tx_errors_);
        return rc;
    }
    out_pll_delta_ns = pll_delta;
    bump_u64(&tx_frames_);
    return CORD_OK;
}

int32_t EcBusBase::quiesce_tx() noexcept {
    cord_store_u32(&tx_quiesced_, 1u);
    cord_barrier_local_store();
    if (!active_ || master_ == nullptr) {
        return CORD_OK;
    }
    const int32_t rc = master_->deactivate();
    if (rc != CORD_OK) {
        record_startup_diag("停发周期帧失败：主站 deactivate 返回错误");
    }
    if (!hw_watchdog_verified_) {
        record_startup_diag("软件静默降级：周期帧已停发，仅软件静默保障，不宣称硬件看门狗已接管");
    }
    for (DeviceSlot& slot : devices_) {
        if (slot.bind.ec_domain_data_out != nullptr) {
            *slot.bind.ec_domain_data_out = nullptr;
        }
    }
    active_ = false;
    configured_ = false;
    sdo_in_flight_ = false;
    sdo_draining_abandoned_ = false;
    active_sdo_req_id_ = 0u;
    active_sdo_deadline_ns_ = 0u;
    return rc;
}

void EcBusBase::stop() noexcept {
    (void)quiesce_tx();
    if (master_ != nullptr && opened_) {
        master_->close();
        opened_ = false;
    }
    configured_ = false;
    sdo_in_flight_ = false;
    sdo_draining_abandoned_ = false;
    active_sdo_req_id_ = 0u;
    active_sdo_deadline_ns_ = 0u;
    txn_pool_.cancel_all(CORD_ERR_IO);
    cord_store_u32(&bus_state_, CORD_HAL_BUS_STATE_STOPPED);
    cord_barrier_local_store();
}

uint8_t* EcBusBase::domain_data() noexcept {
    if (!active_ || master_ == nullptr) {
        return nullptr;
    }
    return master_->domain_data();
}

int32_t EcBusBase::submit_req(const BusTxnReq& req, uint32_t& out_req_id) noexcept {
    if (cfg_.struct_size != sizeof(EcBusConfig)) {
        return CORD_ERR_INVAL;
    }
    if (req.struct_size != sizeof(BusTxnReq) || req.data_bytes > kMaxTxnPayloadBytes) {
        return CORD_ERR_INVAL;
    }
    if (req.op != TxnOp::kRead && req.op != TxnOp::kWrite) {
        return CORD_ERR_UNSUPPORTED;
    }
    return txn_pool_.submit(req, cord_now_mono_ns(), out_req_id);
}

int32_t EcBusBase::poll_req(uint32_t req_id, BusTxnResp& out_resp) noexcept {
    if (req_id == 0u) {
        return CORD_ERR_INVAL;
    }
    return txn_pool_.poll(req_id, cord_now_mono_ns(), out_resp);
}

int32_t EcBusBase::get_diag(cord_hal_bus_diag_t& out_diag) const noexcept {
    out_diag = cord_hal_bus_diag_t{};
    out_diag.struct_size = sizeof(cord_hal_bus_diag_t);
    out_diag.bus_state = cord_load_u32(&bus_state_);
    out_diag.bus_heartbeat = cord_load_u32(&bus_heartbeat_);

    uint32_t caps = CORD_HAL_BUS_CAP_ASYNC_TXN;
    if (hw_watchdog_capable_) {
        caps |= CORD_HAL_BUS_CAP_HW_WATCHDOG;
    }
    if (cfg_.dc_enabled != 0u) {
        caps |= CORD_HAL_BUS_CAP_DC_PLL;
    }
    out_diag.cap_flags = caps;

    out_diag.tx_frames = cord_load_u64(&tx_frames_);
    out_diag.rx_frames = cord_load_u64(&rx_frames_);
    out_diag.tx_errors = cord_load_u64(&tx_errors_);
    out_diag.rx_errors = cord_load_u64(&rx_errors_);
    out_diag.dropped_frames = cord_load_u32(&dropped_frames_);
    out_diag.hw_watchdog_verified = hw_watchdog_verified_ ? 1u : 0u;
    return CORD_OK;
}

int32_t EcBusBase::collect_startup_diag(char* out_buf, uint32_t buf_cap) const noexcept {
    if (out_buf == nullptr || buf_cap == 0u) {
        return CORD_ERR_INVAL;
    }
    std::lock_guard<std::mutex> lock(diag_mutex_);
    const std::size_t cap = static_cast<std::size_t>(buf_cap);
    std::size_t count = startup_diag_.size();
    if (count >= cap) {
        count = cap - 1u;
    }
    if (count > 0u) {
        std::memcpy(out_buf, startup_diag_.data(), count);
    }
    out_buf[count] = '\0';
    return CORD_OK;
}

void EcBusBase::step_sdo_state_machine(uint64_t now_mono_ns) noexcept {
    if (master_ == nullptr) {
        return;
    }
    /* 软件超时后持续轮询排空内核旧 SDO，直到退出 EC_REQUEST_BUSY 才接下一条，防永久 BUSY 卡死。 */
    if (sdo_draining_abandoned_) {
        EcSdoPollResult drain_poll{};
        const int32_t drc = master_->poll_sdo_request(kSdoSlot, drain_poll);
        if (drc == CORD_OK && drain_poll.status == TxnStatus::kPending) {
            return;
        }
        sdo_draining_abandoned_ = false;
    }

    if (sdo_in_flight_) {
        EcSdoPollResult poll{};
        const int32_t rc = master_->poll_sdo_request(kSdoSlot, poll);
        if (rc != CORD_OK) {
            BusTxnResp resp{};
            resp.status = TxnStatus::kFailed;
            resp.err_code = rc;
            txn_pool_.complete(active_sdo_req_id_, resp);
            sdo_in_flight_ = false;
            active_sdo_req_id_ = 0u;
            active_sdo_deadline_ns_ = 0u;
            return;
        }
        if (poll.status == TxnStatus::kPending) {
            if (active_sdo_deadline_ns_ != 0u && now_mono_ns >= active_sdo_deadline_ns_) {
                BusTxnResp resp{};
                resp.status = TxnStatus::kTimedOut;
                resp.err_code = CORD_ERR_TIMEOUT;
                txn_pool_.complete(active_sdo_req_id_, resp);
                sdo_in_flight_ = false;
                sdo_draining_abandoned_ = true;
                active_sdo_req_id_ = 0u;
                active_sdo_deadline_ns_ = 0u;
            }
            return;
        }
        BusTxnResp resp{};
        resp.status = poll.status;
        resp.err_code = poll.err_code;
        resp.abort_code = poll.abort_code;
        resp.data_bytes = clamp_payload(poll.data_bytes);
        if (resp.data_bytes > 0u) {
            std::memcpy(resp.data, poll.data, static_cast<std::size_t>(resp.data_bytes));
        }
        txn_pool_.complete(active_sdo_req_id_, resp);
        sdo_in_flight_ = false;
        active_sdo_req_id_ = 0u;
        active_sdo_deadline_ns_ = 0u;
        return;
    }

    uint32_t req_id = 0u;
    BusTxnReq req{};
    if (!txn_pool_.try_take_next(now_mono_ns, req_id, req)) {
        return;
    }
    const int32_t rc = master_->start_sdo_request(kSdoSlot, req);
    if (rc != CORD_OK) {
        BusTxnResp resp{};
        resp.status = TxnStatus::kFailed;
        resp.err_code = rc;
        txn_pool_.complete(req_id, resp);
        return;
    }
    const uint32_t timeout_ms = req.timeout_ms == 0u ? 500u : req.timeout_ms;
    sdo_in_flight_ = true;
    active_sdo_req_id_ = req_id;
    active_sdo_deadline_ns_ = now_mono_ns + static_cast<uint64_t>(timeout_ms) * kNsPerMs;
}

void EcBusBase::record_startup_diag(const std::string& text) noexcept {
    if (text.empty()) {
        return;
    }
    try {
        std::lock_guard<std::mutex> lock(diag_mutex_);
        if (!startup_diag_.empty()) {
            startup_diag_.append("; ");
        }
        startup_diag_.append(text);
    } catch (...) {
        /* 冷路径诊断写入失败不影响主流程 */
    }
}

}  // namespace cord::bus
