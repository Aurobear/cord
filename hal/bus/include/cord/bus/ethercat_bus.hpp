#pragma once

// CordOS L2 EtherCAT 主站族通用抽象基类（EcBusBase）与主站后端接口（IEcMaster）。
// 职责：封装 SYNC_MASTER 同步收发状态机、IEC 61158-12 WKC 与 wc_state 完整性监控、
// PDO 映射聚合与绑定邮箱切片同步、RT 无锁非阻塞 SDO 事务推进、硬件看门狗核验与 quiesce_tx；
// 具体主站栈（igh / soem / acontis）仅实现 IEcMaster，igh 独立编为唯一动态插件 libcord-bus-igh.so。

#include "cord/bus/bus_types.hpp"
#include "cord/bus/mailbox.hpp"
#include "cord/bus/txn_pool.hpp"

#include <cord/hal/bus.h>

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace cord::bus {

inline constexpr uint32_t kEcRxFlagLinkUp = (1u << 0);
inline constexpr uint32_t kEcRxFlagWcComplete = (1u << 1);

/* 单拍 EtherCAT 主站接收元数据（由 IEcMaster 产出） */
struct EcCycleRxResult {
    uint32_t wkc_actual = 0u;
    uint32_t wkc_expected = 0u;
    uint32_t slaves_responding = 0u;
    uint32_t al_states = 0u;
    int64_t dc_offset_ns = 0;
    uint32_t flags = 0u; /* 位 0: link_up; 位 1: wc_complete */
};

/* 非阻塞 SDO 轮询单步产出 */
struct EcSdoPollResult {
    TxnStatus status = TxnStatus::kPending;
    int32_t err_code = CORD_OK;
    uint32_t abort_code = 0u;
    uint32_t data_bytes = 0u;
    uint8_t data[kMaxTxnPayloadBytes]{};
};

/* EtherCAT 物理主站后端接口（IgH / SOEM / Acontis 实现此纯虚接口） */
class IEcMaster {
public:
    virtual ~IEcMaster() = default;

    [[nodiscard]] virtual int32_t open(const EcBusConfig& cfg, std::string* startup_diag) noexcept = 0;
    [[nodiscard]] virtual int32_t configure(const EcBusConfig& cfg,
                                            std::vector<EcPdoMapEntry>& out_pdo_entries,
                                            uint32_t& out_domain_bytes, uint32_t& out_expected_wkc,
                                            bool& out_hw_watchdog_capable,
                                            std::string* startup_diag) noexcept = 0;
    [[nodiscard]] virtual int32_t activate(std::string* startup_diag) noexcept = 0;
    [[nodiscard]] virtual int32_t deactivate() noexcept = 0;
    virtual void close() noexcept = 0;

    [[nodiscard]] virtual int32_t cycle_rx(uint64_t now_mono_ns, EcCycleRxResult& out_res) noexcept = 0;
    [[nodiscard]] virtual int32_t cycle_tx(uint64_t now_mono_ns, int64_t& out_pll_delta_ns) noexcept = 0;
    [[nodiscard]] virtual uint8_t* domain_data() noexcept = 0;

    /* 非阻塞 SDO 事务后端（严禁在 RT 线程阻塞争抢 master_sem） */
    [[nodiscard]] virtual int32_t start_sdo_request(uint32_t slot_idx, const BusTxnReq& req) noexcept = 0;
    [[nodiscard]] virtual int32_t poll_sdo_request(uint32_t slot_idx, EcSdoPollResult& out_res) noexcept = 0;
};

/* EtherCAT 同步主站族通用实现（CORD_HAL_BUS_SYNC_MASTER） */
class EcBusBase final {
public:
    /* ── 1. 生命周期 ── */
    EcBusBase(const EcBusConfig& cfg, std::unique_ptr<IEcMaster> master) noexcept;
    ~EcBusBase() noexcept;

    EcBusBase(const EcBusBase&) = delete;
    EcBusBase& operator=(const EcBusBase&) = delete;
    EcBusBase(EcBusBase&&) = delete;
    EcBusBase& operator=(EcBusBase&&) = delete;

    [[nodiscard]] int32_t attach(const BusDeviceBind& bind) noexcept;
    [[nodiscard]] int32_t configure(cord_hal_pdo_map_t* out_pdo_map) noexcept;
    [[nodiscard]] int32_t start() noexcept;
    [[nodiscard]] int32_t quiesce_tx() noexcept;
    void stop() noexcept;

    /* ── 2. 同步周期主路径（由调用方 RT MasterLoop 驱动，严格零锁零分配） ── */
    [[nodiscard]] int32_t cycle_rx(cord_hal_bus_rx_meta_t& out_meta) noexcept;
    [[nodiscard]] int32_t cycle_tx(int64_t& out_pll_delta_ns) noexcept;
    [[nodiscard]] uint8_t* domain_data() noexcept;

    /* ── 3. 非阻塞 SDO 事务与诊断 ── */
    [[nodiscard]] int32_t submit_req(const BusTxnReq& req, uint32_t& out_req_id) noexcept;
    [[nodiscard]] int32_t poll_req(uint32_t req_id, BusTxnResp& out_resp) noexcept;
    [[nodiscard]] int32_t get_diag(cord_hal_bus_diag_t& out_diag) const noexcept;
    [[nodiscard]] int32_t collect_startup_diag(char* out_buf, uint32_t buf_cap) const noexcept;

private:
    struct DeviceSlot {
        BusDeviceBind bind{};
        uint32_t last_tx_seq = 0u;
        uint32_t disable_seq = 0u;
        uint32_t rx_seq = 0u;
    };

    void sync_rx_pdo_mailboxes(uint64_t now_mono_ns) noexcept;
    void sync_tx_pdo_mailboxes() noexcept;
    void step_sdo_state_machine(uint64_t now_mono_ns) noexcept;
    void record_startup_diag(const std::string& text) noexcept;

    EcBusConfig cfg_{};
    std::vector<EcSlaveSpec> slaves_copy_{};
    std::vector<EcPdoEntrySpec> pdo_specs_copy_{};
    std::vector<EcStartupSdoSpec> startup_sdos_copy_{};
    std::vector<EcPdoMapEntry> pdo_map_entries_{};
    std::vector<DeviceSlot> devices_{};

    std::unique_ptr<IEcMaster> master_;
    TxnPool txn_pool_{};

    bool opened_ = false;
    bool configured_ = false;
    bool active_ = false;
    bool hw_watchdog_capable_ = false;
    bool hw_watchdog_verified_ = false;
    uint32_t domain_bytes_ = 0u;
    uint32_t expected_wkc_ = 0u;
    uint32_t wkc_mismatch_streak_ = 0u;

    /* 单在途 SDO 槽（由同步周期线程独占推进，带截止期与超时后遗留排空态防永久卡死） */
    bool sdo_in_flight_ = false;
    bool sdo_draining_abandoned_ = false;
    uint32_t active_sdo_req_id_ = 0u;
    uint64_t active_sdo_deadline_ns_ = 0u;

    /* 写: 控制面/周期线程; 读: get_diag; 同步: barrier release/acquire */
    alignas(64) uint32_t tx_quiesced_ = 0u;
    alignas(64) uint32_t bus_state_ = CORD_HAL_BUS_STATE_STOPPED;
    alignas(64) uint32_t bus_heartbeat_ = 0u;
    alignas(64) uint64_t tx_frames_ = 0u;
    alignas(64) uint64_t rx_frames_ = 0u;
    alignas(64) uint64_t tx_errors_ = 0u;
    alignas(64) uint64_t rx_errors_ = 0u;
    alignas(64) uint32_t dropped_frames_ = 0u;

    mutable std::mutex diag_mutex_{};
    std::string startup_diag_{};
};

}  // namespace cord::bus
