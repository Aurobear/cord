// CordOS L2 IgH EtherCAT 唯一动态总线插件（libcord-bus-igh.so）。
// 职责：实现 IEcMaster 并导出唯一 C ABI 入口 cord_hal_bus_plugin_entry；
// 仅动态链接 libethercat.so 以满足 LGPLv2.1 物理隔离。
// 遵循 IEC 61158-12（RxPDO WKC +2 / TxPDO WKC +1 + EC_WC_COMPLETE 核验）、
// 显式调用 ecrt_slave_config_pdos 与 ecrt_slave_config_watchdog，并为 1/2/4/8B SDO 写预建定长请求对象。

#include "cord/bus/ethercat_bus.hpp"

#include <cord/barrier.h>
#include <cord/error.h>
#include <cord/hal/bus.h>

#include <cstdint>
#include <cstring>
#include <ecrt.h>
#include <memory>
#include <new>
#include <string>
#include <utility>
#include <vector>

namespace cord::bus {
namespace {

inline constexpr uint32_t kSdoSlot = 0u;
inline constexpr uint16_t kDefaultSdoIndex = 0x1000u;
inline constexpr uint8_t kDefaultSdoSubindex = 0x00u;
inline constexpr uint32_t kDefaultSdoTimeoutMs = 500u;

void append_diag(std::string* diag, const char* text) noexcept {
    if (diag == nullptr || text == nullptr) {
        return;
    }
    try {
        if (!diag->empty()) {
            diag->append("; ");
        }
        diag->append(text);
    } catch (...) {
        /* 诊断追加失败不影响主流程 */
    }
}

struct IghSlave {
    uint16_t alias = 0u;
    uint16_t position = 0u;
    uint32_t vendor_id = 0u;
    uint32_t product_code = 0u;
    ec_slave_config_t* sc = nullptr;
    /* ⚠ IgH 1.6 ecrt_sdo_request_write 无显式长度参数，按 1/2/4/8B 预建定长请求防发错字节数 */
    ec_sdo_request_t* sdo_read = nullptr;
    ec_sdo_request_t* sdo_write_1 = nullptr;
    ec_sdo_request_t* sdo_write_2 = nullptr;
    ec_sdo_request_t* sdo_write_4 = nullptr;
    ec_sdo_request_t* sdo_write_8 = nullptr;
    uint8_t rx_mapped = 0u;
    uint8_t tx_mapped = 0u;
    uint8_t sm2_watchdog_enable = 1u;
};

ec_sdo_request_t* select_write_sdo(const IghSlave& slave, uint32_t data_bytes) noexcept {
    switch (data_bytes) {
    case 1u:
        return slave.sdo_write_1;
    case 2u:
        return slave.sdo_write_2;
    case 4u:
        return slave.sdo_write_4;
    case 8u:
        return slave.sdo_write_8;
    default:
        return nullptr;
    }
}

}  // namespace

class IghEcMaster final : public IEcMaster {
public:
    IghEcMaster() = default;
    ~IghEcMaster() override { close(); }

    IghEcMaster(const IghEcMaster&) = delete;
    IghEcMaster& operator=(const IghEcMaster&) = delete;

    [[nodiscard]] int32_t open(const EcBusConfig& cfg, std::string* startup_diag) noexcept override {
        if (cfg.struct_size != sizeof(EcBusConfig)) {
            return CORD_ERR_INVAL;
        }
        if (master_ != nullptr) {
            return CORD_OK;
        }
        dc_enabled_ = cfg.dc_enabled != 0u;
        master_ = ecrt_request_master(static_cast<unsigned int>(cfg.master_index));
        if (master_ == nullptr) {
            append_diag(startup_diag, "ecrt_request_master 失败");
            return CORD_ERR_IO;
        }
        domain_ = ecrt_master_create_domain(master_);
        if (domain_ == nullptr) {
            ecrt_release_master(master_);
            master_ = nullptr;
            append_diag(startup_diag, "ecrt_master_create_domain 失败");
            return CORD_ERR_IO;
        }
        return CORD_OK;
    }

    [[nodiscard]] int32_t configure(const EcBusConfig& cfg, std::vector<EcPdoMapEntry>& out_pdo_entries,
                                    uint32_t& out_domain_bytes, uint32_t& out_expected_wkc,
                                    bool& out_hw_watchdog_capable,
                                    std::string* startup_diag) noexcept override {
        if (cfg.struct_size != sizeof(EcBusConfig) || master_ == nullptr || domain_ == nullptr) {
            return CORD_ERR_INVAL;
        }
        try {
            slaves_.clear();
            out_pdo_entries.clear();
            dc_enabled_ = cfg.dc_enabled != 0u;
            out_expected_wkc = 0u;
            out_hw_watchdog_capable = false;

            int32_t rc = configure_slaves(cfg, out_hw_watchdog_capable, startup_diag);
            if (rc != CORD_OK) {
                return rc;
            }
            rc = configure_startup_sdos(cfg, startup_diag);
            if (rc != CORD_OK) {
                return rc;
            }
            rc = configure_slave_pdos(cfg, startup_diag);
            if (rc != CORD_OK) {
                return rc;
            }
            return register_pdo_entries(cfg, out_pdo_entries, out_domain_bytes, out_expected_wkc,
                                        startup_diag);
        } catch (...) {
            return CORD_ERR_NOMEM;
        }
    }

    [[nodiscard]] int32_t activate(std::string* startup_diag) noexcept override {
        if (master_ == nullptr || domain_ == nullptr) {
            return CORD_ERR_INVAL;
        }
        if (ecrt_master_activate(master_) != 0) {
            append_diag(startup_diag, "ecrt_master_activate 失败");
            return CORD_ERR_IO;
        }
        domain_data_ = ecrt_domain_data(domain_);
        if (domain_data_ == nullptr) {
            append_diag(startup_diag, "ecrt_domain_data 返回空指针");
            return CORD_ERR_IO;
        }
        const size_t size = ecrt_domain_size(domain_);
        if (size <= 0xFFFFFFFFu) {
            domain_size_ = static_cast<uint32_t>(size);
        }
        active_ = true;
        return CORD_OK;
    }

    [[nodiscard]] int32_t deactivate() noexcept override {
        if (master_ == nullptr) {
            return CORD_ERR_INVAL;
        }
        if (!active_) {
            return CORD_OK;
        }
        const int32_t rc = ecrt_master_deactivate(master_);
        active_ = false;
        domain_ = nullptr;
        domain_data_ = nullptr;
        domain_size_ = 0u;
        active_sdo_ = nullptr;
        active_sdo_is_read_ = false;
        slaves_.clear();
        return rc == 0 ? CORD_OK : CORD_ERR_IO;
    }

    void close() noexcept override {
        if (master_ != nullptr) {
            ecrt_release_master(master_);
            master_ = nullptr;
        }
        domain_ = nullptr;
        domain_data_ = nullptr;
        domain_size_ = 0u;
        active_ = false;
        active_sdo_ = nullptr;
        active_sdo_is_read_ = false;
        slaves_.clear();
    }

    [[nodiscard]] int32_t cycle_rx(uint64_t now_mono_ns, EcCycleRxResult& out_res) noexcept override {
        (void)now_mono_ns;
        if (master_ == nullptr || domain_ == nullptr) {
            return CORD_ERR_INVAL;
        }
        if (ecrt_master_receive(master_) != 0 || ecrt_domain_process(domain_) != 0) {
            return CORD_ERR_IO;
        }
        ec_domain_state_t domain_state{};
        if (ecrt_domain_state(domain_, &domain_state) != 0) {
            return CORD_ERR_IO;
        }
        ec_master_state_t master_state{};
        if (ecrt_master_state(master_, &master_state) != 0) {
            return CORD_ERR_IO;
        }
        out_res.wkc_actual = static_cast<uint32_t>(domain_state.working_counter);
        out_res.wkc_expected = expected_wkc_;
        out_res.slaves_responding = static_cast<uint32_t>(master_state.slaves_responding);
        out_res.al_states = static_cast<uint32_t>(master_state.al_states);
        out_res.dc_offset_ns = 0;
        uint32_t flags = 0u;
        if (master_state.link_up != 0) {
            flags |= kEcRxFlagLinkUp;
        }
        if (domain_state.wc_state == EC_WC_COMPLETE) {
            flags |= kEcRxFlagWcComplete;
        }
        out_res.flags = flags;
        return CORD_OK;
    }

    [[nodiscard]] int32_t cycle_tx(uint64_t now_mono_ns, int64_t& out_pll_delta_ns) noexcept override {
        out_pll_delta_ns = 0;
        if (master_ == nullptr || domain_ == nullptr) {
            return CORD_ERR_INVAL;
        }
        if (ecrt_domain_queue(domain_) != 0) {
            return CORD_ERR_IO;
        }
        if (dc_enabled_) {
            if (ecrt_master_application_time(master_, now_mono_ns) != 0 ||
                ecrt_master_sync_reference_clock(master_) != 0 ||
                ecrt_master_sync_slave_clocks(master_) != 0) {
                return CORD_ERR_IO;
            }
        }
        return ecrt_master_send(master_) == 0 ? CORD_OK : CORD_ERR_IO;
    }

    [[nodiscard]] uint8_t* domain_data() noexcept override { return domain_data_; }

    [[nodiscard]] int32_t start_sdo_request(uint32_t slot_idx, const BusTxnReq& req) noexcept override {
        if (slot_idx != kSdoSlot || master_ == nullptr) {
            return CORD_ERR_INVAL;
        }
        if (active_sdo_ != nullptr) {
            return CORD_ERR_BUSY;
        }
        if (req.op != TxnOp::kRead && req.op != TxnOp::kWrite) {
            return CORD_ERR_UNSUPPORTED;
        }
        if (req.data_bytes > kMaxTxnPayloadBytes) {
            return CORD_ERR_INVAL;
        }
        IghSlave* slave = find_slave_by_ref(req.slave_alias, req.slave_position);
        if (slave == nullptr) {
            return CORD_ERR_NOENT;
        }

        ec_sdo_request_t* sdo =
            (req.op == TxnOp::kWrite) ? select_write_sdo(*slave, req.data_bytes) : slave->sdo_read;
        if (sdo == nullptr) {
            return CORD_ERR_UNSUPPORTED;
        }

        /* ⚠ 禁止向 ecrt_sdo_request_timeout 传 0 — IgH 中 0 表示永不超时，会永久堵死 SDO 槽 */
        const uint32_t timeout_ms = req.timeout_ms == 0u ? kDefaultSdoTimeoutMs : req.timeout_ms;
        if (ecrt_sdo_request_timeout(sdo, timeout_ms) != 0 ||
            ecrt_sdo_request_index(sdo, req.sdo_index, req.sdo_subindex) != 0) {
            return CORD_ERR_IO;
        }
        uint8_t* data = ecrt_sdo_request_data(sdo);
        if (data == nullptr) {
            return CORD_ERR_IO;
        }
        if (req.op == TxnOp::kWrite) {
            std::memcpy(data, req.data, static_cast<size_t>(req.data_bytes));
            if (ecrt_sdo_request_write(sdo) != 0) {
                return CORD_ERR_IO;
            }
            active_sdo_is_read_ = false;
        } else {
            if (ecrt_sdo_request_read(sdo) != 0) {
                return CORD_ERR_IO;
            }
            active_sdo_is_read_ = true;
        }
        active_sdo_ = sdo;
        return CORD_OK;
    }

    [[nodiscard]] int32_t poll_sdo_request(uint32_t slot_idx, EcSdoPollResult& out_res) noexcept override {
        if (slot_idx != kSdoSlot) {
            return CORD_ERR_INVAL;
        }
        if (active_sdo_ == nullptr) {
            return CORD_ERR_NOENT;
        }
        const ec_request_state_t state = ecrt_sdo_request_state(active_sdo_);
        if (state == EC_REQUEST_BUSY) {
            out_res.status = TxnStatus::kPending;
            return CORD_OK;
        }
        ec_sdo_request_t* finished = active_sdo_;
        active_sdo_ = nullptr;
        if (state != EC_REQUEST_SUCCESS) {
            out_res.status = TxnStatus::kFailed;
            out_res.err_code = CORD_ERR_IO;
            out_res.abort_code = 0u;
            out_res.data_bytes = 0u;
            return CORD_OK;
        }

        out_res.status = TxnStatus::kCompleted;
        out_res.err_code = CORD_OK;
        out_res.abort_code = 0u;
        out_res.data_bytes = 0u;
        if (active_sdo_is_read_) {
            size_t bytes = ecrt_sdo_request_data_size(finished);
            if (bytes > kMaxTxnPayloadBytes) {
                bytes = kMaxTxnPayloadBytes;
            }
            const uint8_t* data = ecrt_sdo_request_data(finished);
            if (data == nullptr && bytes > 0u) {
                out_res.status = TxnStatus::kFailed;
                out_res.err_code = CORD_ERR_IO;
                return CORD_OK;
            }
            if (bytes > 0u) {
                std::memcpy(out_res.data, data, bytes);
            }
            out_res.data_bytes = static_cast<uint32_t>(bytes);
        }
        return CORD_OK;
    }

private:
    int32_t configure_slaves(const EcBusConfig& cfg, bool& out_hw_watchdog_capable,
                             std::string* startup_diag) {
        out_hw_watchdog_capable = cfg.slave_count > 0u;
        for (uint32_t i = 0u; i < cfg.slave_count; ++i) {
            const EcSlaveSpec& spec = cfg.slaves[i];
            ec_slave_config_t* sc = ecrt_master_slave_config(master_, spec.alias, spec.position,
                                                             spec.vendor_id, spec.product_code);
            if (sc == nullptr) {
                append_diag(startup_diag, "ecrt_master_slave_config 失败");
                return CORD_ERR_IO;
            }
            if (spec.dc_assign_activate != 0u &&
                ecrt_slave_config_dc(sc, spec.dc_assign_activate, spec.dc_sync0_cycle_ns,
                                     spec.dc_sync0_shift_ns, spec.dc_sync1_cycle_ns,
                                     spec.dc_sync1_shift_ns) != 0) {
                append_diag(startup_diag, "ecrt_slave_config_dc 失败");
                return CORD_ERR_IO;
            }
            if (spec.sm2_watchdog_enable != 0u) {
                if (ecrt_slave_config_watchdog(sc, spec.watchdog_divider, spec.watchdog_intervals) != 0) {
                    out_hw_watchdog_capable = false;
                    append_diag(startup_diag, "ecrt_slave_config_watchdog 失败，降级无硬件看门狗");
                }
            } else {
                out_hw_watchdog_capable = false;
            }

            IghSlave slave{};
            slave.alias = spec.alias;
            slave.position = spec.position;
            slave.vendor_id = spec.vendor_id;
            slave.product_code = spec.product_code;
            slave.sm2_watchdog_enable = spec.sm2_watchdog_enable;
            slave.sc = sc;
            slave.sdo_read = ecrt_slave_config_create_sdo_request(sc, kDefaultSdoIndex, kDefaultSdoSubindex,
                                                                  static_cast<size_t>(kMaxTxnPayloadBytes));
            slave.sdo_write_1 =
                ecrt_slave_config_create_sdo_request(sc, kDefaultSdoIndex, kDefaultSdoSubindex, 1u);
            slave.sdo_write_2 =
                ecrt_slave_config_create_sdo_request(sc, kDefaultSdoIndex, kDefaultSdoSubindex, 2u);
            slave.sdo_write_4 =
                ecrt_slave_config_create_sdo_request(sc, kDefaultSdoIndex, kDefaultSdoSubindex, 4u);
            slave.sdo_write_8 =
                ecrt_slave_config_create_sdo_request(sc, kDefaultSdoIndex, kDefaultSdoSubindex, 8u);
            if (slave.sdo_read == nullptr || slave.sdo_write_1 == nullptr || slave.sdo_write_2 == nullptr ||
                slave.sdo_write_4 == nullptr || slave.sdo_write_8 == nullptr) {
                append_diag(startup_diag, "ecrt_slave_config_create_sdo_request 失败");
                return CORD_ERR_IO;
            }
            slaves_.push_back(slave);
        }
        return CORD_OK;
    }

    int32_t configure_startup_sdos(const EcBusConfig& cfg, std::string* startup_diag) {
        for (uint32_t i = 0u; i < cfg.startup_sdo_count; ++i) {
            const EcStartupSdoSpec& sdo = cfg.startup_sdos[i];
            if (sdo.data_bytes == 0u || sdo.data_bytes > sizeof(sdo.data)) {
                append_diag(startup_diag, "启动期 SDO 长度非法");
                return CORD_ERR_INVAL;
            }
            IghSlave* slave = find_slave_by_ref(sdo.slave_alias, sdo.slave_position);
            if (slave == nullptr || slave->sc == nullptr) {
                append_diag(startup_diag, "启动期 SDO 指向未配置从站");
                return CORD_ERR_NOENT;
            }
            const int32_t rc = (sdo.complete_access != 0u)
                                   ? ecrt_slave_config_complete_sdo(slave->sc, sdo.index, sdo.data,
                                                                    static_cast<size_t>(sdo.data_bytes))
                                   : ecrt_slave_config_sdo(slave->sc, sdo.index, sdo.subindex, sdo.data,
                                                           static_cast<size_t>(sdo.data_bytes));
            if (rc != 0) {
                append_diag(startup_diag, "启动期 SDO 配置失败");
                return CORD_ERR_IO;
            }
        }
        return CORD_OK;
    }

    int32_t configure_slave_pdos(const EcBusConfig& cfg, std::string* startup_diag) {
        if (cfg.pdo_entry_count == 0u) {
            return CORD_OK;
        }
        struct PdoGroup {
            uint8_t sm_index = 0u;
            uint8_t is_tx_pdo = 0u;
            uint16_t pdo_index = 0u;
            std::vector<ec_pdo_entry_info_t> entries;
        };
        struct SmGroup {
            uint8_t sm_index = 0u;
            uint8_t is_tx_pdo = 0u;
            std::vector<ec_pdo_info_t> pdos;
        };

        for (IghSlave& slave : slaves_) {
            std::vector<PdoGroup> pdo_groups;
            for (uint32_t i = 0u; i < cfg.pdo_entry_count; ++i) {
                const EcPdoEntrySpec& spec = cfg.pdo_entries[i];
                if (spec.slave_alias != slave.alias || spec.slave_position != slave.position) {
                    continue;
                }
                /* 绝不覆写 CoE Mailbox SM0/SM1：sm_index==0 按方向回落 SM2/SM3，sm_index==1 明确拒绝。 */
                if (spec.sm_index == 1u) {
                    append_diag(startup_diag, "PDO 配置禁止占用 CoE Mailbox SM1");
                    return CORD_ERR_INVAL;
                }
                const uint8_t eff_sm =
                    (spec.sm_index == 0u) ? (spec.is_tx_pdo != 0u ? 3u : 2u) : spec.sm_index;
                const ec_pdo_entry_info_t info = {spec.entry_index, spec.entry_subindex, spec.bit_len};

                PdoGroup* found = nullptr;
                for (PdoGroup& grp : pdo_groups) {
                    if (grp.sm_index == eff_sm && grp.is_tx_pdo == spec.is_tx_pdo &&
                        grp.pdo_index == spec.pdo_index) {
                        found = &grp;
                        break;
                    }
                }
                if (found == nullptr) {
                    PdoGroup grp{};
                    grp.sm_index = eff_sm;
                    grp.is_tx_pdo = spec.is_tx_pdo;
                    grp.pdo_index = spec.pdo_index;
                    grp.entries.push_back(info);
                    pdo_groups.push_back(std::move(grp));
                } else {
                    found->entries.push_back(info);
                }
            }
            if (pdo_groups.empty()) {
                continue;
            }

            std::vector<SmGroup> sm_groups;
            for (PdoGroup& pg : pdo_groups) {
                const ec_pdo_info_t pdo_info = {pg.pdo_index, static_cast<unsigned int>(pg.entries.size()),
                                                pg.entries.data()};
                SmGroup* sm = nullptr;
                for (SmGroup& sg : sm_groups) {
                    if (sg.sm_index == pg.sm_index && sg.is_tx_pdo == pg.is_tx_pdo) {
                        sm = &sg;
                        break;
                    }
                }
                if (sm == nullptr) {
                    SmGroup sg{};
                    sg.sm_index = pg.sm_index;
                    sg.is_tx_pdo = pg.is_tx_pdo;
                    sg.pdos.push_back(pdo_info);
                    sm_groups.push_back(std::move(sg));
                } else {
                    sm->pdos.push_back(pdo_info);
                }
            }

            std::vector<ec_sync_info_t> syncs;
            syncs.reserve(sm_groups.size() + 1u);
            for (SmGroup& sg : sm_groups) {
                const ec_direction_t dir = (sg.is_tx_pdo != 0u) ? EC_DIR_INPUT : EC_DIR_OUTPUT;
                const ec_watchdog_mode_t wd =
                    (sg.is_tx_pdo == 0u && slave.sm2_watchdog_enable != 0u) ? EC_WD_ENABLE : EC_WD_DISABLE;
                syncs.push_back(
                    {sg.sm_index, dir, static_cast<unsigned int>(sg.pdos.size()), sg.pdos.data(), wd});
            }
            syncs.push_back({0xFFu, EC_DIR_INVALID, 0u, nullptr, EC_WD_DEFAULT});
            if (ecrt_slave_config_pdos(slave.sc, EC_END, syncs.data()) != 0) {
                append_diag(startup_diag, "ecrt_slave_config_pdos 失败");
                return CORD_ERR_IO;
            }
        }
        return CORD_OK;
    }

    int32_t register_pdo_entries(const EcBusConfig& cfg, std::vector<EcPdoMapEntry>& out_pdo_entries,
                                 uint32_t& out_domain_bytes, uint32_t& out_expected_wkc,
                                 std::string* startup_diag) {
        uint32_t domain_end = 0u;
        for (uint32_t i = 0u; i < cfg.pdo_entry_count; ++i) {
            const EcPdoEntrySpec& entry = cfg.pdo_entries[i];
            IghSlave* slave = find_slave_by_ref(entry.slave_alias, entry.slave_position);
            if (slave == nullptr || slave->sc == nullptr) {
                append_diag(startup_diag, "PDO 条目指向未配置从站");
                return CORD_ERR_NOENT;
            }
            unsigned int bit_pos = 0u;
            const int32_t offset = ecrt_slave_config_reg_pdo_entry(slave->sc, entry.entry_index,
                                                                   entry.entry_subindex, domain_, &bit_pos);
            if (offset < 0) {
                append_diag(startup_diag, "ecrt_slave_config_reg_pdo_entry 失败");
                return CORD_ERR_IO;
            }
            EcPdoMapEntry mapped{};
            mapped.slave_position = entry.slave_position;
            mapped.entry_index = entry.entry_index;
            mapped.entry_subindex = entry.entry_subindex;
            mapped.bit_len = entry.bit_len;
            mapped.bit_position = static_cast<uint8_t>(bit_pos & 0x07u);
            mapped.is_tx_pdo = entry.is_tx_pdo;
            mapped.byte_offset = static_cast<uint32_t>(offset);
            out_pdo_entries.push_back(mapped);
            if (entry.is_tx_pdo != 0u) {
                slave->tx_mapped = 1u;
            } else {
                slave->rx_mapped = 1u;
            }
            const uint32_t entry_bytes = (static_cast<uint32_t>(entry.bit_len) + 7u) / 8u;
            const uint32_t end = mapped.byte_offset + entry_bytes;
            if (end > domain_end) {
                domain_end = end;
            }
        }

        /* IEC 61158-12 规范：LRW 同域下每个从站 RxPDO（写）贡献 WKC +2，TxPDO（读）贡献 +1。 */
        uint32_t wkc = 0u;
        for (const IghSlave& slave : slaves_) {
            if (slave.rx_mapped != 0u) {
                wkc += 2u;
            }
            if (slave.tx_mapped != 0u) {
                wkc += 1u;
            }
        }
        out_expected_wkc = wkc;
        expected_wkc_ = wkc;

        const size_t domain_size = ecrt_domain_size(domain_);
        out_domain_bytes = (domain_size > 0u && domain_size <= 0xFFFFFFFFu)
                               ? static_cast<uint32_t>(domain_size)
                               : domain_end;
        return CORD_OK;
    }

    IghSlave* find_slave_by_ref(uint16_t alias, uint16_t position) noexcept {
        for (IghSlave& slave : slaves_) {
            if (slave.alias == alias && slave.position == position) {
                return &slave;
            }
        }
        return nullptr;
    }

    ec_master_t* master_ = nullptr;
    ec_domain_t* domain_ = nullptr;
    uint8_t* domain_data_ = nullptr;
    uint32_t domain_size_ = 0u;
    uint32_t expected_wkc_ = 0u;
    bool dc_enabled_ = true;
    bool active_ = false;
    ec_sdo_request_t* active_sdo_ = nullptr;
    bool active_sdo_is_read_ = false;
    std::vector<IghSlave> slaves_{};
};

namespace {

int32_t plugin_create(const void* cfg_ptr, void** out_bus) {
    if (cfg_ptr == nullptr || out_bus == nullptr) {
        return CORD_ERR_INVAL;
    }
    *out_bus = nullptr;
    const auto* cfg = static_cast<const EcBusConfig*>(cfg_ptr);
    if (cfg->struct_size != sizeof(EcBusConfig)) {
        return CORD_ERR_INVAL;
    }
    std::unique_ptr<IEcMaster> master(new (std::nothrow) IghEcMaster());
    if (!master) {
        return CORD_ERR_NOMEM;
    }
    auto* bus = new (std::nothrow) EcBusBase(*cfg, std::move(master));
    if (bus == nullptr) {
        return CORD_ERR_NOMEM;
    }
    *out_bus = bus;
    return CORD_OK;
}

void plugin_destroy(void* bus) {
    delete static_cast<EcBusBase*>(bus);
}

int32_t plugin_attach(void* bus, const void* bind_cfg) {
    if (bus == nullptr || bind_cfg == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<EcBusBase*>(bus)->attach(*static_cast<const BusDeviceBind*>(bind_cfg));
}

int32_t plugin_configure(void* bus, cord_hal_pdo_map_t* out_pdo_map) {
    if (bus == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<EcBusBase*>(bus)->configure(out_pdo_map);
}

int32_t plugin_start(void* bus) {
    if (bus == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<EcBusBase*>(bus)->start();
}

int32_t plugin_quiesce_tx(void* bus) {
    if (bus == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<EcBusBase*>(bus)->quiesce_tx();
}

void plugin_stop(void* bus) {
    if (bus != nullptr) {
        static_cast<EcBusBase*>(bus)->stop();
    }
}

int32_t plugin_cycle_rx(void* bus, cord_hal_bus_rx_meta_t* out_meta) {
    if (bus == nullptr || out_meta == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<EcBusBase*>(bus)->cycle_rx(*out_meta);
}

int32_t plugin_cycle_tx(void* bus, int64_t* out_pll_delta_ns) {
    if (bus == nullptr || out_pll_delta_ns == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<EcBusBase*>(bus)->cycle_tx(*out_pll_delta_ns);
}

int32_t plugin_submit_req(void* bus, const void* req, uint32_t* out_req_id) {
    if (bus == nullptr || req == nullptr || out_req_id == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<EcBusBase*>(bus)->submit_req(*static_cast<const BusTxnReq*>(req), *out_req_id);
}

int32_t plugin_poll_req(void* bus, uint32_t req_id, void* out_resp) {
    if (bus == nullptr || out_resp == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<EcBusBase*>(bus)->poll_req(req_id, *static_cast<BusTxnResp*>(out_resp));
}

int32_t plugin_get_diag(const void* bus, cord_hal_bus_diag_t* out_diag) {
    if (bus == nullptr || out_diag == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<const EcBusBase*>(bus)->get_diag(*out_diag);
}

int32_t plugin_collect_startup_diag(const void* bus, char* out_buf, uint32_t buf_cap) {
    if (bus == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<const EcBusBase*>(bus)->collect_startup_diag(out_buf, buf_cap);
}

const cord_hal_bus_ops_t kPluginOps = {
    CORD_HAL_ABI_VERSION,
    static_cast<uint32_t>(sizeof(cord_hal_bus_ops_t)),
    &plugin_create,
    &plugin_destroy,
    &plugin_attach,
    &plugin_configure,
    &plugin_start,
    &plugin_quiesce_tx,
    &plugin_stop,
    &plugin_cycle_rx,
    &plugin_cycle_tx,
    &plugin_submit_req,
    &plugin_poll_req,
    &plugin_get_diag,
    &plugin_collect_startup_diag,
};

}  // namespace

}  // namespace cord::bus

extern "C" CORD_PLUGIN_EXPORT const cord_hal_bus_ops_t* cord_hal_bus_plugin_entry(void) {
    return &cord::bus::kPluginOps;
}
