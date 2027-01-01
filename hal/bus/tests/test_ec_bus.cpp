// CordOS L2 EtherCAT 主站族通用基类（EcBusBase）离线单测（零 <ecrt.h> 依赖）。
// 职责：通过自定义 FakeEcMaster 独立验证 EcBusBase 的深拷贝配置、PDO 映射、WKC 退化、
// 非阻塞 SDO 状态机、硬件看门狗核验与 quiesce_tx，不依赖特定主站栈（IgH/SOEM/Acontis）。

#include "cord/bus/ethercat_bus.hpp"
#include "cord/bus/mailbox.hpp"

#include <cord/error.h>
#include <cord/hal/bus.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace {

int g_failures = 0;

#define CHECK(cond)                                                                    \
    do {                                                                               \
        if (!(cond)) {                                                                 \
            std::fprintf(stderr, "CHECK 失败 %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++g_failures;                                                              \
        }                                                                              \
    } while (false)

using cord::bus::BusDeviceBind;
using cord::bus::BusTxnReq;
using cord::bus::BusTxnResp;
using cord::bus::EcBusBase;
using cord::bus::EcBusConfig;
using cord::bus::EcCycleRxResult;
using cord::bus::EcPdoEntrySpec;
using cord::bus::EcPdoMapEntry;
using cord::bus::EcSdoPollResult;
using cord::bus::EcSlaveSpec;
using cord::bus::IEcMaster;
using cord::bus::TxnOp;
using cord::bus::TxnStatus;

class FakeEcMaster final : public IEcMaster {
public:
    uint32_t wkc_actual = 2u;
    uint32_t slaves_responding = 1u;
    uint32_t al_states = 8u;
    int64_t next_pll_delta_ns = 42;
    bool hw_watchdog_capable = true;
    uint32_t activate_calls = 0u;
    uint32_t deactivate_calls = 0u;
    uint32_t close_calls = 0u;
    uint32_t cycle_tx_calls = 0u;
    uint32_t sdo_polls_left = 0u;
    bool sdo_fail = false;
    std::array<uint8_t, 4> sdo_read_data{0x11u, 0x22u, 0x33u, 0x44u};
    std::array<uint8_t, 64> domain_buf{};

    int32_t open(const EcBusConfig& cfg, std::string* startup_diag) noexcept override {
        (void)cfg;
        if (startup_diag != nullptr) {
            startup_diag->append("fake ec open ok");
        }
        return CORD_OK;
    }

    int32_t configure(const EcBusConfig& cfg, std::vector<EcPdoMapEntry>& out_pdo_entries,
                      uint32_t& out_domain_bytes, uint32_t& out_expected_wkc, bool& out_hw_watchdog_capable,
                      std::string* startup_diag) noexcept override {
        (void)startup_diag;
        out_pdo_entries.clear();
        uint32_t offset = 0u;
        for (uint32_t i = 0u; i < cfg.pdo_entry_count; ++i) {
            EcPdoMapEntry entry{};
            entry.slave_position = cfg.pdo_entries[i].slave_position;
            entry.entry_index = cfg.pdo_entries[i].entry_index;
            entry.entry_subindex = cfg.pdo_entries[i].entry_subindex;
            entry.bit_len = cfg.pdo_entries[i].bit_len;
            entry.is_tx_pdo = cfg.pdo_entries[i].is_tx_pdo;
            entry.byte_offset = offset;
            offset += 4u;
            out_pdo_entries.push_back(entry);
        }
        out_domain_bytes = offset;
        out_expected_wkc = 2u;
        out_hw_watchdog_capable = hw_watchdog_capable;
        return CORD_OK;
    }

    int32_t activate(std::string* startup_diag) noexcept override {
        (void)startup_diag;
        ++activate_calls;
        return CORD_OK;
    }

    int32_t deactivate() noexcept override {
        ++deactivate_calls;
        return CORD_OK;
    }

    void close() noexcept override { ++close_calls; }

    int32_t cycle_rx(uint64_t now_mono_ns, EcCycleRxResult& out_res) noexcept override {
        (void)now_mono_ns;
        out_res.wkc_actual = wkc_actual;
        out_res.wkc_expected = 2u;
        out_res.slaves_responding = slaves_responding;
        out_res.al_states = al_states;
        out_res.dc_offset_ns = -15;
        out_res.flags =
            cord::bus::kEcRxFlagLinkUp | ((wkc_actual >= 2u) ? cord::bus::kEcRxFlagWcComplete : 0u);
        return CORD_OK;
    }

    int32_t cycle_tx(uint64_t now_mono_ns, int64_t& out_pll_delta_ns) noexcept override {
        (void)now_mono_ns;
        ++cycle_tx_calls;
        out_pll_delta_ns = next_pll_delta_ns;
        return CORD_OK;
    }

    uint8_t* domain_data() noexcept override { return domain_buf.data(); }

    int32_t start_sdo_request(uint32_t slot_idx, const BusTxnReq& req) noexcept override {
        (void)slot_idx;
        (void)req;
        sdo_polls_left = 1u;
        return CORD_OK;
    }

    int32_t poll_sdo_request(uint32_t slot_idx, EcSdoPollResult& out_res) noexcept override {
        (void)slot_idx;
        if (sdo_polls_left > 0u) {
            --sdo_polls_left;
            out_res.status = TxnStatus::kPending;
            return CORD_OK;
        }
        if (sdo_fail) {
            out_res.status = TxnStatus::kFailed;
            out_res.err_code = CORD_ERR_IO;
            return CORD_OK;
        }
        out_res.status = TxnStatus::kCompleted;
        out_res.err_code = CORD_OK;
        out_res.data_bytes = static_cast<uint32_t>(sdo_read_data.size());
        std::memcpy(out_res.data, sdo_read_data.data(), sdo_read_data.size());
        return CORD_OK;
    }
};

void test_ec_bus_base_core() {
    auto master_ptr = std::make_unique<FakeEcMaster>();
    FakeEcMaster* fake = master_ptr.get();

    EcSlaveSpec slave{};
    slave.position = 0u;
    slave.sm2_watchdog_enable = 1u;
    std::array<EcPdoEntrySpec, 2> pdos{};
    pdos[0].slave_position = 0u;
    pdos[0].entry_index = 0x6040u;
    pdos[0].bit_len = 16u;
    pdos[0].is_tx_pdo = 0u;
    pdos[1].slave_position = 0u;
    pdos[1].entry_index = 0x6041u;
    pdos[1].bit_len = 16u;
    pdos[1].is_tx_pdo = 1u;

    EcBusConfig cfg{};
    cfg.master_index = 1u;
    cfg.cycle_us = 1000u;
    cfg.dc_enabled = 1u;
    cfg.wkc_fault_cycles = 2u;
    cfg.hw_watchdog_verified_by_config = 0u;
    cfg.slave_count = 1u;
    cfg.slaves = &slave;
    cfg.pdo_entry_count = 2u;
    cfg.pdo_entries = pdos.data();

    EcBusBase bus(cfg, std::move(master_ptr));
    cord_hal_pdo_map_t pdo_map{};
    CHECK(bus.configure(&pdo_map) == CORD_OK);
    CHECK(pdo_map.entry_count == 2u);
    CHECK(bus.start() == CORD_OK);
    CHECK(bus.domain_data() == fake->domain_buf.data());

    cord_hal_bus_rx_meta_t meta{};
    int64_t pll_delta = 0;
    CHECK(bus.cycle_rx(meta) == CORD_OK);
    CHECK(meta.wkc_actual == 2u);
    CHECK(meta.dc_offset_ns == -15);
    CHECK(bus.cycle_tx(pll_delta) == CORD_OK);
    CHECK(pll_delta == 42);

    /* 验证配置中的 wkc_fault_cycles == 2u 生效（不是硬编码默认值） */
    fake->wkc_actual = 1u;
    cord_hal_bus_diag_t diag{};
    CHECK(bus.cycle_rx(meta) == CORD_OK);
    CHECK(bus.get_diag(diag) == CORD_OK);
    CHECK(diag.bus_state == CORD_HAL_BUS_STATE_ERROR_ACTIVE);
    CHECK(bus.cycle_rx(meta) == CORD_OK);
    CHECK(bus.get_diag(diag) == CORD_OK);
    CHECK(diag.bus_state == CORD_HAL_BUS_STATE_WARNING);
    CHECK(diag.hw_watchdog_verified == 0u);

    /* 非阻塞 SDO 事务经 cycle_rx 状态机推进 */
    BusTxnReq req{};
    req.op = TxnOp::kRead;
    req.slave_position = 0u;
    req.sdo_index = 0x1000u;
    uint32_t req_id = 0u;
    CHECK(bus.submit_req(req, req_id) == CORD_OK);
    BusTxnResp resp{};
    CHECK(bus.poll_req(req_id, resp) == CORD_ERR_AGAIN);
    for (int i = 0; i < 4; ++i) {
        CHECK(bus.cycle_rx(meta) == CORD_OK);
    }
    CHECK(bus.poll_req(req_id, resp) == CORD_OK);
    CHECK(resp.status == TxnStatus::kCompleted);
    CHECK(resp.data_bytes == 4u);
    CHECK(resp.data[0] == 0x11u);
    CHECK(resp.data[3] == 0x44u);

    /* quiesce_tx 停发周期帧并保持只读诊断 */
    CHECK(bus.quiesce_tx() == CORD_OK);
    CHECK(fake->deactivate_calls == 1u);
    CHECK(fake->close_calls == 0u);
    const uint32_t tx_before = fake->cycle_tx_calls;
    CHECK(bus.cycle_tx(pll_delta) == CORD_OK);
    CHECK(pll_delta == 0);
    CHECK(fake->cycle_tx_calls == tx_before);

    bus.stop();
    CHECK(fake->close_calls == 1u);
}

/* 并发套圈压测（100,000 次交替 0xAA/0x55 发布）：验证奇偶 seqlock + 原子字拷贝零撕裂、零 TSan 竞争。 */
void test_mailbox_concurrent_wraparound() {
    cord::bus::LockFreeFrameMailbox mb;
    std::atomic<bool> done{false};
    std::atomic<uint32_t> torn_reads{0u};
    std::atomic<uint64_t> valid_reads{0u};

    std::thread reader([&]() {
        while (!done.load(std::memory_order_acquire)) {
            cord::bus::MailboxEntry entry{};
            uint32_t seq = 0u;
            if (!mb.try_read_latest(entry, &seq)) {
                continue;
            }
            const uint8_t expected = (entry.mode_hint == 1u) ? 0xAAu : 0x55u;
            if (entry.frame.data[0] != expected || entry.frame.data[63] != expected ||
                entry.frame.len != 64u) {
                torn_reads.fetch_add(1u, std::memory_order_relaxed);
            } else {
                valid_reads.fetch_add(1u, std::memory_order_relaxed);
            }
        }
    });

    for (uint32_t i = 0u; i < 100000u; ++i) {
        cord::bus::MailboxEntry entry{};
        const uint8_t pat = (i & 1u) != 0u ? 0xAAu : 0x55u;
        entry.mode_hint = (i & 1u) != 0u ? 1u : 2u;
        entry.frame.id = i;
        entry.frame.len = 64u;
        std::memset(entry.frame.data, pat, sizeof(entry.frame.data));
        (void)mb.publish(entry);
    }
    done.store(true, std::memory_order_release);
    reader.join();

    CHECK(torn_reads.load(std::memory_order_relaxed) == 0u);
    CHECK(valid_reads.load(std::memory_order_relaxed) > 0u);
}

/* 并发超时槽回收压测：RT 侧 try_take_next 超时分支与冷路径 poll 并发竞态不得永久泄漏任何槽位。 */
void test_txn_pool_concurrent_timeout_no_leak() {
    cord::bus::TxnPool pool;
    std::atomic<bool> stop{false};

    std::thread rt_worker([&]() {
        while (!stop.load(std::memory_order_acquire)) {
            uint32_t req_id = 0u;
            cord::bus::BusTxnReq req{};
            if (pool.try_take_next(cord_now_mono_ns(), req_id, req)) {
                cord::bus::BusTxnResp resp{};
                resp.status = cord::bus::TxnStatus::kCompleted;
                resp.err_code = CORD_OK;
                pool.complete(req_id, resp);
            }
        }
    });

    uint32_t max_req_id = 0u;
    for (uint32_t iter = 0u; iter < 500u; ++iter) {
        cord::bus::BusTxnReq req{};
        req.op = cord::bus::TxnOp::kRead;
        req.timeout_ms = 1u;
        uint32_t req_id = 0u;
        const uint64_t now = cord_now_mono_ns();
        /* 故意传入已临近/刚过期的时间基线触发 try_take_next 超时与 poll 超时的交错竞态 */
        const uint64_t submit_ts = (iter % 2u == 0u) ? (now - 1000000ull) : now;
        if (pool.submit(req, submit_ts, req_id) == CORD_OK) {
            if (req_id > max_req_id) {
                max_req_id = req_id;
            }
            for (int tries = 0; tries < 200; ++tries) {
                cord::bus::BusTxnResp resp{};
                const int32_t prc = pool.poll(req_id, cord_now_mono_ns() + 2000000ull, resp);
                if (prc == CORD_OK || prc == CORD_ERR_NOENT) {
                    break;
                }
                std::this_thread::yield();
            }
        }
    }

    stop.store(true, std::memory_order_release);
    rt_worker.join();
    /* 清扫任何残留 in-flight 项后，全部 16 槽必须可重新完整申请（0 槽位永久泄漏） */
    pool.cancel_all(CORD_ERR_IO);
    for (uint32_t id = 1u; id <= max_req_id; ++id) {
        cord::bus::BusTxnResp dummy{};
        (void)pool.poll(id, cord_now_mono_ns(), dummy);
    }

    uint32_t ids[cord::bus::kDefaultTxnPoolSlots]{};
    const uint64_t base_ns = cord_now_mono_ns();
    for (std::size_t i = 0u; i < cord::bus::kDefaultTxnPoolSlots; ++i) {
        cord::bus::BusTxnReq req{};
        req.op = cord::bus::TxnOp::kRead;
        req.timeout_ms = 500u;
        CHECK(pool.submit(req, base_ns, ids[i]) == CORD_OK);
    }
    pool.cancel_all(CORD_ERR_IO);
}

}  // namespace

int main() {
    test_ec_bus_base_core();
    test_mailbox_concurrent_wraparound();
    test_txn_pool_concurrent_timeout_no_leak();
    if (g_failures != 0) {
        std::fprintf(stderr, "test_ec_bus: %d 项失败\n", g_failures);
        return 1;
    }
    std::printf("test_ec_bus: 全部检查通过\n");
    return 0;
}
