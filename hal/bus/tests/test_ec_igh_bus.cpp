extern "C" {
#include "mock_ecrt.h"
}

#include <cord/bus/bus_types.hpp>
#include <cord/bus/mailbox.hpp>
#include <cord/error.h>
#include <cord/hal/bus.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <dlfcn.h>
#include <thread>

namespace {

int g_failures = 0;

#define CHECK(cond)                                                                    \
    do {                                                                               \
        if (!(cond)) {                                                                 \
            std::fprintf(stderr, "CHECK 失败 %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++g_failures;                                                              \
        }                                                                              \
    } while (false)

using PluginEntryFn = const cord_hal_bus_ops_t* (*)(void);

struct TestConfig {
    std::array<cord::bus::EcSlaveSpec, 2> slaves{};
    std::array<cord::bus::EcPdoEntrySpec, 2> pdo{};
    std::array<cord::bus::EcStartupSdoSpec, 1> sdos{};
    cord::bus::EcBusConfig cfg{};

    TestConfig() {
        cfg.master_index = 0u;
        cfg.cycle_us = 1000u;
        cfg.dc_enabled = 1u;
        cfg.wkc_fault_cycles = 3u;
        cfg.hw_watchdog_verified_by_config = 0u;
        cfg.slave_count = 1u;
        cfg.slaves = slaves.data();
        cfg.pdo_entry_count = 2u;
        cfg.pdo_entries = pdo.data();
        cfg.startup_sdo_count = 1u;
        cfg.startup_sdos = sdos.data();

        slaves[0].position = 0u;
        slaves[0].vendor_id = 0x1234u;
        slaves[0].product_code = 0x5678u;
        slaves[0].dc_assign_activate = 0u;
        slaves[0].sm2_watchdog_enable = static_cast<uint8_t>(1u);

        pdo[0].slave_position = 0u;
        pdo[0].pdo_index = static_cast<uint16_t>(0x1600u);
        pdo[0].entry_index = static_cast<uint16_t>(0x6040u);
        pdo[0].entry_subindex = static_cast<uint8_t>(0u);
        pdo[0].bit_len = static_cast<uint8_t>(16u);
        pdo[0].sm_index = static_cast<uint8_t>(2u);
        pdo[0].is_tx_pdo = static_cast<uint8_t>(0u);

        pdo[1].slave_position = 0u;
        pdo[1].pdo_index = static_cast<uint16_t>(0x1A00u);
        pdo[1].entry_index = static_cast<uint16_t>(0x6041u);
        pdo[1].entry_subindex = static_cast<uint8_t>(0u);
        pdo[1].bit_len = static_cast<uint8_t>(16u);
        pdo[1].sm_index = static_cast<uint8_t>(3u);
        pdo[1].is_tx_pdo = static_cast<uint8_t>(1u);

        sdos[0].slave_position = 0u;
        sdos[0].index = static_cast<uint16_t>(0x1000u);
        sdos[0].subindex = static_cast<uint8_t>(0u);
        sdos[0].complete_access = static_cast<uint8_t>(0u);
        sdos[0].data_bytes = static_cast<uint8_t>(2u);
        sdos[0].data[0] = static_cast<uint8_t>(0x01u);
        sdos[0].data[1] = static_cast<uint8_t>(0x02u);
    }
};

int32_t prepare_bus(const cord_hal_bus_ops_t* ops, const cord::bus::EcBusConfig& cfg, bool do_start,
                    void** out_bus) {
    mock_ecrt_reset();
    *out_bus = nullptr;
    int32_t rc = ops->create(&cfg, out_bus);
    CHECK(rc == CORD_OK);
    if (rc != CORD_OK || *out_bus == nullptr) {
        return rc != CORD_OK ? rc : CORD_ERR_INVAL;
    }
    cord::bus::BusDeviceBind bind{};
    rc = ops->attach(*out_bus, &bind);
    CHECK(rc == CORD_OK);
    if (rc != CORD_OK) {
        ops->destroy(*out_bus);
        *out_bus = nullptr;
        return rc;
    }
    cord_hal_pdo_map_t map{};
    rc = ops->configure(*out_bus, &map);
    CHECK(rc == CORD_OK);
    if (rc != CORD_OK) {
        ops->destroy(*out_bus);
        *out_bus = nullptr;
        return rc;
    }
    if (do_start) {
        rc = ops->start(*out_bus);
        CHECK(rc == CORD_OK);
        if (rc != CORD_OK) {
            ops->destroy(*out_bus);
            *out_bus = nullptr;
        }
    }
    return rc;
}

void test_plugin_abi(const cord_hal_bus_ops_t* ops) {
    CHECK(ops->abi_version == CORD_HAL_ABI_VERSION);
    CHECK(ops->struct_size == static_cast<uint32_t>(sizeof(cord_hal_bus_ops_t)));
    CHECK(ops->create != nullptr);
    CHECK(ops->destroy != nullptr);
    CHECK(ops->attach != nullptr);
    CHECK(ops->configure != nullptr);
    CHECK(ops->start != nullptr);
    CHECK(ops->quiesce_tx != nullptr);
    CHECK(ops->stop != nullptr);
    CHECK(ops->cycle_rx != nullptr);
    CHECK(ops->cycle_tx != nullptr);
    CHECK(ops->submit_req != nullptr);
    CHECK(ops->poll_req != nullptr);
    CHECK(ops->get_diag != nullptr);
    CHECK(ops->collect_startup_diag != nullptr);
}

void test_configure_and_pdo_map(const cord_hal_bus_ops_t* ops) {
    TestConfig tc;
    mock_ecrt_reset();
    void* bus = nullptr;
    CHECK(ops->create(&tc.cfg, &bus) == CORD_OK);
    CHECK(bus != nullptr);
    if (bus == nullptr) {
        return;
    }

    cord::bus::BusDeviceBind bad_bind{};
    bad_bind.struct_size = 1u;
    CHECK(ops->attach(bus, &bad_bind) == CORD_ERR_INVAL);
    cord::bus::BusDeviceBind bind{};
    CHECK(ops->attach(bus, &bind) == CORD_OK);

    cord_hal_pdo_map_t map{};
    CHECK(ops->configure(bus, &map) == CORD_OK);
    CHECK(map.struct_size == static_cast<uint32_t>(sizeof(cord_hal_pdo_map_t)));
    CHECK(map.entry_count == 2u);
    CHECK(map.domain_offset == 0u);
    CHECK(map.entries != nullptr);
    if (map.entries != nullptr && map.entry_count == 2u) {
        const auto* entries = static_cast<const cord::bus::EcPdoMapEntry*>(map.entries);
        CHECK(entries[0].byte_offset == 0u);
        CHECK(entries[1].byte_offset == 4u);
        CHECK(entries[0].entry_index == 0x6040);
        CHECK(entries[1].entry_index == 0x6041);
        CHECK(entries[0].slave_position == 0);
        CHECK(entries[0].is_tx_pdo == 0);
        CHECK(entries[1].is_tx_pdo == 1);
    }

    mock_ecrt_stats_t stats{};
    mock_ecrt_get_stats(&stats);
    CHECK(stats.request_master_calls == 1u);
    CHECK(stats.create_domain_calls == 1u);
    CHECK(stats.slave_config_calls == 1u);
    CHECK(stats.pdos_config_calls == 1u);
    CHECK(stats.watchdog_config_calls == 1u);
    CHECK(stats.sdo_request_create_calls == 5u);
    CHECK(stats.activate_calls == 0u);

    cord_hal_bus_diag_t diag{};
    CHECK(ops->get_diag(bus, &diag) == CORD_OK);
    CHECK(diag.struct_size == static_cast<uint32_t>(sizeof(cord_hal_bus_diag_t)));
    CHECK((diag.cap_flags & CORD_HAL_BUS_CAP_HW_WATCHDOG) != 0u);
    CHECK((diag.cap_flags & CORD_HAL_BUS_CAP_DC_PLL) != 0u);
    CHECK((diag.cap_flags & CORD_HAL_BUS_CAP_ASYNC_TXN) != 0u);
    CHECK(diag.hw_watchdog_verified == 0u);

    CHECK(ops->start(bus) == CORD_OK);
    CHECK(ops->attach(bus, &bind) == CORD_ERR_BUSY);
    mock_ecrt_get_stats(&stats);
    CHECK(stats.activate_calls == 1u);
    ops->destroy(bus);
    mock_ecrt_get_stats(&stats);
    CHECK(stats.deactivate_calls == 1u);
    CHECK(stats.release_calls == 1u);
}

void test_cycle_paths(const cord_hal_bus_ops_t* ops) {
    TestConfig tc;
    void* bus = nullptr;
    CHECK(prepare_bus(ops, tc.cfg, true, &bus) == CORD_OK);
    if (bus == nullptr) {
        return;
    }

    mock_ecrt_set_wkc(3u);
    mock_ecrt_set_master_state(1u, 8u, 1u);

    cord_hal_bus_rx_meta_t meta{};
    CHECK(ops->cycle_rx(bus, &meta) == CORD_OK);
    CHECK(meta.wkc_actual == 3u);
    CHECK(meta.wkc_expected == 3u);
    CHECK(meta.slaves_responding == 1u);
    CHECK(meta.al_states == 8u);
    CHECK(meta.bus_heartbeat == 1u);
    CHECK(meta.stamp_mono_ns != 0u);

    int64_t pll_delta = 123;
    CHECK(ops->cycle_tx(bus, &pll_delta) == CORD_OK);
    CHECK(pll_delta == 0);
    CHECK(ops->cycle_rx(bus, &meta) == CORD_OK);
    CHECK(meta.bus_heartbeat == 2u);
    CHECK(ops->cycle_tx(bus, &pll_delta) == CORD_OK);

    cord_hal_bus_diag_t diag{};
    CHECK(ops->get_diag(bus, &diag) == CORD_OK);
    CHECK(diag.bus_state == CORD_HAL_BUS_STATE_ERROR_ACTIVE);
    CHECK(diag.bus_heartbeat == 2u);
    CHECK(diag.tx_frames == 2u);
    CHECK(diag.rx_frames == 2u);
    CHECK(diag.tx_errors == 0u);
    CHECK(diag.rx_errors == 0u);

    mock_ecrt_stats_t stats{};
    mock_ecrt_get_stats(&stats);
    CHECK(stats.receive_calls == 2u);
    CHECK(stats.domain_process_calls == 2u);
    CHECK(stats.domain_queue_calls == 2u);
    CHECK(stats.send_calls == 2u);
    CHECK(stats.dc_app_time_calls == 2u);
    CHECK(stats.dc_sync_ref_calls == 2u);
    CHECK(stats.dc_sync_slave_calls == 2u);

    ops->stop(bus);
    CHECK(ops->get_diag(bus, &diag) == CORD_OK);
    CHECK(diag.bus_state == CORD_HAL_BUS_STATE_STOPPED);
    mock_ecrt_get_stats(&stats);
    CHECK(stats.deactivate_calls == 1u);
    CHECK(stats.release_calls == 1u);

    ops->stop(bus);
    mock_ecrt_get_stats(&stats);
    CHECK(stats.release_calls == 1u);
    ops->destroy(bus);
    mock_ecrt_get_stats(&stats);
    CHECK(stats.release_calls == 1u);
}

void test_wkc_degradation(const cord_hal_bus_ops_t* ops) {
    TestConfig tc;
    tc.cfg.wkc_fault_cycles = 3u;
    void* bus = nullptr;
    CHECK(prepare_bus(ops, tc.cfg, true, &bus) == CORD_OK);
    if (bus == nullptr) {
        return;
    }

    cord_hal_bus_rx_meta_t meta{};
    cord_hal_bus_diag_t diag{};

    /* IEC 61158-12 校验：单从站 Rx+Tx 正常 WKC = 3，跌至 2 即应按缺损计数退化。 */
    mock_ecrt_set_wkc(2u);
    for (int i = 0; i < 2; ++i) {
        CHECK(ops->cycle_rx(bus, &meta) == CORD_OK);
        CHECK(ops->get_diag(bus, &diag) == CORD_OK);
        CHECK(diag.bus_state == CORD_HAL_BUS_STATE_ERROR_ACTIVE);
    }
    CHECK(ops->cycle_rx(bus, &meta) == CORD_OK);
    CHECK(ops->get_diag(bus, &diag) == CORD_OK);
    CHECK(diag.bus_state == CORD_HAL_BUS_STATE_WARNING);
    CHECK(diag.rx_errors == 3u);

    mock_ecrt_set_wkc(0u);
    CHECK(ops->cycle_rx(bus, &meta) == CORD_OK);
    CHECK(ops->get_diag(bus, &diag) == CORD_OK);
    CHECK(diag.bus_state == CORD_HAL_BUS_STATE_BUS_OFF);

    mock_ecrt_set_wkc(3u);
    CHECK(ops->cycle_rx(bus, &meta) == CORD_OK);
    CHECK(ops->get_diag(bus, &diag) == CORD_OK);
    CHECK(diag.bus_state == CORD_HAL_BUS_STATE_ERROR_ACTIVE);

    ops->destroy(bus);
}

int32_t drive_txn(const cord_hal_bus_ops_t* ops, void* bus, uint32_t req_id,
                  cord::bus::BusTxnResp& out_resp) {
    int32_t rc = CORD_ERR_AGAIN;
    for (int i = 0; i < 32 && rc == CORD_ERR_AGAIN; ++i) {
        cord_hal_bus_rx_meta_t meta{};
        CHECK(ops->cycle_rx(bus, &meta) == CORD_OK);
        rc = ops->poll_req(bus, req_id, &out_resp);
    }
    return rc;
}

void test_sdo_transactions(const cord_hal_bus_ops_t* ops) {
    TestConfig tc;
    void* bus = nullptr;
    CHECK(prepare_bus(ops, tc.cfg, true, &bus) == CORD_OK);
    if (bus == nullptr) {
        return;
    }

    const std::array<uint8_t, 4> payload = {0xdeu, 0xadu, 0xbeu, 0xefu};
    mock_ecrt_set_sdo_payload(payload.data(), static_cast<uint32_t>(payload.size()));
    mock_ecrt_set_sdo_fail(0u);
    mock_ecrt_set_sdo_delay_polls(2u);

    cord::bus::BusTxnReq req{};
    req.op = cord::bus::TxnOp::kRead;
    req.slave_position = 0u;
    req.sdo_index = static_cast<uint16_t>(0x1018u);
    req.sdo_subindex = static_cast<uint8_t>(1u);
    req.timeout_ms = 500u;
    req.data_bytes = 0u;

    uint32_t req_id = 0u;
    CHECK(ops->submit_req(bus, &req, &req_id) == CORD_OK);
    CHECK(req_id != 0u);
    cord::bus::BusTxnResp resp{};
    CHECK(ops->poll_req(bus, req_id, &resp) == CORD_ERR_AGAIN);

    int32_t rc = drive_txn(ops, bus, req_id, resp);
    CHECK(rc == CORD_OK);
    CHECK(resp.status == cord::bus::TxnStatus::kCompleted);
    CHECK(resp.err_code == CORD_OK);
    CHECK(resp.data_bytes == 4u);
    CHECK(resp.data[0] == 0xdeu);
    CHECK(resp.data[1] == 0xadu);
    CHECK(resp.data[2] == 0xbeu);
    CHECK(resp.data[3] == 0xefu);

    cord::bus::BusTxnReq write_req{};
    write_req.op = cord::bus::TxnOp::kWrite;
    write_req.slave_position = 0u;
    write_req.sdo_index = static_cast<uint16_t>(0x1018u);
    write_req.sdo_subindex = static_cast<uint8_t>(1u);
    write_req.timeout_ms = 0u; /* 0 必须规范化为默认 500ms，严禁传 0 给 IgH */
    write_req.data_bytes = 2u;
    write_req.data[0] = static_cast<uint8_t>(0x55u);
    write_req.data[1] = static_cast<uint8_t>(0xaau);
    uint32_t write_id = 0u;
    CHECK(ops->submit_req(bus, &write_req, &write_id) == CORD_OK);
    resp = cord::bus::BusTxnResp{};
    rc = drive_txn(ops, bus, write_id, resp);
    CHECK(rc == CORD_OK);
    CHECK(resp.status == cord::bus::TxnStatus::kCompleted);
    CHECK(resp.err_code == CORD_OK);

    mock_ecrt_stats_t stats{};
    mock_ecrt_get_stats(&stats);
    CHECK(stats.sdo_read_calls == 1u);
    CHECK(stats.sdo_write_calls == 1u);
    CHECK(stats.last_sdo_write_size == 2u);
    CHECK(stats.last_sdo_timeout_ms == 500u);
    CHECK(stats.sdo_timeout_calls >= 2u);
    CHECK(stats.sdo_index_calls >= 2u);

    /* 非定长（如 3B）SDO 写必须明确拒收，绝不按 64B 错发 */
    cord::bus::BusTxnReq bad_write = write_req;
    bad_write.data_bytes = 3u;
    uint32_t bad_write_id = 0u;
    CHECK(ops->submit_req(bus, &bad_write, &bad_write_id) == CORD_OK);
    resp = cord::bus::BusTxnResp{};
    rc = drive_txn(ops, bus, bad_write_id, resp);
    CHECK(rc == CORD_OK);
    CHECK(resp.status == cord::bus::TxnStatus::kFailed);
    CHECK(resp.err_code == CORD_ERR_UNSUPPORTED);

    mock_ecrt_set_sdo_fail(1u);
    uint32_t fail_id = 0u;
    CHECK(ops->submit_req(bus, &req, &fail_id) == CORD_OK);
    resp = cord::bus::BusTxnResp{};
    rc = drive_txn(ops, bus, fail_id, resp);
    CHECK(rc == CORD_OK);
    CHECK(resp.status == cord::bus::TxnStatus::kFailed);
    CHECK(resp.err_code != CORD_OK);
    mock_ecrt_set_sdo_fail(0u);

    mock_ecrt_set_sdo_delay_polls(6u);
    cord::bus::BusTxnReq timeout_req = req;
    timeout_req.timeout_ms = 1u;
    uint32_t timeout_id = 0u;
    CHECK(ops->submit_req(bus, &timeout_req, &timeout_id) == CORD_OK);
    cord_hal_bus_rx_meta_t meta{};
    CHECK(ops->cycle_rx(bus, &meta) == CORD_OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    /* 软件超时拍触发：释放冷路径调用方并让 EcBusBase 进入遗留 SDO 排空态 */
    CHECK(ops->cycle_rx(bus, &meta) == CORD_OK);
    cord::bus::BusTxnResp timeout_resp{};
    CHECK(ops->poll_req(bus, timeout_id, &timeout_resp) == CORD_OK);
    CHECK(timeout_resp.status == cord::bus::TxnStatus::kTimedOut);
    CHECK(timeout_resp.err_code == CORD_ERR_TIMEOUT);

    /* 在遗留 SDO 仍在内核排空期间直接提交下一条正常 SDO，验证排空后自动发出并成功返回（绝不永久 BUSY） */
    mock_ecrt_set_sdo_delay_polls(1u);
    uint32_t recover_id = 0u;
    CHECK(ops->submit_req(bus, &req, &recover_id) == CORD_OK);
    resp = cord::bus::BusTxnResp{};
    rc = drive_txn(ops, bus, recover_id, resp);
    CHECK(rc == CORD_OK);
    CHECK(resp.status == cord::bus::TxnStatus::kCompleted);
    CHECK(resp.err_code == CORD_OK);
    CHECK(resp.data_bytes == 4u);
    CHECK(resp.data[0] == 0xdeu && resp.data[3] == 0xefu);

    ops->destroy(bus);
}

void test_watchdog_and_quiesce(const cord_hal_bus_ops_t* ops) {
    TestConfig tc;
    void* bus = nullptr;
    CHECK(prepare_bus(ops, tc.cfg, true, &bus) == CORD_OK);
    if (bus == nullptr) {
        return;
    }

    cord_hal_bus_diag_t diag{};
    CHECK(ops->get_diag(bus, &diag) == CORD_OK);
    CHECK(diag.hw_watchdog_verified == 0u);
    CHECK((diag.cap_flags & CORD_HAL_BUS_CAP_HW_WATCHDOG) != 0u);

    int64_t pll_delta = 0;
    CHECK(ops->cycle_tx(bus, &pll_delta) == CORD_OK);
    mock_ecrt_stats_t stats{};
    mock_ecrt_get_stats(&stats);
    CHECK(stats.send_calls == 1u);

    CHECK(ops->quiesce_tx(bus) == CORD_OK);
    mock_ecrt_get_stats(&stats);
    CHECK(stats.deactivate_calls == 1u);
    CHECK(stats.release_calls == 0u);

    CHECK(ops->cycle_tx(bus, &pll_delta) == CORD_OK);
    CHECK(pll_delta == 0);
    mock_ecrt_get_stats(&stats);
    CHECK(stats.send_calls == 1u);
    CHECK(ops->get_diag(bus, &diag) == CORD_OK);
    CHECK(diag.tx_frames == 1u);

    char diag_buf[256] = {};
    CHECK(ops->collect_startup_diag(bus, diag_buf, static_cast<uint32_t>(sizeof(diag_buf))) == CORD_OK);
    CHECK(std::strlen(diag_buf) > 0u);
    CHECK(ops->collect_startup_diag(bus, nullptr, 0u) == CORD_ERR_INVAL);

    ops->stop(bus);
    mock_ecrt_get_stats(&stats);
    CHECK(stats.release_calls == 1u);
    CHECK(ops->get_diag(bus, &diag) == CORD_OK);
    CHECK(diag.bus_state == CORD_HAL_BUS_STATE_STOPPED);
    ops->destroy(bus);
    mock_ecrt_get_stats(&stats);
    CHECK(stats.release_calls == 1u);

    TestConfig no_watchdog;
    no_watchdog.slaves[0].sm2_watchdog_enable = static_cast<uint8_t>(0u);
    no_watchdog.cfg.hw_watchdog_verified_by_config = 1u;
    void* bus2 = nullptr;
    CHECK(prepare_bus(ops, no_watchdog.cfg, false, &bus2) == CORD_OK);
    if (bus2 != nullptr) {
        CHECK(ops->get_diag(bus2, &diag) == CORD_OK);
        CHECK((diag.cap_flags & CORD_HAL_BUS_CAP_HW_WATCHDOG) == 0u);
        CHECK(diag.hw_watchdog_verified == 0u);
        ops->destroy(bus2);
    }

    TestConfig verified;
    verified.cfg.hw_watchdog_verified_by_config = 1u;
    void* bus3 = nullptr;
    CHECK(prepare_bus(ops, verified.cfg, false, &bus3) == CORD_OK);
    if (bus3 != nullptr) {
        CHECK(ops->get_diag(bus3, &diag) == CORD_OK);
        CHECK((diag.cap_flags & CORD_HAL_BUS_CAP_HW_WATCHDOG) != 0u);
        CHECK(diag.hw_watchdog_verified == 1u);
        ops->destroy(bus3);
    }
}

/* 经纯 C ABI 插件验证 PDO 过程数据双向通路（tx_mailbox -> domain -> rx_mailbox 及 ec_domain_data_out）。 */
void test_pdo_mailbox_roundtrip(const cord_hal_bus_ops_t* ops) {
    TestConfig tc;
    mock_ecrt_reset();
    void* bus = nullptr;
    CHECK(ops->create(&tc.cfg, &bus) == CORD_OK && bus != nullptr);
    if (bus == nullptr) {
        return;
    }

    cord::bus::DevRxMailbox rx_mb;
    cord::bus::DevTxMailbox tx_mb;
    uint8_t* dom_ptr = nullptr;
    uint32_t rx_seq = 0u;
    uint32_t actual_mode = 0u;
    uint32_t disable_seq = 0u;

    cord::bus::BusDeviceBind bind{};
    bind.device_index = 0u;
    bind.ec_rx_pdo_offset_bytes = 0u;
    bind.ec_rx_pdo_bytes = 2u;
    bind.ec_tx_pdo_offset_bytes = 4u;
    bind.ec_tx_pdo_bytes = 2u;
    bind.ec_domain_data_out = &dom_ptr;
    bind.rx_mailbox = &rx_mb;
    bind.tx_mailbox = &tx_mb;
    bind.rx_seq_out = &rx_seq;
    bind.actual_sent_mode_out = &actual_mode;
    bind.tx_disable_seq_out = &disable_seq;

    CHECK(ops->attach(bus, &bind) == CORD_OK);
    cord_hal_pdo_map_t map{};
    CHECK(ops->configure(bus, &map) == CORD_OK);
    CHECK(ops->start(bus) == CORD_OK);
    CHECK(dom_ptr != nullptr);

    cord_hal_frame_t tx_frame{};
    tx_frame.len = 2u;
    tx_frame.data[0] = 0x34u;
    tx_frame.data[1] = 0x12u;
    (void)tx_mb.publish(tx_frame, 8u, true);
    int64_t pll_delta = 0;
    CHECK(ops->cycle_tx(bus, &pll_delta) == CORD_OK);
    CHECK(dom_ptr != nullptr && dom_ptr[0] == 0x34u && dom_ptr[1] == 0x12u);
    CHECK(actual_mode == 8u);
    CHECK(disable_seq == 1u);

    if (dom_ptr != nullptr) {
        dom_ptr[4] = 0x78u;
        dom_ptr[5] = 0x56u;
    }
    cord_hal_bus_rx_meta_t meta{};
    CHECK(ops->cycle_rx(bus, &meta) == CORD_OK);
    cord_hal_frame_t got{};
    uint32_t got_seq = 0u;
    CHECK(rx_mb.try_read_latest(got, &got_seq));
    CHECK(got.len == 2u && got.data[0] == 0x78u && got.data[1] == 0x56u);
    CHECK(rx_seq == 1u);

    ops->quiesce_tx(bus);
    CHECK(dom_ptr == nullptr);
    ops->destroy(bus);
}

}  // namespace

int main() {
    void* handle = dlopen(CORD_IGH_TEST_PLUGIN_PATH, RTLD_NOW | RTLD_LOCAL);
    if (handle == nullptr) {
        std::fprintf(stderr, "dlopen 失败: %s\n", dlerror());
        return 2;
    }
    void* symbol = dlsym(handle, "cord_hal_bus_plugin_entry");
    if (symbol == nullptr) {
        std::fprintf(stderr, "dlsym 失败: %s\n", dlerror());
        dlclose(handle);
        return 2;
    }
    const auto entry = reinterpret_cast<PluginEntryFn>(symbol);
    const cord_hal_bus_ops_t* ops = entry();
    if (ops == nullptr) {
        std::fprintf(stderr, "插件入口返回空表\n");
        dlclose(handle);
        return 2;
    }

    test_plugin_abi(ops);
    test_configure_and_pdo_map(ops);
    test_cycle_paths(ops);
    test_wkc_degradation(ops);
    test_sdo_transactions(ops);
    test_watchdog_and_quiesce(ops);
    test_pdo_mailbox_roundtrip(ops);

    dlclose(handle);
    if (g_failures != 0) {
        std::fprintf(stderr, "共 %d 项检查失败\n", g_failures);
        return 1;
    }
    std::printf("test_ec_igh_bus: 全部检查通过\n");
    return 0;
}
