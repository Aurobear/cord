/**
 * @file test_drivers_periph.cpp
 * @brief L1 本体外设（电源板 / BMS / 通用 IO Bank）Modbus-RTU 驱动与 device_core 撮合单测。
 */

#include "common/byte_order.h"
#include "common/modbus_rtu.h"
#include "cord/hal/device.h"
#include "periph/power_bms_io.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

int g_failures = 0;

#define TEST_CHECK(cond)                                                           \
    do {                                                                           \
        if (!(cond)) {                                                             \
            std::fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            g_failures += 1;                                                       \
        }                                                                          \
    } while (0)

void test_device_core_three_compatibles() {
    cord_hal_device_core_t core{};
    cord_hal_device_core_init(&core);
    TEST_CHECK(cord_hal_register_driver(&core, cord_drv_periph_desc()) == CORD_OK);

    const char* compats[3] = {
        CORD_PERIPH_COMPAT_POWER,
        CORD_PERIPH_COMPAT_BMS,
        CORD_PERIPH_COMPAT_IO_BANK,
    };
    const uint32_t expected_kinds[3] = {
        CORD_PERIPH_KIND_POWER,
        CORD_PERIPH_KIND_BMS,
        CORD_PERIPH_KIND_IO_BANK,
    };

    for (uint32_t i = 0u; i < 3u; ++i) {
        cord_hal_dev_spec_t spec{};
        spec.bus_kind = CORD_HAL_BUS_KIND_SERIAL;
        spec.device_class = CORD_HAL_DEV_CLASS_PERIPH;
        spec.name = "periph_dev";
        spec.compatible = compats[i];

        cord_hal_match_result_t res{};
        TEST_CHECK(cord_hal_device_match(&core, &spec, &res) == CORD_OK);
        TEST_CHECK(res.driver == cord_drv_periph_desc());
        TEST_CHECK(res.driver_data != nullptr);
        const uint32_t kind = *static_cast<const uint32_t*>(res.driver_data);
        TEST_CHECK(kind == expected_kinds[i]);
    }
}

void test_power_board_and_safety_din() {
    cord_periph_cfg_t cfg{};
    cord_periph_cfg_defaults(&cfg, CORD_PERIPH_KIND_POWER);
    cfg.device_id = 1u;
    cfg.slave_addr = 1u;
    cfg.has_safety_din = 1u;

    void* rx = nullptr;
    void* tx = nullptr;
    const void* ro = nullptr;
    const auto* base = cord_drv_periph_base_ops();
    const auto* ops = cord_drv_periph_ops();
    TEST_CHECK(base->create_pair(&cfg, &rx, &tx, &ro) == CORD_OK);

    cord_hal_drv_caps_t caps{};
    TEST_CHECK(base->get_caps(ro, &caps) == CORD_OK);
    TEST_CHECK((caps.cap_flags & CORD_HAL_DRV_CAP_SAFETY_DIN) != 0u);

    /* 轮询帧与写电源轨帧 */
    cord_hal_frame_t tx_f{};
    uint32_t tx_cnt = 0u;
    TEST_CHECK(ops->tx_encode(tx, nullptr, 0u, &tx_f, 1u, &tx_cnt) == CORD_OK);
    TEST_CHECK(tx_cnt == 1u && tx_f.len == 8u && tx_f.data[0] == 1u &&
               tx_f.data[1] == CORD_MODBUS_FC_READ_HOLDING);

    cord_periph_tx_cmd_t rail_cmd{};
    rail_cmd.struct_size = static_cast<uint32_t>(sizeof(rail_cmd));
    rail_cmd.op = CORD_PERIPH_TX_OP_SET_RAIL_MASK;
    rail_cmd.rail_enable_mask = 0x05u;
    TEST_CHECK(ops->tx_encode(tx, &rail_cmd, sizeof(rail_cmd), &tx_f, 1u, &tx_cnt) == CORD_OK);
    TEST_CHECK(tx_cnt == 1u && tx_f.data[1] == CORD_MODBUS_FC_WRITE_SINGLE);

    /* 构造含急停置位的电源板回包 */
    cord_power_state_t src{};
    src.bus_v = 48.25f;
    src.bus_i = 12.40f;
    src.status_flags = CORD_SENSOR_F_ONLINE | CORD_SENSOR_F_VALID;
    src.rail_enable_mask = 0x05u;
    src.rail_known_mask = 0x0Fu;
    src.fan_rpm_0 = 3200u;
    src.rail_v[0] = 24.05f;
    src.temp_c[0] = 38.5f;

    cord_hal_frame_t rx_f{};
    rx_f.stamp_mono_ns = 777000ull;
    TEST_CHECK(cord_periph_build_power_resp(1u, &src, 1u, 1u, 0u, rx_f.data, sizeof(rx_f.data), &rx_f.len) ==
               CORD_OK);

    cord_power_state_t out{};
    uint32_t rx_flags = 0u;
    TEST_CHECK(ops->rx_decode(rx, &rx_f, &out, sizeof(out), &rx_flags) == CORD_OK);
    TEST_CHECK(rx_flags == CORD_RX_F_COMMIT);
    TEST_CHECK(std::fabs(static_cast<double>(out.bus_v) - 48.25) < 0.02);
    TEST_CHECK(std::fabs(static_cast<double>(out.bus_i) - 12.40) < 0.02);
    TEST_CHECK(out.rail_enable_mask == 0x05u && out.fan_rpm_0 == 3200u);

    /* 读取硬件急停离散输入 */
    cord_hal_safety_din_t din{};
    TEST_CHECK(ops->read_safety_din(rx, &din) == CORD_OK);
    TEST_CHECK(din.hw_estop_asserted == 1u && din.sto_active == 1u && din.stamp_mono_ns == 777000ull);

    /* 缓冲过小拒绝 */
    TEST_CHECK(ops->rx_decode(rx, &rx_f, &out, 16u, &rx_flags) == CORD_ERR_NOMEM);

    base->destroy_pair(rx, tx, ro);
}

void test_bms_and_io_bank() {
    const auto* base = cord_drv_periph_base_ops();
    const auto* ops = cord_drv_periph_ops();

    /* BMS 可拆卸缺席场景 + 异常响应 */
    cord_periph_cfg_t bcfg{};
    cord_periph_cfg_defaults(&bcfg, CORD_PERIPH_KIND_BMS);
    bcfg.device_id = 2u;
    bcfg.slave_addr = 2u;

    void* brx = nullptr;
    void* btx = nullptr;
    const void* bro = nullptr;
    TEST_CHECK(base->create_pair(&bcfg, &brx, &btx, &bro) == CORD_OK);

    cord_hal_safety_din_t din{};
    TEST_CHECK(ops->read_safety_din(brx, &din) == CORD_ERR_UNSUPPORTED);

    cord_battery_state_t bsrc{};
    bsrc.pack_v = 51.2f;
    bsrc.pack_i = -4.5f;
    bsrc.soc_pct = 84.5f;
    bsrc.soh_pct = 98.0f;
    bsrc.cell_min_v = 3.650f;
    bsrc.cell_max_v = 3.662f;
    bsrc.temp_min_c = 25.0f;
    bsrc.temp_max_c = 29.5f;
    bsrc.mos_temp_c = 34.0f;
    bsrc.cycle_count = 42u;
    bsrc.cell_count = 14u;
    bsrc.presence_state = 0u;
    bsrc.status_flags = CORD_SENSOR_F_ONLINE | CORD_SENSOR_F_REMOVABLE_ABSENT;

    cord_hal_frame_t bf{};
    bf.stamp_mono_ns = 111000ull;
    TEST_CHECK(cord_periph_build_bms_resp(2u, &bsrc, 0u, bf.data, sizeof(bf.data), &bf.len) == CORD_OK);
    cord_battery_state_t bout{};
    uint32_t rx_flags = 0u;
    TEST_CHECK(ops->rx_decode(brx, &bf, &bout, sizeof(bout), &rx_flags) == CORD_OK);
    TEST_CHECK(rx_flags == CORD_RX_F_COMMIT);
    TEST_CHECK((bout.status_flags & CORD_SENSOR_F_REMOVABLE_ABSENT) != 0u);
    TEST_CHECK(bout.presence_state == 0u);
    TEST_CHECK(std::fabs(static_cast<double>(bout.soc_pct) - 84.5) < 0.2);

    /* Modbus 异常帧映射到 FAULT */
    cord_hal_frame_t exc_f{};
    exc_f.data[0] = 2u;
    exc_f.data[1] = 0x84u;
    exc_f.data[2] = 0x03u;
    const uint16_t ecrc = cord_modbus_crc16(exc_f.data, 3u);
    cord_wr_u16_le(&exc_f.data[3], ecrc);
    exc_f.len = 5u;
    TEST_CHECK(ops->rx_decode(brx, &exc_f, &bout, sizeof(bout), &rx_flags) == CORD_OK);
    TEST_CHECK(rx_flags == CORD_RX_F_COMMIT && (bout.status_flags & CORD_SENSOR_F_FAULT) != 0u);

    base->destroy_pair(brx, btx, bro);

    /* IO Bank 读写往返 */
    cord_periph_cfg_t icfg{};
    cord_periph_cfg_defaults(&icfg, CORD_PERIPH_KIND_IO_BANK);
    icfg.device_id = 4u;
    icfg.slave_addr = 4u;

    void* irx = nullptr;
    void* itx = nullptr;
    const void* iro = nullptr;
    TEST_CHECK(base->create_pair(&icfg, &irx, &itx, &iro) == CORD_OK);

    cord_periph_tx_cmd_t iocmd{};
    iocmd.struct_size = static_cast<uint32_t>(sizeof(iocmd));
    iocmd.op = CORD_PERIPH_TX_OP_SET_IO_BANK;
    iocmd.io_cmd.digital_bits = 0xA5A5u;
    iocmd.io_cmd.digital_valid_mask = 0xFFFFu;
    cord_hal_frame_t itx_f{};
    uint32_t cnt = 0u;
    TEST_CHECK(ops->tx_encode(itx, &iocmd, sizeof(iocmd), &itx_f, 1u, &cnt) == CORD_OK);
    TEST_CHECK(cnt == 1u && itx_f.data[1] == CORD_MODBUS_FC_WRITE_MULTIPLE);

    cord_io_bank_t isrc{};
    isrc.digital_bits = 0x12345678ull;
    isrc.digital_valid_mask = 0xFFFFFFFFull;
    isrc.analog[0] = 3.300f;
    isrc.analog[7] = -1.250f;
    cord_hal_frame_t irx_f{};
    TEST_CHECK(cord_periph_build_io_resp(4u, &isrc, irx_f.data, sizeof(irx_f.data), &irx_f.len) == CORD_OK);
    cord_io_bank_t iout{};
    TEST_CHECK(ops->rx_decode(irx, &irx_f, &iout, sizeof(iout), &rx_flags) == CORD_OK);
    TEST_CHECK(rx_flags == CORD_RX_F_COMMIT);
    TEST_CHECK(iout.digital_bits == 0x12345678ull && iout.digital_valid_mask == 0xFFFFFFFFull);
    TEST_CHECK(std::fabs(static_cast<double>(iout.analog[0]) - 3.3) < 0.005);
    TEST_CHECK(std::fabs(static_cast<double>(iout.analog[7]) - (-1.25)) < 0.005);

    base->destroy_pair(irx, itx, iro);
}

}  // namespace

int main() {
    test_device_core_three_compatibles();
    test_power_board_and_safety_din();
    test_bms_and_io_bank();
    if (g_failures != 0) {
        std::fprintf(stderr, "test_drivers_periph FAILED (%d failures)\n", g_failures);
        return 1;
    }
    std::printf("test_drivers_periph PASSED\n");
    return 0;
}
