/**
 * @file test_drivers_sensors_hand.cpp
 * @brief L1 串口 IMU / 六维力传感器 / 6–16 轴灵巧手协议驱动及 device_core 撮合单测。
 */

#include "common/byte_order.h"
#include "common/modbus_rtu.h"
#include "cord/hal/device.h"
#include "ft/serial_ft.h"
#include "hand/serial_hand.h"
#include "imu/serial_imu.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>

namespace {

int g_failures = 0;

#define TEST_CHECK(cond)                                                           \
    do {                                                                           \
        if (!(cond)) {                                                             \
            std::fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            g_failures += 1;                                                       \
        }                                                                          \
    } while (0)

void test_device_core_matching() {
    cord_hal_device_core_t core{};
    cord_hal_device_core_init(&core);
    TEST_CHECK(cord_hal_register_driver(&core, cord_drv_serial_imu_desc()) == CORD_OK);
    TEST_CHECK(cord_hal_register_driver(&core, cord_drv_serial_ft_desc()) == CORD_OK);
    TEST_CHECK(cord_hal_register_driver(&core, cord_drv_serial_hand_desc()) == CORD_OK);

    cord_hal_dev_spec_t spec{};
    cord_hal_match_result_t res{};

    spec.bus_kind = CORD_HAL_BUS_KIND_SERIAL;
    spec.device_class = CORD_HAL_DEV_CLASS_IMU;
    spec.name = "torso_imu";
    spec.compatible = CORD_SERIAL_IMU_COMPATIBLE;
    TEST_CHECK(cord_hal_device_match(&core, &spec, &res) == CORD_OK);
    TEST_CHECK(res.driver == cord_drv_serial_imu_desc());

    /* 物理总线不匹配（EtherCAT 上挂串口 IMU）必须拒绝 */
    spec.bus_kind = CORD_HAL_BUS_KIND_ETHERCAT;
    TEST_CHECK(cord_hal_device_match(&core, &spec, &res) == CORD_ERR_INVAL);

    spec.bus_kind = CORD_HAL_BUS_KIND_SERIAL;
    spec.device_class = CORD_HAL_DEV_CLASS_FT;
    spec.compatible = CORD_SERIAL_FT_COMPATIBLE;
    TEST_CHECK(cord_hal_device_match(&core, &spec, &res) == CORD_OK);
    TEST_CHECK(res.driver == cord_drv_serial_ft_desc());

    spec.device_class = CORD_HAL_DEV_CLASS_HAND;
    spec.compatible = CORD_SERIAL_HAND_COMPATIBLE;
    TEST_CHECK(cord_hal_device_match(&core, &spec, &res) == CORD_OK);
    TEST_CHECK(res.driver == cord_drv_serial_hand_desc());
}

void test_serial_imu() {
    cord_serial_imu_cfg_t cfg{};
    cord_serial_imu_cfg_defaults(&cfg);
    cfg.sensor_id = 7u;
    cfg.hal_session_id = 42u;

    void* rx = nullptr;
    void* tx = nullptr;
    const void* ro = nullptr;
    const auto* base = cord_drv_serial_imu_base_ops();
    const auto* ops = cord_drv_serial_imu_ops();
    TEST_CHECK(base->create_pair(&cfg, &rx, &tx, &ro) == CORD_OK);
    TEST_CHECK(rx != nullptr && tx != nullptr && ro != nullptr && rx != tx);

    cord_imu_t src{};
    src.quat[0] = 1.0;
    src.gyro[0] = 0.1;
    src.gyro[1] = -0.2;
    src.gyro[2] = 0.3;
    src.accel[2] = 9.81;
    src.temp_c = 36.5f;

    uint8_t wire[CORD_SERIAL_IMU_FRAME_BYTES]{};
    TEST_CHECK(cord_serial_imu_encode_frame(
                   &src, CORD_SERIAL_IMU_PKT_F_VALID | CORD_SERIAL_IMU_PKT_F_CALIBRATED, wire) == CORD_OK);

    /* 分两帧喂入（前导噪声 + 前半包，再喂后半包）检验流重组 */
    cord_hal_frame_t f1{};
    f1.stamp_mono_ns = 1000000ull;
    f1.data[0] = 0x11u;
    f1.data[1] = 0x22u;
    std::memcpy(&f1.data[2], wire, 20u);
    f1.len = 22u;

    cord_imu_t out{};
    uint32_t rx_flags = 0u;
    TEST_CHECK(ops->rx_decode(rx, &f1, &out, &rx_flags) == CORD_OK);
    TEST_CHECK(rx_flags == CORD_RX_F_INCOMPLETE);

    cord_hal_frame_t f2{};
    f2.stamp_mono_ns = 2000000ull;
    std::memcpy(f2.data, &wire[20], CORD_SERIAL_IMU_FRAME_BYTES - 20u);
    f2.len = CORD_SERIAL_IMU_FRAME_BYTES - 20u;
    TEST_CHECK(ops->rx_decode(rx, &f2, &out, &rx_flags) == CORD_OK);
    TEST_CHECK(rx_flags == CORD_RX_F_COMMIT);
    TEST_CHECK(out.sensor_id == 7u && out.hal_session_id == 42u && out.update_seq == 1u);
    TEST_CHECK(std::fabs(out.quat[0] - 1.0) < 1e-5);
    TEST_CHECK(std::fabs(out.accel[2] - 9.81) < 1e-3);
    TEST_CHECK(std::fabs(static_cast<double>(out.temp_c) - 36.5) < 0.02);
    TEST_CHECK((out.status_flags & (CORD_SENSOR_F_ONLINE | CORD_SENSOR_F_VALID | CORD_SENSOR_F_CALIBRATED)) ==
               (CORD_SENSOR_F_ONLINE | CORD_SENSOR_F_VALID | CORD_SENSOR_F_CALIBRATED));

    /* 非单位四元数拒绝 */
    uint8_t bad_quat[CORD_SERIAL_IMU_FRAME_BYTES]{};
    std::memcpy(bad_quat, wire, sizeof(bad_quat));
    cord_wr_f32_le(&bad_quat[4], 5.0f);
    const uint16_t bqcrc = cord_modbus_crc16(bad_quat, CORD_SERIAL_IMU_FRAME_BYTES - 2u);
    cord_wr_u16_le(&bad_quat[46], bqcrc);
    cord_hal_frame_t f_bad{};
    std::memcpy(f_bad.data, bad_quat, sizeof(bad_quat));
    f_bad.len = CORD_SERIAL_IMU_FRAME_BYTES;
    TEST_CHECK(ops->rx_decode(rx, &f_bad, &out, &rx_flags) == CORD_ERR_CORRUPT);

    /* CRC 损坏拒绝 */
    f_bad.data[47] ^= 0xFFu;
    TEST_CHECK(ops->rx_decode(rx, &f_bad, &out, &rx_flags) == CORD_ERR_CORRUPT);

    /* 伪同步头 + 合法帧粘包同帧到达：必须在同一调用内重同步并立即提交合法帧 */
    cord_hal_frame_t f_sticky{};
    f_sticky.stamp_mono_ns = 3000000ull;
    f_sticky.data[0] = CORD_SERIAL_IMU_SYNC0;
    f_sticky.data[1] = CORD_SERIAL_IMU_SYNC1;
    f_sticky.data[2] = 0x99u; /* 伪帧类型 */
    std::memcpy(&f_sticky.data[3], wire, CORD_SERIAL_IMU_FRAME_BYTES);
    f_sticky.len = 3u + CORD_SERIAL_IMU_FRAME_BYTES;
    TEST_CHECK(ops->rx_decode(rx, &f_sticky, &out, &rx_flags) == CORD_OK);
    TEST_CHECK(rx_flags == CORD_RX_F_COMMIT);

    base->destroy_pair(rx, tx, ro);
}

void test_serial_ft() {
    cord_serial_ft_cfg_t cfg{};
    cord_serial_ft_cfg_defaults(&cfg);
    cfg.sensor_id = 3u;
    cfg.max_force_n = 500.0;
    cfg.max_torque_nm = 50.0;

    void* rx = nullptr;
    void* tx = nullptr;
    const void* ro = nullptr;
    const auto* base = cord_drv_serial_ft_base_ops();
    const auto* ops = cord_drv_serial_ft_ops();
    TEST_CHECK(base->create_pair(&cfg, &rx, &tx, &ro) == CORD_OK);

    cord_ft_sensor_t src{};
    src.force[0] = 12.5;
    src.force[2] = -250.0;
    src.torque[1] = 8.25;
    src.hw_stamp_ns = 12345000ull;
    src.temp_c = 28.4f;

    uint8_t wire[CORD_SERIAL_FT_FRAME_BYTES]{};
    TEST_CHECK(cord_serial_ft_encode_frame(&src, CORD_SERIAL_FT_PKT_F_VALID, 0u, wire) == CORD_OK);

    cord_hal_frame_t f{};
    f.stamp_mono_ns = 9000000ull;
    std::memcpy(f.data, wire, CORD_SERIAL_FT_FRAME_BYTES);
    f.len = CORD_SERIAL_FT_FRAME_BYTES;

    cord_ft_sensor_t out{};
    uint32_t rx_flags = 0u;
    TEST_CHECK(ops->rx_decode(rx, &f, &out, &rx_flags) == CORD_OK);
    TEST_CHECK(rx_flags == CORD_RX_F_COMMIT);
    TEST_CHECK(std::fabs(out.force[2] - (-250.0)) < 1e-3);
    TEST_CHECK(std::fabs(out.torque[1] - 8.25) < 1e-3);
    TEST_CHECK(out.hw_stamp_ns == 12345000ull);
    TEST_CHECK((out.status_flags & CORD_SENSOR_F_FAULT) == 0u);

    /* 超限过载判定 */
    src.force[2] = 650.0;
    TEST_CHECK(cord_serial_ft_encode_frame(&src, CORD_SERIAL_FT_PKT_F_VALID, 0u, wire) == CORD_OK);
    std::memcpy(f.data, wire, CORD_SERIAL_FT_FRAME_BYTES);
    TEST_CHECK(ops->rx_decode(rx, &f, &out, &rx_flags) == CORD_OK);
    TEST_CHECK((out.status_flags & CORD_SENSOR_F_FAULT) != 0u);
    TEST_CHECK(out.fault_code == CORD_FAULT_SAFETY_AXIS_TRIP);

    /* 厂商错码查表（已知 + 未知兜底） */
    cord_hal_vendor_err_t verr{};
    TEST_CHECK(base->lookup_vendor_error(ro, CORD_SERIAL_FT_ERR_BRIDGE_OPEN, &verr) == CORD_OK);
    TEST_CHECK(verr.fault_code == CORD_FAULT_DRV_OFFLINE);
    TEST_CHECK(base->lookup_vendor_error(ro, 0xEEu, &verr) == CORD_OK);
    TEST_CHECK(verr.fault_code == CORD_FAULT_DRV_VENDOR_UNMAPPED);

    base->destroy_pair(rx, tx, ro);
}

void test_serial_hand_and_pool() {
    cord_serial_hand_cfg_t cfg{};
    cord_serial_hand_cfg_defaults(&cfg);
    cfg.hand_id = 1u;
    cfg.dof_count = 16u; /* 满 16 轴验证单帧 <= 64B */

    void* rx = nullptr;
    void* tx = nullptr;
    const void* ro = nullptr;
    const auto* base = cord_drv_serial_hand_base_ops();
    const auto* ops = cord_drv_serial_hand_ops();
    TEST_CHECK(base->create_pair(&cfg, &rx, &tx, &ro) == CORD_OK);

    /* 先喂力遥测帧，再喂位置帧，验证合成输出与速度差分 */
    cord_hand_state_t src{};
    src.dof_count = 16u;
    src.bus_voltage_v = 24.2f;
    src.max_temp_c = 41.5f;
    for (uint32_t i = 0u; i < 16u; ++i) {
        src.q[i] = static_cast<float>(i) * 0.1f;
        src.force[i] = 1.5f + (static_cast<float>(i) * 0.25f);
    }

    cord_hal_frame_t ff{};
    ff.stamp_mono_ns = 10000000ull;
    TEST_CHECK(cord_serial_hand_encode_force_state(&src, ff.data, sizeof(ff.data), &ff.len) == CORD_OK);
    TEST_CHECK(ff.len == 40u);

    cord_hand_state_t out{};
    uint32_t rx_flags = 0u;
    TEST_CHECK(ops->rx_decode(rx, &ff, &out, &rx_flags) == CORD_OK);
    TEST_CHECK(rx_flags == CORD_RX_F_INCOMPLETE);

    cord_hal_frame_t fp{};
    fp.stamp_mono_ns = 20000000ull;
    TEST_CHECK(cord_serial_hand_encode_pos_state(&src, CORD_SERIAL_HAND_PKT_F_VALID, fp.data, sizeof(fp.data),
                                                 &fp.len) == CORD_OK);
    TEST_CHECK(fp.len == 44u);
    TEST_CHECK(ops->rx_decode(rx, &fp, &out, &rx_flags) == CORD_OK);
    TEST_CHECK(rx_flags == CORD_RX_F_COMMIT);
    TEST_CHECK(out.dof_count == 16u);
    TEST_CHECK(std::fabs(static_cast<double>(out.q[15]) - 1.5) < 0.005);
    TEST_CHECK(std::fabs(static_cast<double>(out.force[15]) - 5.25) < 0.02);

    /* TX 正常编码 + NaN 拒绝 + tx_safe_disable */
    cord_hand_cmd_t cmd{};
    cmd.dof_count = 16u;
    cmd.mode = 1u;
    cmd.active_mask = 0xFFFFu;
    for (uint32_t i = 0u; i < 16u; ++i) {
        cmd.q_des[i] = 1.0f;
    }
    cord_hal_frame_t tx_f{};
    uint32_t tx_cnt = 0u;
    TEST_CHECK(ops->tx_encode(tx, &cmd, &tx_f, 1u, &tx_cnt) == CORD_OK);
    TEST_CHECK(tx_cnt == 1u && tx_f.len == 42u && cord_modbus_verify_crc(tx_f.data, tx_f.len) == 1u);

    cmd.q_des[3] = std::numeric_limits<float>::quiet_NaN();
    TEST_CHECK(ops->tx_encode(tx, &cmd, &tx_f, 1u, &tx_cnt) == CORD_ERR_RANGE);

    uint32_t should_send = 0u;
    TEST_CHECK(ops->tx_safe_disable(tx, nullptr, &tx_f, 1u, &tx_cnt, &should_send) == CORD_OK);
    TEST_CHECK(tx_cnt == 1u && should_send == 1u && tx_f.len == 8u &&
               tx_f.data[2] == CORD_SERIAL_HAND_MSG_SAFE_DISABLE);

    /* 验证静态池满载与释放复用 */
    void* rxs[CORD_SERIAL_HAND_MAX_INSTANCES]{};
    void* txs[CORD_SERIAL_HAND_MAX_INSTANCES]{};
    const void* ros[CORD_SERIAL_HAND_MAX_INSTANCES]{};
    rxs[0] = rx;
    txs[0] = tx;
    ros[0] = ro;
    for (uint32_t i = 1u; i < CORD_SERIAL_HAND_MAX_INSTANCES; ++i) {
        TEST_CHECK(base->create_pair(&cfg, &rxs[i], &txs[i], &ros[i]) == CORD_OK);
    }
    void* extra_rx = nullptr;
    void* extra_tx = nullptr;
    const void* extra_ro = nullptr;
    TEST_CHECK(base->create_pair(&cfg, &extra_rx, &extra_tx, &extra_ro) == CORD_ERR_NOMEM);
    base->destroy_pair(rxs[0], txs[0], ros[0]);
    TEST_CHECK(base->create_pair(&cfg, &extra_rx, &extra_tx, &extra_ro) == CORD_OK);
    base->destroy_pair(extra_rx, extra_tx, extra_ro);
    for (uint32_t i = 1u; i < CORD_SERIAL_HAND_MAX_INSTANCES; ++i) {
        base->destroy_pair(rxs[i], txs[i], ros[i]);
    }

    /* 6 轴灵巧手粘包 [FORCE(20B) + POS(24B) = 44B] 同帧到达：必须在单次调用内连续解完并提交 */
    cord_serial_hand_cfg_t cfg6{};
    cord_serial_hand_cfg_defaults(&cfg6);
    cfg6.dof_count = 6u;
    void* rx6 = nullptr;
    void* tx6 = nullptr;
    const void* ro6 = nullptr;
    TEST_CHECK(base->create_pair(&cfg6, &rx6, &tx6, &ro6) == CORD_OK);
    cord_hand_state_t src6{};
    src6.dof_count = 6u;
    src6.bus_voltage_v = 24.0f;
    for (uint32_t i = 0u; i < 6u; ++i) {
        src6.q[i] = 0.5f;
        src6.force[i] = 2.25f;
    }
    uint8_t fbuf[32]{};
    uint8_t pbuf[32]{};
    uint32_t flen = 0u;
    uint32_t plen = 0u;
    TEST_CHECK(cord_serial_hand_encode_force_state(&src6, fbuf, sizeof(fbuf), &flen) == CORD_OK);
    TEST_CHECK(cord_serial_hand_encode_pos_state(&src6, CORD_SERIAL_HAND_PKT_F_VALID, pbuf, sizeof(pbuf),
                                                 &plen) == CORD_OK);
    cord_hal_frame_t sticky{};
    sticky.stamp_mono_ns = 30000000ull;
    std::memcpy(&sticky.data[0], fbuf, flen);
    std::memcpy(&sticky.data[flen], pbuf, plen);
    sticky.len = flen + plen;
    for (int rep = 0; rep < 10; ++rep) {
        cord_hand_state_t out6{};
        uint32_t fl6 = 0u;
        sticky.stamp_mono_ns += 10000000ull;
        TEST_CHECK(ops->rx_decode(rx6, &sticky, &out6, &fl6) == CORD_OK);
        TEST_CHECK(fl6 == CORD_RX_F_COMMIT);
        TEST_CHECK(std::fabs(static_cast<double>(out6.force[0]) - 2.25) < 0.02);
        TEST_CHECK(std::fabs(static_cast<double>(out6.q[0]) - 0.5) < 0.005);
    }
    base->destroy_pair(rx6, tx6, ro6);
}

}  // namespace

int main() {
    test_device_core_matching();
    test_serial_imu();
    test_serial_ft();
    test_serial_hand_and_pool();
    if (g_failures != 0) {
        std::fprintf(stderr, "test_drivers_sensors_hand FAILED (%d failures)\n", g_failures);
        return 1;
    }
    std::printf("test_drivers_sensors_hand PASSED\n");
    return 0;
}
