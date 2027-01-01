/**
 * @file test_drivers_common.cpp
 * @brief L1 通用协议编解码基库（byte_order / cia402 / modbus_rtu / mit_can）单元测试。
 */

#include "common/byte_order.h"
#include "common/cia402_codec.h"
#include "common/mit_can_codec.h"
#include "common/modbus_rtu.h"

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

void test_byte_order_and_finite() {
    uint8_t buf[8]{};

    cord_wr_u16_le(buf, 0x1234u);
    TEST_CHECK(buf[0] == 0x34u && buf[1] == 0x12u);
    TEST_CHECK(cord_rd_u16_le(buf) == 0x1234u);

    cord_wr_i16_le(buf, static_cast<int16_t>(-1234));
    TEST_CHECK(cord_rd_i16_le(buf) == static_cast<int16_t>(-1234));

    cord_wr_u32_le(buf, 0xDEADBEEFu);
    TEST_CHECK(buf[0] == 0xEFu && buf[3] == 0xDEu);
    TEST_CHECK(cord_rd_u32_le(buf) == 0xDEADBEEFu);

    cord_wr_i32_le(buf, -100000);
    TEST_CHECK(cord_rd_i32_le(buf) == -100000);

    cord_wr_f32_le(buf, -3.25f);
    TEST_CHECK(std::fabs(static_cast<double>(cord_rd_f32_le(buf)) - (-3.25)) < 1e-6);

    cord_wr_u16_be(buf, 0xABCDu);
    TEST_CHECK(buf[0] == 0xABu && buf[1] == 0xCDu);
    TEST_CHECK(cord_rd_u16_be(buf) == 0xABCDu);

    cord_wr_u32_be(buf, 0x01020304u);
    TEST_CHECK(cord_rd_u32_be(buf) == 0x01020304u);

    cord_wr_f32_be(buf, 42.5f);
    TEST_CHECK(std::fabs(static_cast<double>(cord_rd_f32_be(buf)) - 42.5) < 1e-6);

    TEST_CHECK(cord_f32_is_finite(0.0f) == 1u);
    TEST_CHECK(cord_f32_is_finite(std::numeric_limits<float>::quiet_NaN()) == 0u);
    TEST_CHECK(cord_f32_is_finite(std::numeric_limits<float>::infinity()) == 0u);
    TEST_CHECK(cord_f64_is_finite(-1.0) == 1u);
    TEST_CHECK(cord_f64_is_finite(std::numeric_limits<double>::quiet_NaN()) == 0u);
    TEST_CHECK(cord_f64_is_finite(-std::numeric_limits<double>::infinity()) == 0u);
}

void test_cia402_codec() {
    TEST_CHECK(cord_cia402_decode_status(0x0000u) == CORD_CIA402_STATE_NOT_READY);
    TEST_CHECK(cord_cia402_decode_status(0x0040u) == CORD_CIA402_STATE_SWITCH_ON_DISABLED);
    TEST_CHECK(cord_cia402_decode_status(0x0021u) == CORD_CIA402_STATE_READY_TO_SWITCH_ON);
    TEST_CHECK(cord_cia402_decode_status(0x0023u) == CORD_CIA402_STATE_SWITCHED_ON);
    TEST_CHECK(cord_cia402_decode_status(0x0027u) == CORD_CIA402_STATE_OP_ENABLED);
    TEST_CHECK(cord_cia402_decode_status(0x0007u) == CORD_CIA402_STATE_QUICK_STOP_ACTIVE);
    TEST_CHECK(cord_cia402_decode_status(0x000Fu) == CORD_CIA402_STATE_FAULT_REACTION_ACTIVE);
    TEST_CHECK(cord_cia402_decode_status(0x0008u) == CORD_CIA402_STATE_FAULT);

    /* 使能步进：SWITCH_ON_DISABLED -> SHUTDOWN -> SWITCH_ON -> ENABLE_OP */
    TEST_CHECK(cord_cia402_next_enable_cw(0x0040u) == CORD_CIA402_CW_SHUTDOWN);
    TEST_CHECK(cord_cia402_next_enable_cw(0x0021u) == CORD_CIA402_CW_SWITCH_ON);
    TEST_CHECK(cord_cia402_next_enable_cw(0x0023u) == CORD_CIA402_CW_ENABLE_OP);
    TEST_CHECK(cord_cia402_next_enable_cw(0x0027u) == CORD_CIA402_CW_ENABLE_OP);
    /* 故障态绝不自动发清障 */
    TEST_CHECK(cord_cia402_next_enable_cw(0x0008u) == CORD_CIA402_CW_DISABLE_VOLTAGE);

    /* 安全失能与清障脉冲 */
    TEST_CHECK(cord_cia402_safe_disable_cw(0x0027u, 1u) == CORD_CIA402_CW_QUICK_STOP);
    TEST_CHECK(cord_cia402_safe_disable_cw(0x0027u, 0u) == CORD_CIA402_CW_DISABLE_VOLTAGE);
    TEST_CHECK(cord_cia402_safe_disable_cw(0x0040u, 1u) == CORD_CIA402_CW_DISABLE_VOLTAGE);
    TEST_CHECK(cord_cia402_fault_reset_cw(1u) == CORD_CIA402_CW_FAULT_RESET_BIT);
    TEST_CHECK(cord_cia402_fault_reset_cw(0u) == CORD_CIA402_CW_DISABLE_VOLTAGE);

    /* 模式映射 */
    int8_t opmode = 0;
    TEST_CHECK(cord_cia402_mode_from_cord(CORD_ACT_MODE_CSP, &opmode) == CORD_OK && opmode == 8);
    TEST_CHECK(cord_cia402_mode_from_cord(CORD_ACT_MODE_CSV, &opmode) == CORD_OK && opmode == 9);
    TEST_CHECK(cord_cia402_mode_from_cord(CORD_ACT_MODE_CST, &opmode) == CORD_OK && opmode == 10);
    TEST_CHECK(cord_cia402_mode_from_cord(CORD_ACT_MODE_MIT, &opmode) == CORD_ERR_UNSUPPORTED);
    TEST_CHECK(cord_cia402_mode_to_cord(8) == CORD_ACT_MODE_CSP);
    TEST_CHECK(cord_cia402_mode_to_cord(9) == CORD_ACT_MODE_CSV);
    TEST_CHECK(cord_cia402_mode_to_cord(10) == CORD_ACT_MODE_CST);
    TEST_CHECK(cord_cia402_mode_to_cord(99) == CORD_ACT_MODE_DISABLE);
}

void test_modbus_rtu() {
    /* 标准测试向量："123456789" 的 Modbus CRC-16 为 0x4B37 */
    const uint8_t vec[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    TEST_CHECK(cord_modbus_crc16(vec, 9u) == 0x4B37u);

    uint8_t frame[64]{};
    uint32_t flen = 0u;
    TEST_CHECK(cord_modbus_build_read_regs(1u, CORD_MODBUS_FC_READ_HOLDING, 0x0010u, 2u, frame, sizeof(frame),
                                           &flen) == CORD_OK);
    TEST_CHECK(flen == 8u);
    TEST_CHECK(cord_modbus_verify_crc(frame, flen) == 1u);

    /* 非法地址 / 越界数量 */
    TEST_CHECK(cord_modbus_build_read_regs(0u, CORD_MODBUS_FC_READ_HOLDING, 0u, 1u, frame, sizeof(frame),
                                           &flen) == CORD_ERR_INVAL);
    TEST_CHECK(cord_modbus_build_read_regs(1u, CORD_MODBUS_FC_READ_HOLDING, 0u, 0u, frame, sizeof(frame),
                                           &flen) == CORD_ERR_RANGE);

    /* 0x03 正常响应解析 */
    uint8_t resp_raw[9] = {0x01u, 0x03u, 0x04u, 0x12u, 0x34u, 0xFEu, 0xDCu, 0x00u, 0x00u};
    const uint16_t rcrc = cord_modbus_crc16(resp_raw, 7u);
    cord_wr_u16_le(&resp_raw[7], rcrc);

    cord_modbus_resp_t resp{};
    TEST_CHECK(cord_modbus_parse_resp(resp_raw, 9u, 1u, &resp) == CORD_OK);
    TEST_CHECK(resp.is_exception == 0u);
    TEST_CHECK(resp.reg_count == 2u);
    TEST_CHECK(resp.regs[0] == 0x1234u && resp.regs[1] == 0xFEDCu);

    /* 错从站地址 / 坏 CRC / 截断帧 */
    TEST_CHECK(cord_modbus_parse_resp(resp_raw, 9u, 2u, &resp) == CORD_ERR_INVAL);
    resp_raw[8] ^= 0xFFu;
    TEST_CHECK(cord_modbus_parse_resp(resp_raw, 9u, 1u, &resp) == CORD_ERR_CORRUPT);
    TEST_CHECK(cord_modbus_parse_resp(resp_raw, 4u, 1u, &resp) == CORD_ERR_CORRUPT);

    /* 异常响应帧 */
    uint8_t exc_raw[5] = {0x02u, 0x84u, 0x02u, 0x00u, 0x00u};
    const uint16_t ecrc = cord_modbus_crc16(exc_raw, 3u);
    cord_wr_u16_le(&exc_raw[3], ecrc);
    TEST_CHECK(cord_modbus_parse_resp(exc_raw, 5u, 2u, &resp) == CORD_OK);
    TEST_CHECK(resp.is_exception == 1u && resp.func_code == 0x04u && resp.exception_code == 0x02u);

    /* 0x06 / 0x10 构造与回包解析 */
    TEST_CHECK(cord_modbus_build_write_single(3u, 0x0101u, 0x000Fu, frame, sizeof(frame), &flen) == CORD_OK);
    TEST_CHECK(flen == 8u);
    TEST_CHECK(cord_modbus_parse_resp(frame, flen, 3u, &resp) == CORD_OK);
    TEST_CHECK(resp.reg_addr == 0x0101u && resp.regs[0] == 0x000Fu);

    const uint16_t wregs[2] = {0x00AAu, 0x5500u};
    TEST_CHECK(cord_modbus_build_write_multiple(4u, 0x0200u, wregs, 2u, frame, sizeof(frame), &flen) ==
               CORD_OK);
    TEST_CHECK(flen == 13u && cord_modbus_verify_crc(frame, flen) == 1u);
}

void test_mit_can_codec() {
    cord_mit_limits_t lim{};
    lim.p_min = -12.5;
    lim.p_max = 12.5;
    lim.v_min = -45.0;
    lim.v_max = 45.0;
    lim.kp_min = 0.0;
    lim.kp_max = 500.0;
    lim.kd_min = 0.0;
    lim.kd_max = 5.0;
    lim.t_min = -18.0;
    lim.t_max = 18.0;
    TEST_CHECK(cord_mit_limits_valid(&lim) == 1u);

    uint32_t encoded = 0u;
    TEST_CHECK(cord_mit_float_to_uint(std::numeric_limits<double>::quiet_NaN(), -1.0, 1.0, 12u, &encoded) ==
               CORD_ERR_RANGE);
    TEST_CHECK(cord_mit_float_to_uint(999.0, -1.0, 1.0, 12u, &encoded) == CORD_OK && encoded == 4095u);
    TEST_CHECK(cord_mit_float_to_uint(-999.0, -1.0, 1.0, 12u, &encoded) == CORD_OK && encoded == 0u);

    cord_mit_cmd_t cmd{1.25, -3.5, 120.0, 1.5, 4.2};
    uint8_t data[8]{};
    TEST_CHECK(cord_mit_pack_cmd(&lim, &cmd, data) == CORD_OK);

    /* 含 NaN 指令必须拒绝 */
    cord_mit_cmd_t bad_cmd = cmd;
    bad_cmd.tau_ff = std::numeric_limits<double>::quiet_NaN();
    TEST_CHECK(cord_mit_pack_cmd(&lim, &bad_cmd, data) == CORD_ERR_RANGE);

    /* 构造 8B 反馈帧验证解包精度与温度 */
    uint32_t p_u = 0u;
    uint32_t v_u = 0u;
    uint32_t t_u = 0u;
    TEST_CHECK(cord_mit_float_to_uint(2.5, lim.p_min, lim.p_max, 16u, &p_u) == CORD_OK);
    TEST_CHECK(cord_mit_float_to_uint(-10.0, lim.v_min, lim.v_max, 12u, &v_u) == CORD_OK);
    TEST_CHECK(cord_mit_float_to_uint(6.0, lim.t_min, lim.t_max, 12u, &t_u) == CORD_OK);

    uint8_t fb_raw[8]{};
    fb_raw[0] = static_cast<uint8_t>((0x3u << 4) | 0x5u);
    fb_raw[1] = static_cast<uint8_t>((p_u >> 8) & 0xFFu);
    fb_raw[2] = static_cast<uint8_t>(p_u & 0xFFu);
    fb_raw[3] = static_cast<uint8_t>((v_u >> 4) & 0xFFu);
    fb_raw[4] = static_cast<uint8_t>(((v_u & 0x0Fu) << 4) | ((t_u >> 8) & 0x0Fu));
    fb_raw[5] = static_cast<uint8_t>(t_u & 0xFFu);
    fb_raw[6] = 42u;
    fb_raw[7] = 55u;

    cord_mit_feedback_t fb{};
    TEST_CHECK(cord_mit_unpack_feedback(&lim, fb_raw, 8u, &fb) == CORD_OK);
    TEST_CHECK(fb.motor_id == 5u && fb.err_code == 3u);
    TEST_CHECK(std::fabs(fb.q_mech - 2.5) < 1e-3);
    TEST_CHECK(std::fabs(fb.dq_mech - (-10.0)) < 0.05);
    TEST_CHECK(std::fabs(fb.tau_mech - 6.0) < 0.02);
    TEST_CHECK(std::fabs(static_cast<double>(fb.mos_temp_c) - 42.0) < 1e-3);
    TEST_CHECK(std::fabs(static_cast<double>(fb.rotor_temp_c) - 55.0) < 1e-3);
    TEST_CHECK(cord_mit_unpack_feedback(&lim, fb_raw, 5u, &fb) == CORD_ERR_INVAL);

    uint8_t sp[8]{};
    cord_mit_pack_special(CORD_MIT_SPECIAL_EXIT_MODE, sp);
    TEST_CHECK(sp[0] == 0xFFu && sp[6] == 0xFFu && sp[7] == 0xFDu);
}

}  // namespace

int main() {
    test_byte_order_and_finite();
    test_cia402_codec();
    test_modbus_rtu();
    test_mit_can_codec();
    if (g_failures != 0) {
        std::fprintf(stderr, "test_drivers_common FAILED (%d failures)\n", g_failures);
        return 1;
    }
    std::printf("test_drivers_common PASSED\n");
    return 0;
}
