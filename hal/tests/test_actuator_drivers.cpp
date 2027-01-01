/**
 * @file test_actuator_drivers.cpp
 * @brief L1 纯核心执行器协议驱动单测：CiA-402 / MIT-CAN / 静态注册表 / 固定实例池。
 */

#include "actuator_registry.h"
#include "cia402_actuator.h"
#include "cord/pod/joint.h"
#include "mit_can_actuator.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>

namespace {

int failures = 0;

#define CORD_TEST_CHECK(condition)                                                    \
    do {                                                                              \
        if (!(condition)) {                                                           \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
            ++failures;                                                               \
        }                                                                             \
    } while (0)

constexpr double kEpsTight = 1e-12;

bool almost_eq(double a, double b, double eps) {
    if (!std::isfinite(a) || !std::isfinite(b)) {
        return false;
    }
    return std::fabs(a - b) <= eps;
}

uint16_t get_u16_le(const uint8_t* p) {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) |
                                 static_cast<uint16_t>(static_cast<uint16_t>(p[1]) << 8));
}

void put_u16_le(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

uint32_t get_u32_le(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

void put_u32_le(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

int32_t get_i32_le(const uint8_t* p) {
    uint32_t u = get_u32_le(p);
    int32_t v = 0;
    std::memcpy(&v, &u, sizeof(v));
    return v;
}

void put_i32_le(uint8_t* p, int32_t v) {
    uint32_t u = 0;
    std::memcpy(&u, &v, sizeof(u));
    put_u32_le(p, u);
}

int16_t get_i16_le(const uint8_t* p) {
    uint16_t u = get_u16_le(p);
    int16_t v = 0;
    std::memcpy(&v, &u, sizeof(v));
    return v;
}

void put_i16_le(uint8_t* p, int16_t v) {
    uint16_t u = 0;
    std::memcpy(&u, &v, sizeof(u));
    put_u16_le(p, u);
}

struct PairCtx {
    void* rx = nullptr;
    void* tx = nullptr;
    const void* ro = nullptr;
};

bool register_pair(const cord_hal_drv_base_ops_t* base, const void* cfg, PairCtx& p) {
    p.rx = nullptr;
    p.tx = nullptr;
    p.ro = nullptr;
    const int32_t rc = base->create_pair(cfg, &p.rx, &p.tx, &p.ro);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(p.rx != nullptr);
    CORD_TEST_CHECK(p.tx != nullptr);
    CORD_TEST_CHECK(p.ro != nullptr);
    return rc == CORD_OK && p.rx != nullptr && p.tx != nullptr && p.ro != nullptr;
}

cord_cia402_cfg_t make_cia_cfg() {
    cord_cia402_cfg_t cfg{};
    cord_cia402_cfg_defaults(&cfg);
    cfg.counts_per_rad = 1000.0;
    cfg.vel_counts_per_rad_s = 2000.0;
    cfg.rated_torque_nm = 20.0;
    cfg.node_id = 3u;
    cfg.device_id = 0x22u;
    return cfg;
}

cord_mit_can_cfg_t make_mit_cfg() {
    cord_mit_can_cfg_t cfg{};
    cord_mit_can_cfg_defaults(&cfg);
    cfg.can_id = 0x12u;
    cfg.feedback_id = 0x112u;
    return cfg;
}

void unpack_mit_cmd(const uint8_t* d, uint32_t& p, uint32_t& v, uint32_t& kp, uint32_t& kd, uint32_t& t) {
    p = (static_cast<uint32_t>(d[0]) << 8) | static_cast<uint32_t>(d[1]);
    v = (static_cast<uint32_t>(d[2]) << 4) | (static_cast<uint32_t>(d[3]) >> 4);
    kp = ((static_cast<uint32_t>(d[3]) & 0x0Fu) << 8) | static_cast<uint32_t>(d[4]);
    kd = (static_cast<uint32_t>(d[5]) << 4) | (static_cast<uint32_t>(d[6]) >> 4);
    t = ((static_cast<uint32_t>(d[6]) & 0x0Fu) << 8) | static_cast<uint32_t>(d[7]);
}

double decode_mit_field(uint32_t raw, double lo, double hi, uint32_t bits) {
    const double max_raw = static_cast<double>((1u << bits) - 1u);
    return lo + ((static_cast<double>(raw) / max_raw) * (hi - lo));
}

void test_registry() {
    const uint32_t count = cord_actuator_registry_count();
    CORD_TEST_CHECK(count == 2u);
    CORD_TEST_CHECK(cord_actuator_registry_at(0u) != nullptr);
    CORD_TEST_CHECK(cord_actuator_registry_at(1u) != nullptr);
    CORD_TEST_CHECK(cord_actuator_registry_at(2u) == nullptr);
    CORD_TEST_CHECK(cord_actuator_registry_find(nullptr) == nullptr);
    CORD_TEST_CHECK(cord_actuator_registry_find("generic,unknown-motor") == nullptr);

    const cord_hal_actuator_driver_desc_t* cia = cord_actuator_registry_find("generic,cia402-servo");
    CORD_TEST_CHECK(cia != nullptr);
    if (cia != nullptr) {
        CORD_TEST_CHECK(cia->compatible != nullptr);
        CORD_TEST_CHECK(std::strcmp(cia->compatible, "generic,cia402-servo") == 0);
        CORD_TEST_CHECK(cia->base_ops != nullptr);
        CORD_TEST_CHECK(cia->actuator_ops != nullptr);
        CORD_TEST_CHECK(cia->base_ops == cord_drv_cia402_base_ops());
        CORD_TEST_CHECK(cia->actuator_ops == cord_drv_cia402_actuator_ops());
        if (cia->base_ops != nullptr) {
            CORD_TEST_CHECK(cia->base_ops->create_pair != nullptr);
            CORD_TEST_CHECK(cia->base_ops->bind_pdo != nullptr);
            CORD_TEST_CHECK(cia->base_ops->destroy_pair != nullptr);
            CORD_TEST_CHECK(cia->base_ops->get_caps != nullptr);
            CORD_TEST_CHECK(cia->base_ops->lookup_vendor_error != nullptr);
        }
        if (cia->actuator_ops != nullptr) {
            CORD_TEST_CHECK(cia->actuator_ops->rx_decode != nullptr);
            CORD_TEST_CHECK(cia->actuator_ops->rx_actual_mode != nullptr);
            CORD_TEST_CHECK(cia->actuator_ops->tx_encode != nullptr);
            CORD_TEST_CHECK(cia->actuator_ops->tx_init_step != nullptr);
            CORD_TEST_CHECK(cia->actuator_ops->tx_safe_disable != nullptr);
            CORD_TEST_CHECK(cia->actuator_ops->tx_fault_clear_step != nullptr);
        }
    }

    const cord_hal_actuator_driver_desc_t* mit = cord_actuator_registry_find("generic,mit-can-motor");
    CORD_TEST_CHECK(mit != nullptr);
    if (mit != nullptr) {
        CORD_TEST_CHECK(std::strcmp(mit->compatible, "generic,mit-can-motor") == 0);
        CORD_TEST_CHECK(mit->base_ops == cord_drv_mit_can_base_ops());
        CORD_TEST_CHECK(mit->actuator_ops == cord_drv_mit_can_actuator_ops());
    }
}

void test_cia402_caps_and_isolation() {
    const cord_hal_drv_base_ops_t* base = cord_drv_cia402_base_ops();
    const cord_hal_actuator_ops_t* act = cord_drv_cia402_actuator_ops();
    cord_cia402_cfg_t cfg = make_cia_cfg();
    PairCtx p{};
    if (!register_pair(base, &cfg, p)) {
        return;
    }
    CORD_TEST_CHECK(p.rx != p.tx);
    CORD_TEST_CHECK(p.rx != p.ro);
    CORD_TEST_CHECK(p.tx != p.ro);
    CORD_TEST_CHECK(static_cast<const void*>(base) != static_cast<const void*>(act));

    cord_hal_drv_caps_t caps{};
    CORD_TEST_CHECK(base->get_caps(p.ro, &caps) == CORD_OK);
    const uint32_t want_caps = CORD_HAL_DRV_CAP_ENABLE_CONFIRM | CORD_HAL_DRV_CAP_MODE_READBACK |
                               CORD_HAL_DRV_CAP_ASYNC_FAULT_CLEAR | CORD_HAL_DRV_CAP_SW_MIT_FALLBACK |
                               CORD_HAL_DRV_CAP_INIT_SEQUENCE;
    CORD_TEST_CHECK(caps.struct_size == sizeof(cord_hal_drv_caps_t));
    CORD_TEST_CHECK((caps.cap_flags & want_caps) == want_caps);
    CORD_TEST_CHECK((caps.native_modes_mask & (1u << CORD_ACT_MODE_CSP)) != 0u);
    CORD_TEST_CHECK((caps.native_modes_mask & (1u << CORD_ACT_MODE_CSV)) != 0u);
    CORD_TEST_CHECK((caps.native_modes_mask & (1u << CORD_ACT_MODE_CST)) != 0u);
    CORD_TEST_CHECK((caps.native_modes_mask & (1u << CORD_ACT_MODE_HOLD)) != 0u);
    CORD_TEST_CHECK((caps.native_modes_mask & (1u << CORD_ACT_MODE_DISABLE)) != 0u);
    CORD_TEST_CHECK((caps.native_modes_mask & (1u << CORD_ACT_MODE_MIT)) == 0u);
    CORD_TEST_CHECK((caps.supported_modes_mask & (1u << CORD_ACT_MODE_MIT)) != 0u);
    CORD_TEST_CHECK(caps.default_offline_timeout_ms == 50u);
    CORD_TEST_CHECK(caps.default_enable_grace_ms == 200u);
    CORD_TEST_CHECK(base->get_caps(p.ro, nullptr) == CORD_ERR_INVAL);

    base->destroy_pair(p.rx, p.tx, p.ro);
}

void test_cia402_rx_decode_and_status() {
    const cord_hal_drv_base_ops_t* base = cord_drv_cia402_base_ops();
    const cord_hal_actuator_ops_t* act = cord_drv_cia402_actuator_ops();
    cord_cia402_cfg_t cfg = make_cia_cfg();
    PairCtx p{};
    if (!register_pair(base, &cfg, p)) {
        return;
    }

    cord_hal_frame_t in{};
    in.stamp_mono_ns = 123456789ULL;
    in.id = cfg.node_id;
    in.len = 24u;
    put_u16_le(&in.data[0], 0x0027u);
    in.data[2] = 8u;
    put_u16_le(&in.data[4], 0u);
    put_i32_le(&in.data[8], 2750);
    put_i32_le(&in.data[12], -4000);
    put_i16_le(&in.data[16], 250);
    put_u16_le(&in.data[18], 48000u);
    put_i16_le(&in.data[20], 425);

    cord_hal_mech_state_t st{};
    uint32_t flags = 0u;
    CORD_TEST_CHECK(act->rx_decode(p.rx, &in, &st, &flags) == CORD_OK);
    CORD_TEST_CHECK(flags == CORD_RX_F_COMMIT);
    CORD_TEST_CHECK(st.stamp_mono_ns == 123456789ULL);
    CORD_TEST_CHECK(almost_eq(st.q_mech, 2.75, kEpsTight));
    CORD_TEST_CHECK(almost_eq(st.dq_mech, -2.0, kEpsTight));
    CORD_TEST_CHECK(almost_eq(st.ddq_mech, 0.0, kEpsTight));
    CORD_TEST_CHECK(almost_eq(st.tau_mech, 5.0, kEpsTight));
    CORD_TEST_CHECK(st.status_word == 0x0027u);
    CORD_TEST_CHECK(st.mode_actual == CORD_ACT_MODE_CSP);
    CORD_TEST_CHECK(st.fault_code == CORD_FAULT_NONE);
    CORD_TEST_CHECK(st.vendor_error == 0u);
    CORD_TEST_CHECK(almost_eq(static_cast<double>(st.motor_temp_c), 42.5, 1e-5));
    CORD_TEST_CHECK(almost_eq(static_cast<double>(st.bus_voltage_v), 48.0, 1e-5));
    uint32_t actual_mode = 0u;
    CORD_TEST_CHECK(act->rx_actual_mode(p.rx, &actual_mode) == CORD_OK);
    CORD_TEST_CHECK(actual_mode == CORD_ACT_MODE_CSP);

    /* 状态字语义：非故障状态无故障码，Fault/FaultReaction 置故障。 */
    const uint16_t nonfault_sw[] = {0x0040u, 0x0021u, 0x0023u, 0x0027u};
    for (size_t i = 0; i < sizeof(nonfault_sw) / sizeof(nonfault_sw[0]); ++i) {
        put_u16_le(&in.data[0], nonfault_sw[i]);
        put_u16_le(&in.data[4], 0u);
        CORD_TEST_CHECK(act->rx_decode(p.rx, &in, &st, &flags) == CORD_OK);
        CORD_TEST_CHECK(st.status_word == static_cast<uint32_t>(nonfault_sw[i]));
        CORD_TEST_CHECK(st.fault_code == CORD_FAULT_NONE);
    }
    const uint16_t fault_sw[] = {0x0008u, 0x000Fu};
    for (size_t i = 0; i < sizeof(fault_sw) / sizeof(fault_sw[0]); ++i) {
        put_u16_le(&in.data[0], fault_sw[i]);
        put_u16_le(&in.data[4], 0u);
        CORD_TEST_CHECK(act->rx_decode(p.rx, &in, &st, &flags) == CORD_OK);
        CORD_TEST_CHECK(st.fault_code != CORD_FAULT_NONE);
        CORD_TEST_CHECK(st.fault_code != CORD_FAULT_DRV_VENDOR_UNMAPPED);
    }

    /* 模式回读 9/10/0。 */
    put_u16_le(&in.data[0], 0x0027u);
    in.data[2] = 9u;
    CORD_TEST_CHECK(act->rx_decode(p.rx, &in, &st, &flags) == CORD_OK);
    CORD_TEST_CHECK(st.mode_actual == CORD_ACT_MODE_CSV);
    CORD_TEST_CHECK(act->rx_actual_mode(p.rx, &actual_mode) == CORD_OK);
    CORD_TEST_CHECK(actual_mode == CORD_ACT_MODE_CSV);
    in.data[2] = 10u;
    CORD_TEST_CHECK(act->rx_decode(p.rx, &in, &st, &flags) == CORD_OK);
    CORD_TEST_CHECK(st.mode_actual == CORD_ACT_MODE_CST);
    in.data[2] = 0u;
    CORD_TEST_CHECK(act->rx_decode(p.rx, &in, &st, &flags) == CORD_OK);
    CORD_TEST_CHECK(st.mode_actual == CORD_ACT_MODE_DISABLE);
    in.data[2] = 8u;

    /* 错误码映射。 */
    put_u16_le(&in.data[4], 0x2310u);
    CORD_TEST_CHECK(act->rx_decode(p.rx, &in, &st, &flags) == CORD_OK);
    CORD_TEST_CHECK(st.vendor_error == 0x2310u);
    CORD_TEST_CHECK(st.fault_code == CORD_FAULT_SAFETY_AXIS_TRIP);
    put_u16_le(&in.data[4], 0x8130u);
    CORD_TEST_CHECK(act->rx_decode(p.rx, &in, &st, &flags) == CORD_OK);
    CORD_TEST_CHECK(st.fault_code == CORD_FAULT_DRV_OFFLINE);
    put_u16_le(&in.data[4], 0x5441u);
    CORD_TEST_CHECK(act->rx_decode(p.rx, &in, &st, &flags) == CORD_OK);
    CORD_TEST_CHECK(st.fault_code == CORD_FAULT_SAFETY_HW_ESTOP);
    put_u16_le(&in.data[4], 0x1234u);
    CORD_TEST_CHECK(act->rx_decode(p.rx, &in, &st, &flags) == CORD_OK);
    CORD_TEST_CHECK(st.vendor_error == 0x1234u);
    CORD_TEST_CHECK(st.fault_code == CORD_FAULT_DRV_VENDOR_UNMAPPED);

    /* 短帧/空参拒绝。 */
    cord_hal_frame_t short_in = in;
    short_in.len = 23u;
    flags = 0xFFu;
    CORD_TEST_CHECK(act->rx_decode(p.rx, &short_in, &st, &flags) == CORD_ERR_RANGE);
    CORD_TEST_CHECK(flags == 0u);
    CORD_TEST_CHECK(act->rx_decode(nullptr, &in, &st, &flags) == CORD_ERR_INVAL);
    CORD_TEST_CHECK(act->rx_decode(p.rx, nullptr, &st, &flags) == CORD_ERR_INVAL);
    CORD_TEST_CHECK(act->rx_decode(p.rx, &in, nullptr, &flags) == CORD_ERR_INVAL);
    CORD_TEST_CHECK(act->rx_actual_mode(p.rx, nullptr) == CORD_ERR_INVAL);

    base->destroy_pair(p.rx, p.tx, p.ro);
}

void test_cia402_tx_encode_and_roundtrip() {
    const cord_hal_drv_base_ops_t* base = cord_drv_cia402_base_ops();
    const cord_hal_actuator_ops_t* act = cord_drv_cia402_actuator_ops();
    cord_cia402_cfg_t cfg = make_cia_cfg();
    PairCtx p{};
    if (!register_pair(base, &cfg, p)) {
        return;
    }

    cord_hal_mech_cmd_t cmd{};
    cord_hal_frame_t f{};
    uint32_t count = 0u;
    uint32_t actual = 0u;

    /* CSP。 */
    cmd = cord_hal_mech_cmd_t{};
    cmd.mode = CORD_ACT_MODE_CSP;
    cmd.q_des = 1.25;
    cmd.dq_des = 0.5;
    cmd.tau_ff = 2.0;
    cmd.kp = 10.0;
    cmd.kd = 1.0;
    cmd.torque_limit = 20.0;
    cmd.cmd_flags = CORD_JCMD_F_VALID;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_OK);
    CORD_TEST_CHECK(count == 1u);
    CORD_TEST_CHECK(actual == CORD_ACT_MODE_CSP);
    CORD_TEST_CHECK(f.len == 24u);
    CORD_TEST_CHECK(f.id == cfg.node_id);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x000Fu);
    CORD_TEST_CHECK(f.data[2] == 8u);
    CORD_TEST_CHECK(get_i32_le(&f.data[4]) == 1250);
    CORD_TEST_CHECK(get_i32_le(&f.data[8]) == 1000);
    CORD_TEST_CHECK(get_i16_le(&f.data[12]) == 100);

    /* CSV。 */
    cmd = cord_hal_mech_cmd_t{};
    cmd.mode = CORD_ACT_MODE_CSV;
    cmd.q_des = 1.25;
    cmd.dq_des = -3.0;
    cmd.tau_ff = 0.5;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_OK);
    CORD_TEST_CHECK(actual == CORD_ACT_MODE_CSV);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x000Fu);
    CORD_TEST_CHECK(f.data[2] == 9u);
    CORD_TEST_CHECK(get_i32_le(&f.data[8]) == -6000);
    CORD_TEST_CHECK(get_i16_le(&f.data[12]) == 25);

    /* CST。 */
    cmd = cord_hal_mech_cmd_t{};
    cmd.mode = CORD_ACT_MODE_CST;
    cmd.q_des = 0.0;
    cmd.dq_des = 0.0;
    cmd.tau_ff = -4.5;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_OK);
    CORD_TEST_CHECK(actual == CORD_ACT_MODE_CST);
    CORD_TEST_CHECK(f.data[2] == 10u);
    CORD_TEST_CHECK(get_i16_le(&f.data[12]) == -225);

    /* HOLD：映射为 CSP（mode 8），速度/力矩前馈清零但保持目标位置。 */
    cmd = cord_hal_mech_cmd_t{};
    cmd.mode = CORD_ACT_MODE_HOLD;
    cmd.q_des = 0.75;
    cmd.dq_des = 9.0;
    cmd.tau_ff = 9.0;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_OK);
    CORD_TEST_CHECK(actual == CORD_ACT_MODE_CSP);
    CORD_TEST_CHECK(f.data[2] == 8u);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x000Fu);
    CORD_TEST_CHECK(get_i32_le(&f.data[4]) == 750);
    CORD_TEST_CHECK(get_i32_le(&f.data[8]) == 0);
    CORD_TEST_CHECK(get_i16_le(&f.data[12]) == 0);

    /* MIT 软件回退到 CST 力矩通道。 */
    cmd = cord_hal_mech_cmd_t{};
    cmd.mode = CORD_ACT_MODE_MIT;
    cmd.q_des = 0.0;
    cmd.dq_des = 0.0;
    cmd.kp = 50.0;
    cmd.kd = 1.0;
    cmd.tau_ff = 1.0;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_OK);
    CORD_TEST_CHECK(actual == CORD_ACT_MODE_CST);
    CORD_TEST_CHECK(f.data[2] == 10u);
    CORD_TEST_CHECK(get_i16_le(&f.data[12]) == 50);

    /* 显式 DISABLE：controlword = 0x0000，保留合法 mode_of_operation。 */
    cmd = cord_hal_mech_cmd_t{};
    cmd.mode = CORD_ACT_MODE_DISABLE;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_OK);
    CORD_TEST_CHECK(actual == CORD_ACT_MODE_DISABLE);
    CORD_TEST_CHECK(count == 1u);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x0000u);
    CORD_TEST_CHECK(f.data[2] == 8u || f.data[2] == 9u || f.data[2] == 10u);

    /* 大范围饱和，不回绕。 */
    cmd = cord_hal_mech_cmd_t{};
    cmd.mode = CORD_ACT_MODE_CSP;
    cmd.q_des = 1.0e12;
    cmd.dq_des = -1.0e12;
    cmd.tau_ff = 1.0e12;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_OK);
    CORD_TEST_CHECK(get_i32_le(&f.data[4]) == std::numeric_limits<int32_t>::max());
    CORD_TEST_CHECK(get_i32_le(&f.data[8]) == std::numeric_limits<int32_t>::min());
    CORD_TEST_CHECK(get_i16_le(&f.data[12]) == std::numeric_limits<int16_t>::max());

    /* NaN 拒帧：返回 INVAL 且下发安全失能帧。 */
    cmd = cord_hal_mech_cmd_t{};
    cmd.mode = CORD_ACT_MODE_CSP;
    cmd.q_des = std::numeric_limits<double>::quiet_NaN();
    cmd.dq_des = 0.0;
    cmd.tau_ff = 0.0;
    count = 0u;
    actual = 999u;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_ERR_INVAL);
    CORD_TEST_CHECK(count == 1u);
    CORD_TEST_CHECK(actual == CORD_ACT_MODE_DISABLE);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x0000u);
    CORD_TEST_CHECK(f.data[2] == 8u || f.data[2] == 9u || f.data[2] == 10u);

    /* Inf 同样拒帧。 */
    cmd = cord_hal_mech_cmd_t{};
    cmd.mode = CORD_ACT_MODE_CST;
    cmd.tau_ff = std::numeric_limits<double>::infinity();
    count = 0u;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_ERR_INVAL);
    CORD_TEST_CHECK(count == 1u);
    CORD_TEST_CHECK(actual == CORD_ACT_MODE_DISABLE);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x0000u);

    /* 缓冲不足/空参。 */
    count = 0u;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 0u, &count, &actual) == CORD_ERR_RANGE);
    CORD_TEST_CHECK(act->tx_encode(nullptr, &cmd, &f, 1u, &count, &actual) == CORD_ERR_INVAL);

    base->destroy_pair(p.rx, p.tx, p.ro);
}

void test_cia402_init_sequence_and_fault_clear() {
    const cord_hal_drv_base_ops_t* base = cord_drv_cia402_base_ops();
    const cord_hal_actuator_ops_t* act = cord_drv_cia402_actuator_ops();
    cord_cia402_cfg_t cfg = make_cia_cfg();
    PairCtx p{};
    if (!register_pair(base, &cfg, p)) {
        return;
    }

    cord_hal_frame_t f{};
    uint32_t count = 0u;
    uint32_t should_send = 0u;
    cord_hal_rx_hint_t hint{};

    CORD_TEST_CHECK(act->tx_init_step(p.tx, &hint, 1000u, &f, 1u, &count, &should_send) == CORD_OK);
    CORD_TEST_CHECK(count == 1u && should_send == 1u);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x0006u);
    CORD_TEST_CHECK(f.stamp_mono_ns == 1000u);

    CORD_TEST_CHECK(act->tx_init_step(p.tx, &hint, 2000u, &f, 1u, &count, &should_send) == CORD_OK);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x0007u);
    CORD_TEST_CHECK(f.stamp_mono_ns == 2000u);

    CORD_TEST_CHECK(act->tx_init_step(p.tx, &hint, 3000u, &f, 1u, &count, &should_send) == CORD_OK);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x000Fu);
    CORD_TEST_CHECK(f.stamp_mono_ns == 3000u);

    CORD_TEST_CHECK(act->tx_init_step(p.tx, &hint, 4000u, &f, 1u, &count, &should_send) == CORD_OK);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x000Fu);

    /* FAULT 态不隐式清错，只发安全失能并等待显式清错。 */
    hint.status_word = 0x0008u;
    hint.fault_code = CORD_FAULT_SAFETY_AXIS_TRIP;
    CORD_TEST_CHECK(act->tx_init_step(p.tx, &hint, 5000u, &f, 1u, &count, &should_send) == CORD_OK);
    CORD_TEST_CHECK(count == 1u && should_send == 1u);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x0000u);

    /* 显式清错两拍：0x0080 -> 0x0000。 */
    uint32_t actual = 0u;
    CORD_TEST_CHECK(act->tx_safe_disable(p.tx, &hint, 7u, &f, 1u, &count, &should_send, &actual) == CORD_OK);
    CORD_TEST_CHECK(actual == CORD_ACT_MODE_DISABLE);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x0000u);
    CORD_TEST_CHECK(f.data[2] == 8u || f.data[2] == 9u || f.data[2] == 10u);

    CORD_TEST_CHECK(act->tx_fault_clear_step(p.tx, &hint, 11u, 6000u, &f, 1u, &count, &should_send) ==
                    CORD_OK);
    CORD_TEST_CHECK(count == 1u && should_send == 1u);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x0080u);
    CORD_TEST_CHECK(f.stamp_mono_ns == 6000u);

    hint.fault_code = CORD_FAULT_NONE;
    hint.status_word = 0x0000u;
    CORD_TEST_CHECK(act->tx_fault_clear_step(p.tx, &hint, 11u, 7000u, &f, 1u, &count, &should_send) ==
                    CORD_OK);
    CORD_TEST_CHECK(count == 1u && should_send == 1u);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x0000u);

    /* 清除后无故障：一帧不发。 */
    CORD_TEST_CHECK(act->tx_fault_clear_step(p.tx, &hint, 11u, 8000u, &f, 1u, &count, &should_send) ==
                    CORD_OK);
    CORD_TEST_CHECK(count == 0u && should_send == 0u);

    /* 无故障起始请求同样一帧不发。 */
    CORD_TEST_CHECK(act->tx_fault_clear_step(p.tx, &hint, 12u, 9000u, &f, 1u, &count, &should_send) ==
                    CORD_OK);
    CORD_TEST_CHECK(count == 0u && should_send == 0u);

    /* 故障持续时异步重试再次给出 0x0080。 */
    hint.fault_code = CORD_FAULT_SAFETY_AXIS_TRIP;
    hint.status_word = 0x0008u;
    CORD_TEST_CHECK(act->tx_fault_clear_step(p.tx, &hint, 13u, 10000u, &f, 1u, &count, &should_send) ==
                    CORD_OK);
    CORD_TEST_CHECK(count == 1u && should_send == 1u);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x0080u);
    CORD_TEST_CHECK(act->tx_fault_clear_step(p.tx, &hint, 13u, 11000u, &f, 1u, &count, &should_send) ==
                    CORD_OK);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x0000u);

    /* 非零位置使能同步 rx_hint->mech_pos，失能后重新使能必须从 0x0006 重走状态机。 */
    cord_hal_rx_hint_t pos_hint{};
    pos_hint.mech_pos = 1.5;
    pos_hint.status_word = 0x0040u;
    CORD_TEST_CHECK(act->tx_safe_disable(p.tx, &pos_hint, 1u, &f, 1u, &count, &should_send, &actual) == CORD_OK);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x0000u);

    pos_hint.mech_pos = 1.75;
    pos_hint.status_word = 0x0040u;
    CORD_TEST_CHECK(act->tx_init_step(p.tx, &pos_hint, 12000u, &f, 1u, &count, &should_send) == CORD_OK);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x0006u);
    CORD_TEST_CHECK(get_i32_le(&f.data[4]) == 1750);

    pos_hint.status_word = 0x0021u;
    CORD_TEST_CHECK(act->tx_init_step(p.tx, &pos_hint, 13000u, &f, 1u, &count, &should_send) == CORD_OK);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x0007u);
    CORD_TEST_CHECK(get_i32_le(&f.data[4]) == 1750);

    pos_hint.status_word = 0x0023u;
    CORD_TEST_CHECK(act->tx_init_step(p.tx, &pos_hint, 14000u, &f, 1u, &count, &should_send) == CORD_OK);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x000Fu);
    CORD_TEST_CHECK(get_i32_le(&f.data[4]) == 1750);

    /* 无 status_word 的开环重使能：失能后也必须从 0x0006 重走，不能直接发 0x000F。 */
    cord_hal_mech_cmd_t dis_cmd{};
    dis_cmd.mode = CORD_ACT_MODE_DISABLE;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &dis_cmd, &f, 1u, &count, &actual) == CORD_OK);
    cord_hal_rx_hint_t zero_sw_hint{};
    zero_sw_hint.mech_pos = -0.5;
    CORD_TEST_CHECK(act->tx_init_step(p.tx, &zero_sw_hint, 15000u, &f, 1u, &count, &should_send) == CORD_OK);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x0006u);
    CORD_TEST_CHECK(get_i32_le(&f.data[4]) == -500);

    base->destroy_pair(p.rx, p.tx, p.ro);

    /* 不支持 CST 时，supported_modes_mask 不应声明 MIT，cap_flags 不应声明 SW_MIT_FALLBACK。 */
    cord_cia402_cfg_t no_cst_cfg = make_cia_cfg();
    no_cst_cfg.supports_cst = 0u;
    PairCtx p2{};
    if (register_pair(base, &no_cst_cfg, p2)) {
        cord_hal_drv_caps_t caps2{};
        CORD_TEST_CHECK(base->get_caps(p2.ro, &caps2) == CORD_OK);
        CORD_TEST_CHECK((caps2.supported_modes_mask & (1u << CORD_ACT_MODE_MIT)) == 0u);
        CORD_TEST_CHECK((caps2.cap_flags & CORD_HAL_DRV_CAP_SW_MIT_FALLBACK) == 0u);
        base->destroy_pair(p2.rx, p2.tx, p2.ro);
    }
}

void test_cia402_safe_disable_and_lookup() {
    const cord_hal_drv_base_ops_t* base = cord_drv_cia402_base_ops();
    const cord_hal_actuator_ops_t* act = cord_drv_cia402_actuator_ops();
    cord_cia402_cfg_t cfg = make_cia_cfg();
    PairCtx p{};
    if (!register_pair(base, &cfg, p)) {
        return;
    }

    cord_hal_mech_cmd_t cmd{};
    cmd.mode = CORD_ACT_MODE_CSP;
    cmd.q_des = 1.25;
    cmd.dq_des = 0.0;
    cmd.tau_ff = 0.0;
    cord_hal_frame_t f{};
    uint32_t count = 0u;
    uint32_t actual = 0u;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_OK);

    cord_hal_rx_hint_t hint{};
    hint.mech_pos = 0.5;
    hint.status_word = 0x0027u;
    uint32_t should_send = 0u;
    CORD_TEST_CHECK(act->tx_safe_disable(p.tx, &hint, 1u, &f, 1u, &count, &should_send, &actual) == CORD_OK);
    CORD_TEST_CHECK(count == 1u && should_send == 1u);
    CORD_TEST_CHECK(actual == CORD_ACT_MODE_DISABLE);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x0000u);
    CORD_TEST_CHECK(f.data[2] == 8u);
    CORD_TEST_CHECK(get_i32_le(&f.data[4]) == 500);
    CORD_TEST_CHECK(get_i32_le(&f.data[8]) == 0);
    CORD_TEST_CHECK(get_i16_le(&f.data[12]) == 0);

    /* rx_hint 空时沿用上次目标位置，不清零。 */
    CORD_TEST_CHECK(act->tx_safe_disable(p.tx, nullptr, 2u, &f, 1u, &count, &should_send, &actual) ==
                    CORD_OK);
    CORD_TEST_CHECK(get_i32_le(&f.data[4]) == 500);

    static const uint32_t codes[] = {0x2310u, 0x3210u, 0x3220u, 0x4210u, 0x7300u, 0x8611u};
    for (size_t i = 0; i < sizeof(codes) / sizeof(codes[0]); ++i) {
        cord_hal_vendor_err_t info{};
        CORD_TEST_CHECK(base->lookup_vendor_error(p.ro, codes[i], &info) == CORD_OK);
        CORD_TEST_CHECK(info.raw_code == codes[i]);
        CORD_TEST_CHECK(info.fault_code == CORD_FAULT_SAFETY_AXIS_TRIP);
        CORD_TEST_CHECK(info.severity == 3u);
        CORD_TEST_CHECK(info.text[0] != '\0');
    }
    cord_hal_vendor_err_t info{};
    CORD_TEST_CHECK(base->lookup_vendor_error(p.ro, 0x8130u, &info) == CORD_OK);
    CORD_TEST_CHECK(info.fault_code == CORD_FAULT_DRV_OFFLINE);
    CORD_TEST_CHECK(base->lookup_vendor_error(p.ro, 0x5441u, &info) == CORD_OK);
    CORD_TEST_CHECK(info.fault_code == CORD_FAULT_SAFETY_HW_ESTOP);
    CORD_TEST_CHECK(info.severity == 4u);
    CORD_TEST_CHECK(base->lookup_vendor_error(p.ro, 0x1234u, &info) == CORD_OK);
    CORD_TEST_CHECK(info.raw_code == 0x1234u);
    CORD_TEST_CHECK(info.fault_code == CORD_FAULT_DRV_VENDOR_UNMAPPED);
    CORD_TEST_CHECK(info.text[0] != '\0');
    CORD_TEST_CHECK(base->lookup_vendor_error(p.ro, 0u, &info) == CORD_OK);
    CORD_TEST_CHECK(info.fault_code == CORD_FAULT_NONE);
    CORD_TEST_CHECK(base->lookup_vendor_error(p.ro, 0x2310u, nullptr) == CORD_ERR_INVAL);

    base->destroy_pair(p.rx, p.tx, p.ro);
}

void test_cia402_bind_pdo() {
    const cord_hal_drv_base_ops_t* base = cord_drv_cia402_base_ops();
    const cord_hal_actuator_ops_t* act = cord_drv_cia402_actuator_ops();
    cord_cia402_cfg_t cfg = make_cia_cfg();
    PairCtx p{};
    if (!register_pair(base, &cfg, p)) {
        return;
    }

    cord_cia402_pdo_entry_t entries[] = {
        {0u, 0x6040u, 0u, 16u, 0u, 0u, 0u},  {0u, 0x6060u, 0u, 8u, 0u, 0u, 2u},
        {0u, 0x607Au, 0u, 32u, 0u, 0u, 6u},  {0u, 0x60FFu, 0u, 32u, 0u, 0u, 10u},
        {0u, 0x6071u, 0u, 16u, 0u, 0u, 14u}, {0u, 0x6041u, 0u, 16u, 0u, 1u, 0u},
        {0u, 0x6061u, 0u, 8u, 0u, 1u, 2u},   {0u, 0x603Fu, 0u, 16u, 0u, 1u, 4u},
        {0u, 0x6064u, 0u, 32u, 0u, 1u, 6u},  {0u, 0x606Cu, 0u, 32u, 0u, 1u, 10u},
        {0u, 0x6077u, 0u, 16u, 0u, 1u, 14u}, {0u, 0x6079u, 0u, 16u, 0u, 1u, 16u},
    };
    cord_hal_pdo_map_t map{};
    map.struct_size = sizeof(cord_hal_pdo_map_t);
    map.entry_count = static_cast<uint32_t>(sizeof(entries) / sizeof(entries[0]));
    map.domain_offset = 0u;
    map.entries = entries;
    CORD_TEST_CHECK(base->bind_pdo(p.rx, p.tx, &map) == CORD_OK);

    cord_hal_mech_cmd_t cmd{};
    cmd.mode = CORD_ACT_MODE_CSP;
    cmd.q_des = 0.5;
    cmd.dq_des = 1.0;
    cmd.tau_ff = 2.0;
    cord_hal_frame_t f{};
    uint32_t count = 0u;
    uint32_t actual = 0u;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_OK);
    CORD_TEST_CHECK(f.len == 24u);
    CORD_TEST_CHECK(get_u16_le(&f.data[0]) == 0x000Fu);
    CORD_TEST_CHECK(f.data[2] == 8u);
    CORD_TEST_CHECK(get_i32_le(&f.data[6]) == 500);
    CORD_TEST_CHECK(get_i32_le(&f.data[10]) == 2000);
    CORD_TEST_CHECK(get_i16_le(&f.data[14]) == 100);

    cord_hal_frame_t in{};
    in.len = 24u;
    in.stamp_mono_ns = 777ULL;
    put_u16_le(&in.data[0], 0x0027u);
    in.data[2] = 8u;
    put_u16_le(&in.data[4], 0u);
    put_i32_le(&in.data[6], 1500);
    put_i32_le(&in.data[10], -2000);
    put_i16_le(&in.data[14], 100);
    put_u16_le(&in.data[16], 24000u);
    put_i16_le(&in.data[20], 300);

    cord_hal_mech_state_t st{};
    uint32_t flags = 0u;
    CORD_TEST_CHECK(act->rx_decode(p.rx, &in, &st, &flags) == CORD_OK);
    CORD_TEST_CHECK(flags == CORD_RX_F_COMMIT);
    CORD_TEST_CHECK(almost_eq(st.q_mech, 1.5, kEpsTight));
    CORD_TEST_CHECK(almost_eq(st.dq_mech, -1.0, kEpsTight));
    CORD_TEST_CHECK(almost_eq(st.tau_mech, 2.0, kEpsTight));
    CORD_TEST_CHECK(almost_eq(static_cast<double>(st.bus_voltage_v), 24.0, 1e-5));
    CORD_TEST_CHECK(almost_eq(static_cast<double>(st.motor_temp_c), 30.0, 1e-5));

    /* 空 map / 空指针为无覆盖成功。 */
    CORD_TEST_CHECK(base->bind_pdo(p.rx, p.tx, nullptr) == CORD_OK);
    cord_hal_pdo_map_t empty_map{};
    empty_map.struct_size = sizeof(cord_hal_pdo_map_t);
    CORD_TEST_CHECK(base->bind_pdo(p.rx, p.tx, &empty_map) == CORD_OK);

    /* 越界偏移拒绝。 */
    cord_cia402_pdo_entry_t bad_entry = {0u, 0x607Au, 0u, 32u, 0u, 0u, 22u};
    cord_hal_pdo_map_t bad_map{};
    bad_map.struct_size = sizeof(cord_hal_pdo_map_t);
    bad_map.entry_count = 1u;
    bad_map.entries = &bad_entry;
    CORD_TEST_CHECK(base->bind_pdo(p.rx, p.tx, &bad_map) == CORD_ERR_RANGE);

    base->destroy_pair(p.rx, p.tx, p.ro);
}

void test_cia402_pool() {
    const cord_hal_drv_base_ops_t* base = cord_drv_cia402_base_ops();
    cord_cia402_cfg_t cfg = make_cia_cfg();
    PairCtx pairs[CORD_ACTUATOR_MAX_INSTANCES];
    bool active[CORD_ACTUATOR_MAX_INSTANCES];
    for (uint32_t i = 0u; i < CORD_ACTUATOR_MAX_INSTANCES; ++i) {
        active[i] = register_pair(base, &cfg, pairs[i]);
        CORD_TEST_CHECK(pairs[i].rx != pairs[i].tx);
    }
    void* extra_rx = nullptr;
    void* extra_tx = nullptr;
    const void* extra_ro = nullptr;
    CORD_TEST_CHECK(base->create_pair(&cfg, &extra_rx, &extra_tx, &extra_ro) == CORD_ERR_POOL_EXHAUSTED);

    /* 释放两个槽位并验证可复用。 */
    base->destroy_pair(pairs[17u].rx, pairs[17u].tx, pairs[17u].ro);
    active[17u] = false;
    base->destroy_pair(pairs[40u].rx, pairs[40u].tx, pairs[40u].ro);
    active[40u] = false;

    PairCtx reused{};
    CORD_TEST_CHECK(register_pair(base, &cfg, reused));
    CORD_TEST_CHECK(reused.rx == pairs[17u].rx || reused.rx == pairs[40u].rx);
    CORD_TEST_CHECK(reused.tx != reused.rx);
    base->destroy_pair(reused.rx, reused.tx, reused.ro);

    for (uint32_t i = 0u; i < CORD_ACTUATOR_MAX_INSTANCES; ++i) {
        if (active[i]) {
            base->destroy_pair(pairs[i].rx, pairs[i].tx, pairs[i].ro);
        }
    }

    /* 全部释放后仍可再次创建。 */
    PairCtx fresh{};
    CORD_TEST_CHECK(register_pair(base, &cfg, fresh));
    base->destroy_pair(fresh.rx, fresh.tx, fresh.ro);
}

void test_mit_caps_and_magic_frames() {
    const cord_hal_drv_base_ops_t* base = cord_drv_mit_can_base_ops();
    const cord_hal_actuator_ops_t* act = cord_drv_mit_can_actuator_ops();
    cord_mit_can_cfg_t cfg = make_mit_cfg();
    CORD_TEST_CHECK(cfg.p_min == -12.5 && cfg.p_max == 12.5);
    CORD_TEST_CHECK(cfg.v_min == -30.0 && cfg.v_max == 30.0);
    CORD_TEST_CHECK(cfg.kp_min == 0.0 && cfg.kp_max == 500.0);
    CORD_TEST_CHECK(cfg.kd_min == 0.0 && cfg.kd_max == 5.0);
    CORD_TEST_CHECK(cfg.t_min == -18.0 && cfg.t_max == 18.0);

    PairCtx p{};
    if (!register_pair(base, &cfg, p)) {
        return;
    }
    CORD_TEST_CHECK(p.rx != p.tx);
    CORD_TEST_CHECK(p.rx != p.ro && p.tx != p.ro);

    cord_hal_drv_caps_t caps{};
    CORD_TEST_CHECK(base->get_caps(p.ro, &caps) == CORD_OK);
    const uint32_t want_caps = CORD_HAL_DRV_CAP_POLL_ON_DISABLE | CORD_HAL_DRV_CAP_FAULT_CLEAR_ON_ENABLE |
                               CORD_HAL_DRV_CAP_SW_MIT_FALLBACK;
    CORD_TEST_CHECK((caps.cap_flags & want_caps) == want_caps);
    CORD_TEST_CHECK((caps.native_modes_mask & (1u << CORD_ACT_MODE_MIT)) != 0u);
    CORD_TEST_CHECK((caps.native_modes_mask & (1u << CORD_ACT_MODE_HOLD)) != 0u);
    CORD_TEST_CHECK((caps.native_modes_mask & (1u << CORD_ACT_MODE_DISABLE)) != 0u);
    CORD_TEST_CHECK(caps.default_offline_timeout_ms == 50u);
    CORD_TEST_CHECK(caps.default_enable_grace_ms == 200u);

    cord_hal_frame_t f{};
    uint32_t count = 0u;
    uint32_t should_send = 0u;
    uint32_t actual = 0u;

    cord_hal_mech_cmd_t cmd{};
    cmd.mode = CORD_ACT_MODE_DISABLE;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_OK);
    CORD_TEST_CHECK(count == 1u && actual == CORD_ACT_MODE_DISABLE);
    CORD_TEST_CHECK(f.len == 8u && f.id == cfg.can_id);
    for (uint32_t i = 0u; i < 7u; ++i) {
        CORD_TEST_CHECK(f.data[i] == 0xFFu);
    }
    CORD_TEST_CHECK(f.data[7] == 0xFDu);

    cord_hal_rx_hint_t hint{};
    CORD_TEST_CHECK(act->tx_init_step(p.tx, &hint, 100u, &f, 1u, &count, &should_send) == CORD_OK);
    CORD_TEST_CHECK(count == 1u && should_send == 1u);
    CORD_TEST_CHECK(f.data[7] == 0xFCu && f.len == 8u);
    for (uint32_t i = 0u; i < 7u; ++i) {
        CORD_TEST_CHECK(f.data[i] == 0xFFu);
    }

    CORD_TEST_CHECK(act->tx_safe_disable(p.tx, &hint, 2u, &f, 1u, &count, &should_send, &actual) == CORD_OK);
    CORD_TEST_CHECK(count == 1u && should_send == 1u);
    CORD_TEST_CHECK(actual == CORD_ACT_MODE_DISABLE);
    CORD_TEST_CHECK(f.data[7] == 0xFDu);

    CORD_TEST_CHECK(act->tx_fault_clear_step(p.tx, &hint, 1u, 200u, &f, 1u, &count, &should_send) == CORD_OK);
    CORD_TEST_CHECK(count == 1u && should_send == 1u);
    CORD_TEST_CHECK(f.data[7] == 0xFBu);

    base->destroy_pair(p.rx, p.tx, p.ro);
}

void test_mit_pack_roundtrip_and_saturation() {
    const cord_hal_drv_base_ops_t* base = cord_drv_mit_can_base_ops();
    const cord_hal_actuator_ops_t* act = cord_drv_mit_can_actuator_ops();
    cord_mit_can_cfg_t cfg = make_mit_cfg();
    PairCtx p{};
    if (!register_pair(base, &cfg, p)) {
        return;
    }

    cord_hal_mech_cmd_t cmd{};
    cmd.mode = CORD_ACT_MODE_MIT;
    cmd.q_des = 1.234;
    cmd.dq_des = -2.345;
    cmd.kp = 123.4;
    cmd.kd = 1.234;
    cmd.tau_ff = 3.21;
    cmd.torque_limit = 18.0;
    cord_hal_frame_t f{};
    uint32_t count = 0u;
    uint32_t actual = 0u;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_OK);
    CORD_TEST_CHECK(count == 1u);
    CORD_TEST_CHECK(actual == CORD_ACT_MODE_MIT);
    CORD_TEST_CHECK(f.len == 8u && f.id == cfg.can_id);

    uint32_t rp = 0u;
    uint32_t rv = 0u;
    uint32_t rkp = 0u;
    uint32_t rkd = 0u;
    uint32_t rt = 0u;
    unpack_mit_cmd(f.data, rp, rv, rkp, rkd, rt);
    CORD_TEST_CHECK(almost_eq(decode_mit_field(rp, cfg.p_min, cfg.p_max, 16u), cmd.q_des, 25.0 / 65535.0));
    CORD_TEST_CHECK(almost_eq(decode_mit_field(rv, cfg.v_min, cfg.v_max, 12u), cmd.dq_des, 60.0 / 4095.0));
    CORD_TEST_CHECK(almost_eq(decode_mit_field(rkp, cfg.kp_min, cfg.kp_max, 12u), cmd.kp, 500.0 / 4095.0));
    CORD_TEST_CHECK(almost_eq(decode_mit_field(rkd, cfg.kd_min, cfg.kd_max, 12u), cmd.kd, 5.0 / 4095.0));
    CORD_TEST_CHECK(almost_eq(decode_mit_field(rt, cfg.t_min, cfg.t_max, 12u), cmd.tau_ff, 36.0 / 4095.0));

    /* 超界饱和绝不回绕。 */
    cmd.q_des = 1.0e12;
    cmd.dq_des = -1.0e12;
    cmd.kp = 1.0e12;
    cmd.kd = 1.0e12;
    cmd.tau_ff = -1.0e12;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_OK);
    unpack_mit_cmd(f.data, rp, rv, rkp, rkd, rt);
    CORD_TEST_CHECK(rp == 65535u);
    CORD_TEST_CHECK(rv == 0u);
    CORD_TEST_CHECK(rkp == 4095u);
    CORD_TEST_CHECK(rkd == 4095u);
    CORD_TEST_CHECK(rt == 0u);

    cmd.q_des = -1.0e12;
    cmd.dq_des = 1.0e12;
    cmd.kp = -1.0e12;
    cmd.kd = -1.0e12;
    cmd.tau_ff = 1.0e12;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_OK);
    unpack_mit_cmd(f.data, rp, rv, rkp, rkd, rt);
    CORD_TEST_CHECK(rp == 0u);
    CORD_TEST_CHECK(rv == 4095u);
    CORD_TEST_CHECK(rkp == 0u);
    CORD_TEST_CHECK(rkd == 0u);
    CORD_TEST_CHECK(rt == 4095u);

    /* CST：纯力矩帧，增益清零。 */
    cmd = cord_hal_mech_cmd_t{};
    cmd.mode = CORD_ACT_MODE_CST;
    cmd.q_des = 0.25;
    cmd.tau_ff = 5.0;
    cmd.kp = 1.0e9;
    cmd.kd = 1.0e9;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_OK);
    CORD_TEST_CHECK(actual == CORD_ACT_MODE_MIT);
    unpack_mit_cmd(f.data, rp, rv, rkp, rkd, rt);
    CORD_TEST_CHECK(rkp == 0u);
    CORD_TEST_CHECK(rkd == 0u);
    CORD_TEST_CHECK(almost_eq(decode_mit_field(rv, cfg.v_min, cfg.v_max, 12u), 0.0, 60.0 / 4095.0));
    CORD_TEST_CHECK(almost_eq(decode_mit_field(rt, cfg.t_min, cfg.t_max, 12u), 5.0, 36.0 / 4095.0));

    /* HOLD：保留位置锚点并沿用最近有效 MIT 增益。 */
    cmd = cord_hal_mech_cmd_t{};
    cmd.mode = CORD_ACT_MODE_MIT;
    cmd.q_des = 0.0;
    cmd.kp = 100.0;
    cmd.kd = 2.0;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_OK);
    cmd = cord_hal_mech_cmd_t{};
    cmd.mode = CORD_ACT_MODE_HOLD;
    cmd.q_des = 0.5;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_OK);
    unpack_mit_cmd(f.data, rp, rv, rkp, rkd, rt);
    CORD_TEST_CHECK(almost_eq(decode_mit_field(rp, cfg.p_min, cfg.p_max, 16u), 0.5, 25.0 / 65535.0));
    CORD_TEST_CHECK(almost_eq(decode_mit_field(rv, cfg.v_min, cfg.v_max, 12u), 0.0, 60.0 / 4095.0));
    CORD_TEST_CHECK(almost_eq(decode_mit_field(rkp, cfg.kp_min, cfg.kp_max, 12u), 100.0, 500.0 / 4095.0));
    CORD_TEST_CHECK(almost_eq(decode_mit_field(rkd, cfg.kd_min, cfg.kd_max, 12u), 2.0, 5.0 / 4095.0));
    CORD_TEST_CHECK(almost_eq(decode_mit_field(rt, cfg.t_min, cfg.t_max, 12u), 0.0, 36.0 / 4095.0));

    /* NaN/Inf 拒帧 -> 失能魔数帧。 */
    cmd = cord_hal_mech_cmd_t{};
    cmd.mode = CORD_ACT_MODE_MIT;
    cmd.q_des = std::numeric_limits<double>::quiet_NaN();
    count = 0u;
    actual = 999u;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_ERR_INVAL);
    CORD_TEST_CHECK(count == 1u && actual == CORD_ACT_MODE_DISABLE);
    CORD_TEST_CHECK(f.data[7] == 0xFDu && f.len == 8u);
    for (uint32_t i = 0u; i < 7u; ++i) {
        CORD_TEST_CHECK(f.data[i] == 0xFFu);
    }
    cmd.q_des = 0.0;
    cmd.tau_ff = std::numeric_limits<double>::infinity();
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_ERR_INVAL);
    CORD_TEST_CHECK(f.data[7] == 0xFDu);

    /* 不支持模式 -> UNSUPPORTED 且发失能帧。 */
    cmd = cord_hal_mech_cmd_t{};
    cmd.mode = CORD_ACT_MODE_CSP;
    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 1u, &count, &actual) == CORD_ERR_UNSUPPORTED);
    CORD_TEST_CHECK(count == 1u && actual == CORD_ACT_MODE_DISABLE);
    CORD_TEST_CHECK(f.data[7] == 0xFDu);

    CORD_TEST_CHECK(act->tx_encode(p.tx, &cmd, &f, 0u, &count, &actual) == CORD_ERR_RANGE);

    base->destroy_pair(p.rx, p.tx, p.ro);
}

void test_mit_rx_decode_and_lookup() {
    const cord_hal_drv_base_ops_t* base = cord_drv_mit_can_base_ops();
    const cord_hal_actuator_ops_t* act = cord_drv_mit_can_actuator_ops();
    cord_mit_can_cfg_t cfg = make_mit_cfg();
    PairCtx p{};
    if (!register_pair(base, &cfg, p)) {
        return;
    }

    const uint32_t pos_raw = 46000u;
    const uint32_t vel_raw = 2500u;
    const uint32_t tau_raw = 1000u;
    cord_hal_frame_t in{};
    in.id = cfg.feedback_id;
    in.len = 8u;
    in.stamp_mono_ns = 555ULL;
    in.data[0] = 0x07u;
    in.data[1] = static_cast<uint8_t>((pos_raw >> 8) & 0xFFu);
    in.data[2] = static_cast<uint8_t>(pos_raw & 0xFFu);
    in.data[3] = static_cast<uint8_t>((vel_raw >> 4) & 0xFFu);
    in.data[4] = static_cast<uint8_t>(((vel_raw & 0x0Fu) << 4) | ((tau_raw >> 8) & 0x0Fu));
    in.data[5] = static_cast<uint8_t>(tau_raw & 0xFFu);
    in.data[6] = static_cast<uint8_t>(45);
    in.data[7] = 0u;

    cord_hal_mech_state_t st{};
    uint32_t flags = 0u;
    CORD_TEST_CHECK(act->rx_decode(p.rx, &in, &st, &flags) == CORD_OK);
    CORD_TEST_CHECK(flags == CORD_RX_F_COMMIT);
    CORD_TEST_CHECK(st.stamp_mono_ns == 555ULL);
    CORD_TEST_CHECK(almost_eq(st.q_mech, decode_mit_field(pos_raw, cfg.p_min, cfg.p_max, 16u), kEpsTight));
    CORD_TEST_CHECK(almost_eq(st.dq_mech, decode_mit_field(vel_raw, cfg.v_min, cfg.v_max, 12u), kEpsTight));
    CORD_TEST_CHECK(almost_eq(st.tau_mech, decode_mit_field(tau_raw, cfg.t_min, cfg.t_max, 12u), kEpsTight));
    CORD_TEST_CHECK(st.status_word == 7u);
    CORD_TEST_CHECK(st.mode_actual == CORD_ACT_MODE_MIT);
    CORD_TEST_CHECK(st.fault_code == CORD_FAULT_NONE);
    CORD_TEST_CHECK(st.vendor_error == 0u);
    CORD_TEST_CHECK(almost_eq(static_cast<double>(st.motor_temp_c), 45.0, 1e-5));
    uint32_t actual_mode = 0u;
    CORD_TEST_CHECK(act->rx_actual_mode(p.rx, &actual_mode) == CORD_OK);
    CORD_TEST_CHECK(actual_mode == CORD_ACT_MODE_MIT);

    /* 6B 反馈帧：无温度/错误码。 */
    cord_hal_frame_t six = in;
    six.len = 6u;
    CORD_TEST_CHECK(act->rx_decode(p.rx, &six, &st, &flags) == CORD_OK);
    CORD_TEST_CHECK(almost_eq(static_cast<double>(st.motor_temp_c), 0.0, 1e-6));
    CORD_TEST_CHECK(st.vendor_error == 0u);
    CORD_TEST_CHECK(st.fault_code == CORD_FAULT_NONE);

    /* 反馈错误码映射。 */
    in.data[7] = 3u;
    CORD_TEST_CHECK(act->rx_decode(p.rx, &in, &st, &flags) == CORD_OK);
    CORD_TEST_CHECK(st.vendor_error == 3u);
    CORD_TEST_CHECK(st.fault_code == CORD_FAULT_SAFETY_AXIS_TRIP);
    in.data[7] = 7u;
    CORD_TEST_CHECK(act->rx_decode(p.rx, &in, &st, &flags) == CORD_OK);
    CORD_TEST_CHECK(st.fault_code == CORD_FAULT_DRV_OFFLINE);
    in.data[7] = 0xEEu;
    CORD_TEST_CHECK(act->rx_decode(p.rx, &in, &st, &flags) == CORD_OK);
    CORD_TEST_CHECK(st.vendor_error == 0xEEu);
    CORD_TEST_CHECK(st.fault_code == CORD_FAULT_DRV_VENDOR_UNMAPPED);

    /* ID 过滤与短帧。 */
    cord_hal_frame_t wrong_id = in;
    wrong_id.id = cfg.feedback_id + 1u;
    flags = 0xFFu;
    CORD_TEST_CHECK(act->rx_decode(p.rx, &wrong_id, &st, &flags) == CORD_ERR_INVAL);
    CORD_TEST_CHECK(flags == 0u);
    cord_hal_frame_t short_frame = in;
    short_frame.len = 5u;
    CORD_TEST_CHECK(act->rx_decode(p.rx, &short_frame, &st, &flags) == CORD_ERR_RANGE);
    CORD_TEST_CHECK(act->rx_decode(p.rx, nullptr, &st, &flags) == CORD_ERR_INVAL);
    CORD_TEST_CHECK(act->rx_actual_mode(p.rx, nullptr) == CORD_ERR_INVAL);

    /* 厂商标错查表。 */
    static const uint32_t hit_codes[] = {1u, 2u, 3u, 4u, 5u, 6u};
    for (size_t i = 0; i < sizeof(hit_codes) / sizeof(hit_codes[0]); ++i) {
        cord_hal_vendor_err_t info{};
        CORD_TEST_CHECK(base->lookup_vendor_error(p.ro, hit_codes[i], &info) == CORD_OK);
        CORD_TEST_CHECK(info.raw_code == hit_codes[i]);
        CORD_TEST_CHECK(info.fault_code == CORD_FAULT_SAFETY_AXIS_TRIP);
        CORD_TEST_CHECK(info.text[0] != '\0');
    }
    cord_hal_vendor_err_t info{};
    CORD_TEST_CHECK(base->lookup_vendor_error(p.ro, 7u, &info) == CORD_OK);
    CORD_TEST_CHECK(info.fault_code == CORD_FAULT_DRV_OFFLINE);
    CORD_TEST_CHECK(base->lookup_vendor_error(p.ro, 9u, &info) == CORD_OK);
    CORD_TEST_CHECK(info.fault_code == CORD_FAULT_SAFETY_HW_ESTOP);
    CORD_TEST_CHECK(base->lookup_vendor_error(p.ro, 0xEEu, &info) == CORD_OK);
    CORD_TEST_CHECK(info.fault_code == CORD_FAULT_DRV_VENDOR_UNMAPPED);
    CORD_TEST_CHECK(base->lookup_vendor_error(p.ro, 0u, &info) == CORD_OK);
    CORD_TEST_CHECK(info.fault_code == CORD_FAULT_NONE);
    CORD_TEST_CHECK(base->lookup_vendor_error(p.ro, 1u, nullptr) == CORD_ERR_INVAL);

    /* bind_pdo 对 CAN 驱动为无覆盖成功，并校验 map 头。 */
    CORD_TEST_CHECK(base->bind_pdo(p.rx, p.tx, nullptr) == CORD_OK);
    cord_hal_pdo_map_t bad_map{};
    bad_map.struct_size = 1u;
    CORD_TEST_CHECK(base->bind_pdo(p.rx, p.tx, &bad_map) == CORD_ERR_INVAL);

    base->destroy_pair(p.rx, p.tx, p.ro);
}

void test_mit_pool() {
    const cord_hal_drv_base_ops_t* base = cord_drv_mit_can_base_ops();
    cord_mit_can_cfg_t cfg = make_mit_cfg();
    PairCtx pairs[CORD_ACTUATOR_MAX_INSTANCES];
    bool active[CORD_ACTUATOR_MAX_INSTANCES];
    for (uint32_t i = 0u; i < CORD_ACTUATOR_MAX_INSTANCES; ++i) {
        active[i] = register_pair(base, &cfg, pairs[i]);
        CORD_TEST_CHECK(pairs[i].rx != pairs[i].tx);
    }
    void* extra_rx = nullptr;
    void* extra_tx = nullptr;
    const void* extra_ro = nullptr;
    CORD_TEST_CHECK(base->create_pair(&cfg, &extra_rx, &extra_tx, &extra_ro) == CORD_ERR_POOL_EXHAUSTED);

    base->destroy_pair(pairs[5u].rx, pairs[5u].tx, pairs[5u].ro);
    active[5u] = false;
    PairCtx reused{};
    CORD_TEST_CHECK(register_pair(base, &cfg, reused));
    CORD_TEST_CHECK(reused.rx == pairs[5u].rx);
    base->destroy_pair(reused.rx, reused.tx, reused.ro);

    for (uint32_t i = 0u; i < CORD_ACTUATOR_MAX_INSTANCES; ++i) {
        if (active[i]) {
            base->destroy_pair(pairs[i].rx, pairs[i].tx, pairs[i].ro);
        }
    }

    PairCtx fresh{};
    CORD_TEST_CHECK(register_pair(base, &cfg, fresh));
    base->destroy_pair(fresh.rx, fresh.tx, fresh.ro);
}

void test_invalid_cfg() {
    const cord_hal_drv_base_ops_t* cia = cord_drv_cia402_base_ops();
    cord_cia402_cfg_t ccfg = make_cia_cfg();
    ccfg.counts_per_rad = 0.0;
    PairCtx p{};
    void* rx = nullptr;
    void* tx = nullptr;
    const void* ro = nullptr;
    CORD_TEST_CHECK(cia->create_pair(&ccfg, &rx, &tx, &ro) == CORD_ERR_INVAL);
    ccfg = make_cia_cfg();
    ccfg.rxpdo.frame_bytes = 8u;
    CORD_TEST_CHECK(cia->create_pair(&ccfg, &rx, &tx, &ro) == CORD_ERR_INVAL);
    CORD_TEST_CHECK(cia->create_pair(nullptr, &rx, &tx, &ro) == CORD_ERR_INVAL);
    CORD_TEST_CHECK(cia->create_pair(&ccfg, nullptr, &tx, &ro) == CORD_ERR_INVAL);
    (void)p;

    const cord_hal_drv_base_ops_t* mit = cord_drv_mit_can_base_ops();
    cord_mit_can_cfg_t mcfg = make_mit_cfg();
    mcfg.p_min = 1.0;
    mcfg.p_max = 1.0;
    CORD_TEST_CHECK(mit->create_pair(&mcfg, &rx, &tx, &ro) == CORD_ERR_INVAL);
    mcfg = make_mit_cfg();
    mcfg.t_min = 2.0;
    mcfg.t_max = -2.0;
    CORD_TEST_CHECK(mit->create_pair(&mcfg, &rx, &tx, &ro) == CORD_ERR_INVAL);
    CORD_TEST_CHECK(mit->create_pair(nullptr, &rx, &tx, &ro) == CORD_ERR_INVAL);
}

}  // namespace

int main() {
    test_registry();
    test_cia402_caps_and_isolation();
    test_cia402_rx_decode_and_status();
    test_cia402_tx_encode_and_roundtrip();
    test_cia402_init_sequence_and_fault_clear();
    test_cia402_safe_disable_and_lookup();
    test_cia402_bind_pdo();
    test_cia402_pool();
    test_mit_caps_and_magic_frames();
    test_mit_pack_roundtrip_and_saturation();
    test_mit_rx_decode_and_lookup();
    test_mit_pool();
    test_invalid_cfg();

    if (failures != 0) {
        std::fprintf(stderr, "test_actuator_drivers: %d failure(s)\n", failures);
        return 1;
    }
    std::printf("test_actuator_drivers: all checks passed\n");
    return 0;
}
