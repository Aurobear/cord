/**
 * @file test_device_core.cpp
 * @brief L1 DeviceCore 统一匹配（match_table + driver_data + 总线强约束）与静态拓扑排序单测。
 */

#include "cord/hal/device.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

int g_checks = 0;

#define CORE_CHECK(cond)                                                                           \
    do {                                                                                           \
        ++g_checks;                                                                                \
        if (!(cond)) {                                                                             \
            std::fprintf(stderr, "CHECK FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond);           \
            std::exit(1);                                                                          \
        }                                                                                          \
    } while (0)

struct FakeModelParams {
    double rated_torque_nm;
    double max_vel_rad_s;
};

constexpr FakeModelParams kModelA{45.0, 20.0};
constexpr FakeModelParams kModelB{120.0, 10.0};

const cord_hal_drv_base_ops_t kDummyBaseOps{
    CORD_HAL_ABI_VERSION,
    static_cast<uint32_t>(sizeof(cord_hal_drv_base_ops_t)),
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
};

const cord_hal_actuator_ops_t kDummyActOps{
    CORD_HAL_ABI_VERSION,
    static_cast<uint32_t>(sizeof(cord_hal_actuator_ops_t)),
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
};

const cord_hal_imu_ops_t kDummyImuOps{
    CORD_HAL_ABI_VERSION,
    static_cast<uint32_t>(sizeof(cord_hal_imu_ops_t)),
    nullptr,
};

const cord_hal_bus_ops_t kDummyBusOps{
    CORD_HAL_ABI_VERSION,
    static_cast<uint32_t>(sizeof(cord_hal_bus_ops_t)),
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
};

const cord_hal_match_id_t kCia402Matches[] = {
    {"generic,cia402-45nm", &kModelA},
    {"generic,cia402-120nm", &kModelB},
    {nullptr, nullptr},
};

const cord_hal_match_id_t kMitCanMatches[] = {
    {"generic,mit-can-motor", &kModelA},
    {nullptr, nullptr},
};

const cord_hal_match_id_t kSerialImuMatches[] = {
    {"generic,serial-imu", nullptr},
    {nullptr, nullptr},
};

void test_bus_and_driver_match() {
    cord_hal_device_core_t core{};
    cord_hal_device_core_init(&core);

    const cord_hal_bus_type_desc_t ecat_bus{
        CORD_HAL_ABI_VERSION,
        static_cast<uint32_t>(sizeof(cord_hal_bus_type_desc_t)),
        CORD_HAL_BUS_KIND_ETHERCAT,
        0u,
        "ethercat",
        &kDummyBusOps,
    };
    const cord_hal_bus_type_desc_t can_bus{
        CORD_HAL_ABI_VERSION,
        static_cast<uint32_t>(sizeof(cord_hal_bus_type_desc_t)),
        CORD_HAL_BUS_KIND_CANFD,
        0u,
        "canfd",
        &kDummyBusOps,
    };
    CORE_CHECK(cord_hal_register_bus_type(&core, &ecat_bus) == CORD_OK);
    CORE_CHECK(cord_hal_register_bus_type(&core, &can_bus) == CORD_OK);
    CORE_CHECK(cord_hal_register_bus_type(&core, &ecat_bus) == CORD_ERR_BUSY);
    CORE_CHECK(cord_hal_find_bus_type(&core, CORD_HAL_BUS_KIND_ETHERCAT) == &ecat_bus);
    CORE_CHECK(cord_hal_find_bus_type_by_name(&core, "canfd") == &can_bus);

    const cord_hal_driver_desc_t cia402_drv{
        CORD_HAL_ABI_VERSION,
        static_cast<uint32_t>(sizeof(cord_hal_driver_desc_t)),
        CORD_HAL_DEV_CLASS_ACTUATOR,
        CORD_HAL_BUS_KIND_BIT_ETHERCAT | CORD_HAL_BUS_KIND_BIT_CAN,
        "cia402_servo",
        kCia402Matches,
        &kDummyBaseOps,
        &kDummyActOps,
        nullptr,
        nullptr,
        nullptr,
        nullptr,
    };
    const cord_hal_driver_desc_t mit_drv{
        CORD_HAL_ABI_VERSION,
        static_cast<uint32_t>(sizeof(cord_hal_driver_desc_t)),
        CORD_HAL_DEV_CLASS_ACTUATOR,
        CORD_HAL_BUS_KIND_BIT_CAN | CORD_HAL_BUS_KIND_BIT_CANFD,
        "mit_can_motor",
        kMitCanMatches,
        &kDummyBaseOps,
        &kDummyActOps,
        nullptr,
        nullptr,
        nullptr,
        nullptr,
    };
    const cord_hal_driver_desc_t imu_drv{
        CORD_HAL_ABI_VERSION,
        static_cast<uint32_t>(sizeof(cord_hal_driver_desc_t)),
        CORD_HAL_DEV_CLASS_IMU,
        CORD_HAL_BUS_KIND_BIT_SERIAL,
        "serial_imu",
        kSerialImuMatches,
        &kDummyBaseOps,
        nullptr,
        &kDummyImuOps,
        nullptr,
        nullptr,
        nullptr,
    };

    CORE_CHECK(cord_hal_register_driver(&core, &cia402_drv) == CORD_OK);
    CORE_CHECK(cord_hal_register_driver(&core, &mit_drv) == CORD_OK);
    CORE_CHECK(cord_hal_register_driver(&core, &imu_drv) == CORD_OK);
    CORE_CHECK(cord_hal_register_driver(&core, &cia402_drv) == CORD_ERR_BUSY);

    /* 1. 多型号 match_table + driver_data 精确区分 */
    cord_hal_match_result_t res{};
    const cord_hal_dev_spec_t knee_spec{
        CORD_HAL_BUS_KIND_ETHERCAT,
        CORD_HAL_DEV_CLASS_ACTUATOR,
        "l_knee",
        "generic,cia402-120nm",
        nullptr,
    };
    CORE_CHECK(cord_hal_device_match(&core, &knee_spec, &res) == CORD_OK);
    CORE_CHECK(res.driver == &cia402_drv);
    CORE_CHECK(res.driver_data == &kModelB);
    CORE_CHECK(static_cast<const FakeModelParams*>(res.driver_data)->rated_torque_nm == 120.0);

    /* 2. 跨总线错配拦截：EtherCAT CiA-402 错挂到串口必须拒绝 */
    const cord_hal_dev_spec_t bad_bus_spec{
        CORD_HAL_BUS_KIND_SERIAL,
        CORD_HAL_DEV_CLASS_ACTUATOR,
        "bad_joint",
        "generic,cia402-45nm",
        nullptr,
    };
    CORE_CHECK(cord_hal_device_match(&core, &bad_bus_spec, &res) == CORD_ERR_INVAL);

    /* 3. 跨设备类错配拦截：actuator 驱动错挂到 IMU 必须拒绝 */
    const cord_hal_dev_spec_t bad_class_spec{
        CORD_HAL_BUS_KIND_ETHERCAT,
        CORD_HAL_DEV_CLASS_IMU,
        "bad_imu",
        "generic,cia402-45nm",
        nullptr,
    };
    CORE_CHECK(cord_hal_device_match(&core, &bad_class_spec, &res) == CORD_ERR_INVAL);

    /* 4. driver_override 覆盖匹配与约束核对 */
    const cord_hal_dev_spec_t override_spec{
        CORD_HAL_BUS_KIND_CAN,
        CORD_HAL_DEV_CLASS_ACTUATOR,
        "custom_joint",
        "vendor,unlisted-model",
        "mit_can_motor",
    };
    CORE_CHECK(cord_hal_device_match(&core, &override_spec, &res) == CORD_OK);
    CORE_CHECK(res.driver == &mit_drv);
    CORE_CHECK(res.driver_data == nullptr);

    const cord_hal_dev_spec_t override_bad_bus{
        CORD_HAL_BUS_KIND_SERIAL,
        CORD_HAL_DEV_CLASS_ACTUATOR,
        "custom_joint",
        "vendor,unlisted-model",
        "mit_can_motor",
    };
    CORE_CHECK(cord_hal_device_match(&core, &override_bad_bus, &res) == CORD_ERR_INVAL);

    /* 5. 未知 compatible 返回 CORD_ERR_NOENT */
    const cord_hal_dev_spec_t unknown_spec{
        CORD_HAL_BUS_KIND_CANFD,
        CORD_HAL_DEV_CLASS_ACTUATOR,
        "ghost",
        "vendor,nonexistent",
        nullptr,
    };
    CORE_CHECK(cord_hal_device_match(&core, &unknown_spec, &res) == CORD_ERR_NOENT);
}

void test_topo_sort() {
    /* 0: bus_ecat -> 1: act_l, 2: act_r -> 3: ankle_transform */
    const cord_hal_dep_edge_t edges[] = {
        {0u, 1u},
        {0u, 2u},
        {1u, 3u},
        {2u, 3u},
    };
    uint32_t order[4] = {};
    CORE_CHECK(cord_hal_topo_sort(4u, edges, 4u, order) == CORD_OK);
    CORE_CHECK(order[0] == 0u);
    CORE_CHECK(order[1] == 1u);
    CORE_CHECK(order[2] == 2u);
    CORE_CHECK(order[3] == 3u);

    /* 成环必须拒绝 */
    const cord_hal_dep_edge_t cyclic[] = {
        {0u, 1u},
        {1u, 2u},
        {2u, 0u},
    };
    CORE_CHECK(cord_hal_topo_sort(3u, cyclic, 3u, order) == CORD_ERR_INVAL);

    /* 自环必须拒绝 */
    const cord_hal_dep_edge_t self_loop[] = {{1u, 1u}};
    CORE_CHECK(cord_hal_topo_sort(2u, self_loop, 1u, order) == CORD_ERR_INVAL);

    /* 空图无边通过，空图有边拒绝 */
    CORE_CHECK(cord_hal_topo_sort(0u, nullptr, 0u, nullptr) == CORD_OK);
    CORE_CHECK(cord_hal_topo_sort(0u, self_loop, 1u, order) == CORD_ERR_INVAL);
}

struct FakeDrvState {
    int create_calls = 0;
    int bind_pdo_calls = 0;
    int destroy_calls = 0;
    int fail_create = 0;
};

int32_t fake_drv_create_pair(const void* cfg, void** out_rx, void** out_tx, const void** out_ro) {
    FakeDrvState* st = const_cast<FakeDrvState*>(static_cast<const FakeDrvState*>(cfg));
    if (st == nullptr || st->fail_create != 0) {
        return CORD_ERR_IO;
    }
    st->create_calls += 1;
    *out_rx = st;
    *out_tx = st;
    *out_ro = st;
    return CORD_OK;
}

int32_t fake_drv_bind_pdo(void* rx, void* tx, const cord_hal_pdo_map_t* map) {
    if (rx == nullptr || tx == nullptr || map == nullptr) {
        return CORD_ERR_INVAL;
    }
    static_cast<FakeDrvState*>(rx)->bind_pdo_calls += 1;
    return CORD_OK;
}

void fake_drv_destroy_pair(void* rx, void* tx, const void* ro) {
    (void)tx;
    (void)ro;
    if (rx != nullptr) {
        static_cast<FakeDrvState*>(rx)->destroy_calls += 1;
    }
}

int32_t fake_drv_get_caps(const void* ro, cord_hal_drv_caps_t* out_caps) {
    (void)ro;
    if (out_caps == nullptr) {
        return CORD_ERR_INVAL;
    }
    std::memset(out_caps, 0, sizeof(*out_caps));
    out_caps->struct_size = static_cast<uint32_t>(sizeof(*out_caps));
    out_caps->cap_flags = CORD_HAL_DRV_CAP_INIT_SEQUENCE;
    out_caps->default_offline_timeout_ms = 50u;
    return CORD_OK;
}

void test_device_lifecycle() {
    static const cord_hal_drv_base_ops_t kLifeBaseOps = {
        CORD_HAL_ABI_VERSION,
        static_cast<uint32_t>(sizeof(cord_hal_drv_base_ops_t)),
        fake_drv_create_pair,
        fake_drv_bind_pdo,
        fake_drv_destroy_pair,
        fake_drv_get_caps,
        nullptr,
        nullptr,
        nullptr,
    };
    static const cord_hal_driver_desc_t kLifeDrv = {
        CORD_HAL_ABI_VERSION,
        static_cast<uint32_t>(sizeof(cord_hal_driver_desc_t)),
        CORD_HAL_DEV_CLASS_ACTUATOR,
        CORD_HAL_BUS_KIND_BIT_ETHERCAT,
        "life_cia402",
        kCia402Matches,
        &kLifeBaseOps,
        &kDummyActOps,
        nullptr,
        nullptr,
        nullptr,
        nullptr,
    };
    static const cord_hal_bus_type_desc_t kEcatBus = {
        CORD_HAL_ABI_VERSION,
        static_cast<uint32_t>(sizeof(cord_hal_bus_type_desc_t)),
        CORD_HAL_BUS_KIND_ETHERCAT,
        0u,
        "ethercat",
        &kDummyBusOps,
    };
    static const cord_hal_bus_type_desc_t kCanBus = {
        CORD_HAL_ABI_VERSION,
        static_cast<uint32_t>(sizeof(cord_hal_bus_type_desc_t)),
        CORD_HAL_BUS_KIND_CAN,
        0u,
        "can",
        &kDummyBusOps,
    };

    cord_hal_device_core_t core{};
    cord_hal_device_core_init(&core);
    CORE_CHECK(cord_hal_register_bus_type(&core, &kEcatBus) == CORD_OK);
    CORE_CHECK(cord_hal_register_driver(&core, &kLifeDrv) == CORD_OK);

    const cord_hal_dev_spec_t spec{
        CORD_HAL_BUS_KIND_ETHERCAT,
        CORD_HAL_DEV_CLASS_ACTUATOR,
        "leg_l_hip",
        "generic,cia402-120nm",
        nullptr,
    };
    cord_hal_device_t dev{};
    CORE_CHECK(cord_hal_device_init(&dev, &spec, 3u, 0u, 2u) == CORD_OK);
    CORE_CHECK(dev.state == CORD_HAL_DEV_STATE_UNINIT);
    CORE_CHECK(dev.device_index == 3u && dev.class_slot == 2u);
    CORE_CHECK(std::strcmp(dev.name, "leg_l_hip") == 0);
    CORE_CHECK(std::strcmp(dev.compatible, "generic,cia402-120nm") == 0);

    /* 未绑定驱动时 probe 必须拒绝 */
    FakeDrvState drv_state{};
    CORE_CHECK(cord_hal_device_probe(&dev, &drv_state) == CORD_ERR_INVAL);

    /* 撮合并绑定驱动 */
    CORE_CHECK(cord_hal_device_match_and_bind(&core, &dev, &spec) == CORD_OK);
    CORE_CHECK(dev.state == CORD_HAL_DEV_STATE_BOUND);
    CORE_CHECK(dev.driver == &kLifeDrv && dev.driver_data == &kModelB);

    /* 挂错总线类型必须拒绝，挂对总线通过 */
    CORE_CHECK(cord_hal_device_attach_bus(&dev, &kCanBus, &drv_state) == CORD_ERR_INVAL);
    CORE_CHECK(cord_hal_device_attach_bus(&dev, &kEcatBus, &drv_state) == CORD_OK);
    CORE_CHECK(dev.bus_type == &kEcatBus && dev.bus_ctx == &drv_state);

    /* probe 失败计数并停留在 BOUND */
    drv_state.fail_create = 1;
    CORE_CHECK(cord_hal_device_probe(&dev, &drv_state) == CORD_ERR_IO);
    CORE_CHECK(dev.state == CORD_HAL_DEV_STATE_BOUND && dev.error_count == 1u);

    /* probe 成功提取 caps 与默认离线超时 */
    drv_state.fail_create = 0;
    CORE_CHECK(cord_hal_device_probe(&dev, &drv_state) == CORD_OK);
    CORE_CHECK(dev.state == CORD_HAL_DEV_STATE_PROBED);
    CORE_CHECK(drv_state.create_calls == 1 && dev.caps_valid == 1u && dev.offline_timeout_ms == 50u);

    /* bind_pdo + start */
    cord_hal_pdo_map_t pdo{};
    pdo.struct_size = static_cast<uint32_t>(sizeof(pdo));
    CORE_CHECK(cord_hal_device_bind_pdo(&dev, &pdo) == CORD_OK);
    CORE_CHECK(drv_state.bind_pdo_calls == 1);
    CORE_CHECK(cord_hal_device_start(&dev) == CORD_OK);
    CORE_CHECK(dev.state == CORD_HAL_DEV_STATE_ONLINE);

    /* 遥测：收帧/新鲜度/超时变 STALE/收帧恢复 ONLINE/故障置 FAULT */
    CORE_CHECK(cord_hal_device_check_fresh(&dev, 10000000ULL, 0u) == 0u);
    cord_hal_device_note_rx(&dev, 10000000ULL);
    cord_hal_device_note_tx(&dev);
    CORE_CHECK(dev.has_rx == 1u && dev.rx_seq == 1u && dev.tx_seq == 1u);
    CORE_CHECK(cord_hal_device_check_fresh(&dev, 40000000ULL, 0u) == 1u);
    CORE_CHECK(cord_hal_device_check_fresh(&dev, 70000000ULL, 0u) == 0u);
    CORE_CHECK(dev.state == CORD_HAL_DEV_STATE_STALE);

    cord_hal_device_note_rx(&dev, 75000000ULL);
    CORE_CHECK(dev.state == CORD_HAL_DEV_STATE_ONLINE);
    /* 时钟倒流必须判失活，而非归零放行 */
    CORE_CHECK(cord_hal_device_check_fresh(&dev, 70000000ULL, 0u) == 0u);
    CORE_CHECK(dev.state == CORD_HAL_DEV_STATE_STALE);

    cord_hal_device_note_rx(&dev, 80000000ULL);
    CORE_CHECK(dev.state == CORD_HAL_DEV_STATE_ONLINE);
    cord_hal_device_note_timeout(&dev);
    CORE_CHECK(dev.state == CORD_HAL_DEV_STATE_STALE && dev.consecutive_timeouts == 1u);
    CORE_CHECK(cord_hal_device_check_fresh(&dev, 85000000ULL, 0u) == 0u);
    cord_hal_device_note_error(&dev, CORD_ERR_IO, 1u);
    CORE_CHECK(dev.state == CORD_HAL_DEV_STATE_FAULT && dev.last_error == CORD_ERR_IO);
    CORE_CHECK(cord_hal_device_check_fresh(&dev, 85000000ULL, 0u) == 0u);

    /* stop 必须清收帧缓存，STOPPED 态禁止误报在线；destroy 必须清空旧指针与超时配置 */
    CORE_CHECK(cord_hal_device_stop(&dev) == CORD_OK);
    CORE_CHECK(dev.state == CORD_HAL_DEV_STATE_STOPPED && dev.has_rx == 0u && dev.last_rx_mono_ns == 0u);
    CORE_CHECK(cord_hal_device_check_fresh(&dev, 85000000ULL, 0u) == 0u);
    cord_hal_device_destroy(&dev);
    cord_hal_device_destroy(&dev);
    CORE_CHECK(drv_state.destroy_calls == 1 && dev.state == CORD_HAL_DEV_STATE_UNINIT);
    CORE_CHECK(dev.rx_ctx == nullptr && dev.tx_ctx == nullptr && dev.ro_shared == nullptr);
    CORE_CHECK(dev.base_ops == nullptr && dev.bus_ctx == nullptr && dev.offline_timeout_ms == 0u);

    /* bind_ops 外部插件表直绑路径 */
    cord_hal_device_t dev2{};
    CORE_CHECK(cord_hal_device_init(&dev2, &spec, 4u, 0u, 3u) == CORD_OK);
    CORE_CHECK(cord_hal_device_bind_ops(&dev2, &kLifeBaseOps, &kDummyActOps, &kModelA) == CORD_OK);
    CORE_CHECK(dev2.state == CORD_HAL_DEV_STATE_BOUND && dev2.driver_data == &kModelA);
    CORE_CHECK(cord_hal_device_probe(&dev2, &drv_state) == CORD_OK);
    cord_hal_device_destroy(&dev2);
    CORE_CHECK(drv_state.destroy_calls == 2);
}

}  // namespace

int main() {
    test_bus_and_driver_match();
    test_topo_sort();
    test_device_lifecycle();
    std::printf("test_device_core: ALL PASS (checks=%d)\n", g_checks);
    return 0;
}
