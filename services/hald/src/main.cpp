/**
 * @file main.cpp
 * @brief `cord-hald` 守护进程入口：装配单 Domain 主拍、控制面与 manifest 自省。
 *
 * 唯一职责：CLI 解析、信号安全停机标志、RDT/标定加载、Mock 后端与三段式静默排空编排；
 * 不承载任何安全裁决或硬件协议逻辑。
 */

#include "actuator_registry.h"
#include "ft/serial_ft.h"
#include "hand/serial_hand.h"
#include "imu/serial_imu.h"
#include "periph/power_bms_io.h"
#include "control_service_host.hpp"
#include "manifest_writer.hpp"
#include "master_loop.hpp"
#include "mock_backend.hpp"
#include "rdt_loader.hpp"
#include "real_backend.hpp"
#include "sim_bridge.hpp"

#include <cord/bus/can_bus.hpp>
#include <cord/bus/serial_bus.hpp>
#include <cord/error.h>
#include <cord/hal/device.h>

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <signal.h>
#include <string>
#include <time.h>
#include <unistd.h>
#include <vector>

namespace {

volatile sig_atomic_t g_stop_requested = 0;

void handle_signal(int signo) {
    (void)signo;
    g_stop_requested = 1;
}

uint64_t real_now_mono_ns(void* ctx) {
    (void)ctx;
    return cord_now_mono_ns();
}

int32_t real_wait_next_tick(void* ctx, uint64_t target_ns, int64_t pll_delta_ns, uint64_t* out_actual_ns) {
    (void)ctx;
    (void)pll_delta_ns;
    struct timespec ts;
    ts.tv_sec = static_cast<time_t>(target_ns / 1000000000ULL);
    ts.tv_nsec = static_cast<long>(target_ns % 1000000000ULL);
    int rc = 0;
    do {
        rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr);
    } while (rc == EINTR);
    if (out_actual_ns != nullptr) {
        *out_actual_ns = cord_now_mono_ns();
    }
    return rc == 0 ? CORD_OK : CORD_ERR_TIMEOUT;
}

uint32_t next_session_id(uint32_t* state) {
    uint32_t x = (*state == 0u) ? 0x9E3779B9u : *state;
    x ^= x << 13u;
    x ^= x >> 17u;
    x ^= x << 5u;
    if (x == 0u) {
        x = 0xA5A5A5A5u;
    }
    *state = x;
    return x;
}

void print_usage() {
    std::fprintf(stderr,
                 "用法: cord-hald --rdt <resolved_rdt.json> [--backend mock|real|sim] [--domain <name>] "
                 "[--sim-plant <id>] [--sim-clock lockstep|wall_realtime] [--replay <raw.mcap>] "
                 "[--max-ticks <N>]\n");
}

}  // namespace

int main(int argc, char** argv) {
    std::string rdt_path;
    std::string backend_name;
    std::string domain_name;
    std::string sim_plant_id = "default";
    std::string sim_clock_mode = "lockstep";
    std::string replay_path;
    uint64_t max_ticks = 0u;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--rdt" && i + 1 < argc) {
            rdt_path = argv[++i];
        } else if (arg == "--backend" && i + 1 < argc) {
            backend_name = argv[++i];
        } else if (arg == "--domain" && i + 1 < argc) {
            domain_name = argv[++i];
        } else if (arg == "--sim-plant" && i + 1 < argc) {
            sim_plant_id = argv[++i];
        } else if (arg == "--sim-clock" && i + 1 < argc) {
            sim_clock_mode = argv[++i];
            if (sim_clock_mode != "lockstep" && sim_clock_mode != "wall_realtime") {
                print_usage();
                return 2;
            }
        } else if (arg == "--replay" && i + 1 < argc) {
            replay_path = argv[++i];
        } else if (arg == "--max-ticks" && i + 1 < argc) {
            const std::string value = argv[++i];
            char* end_ptr = nullptr;
            errno = 0;
            const unsigned long long parsed = std::strtoull(value.c_str(), &end_ptr, 10);
            if (errno != 0 || end_ptr == nullptr || *end_ptr != '\0') {
                print_usage();
                return 2;
            }
            max_ticks = static_cast<uint64_t>(parsed);
        } else if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else {
            print_usage();
            return 2;
        }
    }
    if (rdt_path.empty()) {
        print_usage();
        return 2;
    }
    if (!backend_name.empty() && backend_name != "mock" && backend_name != "real" && backend_name != "sim" &&
        backend_name != "sim_bridge") {
        print_usage();
        return 2;
    }

    struct sigaction sa;
    std::memset(&sa, 0, sizeof(sa));
    sa.sa_handler = handle_signal;
    sigemptyset(&sa.sa_mask);
    (void)sigaction(SIGINT, &sa, nullptr);
    (void)sigaction(SIGTERM, &sa, nullptr);

    cord::hald::LoadedRdt rdt;
    std::string error;
    int32_t rc = cord::hald::load_resolved_rdt(rdt_path, rdt, &error);
    if (rc != CORD_OK) {
        std::fprintf(stderr, "cord-hald: 加载 RDT 失败: %s\n", error.c_str());
        return 2;
    }
    if (backend_name.empty()) {
        backend_name = rdt.backend.empty() ? "mock" : rdt.backend;
    }
    if (backend_name != "mock" && backend_name != "real" && backend_name != "sim" &&
        backend_name != "sim_bridge") {
        std::fprintf(stderr, "cord-hald: 不支持的 backend 配置: %s\n", backend_name.c_str());
        return 2;
    }
    if (domain_name.empty()) {
        domain_name = rdt.domains.empty() ? "main" : rdt.domains[0].name;
    }
    cord::hald::LoadedCalibration calibration;
    rc = cord::hald::load_calibration(rdt.calibration, rdt.robot_model, rdt.hashes.calibration_hash,
                                      calibration, &error);
    if (rc != CORD_OK) {
        std::fprintf(stderr, "cord-hald: 加载标定失败: %s\n", error.c_str());
        return 1;
    }
    if (calibration.corrupt_locked) {
        std::fprintf(stderr, "cord-hald: 标定校验失败，进入 DISABLED 永久锁存\n");
    }

    uint32_t seed = static_cast<uint32_t>(cord_now_mono_ns() ^ (static_cast<uint64_t>(::getpid()) << 16u));
    uint32_t global_session_id = next_session_id(&seed);
    uint32_t domain_session_id = next_session_id(&seed);
    if (domain_session_id == global_session_id) {
        domain_session_id = next_session_id(&seed);
    }

    cord::hald::ReplayAnchor replay_anchor;
    replay_anchor.session_id = domain_session_id;
    replay_anchor.control_epoch = 0u;
    cord_clock_t clock{};
    clock.abi_version = CORD_ABI_VERSION;
    clock.struct_size = static_cast<uint32_t>(sizeof(clock));
    clock.ctx = nullptr;
    clock.now_mono_ns = real_now_mono_ns;
    clock.wait_next_tick = real_wait_next_tick;

    const bool use_real_backend = (backend_name == "real");
    const bool use_sim_backend = (backend_name == "sim" || backend_name == "sim_bridge");
    cord::hald::MockBackendConfig mock_cfg;
    cord::hald::RealBackendConfig real_cfg;
    cord::hald::SimBridgeBackend sim_backend;
    cord_clock_t sim_clock{};
    cord_hal_device_core_t device_core{};
    cord_hal_bus_type_desc_t can_bus_desc{};
    cord_hal_bus_type_desc_t canfd_bus_desc{};
    cord_hal_bus_type_desc_t serial_bus_desc{};
    if (use_real_backend) {
        cord_hal_device_core_init(&device_core);
        can_bus_desc.abi_version = CORD_ABI_VERSION;
        can_bus_desc.struct_size = static_cast<uint32_t>(sizeof(can_bus_desc));
        can_bus_desc.bus_kind = CORD_HAL_BUS_KIND_CAN;
        can_bus_desc.name = "socketcan";
        can_bus_desc.ops = cord::bus::socketcan_bus_ops();
        (void)cord_hal_register_bus_type(&device_core, &can_bus_desc);

        canfd_bus_desc.abi_version = CORD_ABI_VERSION;
        canfd_bus_desc.struct_size = static_cast<uint32_t>(sizeof(canfd_bus_desc));
        canfd_bus_desc.bus_kind = CORD_HAL_BUS_KIND_CANFD;
        canfd_bus_desc.name = "socketcan_fd";
        canfd_bus_desc.ops = cord::bus::socketcan_bus_ops();
        (void)cord_hal_register_bus_type(&device_core, &canfd_bus_desc);

        serial_bus_desc.abi_version = CORD_ABI_VERSION;
        serial_bus_desc.struct_size = static_cast<uint32_t>(sizeof(serial_bus_desc));
        serial_bus_desc.bus_kind = CORD_HAL_BUS_KIND_SERIAL;
        serial_bus_desc.name = "posix_serial";
        serial_bus_desc.ops = cord::bus::posix_serial_bus_ops();
        (void)cord_hal_register_bus_type(&device_core, &serial_bus_desc);

        (void)cord_actuator_register_all(&device_core);
        (void)cord_hal_register_driver(&device_core, cord_drv_serial_imu_desc());
        (void)cord_hal_register_driver(&device_core, cord_drv_serial_ft_desc());
        (void)cord_hal_register_driver(&device_core, cord_drv_serial_hand_desc());
        (void)cord_hal_register_driver(&device_core, cord_drv_periph_desc());
        real_cfg.rdt = &rdt;
        real_cfg.domain_name = domain_name;
        real_cfg.device_core = &device_core;
        real_cfg.clock = &clock;
    } else if (use_sim_backend) {
        std::vector<cord::hald::AxisSpec> sim_axes;
        std::vector<std::string> sim_buses;
        const int32_t ax_rc =
            cord::hald::build_domain_axes(rdt, domain_name, calibration, sim_axes, &sim_buses, &error);
        if (ax_rc != CORD_OK && ax_rc != CORD_ERR_NOENT) {
            std::fprintf(stderr, "cord-hald: 解析仿真域轴表失败: %s\n", error.c_str());
            return 1;
        }
        uint32_t sim_imus = 0u;
        for (const cord::hald::RdtDevice& dev : rdt.devices) {
            if (dev.cls == "imu" && (dev.domain.empty() || dev.domain == domain_name)) {
                ++sim_imus;
            }
        }
        const cord::hald::RdtDomain* dom = cord::hald::find_domain(rdt, domain_name);
        cord::hald::SimBridgeConfig sim_cfg;
        sim_cfg.plant_id = sim_plant_id;
        sim_cfg.actuator_count = sim_axes.empty() ? 1u : static_cast<uint32_t>(sim_axes.size());
        sim_cfg.imu_count = sim_imus;
        sim_cfg.step_dt_ns =
            static_cast<uint64_t>((dom != nullptr && dom->cycle_us != 0u) ? dom->cycle_us : 1000u) * 1000ULL;
        sim_cfg.lockstep = (sim_clock_mode == "lockstep");
        sim_cfg.fallback_clock = &clock;
        rc = sim_backend.init(sim_cfg, &error);
        if (rc != CORD_OK) {
            std::fprintf(stderr, "cord-hald: 初始化 SimBridge 后端失败: %s\n", error.c_str());
            return 1;
        }
        sim_clock = sim_backend.clock();
    } else {
        rc = cord::hald::fill_mock_config_from_rdt(rdt, calibration, domain_name, &clock, mock_cfg, &error);
        if (rc != CORD_OK) {
            std::fprintf(stderr, "cord-hald: 构造 Mock 后端配置失败: %s\n", error.c_str());
            return 1;
        }
        mock_cfg.initial_session_id = domain_session_id;
        mock_cfg.replay_path = replay_path;
        mock_cfg.replay_anchor = &replay_anchor;
    }

    cord::hald::MasterLoop loop;
    cord::hald::MasterLoopConfig loop_cfg;
    loop_cfg.rdt = &rdt;
    loop_cfg.calibration = &calibration;
    loop_cfg.domain_name = domain_name;
    loop_cfg.global_session_id = global_session_id;
    loop_cfg.domain_session_id = domain_session_id;
    loop_cfg.clock = use_sim_backend ? &sim_clock : &clock;
    loop_cfg.backend_ops = use_real_backend ? cord::hald::get_real_backend_ops()
                                            : (use_sim_backend ? cord::hald::get_sim_bridge_backend_ops()
                                                               : cord::hald::mock_backend_ops());
    loop_cfg.backend_cfg = use_real_backend
                               ? static_cast<const void*>(&real_cfg)
                               : (use_sim_backend ? nullptr : static_cast<const void*>(&mock_cfg));
    loop_cfg.backend_ctx = use_sim_backend ? static_cast<void*>(&sim_backend) : nullptr;
    loop_cfg.owns_backend_ctx = false;
    loop_cfg.replay_anchor = &replay_anchor;
    rc = loop.init(loop_cfg, &error);
    if (rc != CORD_OK) {
        std::fprintf(stderr, "cord-hald: MasterLoop 初始化失败 (backend=%s, rc=%d): %s\n",
                     backend_name.c_str(), rc, error.c_str());
        return 1;
    }
    const cord::hald::RdtDomain* domain_cfg = cord::hald::find_domain(rdt, domain_name);
    const std::string service_name = (domain_cfg != nullptr && !domain_cfg->control_service.empty())
                                         ? domain_cfg->control_service
                                         : "cord/sys/control/rpc";
    const std::string producer = "hal_" + domain_name;

    cord::hald::ManifestWriter manifest;
    const int32_t manifest_rc =
        manifest.open_and_write(rdt, calibration, producer, domain_name, service_name, &error);
    if (manifest_rc != CORD_OK) {
        std::fprintf(stderr, "cord-hald: manifest 写入警告: %s\n", error.c_str());
    }

    cord::hald::ControlServiceHost host;
    cord::hald::ControlServiceHost::Config host_cfg;
    host_cfg.service_name = service_name;
    host_cfg.domain_name = domain_name;
    host_cfg.producer = producer;
    host_cfg.process_name = "cord-hald";
    host_cfg.global_session_id = global_session_id;
    host_cfg.domain_session_id = domain_session_id;
    host_cfg.rdt = rdt;
    host_cfg.calibration = calibration;
    host_cfg.master = &loop;
    rc = host.init(host_cfg, &error);
    if (rc == CORD_OK) {
        rc = host.start();
    }
    if (rc != CORD_OK) {
        std::fprintf(stderr, "cord-hald: 控制面启动失败: %s\n", error.c_str());
        (void)loop.quiescent_teardown();
        manifest.release();
        return 1;
    }

    uint32_t cycle_us = 1000u;
    if (domain_cfg != nullptr && domain_cfg->cycle_us != 0u) {
        cycle_us = domain_cfg->cycle_us;
    }
    const uint64_t cycle_ns = static_cast<uint64_t>(cycle_us) * 1000ULL;
    cord_clock_t* active_clock = use_sim_backend ? &sim_clock : &clock;
    uint64_t next_tick_ns = active_clock->now_mono_ns(active_clock->ctx);
    uint64_t ticks = 0u;
    bool session_changed_exit = false;
    bool sim_clock_fault_exit = false;
    while (g_stop_requested == 0) {
        if (max_ticks != 0u && ticks >= max_ticks) {
            break;
        }
        next_tick_ns += cycle_ns;
        uint64_t actual = 0u;
        const int32_t wrc = active_clock->wait_next_tick(active_clock->ctx, next_tick_ns, 0, &actual);
        if (wrc != CORD_OK) {
            if (use_sim_backend) {
                std::fprintf(stderr, "cord-hald: 仿真时钟锁步失败 (rc=%d)，进入安全退态\n", wrc);
                loop.request_fast_estop();
                sim_clock_fault_exit = true;
                break;
            }
        } else if (actual > next_tick_ns) {
            next_tick_ns = actual;
        }
        if (g_stop_requested != 0) {
            break;
        }
        if (loop.step_once() != CORD_OK) {
            break;
        }
        ++ticks;
        if (loop.snapshot_status().session_changed != 0u) {
            session_changed_exit = true;
            break;
        }
    }
    /* 三段式静默排空：先停控制面准入，再交 MasterLoop 停总线/失能/逆序释放 */
    host.stop();
    (void)loop.quiescent_teardown();
    manifest.release();
    if (sim_clock_fault_exit) {
        std::fprintf(stderr, "cord-hald: 仿真对端失联/超时，安全退态完成\n");
        return 4;
    }
    if (session_changed_exit) {
        std::fprintf(stderr, "cord-hald: 检测到安全页会话变更，fail-safe 退出\n");
        return 3;
    }
    return 0;
}
