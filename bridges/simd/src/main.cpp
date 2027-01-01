/**
 * @file main.cpp
 * @brief cord-simd 通用仿真守护进程入口（非 RT，零 Python，零厂商私有依赖）。
 */

#include "sim_runner.hpp"

#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

namespace {

volatile sig_atomic_t g_stop_requested = 0;

void handle_signal(int signo) {
    (void)signo;
    g_stop_requested = 1;
}

void print_usage() {
    std::fprintf(stderr,
                 "用法: cord-simd [--backend kinematic|mujoco] [--backend-plugin <path>]\n"
                 "                [--model-path <path>] [--extra-args <text>]\n"
                 "                [--plant-id <id>] [--transform-mode native_motor|serial_coupled]\n"
                 "                [--clock-mode lockstep|wall_realtime] [--actuators <1..64>]\n"
                 "                [--imus <0..4>] [--step-dt-ns <ns> | --step-dt-us <us>]\n"
                 "                [--allow-standalone] [--no-rpc] [--help]\n");
}

bool parse_u64(const char* text, uint64_t& out) {
    if (text == nullptr || text[0] == '\0') {
        return false;
    }
    errno = 0;
    char* end = nullptr;
    const unsigned long long value = std::strtoull(text, &end, 10);
    if (errno != 0 || end == nullptr || *end != '\0') {
        return false;
    }
    out = static_cast<uint64_t>(value);
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    cord::simd::SimDaemonConfig cfg;
    cfg.plant_id = "default";
    cfg.backend = "kinematic";
    cfg.transform_mode = cord::simd::TransformMode::kNativeMotor;
    cfg.clock_mode = cord::simd::ClockMode::kLockstep;
    cfg.actuator_count = 1u;
    cfg.imu_count = 1u;
    cfg.step_dt_ns = 1000000ULL;
    cfg.allow_standalone_reset = false;
    cfg.enable_rpc = true;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--plant-id" || arg == "--plant" || arg == "--id") {
            if (i + 1 >= argc) {
                print_usage();
                return 2;
            }
            cfg.plant_id = argv[++i];
        } else if (arg == "--backend") {
            if (i + 1 >= argc) {
                print_usage();
                return 2;
            }
            cfg.backend = argv[++i];
        } else if (arg == "--backend-plugin") {
            if (i + 1 >= argc) {
                print_usage();
                return 2;
            }
            cfg.backend_plugin_path = argv[++i];
        } else if (arg == "--model-path") {
            if (i + 1 >= argc) {
                print_usage();
                return 2;
            }
            cfg.model_path = argv[++i];
        } else if (arg == "--extra-args") {
            if (i + 1 >= argc) {
                print_usage();
                return 2;
            }
            cfg.extra_args = argv[++i];
        } else if (arg == "--transform-mode" || arg == "--mjcf-mode") {
            if (i + 1 >= argc || !cord::simd::parse_transform_mode(argv[++i], cfg.transform_mode)) {
                print_usage();
                return 2;
            }
        } else if (arg == "--clock-mode" || arg == "--clock") {
            if (i + 1 >= argc || !cord::simd::parse_clock_mode(argv[++i], cfg.clock_mode)) {
                print_usage();
                return 2;
            }
        } else if (arg == "--actuators") {
            if (i + 1 >= argc) {
                print_usage();
                return 2;
            }
            uint64_t value = 0u;
            if (!parse_u64(argv[++i], value) || value == 0u || value > CORD_SIM_MAX_ACTUATORS) {
                print_usage();
                return 2;
            }
            cfg.actuator_count = static_cast<uint32_t>(value);
        } else if (arg == "--imus") {
            if (i + 1 >= argc) {
                print_usage();
                return 2;
            }
            uint64_t value = 0u;
            if (!parse_u64(argv[++i], value) || value > CORD_SIM_MAX_IMUS) {
                print_usage();
                return 2;
            }
            cfg.imu_count = static_cast<uint32_t>(value);
        } else if (arg == "--step-dt-ns") {
            if (i + 1 >= argc) {
                print_usage();
                return 2;
            }
            uint64_t value = 0u;
            if (!parse_u64(argv[++i], value) || value == 0u || value > 100000000ULL) {
                print_usage();
                return 2;
            }
            cfg.step_dt_ns = value;
        } else if (arg == "--step-dt-us") {
            if (i + 1 >= argc) {
                print_usage();
                return 2;
            }
            uint64_t value = 0u;
            if (!parse_u64(argv[++i], value) || value == 0u || value > 100000ULL) {
                print_usage();
                return 2;
            }
            cfg.step_dt_ns = value * 1000ULL;
        } else if (arg == "--allow-standalone") {
            cfg.allow_standalone_reset = true;
        } else if (arg == "--no-rpc") {
            cfg.enable_rpc = false;
        } else if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else {
            print_usage();
            return 2;
        }
    }
    if (cfg.backend_plugin_path.empty() && cfg.backend != "kinematic" && cfg.backend != "mujoco") {
        print_usage();
        return 2;
    }

    struct sigaction sa;
    std::memset(&sa, 0, sizeof(sa));
    sa.sa_handler = handle_signal;
    sigemptyset(&sa.sa_mask);
    (void)sigaction(SIGINT, &sa, nullptr);
    (void)sigaction(SIGTERM, &sa, nullptr);

    cord::simd::SimRunner runner;
    std::string error;
    const int32_t rc = runner.init(cfg, &error);
    if (rc != CORD_OK) {
        std::fprintf(stderr, "cord-simd: 初始化失败 (rc=%d): %s\n", rc, error.c_str());
        return 1;
    }
    const int32_t run_rc = runner.run(nullptr, &g_stop_requested);
    runner.shutdown();
    if (run_rc != CORD_OK) {
        std::fprintf(stderr, "cord-simd: 运行异常退出 (rc=%d)\n", run_rc);
        return 1;
    }
    return 0;
}
