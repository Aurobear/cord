/**
 * @file main.cpp
 * @brief cord-periphd 守护进程入口（先加载 RDT 再应用命令行覆写、同步 CORD_RUNTIME_DIR）。
 */

#include "periphd_config.hpp"
#include "periphd_runtime.hpp"

#include <atomic>
#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unistd.h>

namespace {

std::atomic<bool> g_stop_requested{false};

void on_signal(int /*sig*/) noexcept {
    g_stop_requested.store(true, std::memory_order_release);
}

bool parse_strict_u32(const char* s, uint32_t min_v, uint32_t max_v, uint32_t& out) noexcept {
    if (s == nullptr || s[0] == '\0' || s[0] == '-' || s[0] == '+') {
        return false;
    }
    errno = 0;
    char* endp = nullptr;
    const unsigned long val = std::strtoul(s, &endp, 10);
    if (errno != 0 || endp != s + std::strlen(s) || val < min_v || val > max_v) {
        return false;
    }
    out = static_cast<uint32_t>(val);
    return true;
}

void print_usage(const char* argv0) {
    std::fprintf(stderr,
                 "Usage: %s [--rdt <resolved_rdt.json>] --serial-dev <tty_path> [--runtime-dir <dir>]\n"
                 "          [--safety-slot <0..11>] [--poll-ms <5..5000>] [--no-safety]\n",
                 argv0);
}

}  // namespace

int main(int argc, char** argv) {
    cord::periphd::PeriphdConfig cfg{};
    const char* env_rt = ::getenv("CORD_RUNTIME_DIR");
    if (env_rt != nullptr && env_rt[0] != '\0') {
        cfg.runtime_dir = env_rt;
    }

    std::string rdt_path;
    bool has_serial_dev = false;
    std::string cli_serial_dev;
    bool has_runtime_dir = false;
    std::string cli_runtime_dir;
    bool has_safety_slot = false;
    uint32_t cli_safety_slot = 11u;
    bool has_poll_ms = false;
    uint32_t cli_poll_ms = 50u;
    bool cli_no_safety = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--rdt" && i + 1 < argc) {
            rdt_path = argv[++i];
        } else if (arg == "--serial-dev" && i + 1 < argc) {
            has_serial_dev = true;
            cli_serial_dev = argv[++i];
        } else if (arg == "--runtime-dir" && i + 1 < argc) {
            has_runtime_dir = true;
            cli_runtime_dir = argv[++i];
        } else if (arg == "--safety-slot" && i + 1 < argc) {
            if (!parse_strict_u32(argv[++i], 0u, 11u, cli_safety_slot)) {
                std::fprintf(stderr, "[cord-periphd] invalid --safety-slot (expected 0..11)\n");
                return 2;
            }
            has_safety_slot = true;
        } else if (arg == "--poll-ms" && i + 1 < argc) {
            if (!parse_strict_u32(argv[++i], 5u, 5000u, cli_poll_ms)) {
                std::fprintf(stderr, "[cord-periphd] invalid --poll-ms (expected 5..5000)\n");
                return 2;
            }
            has_poll_ms = true;
        } else if (arg == "--no-safety") {
            cli_no_safety = true;
        } else if (arg == "--help" || arg == "-h") {
            print_usage(argv[0]);
            return 0;
        } else {
            std::fprintf(stderr, "Unknown argument: %s\n", arg.c_str());
            print_usage(argv[0]);
            return 2;
        }
    }

    /* 先加载 RDT，再由命令行参数显式覆写 */
    if (!rdt_path.empty()) {
        std::string err;
        if (!cord::periphd::load_periphd_config_from_rdt(rdt_path, cfg, &err)) {
            std::fprintf(stderr, "[cord-periphd] %s\n", err.c_str());
            return 1;
        }
    }
    if (has_serial_dev) {
        cfg.serial_device = cli_serial_dev;
    }
    if (has_runtime_dir && !cli_runtime_dir.empty()) {
        cfg.runtime_dir = cli_runtime_dir;
        /* 同步更新 CORD_RUNTIME_DIR，确保 libcord SHM/锁与 manifest.d 位于同一运行时根目录 */
        (void)::setenv("CORD_RUNTIME_DIR", cfg.runtime_dir.c_str(), 1);
    }
    if (has_safety_slot) {
        cfg.periphd_safety_slot = cli_safety_slot;
    }
    if (has_poll_ms) {
        cfg.poll_period_ms = cli_poll_ms;
    }
    if (cli_no_safety) {
        cfg.enable_safety_page = false;
    }

    if (cfg.serial_device.empty()) {
        std::fprintf(stderr, "[cord-periphd] missing --serial-dev (or periph.serial_device in RDT)\n");
        print_usage(argv[0]);
        return 2;
    }

    cord::periphd::apply_housekeeping_affinity(cfg.housekeeping_cpus);
    (void)std::signal(SIGINT, on_signal);
    (void)std::signal(SIGTERM, on_signal);
    (void)std::signal(SIGPIPE, SIG_IGN);

    cord::periphd::PeriphdRuntime runtime(cfg);
    std::string err;
    if (runtime.init(&err) != CORD_OK) {
        std::fprintf(stderr, "[cord-periphd] init failed: %s\n", err.c_str());
        return 1;
    }
    if (runtime.start(&err) != CORD_OK) {
        std::fprintf(stderr, "[cord-periphd] start failed: %s\n", err.c_str());
        return 1;
    }

    while (!g_stop_requested.load(std::memory_order_acquire)) {
        ::usleep(20000u);
    }

    runtime.stop();
    return 0;
}
