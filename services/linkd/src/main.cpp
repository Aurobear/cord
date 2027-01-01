/**
 * @file main.cpp
 * @brief `cord-linkd` 守护进程入口：CLI 路由装载、信号停机、核亲和自检与事件循环。
 */

#include "cord/error.h"
#include "linkd_core.h"
#include "transport.h"

#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unistd.h>

namespace {

volatile sig_atomic_t g_stop_requested = 0;

void handle_signal(int signo) {
    (void)signo;
    g_stop_requested = 1;
}

uint32_t parse_u32(const std::string& text, bool* ok) {
    char* end_ptr = nullptr;
    errno = 0;
    const unsigned long long value = std::strtoull(text.c_str(), &end_ptr, 10);
    if (errno != 0 || end_ptr == nullptr || *end_ptr != '\0' || value > 0xFFFFFFFFull) {
        *ok = false;
        return 0u;
    }
    *ok = true;
    return static_cast<uint32_t>(value);
}

uint16_t parse_u16(const std::string& text, bool* ok) {
    const uint32_t value = parse_u32(text, ok);
    if (!*ok || value > 65535u) {
        *ok = false;
        return 0u;
    }
    return static_cast<uint16_t>(value);
}

bool split_colon(const std::string& text, std::string* out, std::size_t max_parts) {
    std::size_t count = 0u;
    std::size_t start = 0u;
    while (start <= text.size()) {
        const std::size_t pos = text.find(':', start);
        const std::size_t end = (pos == std::string::npos) ? text.size() : pos;
        if (count >= max_parts) {
            return false;
        }
        out[count++] = text.substr(start, end - start);
        if (pos == std::string::npos) {
            break;
        }
        start = pos + 1u;
    }
    return true;
}

bool parse_cpumask(const std::string& text, cord_linkd_cpumask_t* out) {
    std::memset(out, 0, sizeof(*out));
    if (text.empty()) {
        return false;
    }
    std::size_t start = 0u;
    while (start <= text.size()) {
        const std::size_t comma = text.find(',', start);
        const std::size_t end = (comma == std::string::npos) ? text.size() : comma;
        const std::string part = text.substr(start, end - start);
        if (part.empty()) {
            return false;
        }
        {
            const std::size_t dash = part.find('-');
            bool ok1 = true;
            bool ok2 = true;
            const uint32_t first = parse_u32(part.substr(0u, dash), &ok1);
            const uint32_t last =
                (dash == std::string::npos) ? first : parse_u32(part.substr(dash + 1u), &ok2);
            if (!ok1 || !ok2 || first > last || last >= CORD_LINKD_CPUS_WORDS * 64u) {
                return false;
            }
            for (uint32_t cpu = first; cpu <= last; ++cpu) {
                out->words[cpu / 64u] |= (1ULL << (cpu % 64u));
            }
        }
        if (comma == std::string::npos) {
            break;
        }
        start = comma + 1u;
    }
    return true;
}

void print_usage() {
    std::fprintf(stderr,
                 "用法: cord-linkd --node-id <u32> --robot-id <id> [options]\n"
                 "  --runtime-dir <path>      设置 CORD_RUNTIME_DIR\n"
                 "  --bind-addr <ip>          本地监听地址 (默认 127.0.0.1)\n"
                 "  --ctrl-port <port>        CTRL 监听端口 (默认 7447)\n"
                 "  --bulk-port <port>        BULK 监听端口 (默认 7448)\n"
                 "  --peer-addr <ip>          对端地址 (默认 127.0.0.1)\n"
                 "  --peer-ctrl-port <port>   对端 CTRL 端口\n"
                 "  --peer-bulk-port <port>   对端 BULK 端口\n"
                 "  --route <dir>:<kind>:<name>[:g1[:g2[:g3[:g4]]]]\n"
                 "      dir=import|export kind=chan|blob\n"
                 "  --service <dir>:<name>[:max_payload]\n"
                 "  --safety-export | --safety-proxy --safety-timeout-ms <ms>\n"
                 "  --max-hops <n> | --no-manifest-export\n"
                 "  --housekeeping-cpus <list> --isolated-cpus <list>\n");
}

bool parse_route(const std::string& spec, cord_linkd_route_cfg_t* route) {
    std::string parts[7];
    if (!split_colon(spec, parts, 7u)) {
        return false;
    }
    if (parts[0] != "import" && parts[0] != "export") {
        return false;
    }
    if (parts[1] != "chan" && parts[1] != "blob") {
        return false;
    }
    if (parts[2].empty() || parts[2].size() >= CORD_NAME_MAX_BYTES) {
        return false;
    }
    std::memset(route, 0, sizeof(*route));
    route->direction = (parts[0] == "import") ? CORD_LINKD_DIR_IMPORT : CORD_LINKD_DIR_EXPORT;
    route->kind = (parts[1] == "chan") ? CORD_LINKD_KIND_CHAN : CORD_LINKD_KIND_BLOB;
    route->lane = (route->kind == CORD_LINKD_KIND_BLOB) ? CORD_LINKD_LANE_BULK : CORD_LINKD_LANE_CTRL;
    std::memcpy(route->name, parts[2].c_str(), parts[2].size() + 1u);
    if (route->kind == CORD_LINKD_KIND_CHAN) {
        route->slot_stride = CORD_LINKD_DEFAULT_SLOT_STRIDE;
        route->slot_count = CORD_LINKD_DEFAULT_SLOT_COUNT;
        route->ring_depth = CORD_LINKD_DEFAULT_RING_DEPTH;
    } else {
        route->slot_stride = CORD_LINKD_DEFAULT_BLOB_BYTES;
        route->ring_depth = CORD_LINKD_DEFAULT_RING_DEPTH;
        route->max_readers = CORD_LINKD_DEFAULT_MAX_READERS;
        route->lease_timeout_ms = CORD_LINKD_DEFAULT_LEASE_MS;
    }
    for (std::size_t i = 3u; i < 7u; ++i) {
        if (parts[i].empty()) {
            continue;
        }
        bool ok = true;
        const uint32_t value = parse_u32(parts[i], &ok);
        if (!ok) {
            return false;
        }
        if (route->kind == CORD_LINKD_KIND_CHAN) {
            if (i == 3u) {
                route->slot_stride = value;
            } else if (i == 4u) {
                route->slot_count = value;
            } else if (i == 5u) {
                route->ring_depth = value;
            } else {
                return false;
            }
        } else {
            if (i == 3u) {
                route->slot_stride = value;
            } else if (i == 4u) {
                route->ring_depth = value;
            } else if (i == 5u) {
                route->max_readers = value;
            } else if (i == 6u) {
                route->lease_timeout_ms = value;
            }
        }
    }
    return true;
}

bool parse_service(const std::string& spec, cord_linkd_service_cfg_t* svc) {
    std::string parts[3];
    if (!split_colon(spec, parts, 3u)) {
        return false;
    }
    if (parts[0] != "import" && parts[0] != "export") {
        return false;
    }
    if (parts[1].empty() || parts[1].size() >= CORD_NAME_MAX_BYTES) {
        return false;
    }
    std::memset(svc, 0, sizeof(*svc));
    svc->direction = (parts[0] == "import") ? CORD_LINKD_DIR_IMPORT : CORD_LINKD_DIR_EXPORT;
    svc->lane = CORD_LINKD_LANE_CTRL;
    svc->max_payload_bytes = CORD_LINKD_DEFAULT_SVC_PAYLOAD;
    std::memcpy(svc->name, parts[1].c_str(), parts[1].size() + 1u);
    if (!parts[2].empty()) {
        bool ok = true;
        const uint32_t value = parse_u32(parts[2], &ok);
        if (!ok) {
            return false;
        }
        svc->max_payload_bytes = value;
    }
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    (void)std::signal(SIGPIPE, SIG_IGN);
    cord_linkd_config_t cfg;
    cord_linkd_config_init(&cfg);
    cord_link_transport_cfg_t tcfg;
    std::memset(&tcfg, 0, sizeof(tcfg));
    tcfg.bind_addr = "127.0.0.1";
    tcfg.peer_addr = "127.0.0.1";
    tcfg.ctrl_port = 7447u;
    tcfg.bulk_port = 7448u;
    tcfg.peer_ctrl_port = 7447u;
    tcfg.peer_bulk_port = 7448u;
    tcfg.reconnect_interval_ms = 20u;
    std::string bind_addr = "127.0.0.1";
    std::string peer_addr = "127.0.0.1";
    std::string robot_id;
    bool have_housekeeping = false;
    bool have_isolated = false;
    cord_linkd_cpumask_t hk_mask;
    cord_linkd_cpumask_t iso_mask;
    std::memset(&hk_mask, 0, sizeof(hk_mask));
    std::memset(&iso_mask, 0, sizeof(iso_mask));
    bool manifest_disabled = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        bool ok = true;
        if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else if (arg == "--node-id" && i + 1 < argc) {
            cfg.node_id = parse_u32(argv[++i], &ok);
        } else if (arg == "--robot-id" && i + 1 < argc) {
            robot_id = argv[++i];
        } else if (arg == "--runtime-dir" && i + 1 < argc) {
            const std::string dir = argv[++i];
            if (dir.empty() || dir.size() >= sizeof(cfg.runtime_dir)) {
                ok = false;
            } else {
                std::snprintf(cfg.runtime_dir, sizeof(cfg.runtime_dir), "%s", dir.c_str());
                (void)setenv("CORD_RUNTIME_DIR", dir.c_str(), 1);
            }
        } else if (arg == "--bind-addr" && i + 1 < argc) {
            bind_addr = argv[++i];
        } else if (arg == "--peer-addr" && i + 1 < argc) {
            peer_addr = argv[++i];
        } else if (arg == "--ctrl-port" && i + 1 < argc) {
            tcfg.ctrl_port = parse_u16(argv[++i], &ok);
        } else if (arg == "--bulk-port" && i + 1 < argc) {
            tcfg.bulk_port = parse_u16(argv[++i], &ok);
        } else if (arg == "--peer-ctrl-port" && i + 1 < argc) {
            tcfg.peer_ctrl_port = parse_u16(argv[++i], &ok);
        } else if (arg == "--peer-bulk-port" && i + 1 < argc) {
            tcfg.peer_bulk_port = parse_u16(argv[++i], &ok);
        } else if (arg == "--route" && i + 1 < argc) {
            if (cfg.route_count >= CORD_LINKD_MAX_ROUTES ||
                !parse_route(argv[++i], &cfg.routes[cfg.route_count])) {
                std::fprintf(stderr, "cord-linkd: 非法路由配置\n");
                return 2;
            }
            cfg.route_count += 1u;
        } else if (arg == "--service" && i + 1 < argc) {
            if (cfg.service_count >= CORD_LINKD_MAX_SERVICES ||
                !parse_service(argv[++i], &cfg.services[cfg.service_count])) {
                std::fprintf(stderr, "cord-linkd: 非法服务路由配置\n");
                return 2;
            }
            cfg.service_count += 1u;
        } else if (arg == "--safety-export") {
            cfg.safety_export = 1u;
        } else if (arg == "--safety-proxy") {
            cfg.safety_proxy = 1u;
        } else if (arg == "--safety-timeout-ms" && i + 1 < argc) {
            cfg.safety_timeout_ms = parse_u32(argv[++i], &ok);
        } else if (arg == "--max-hops" && i + 1 < argc) {
            cfg.max_hops = parse_u32(argv[++i], &ok);
        } else if (arg == "--no-manifest-export") {
            manifest_disabled = true;
        } else if (arg == "--housekeeping-cpus" && i + 1 < argc) {
            have_housekeeping = parse_cpumask(argv[++i], &hk_mask);
            ok = have_housekeeping;
        } else if (arg == "--isolated-cpus" && i + 1 < argc) {
            have_isolated = parse_cpumask(argv[++i], &iso_mask);
            ok = have_isolated;
        } else {
            print_usage();
            return 2;
        }
        if (!ok) {
            std::fprintf(stderr, "cord-linkd: 参数解析失败: %s\n", arg.c_str());
            return 2;
        }
    }
    if (cfg.node_id == 0u || robot_id.empty() || robot_id.size() >= CORD_LINKD_ROBOT_ID_MAX) {
        print_usage();
        return 2;
    }
    std::memcpy(cfg.robot_id, robot_id.c_str(), robot_id.size() + 1u);
    if (manifest_disabled) {
        cfg.manifest_export = 0u;
    }
    if (have_housekeeping) {
        int32_t prc = linkd_pin_and_verify_cpus(&hk_mask, have_isolated ? &iso_mask : nullptr);
        if (prc != CORD_OK) {
            std::fprintf(stderr, "cord-linkd: CPU 亲和绑定失败 rc=%d\n", prc);
            return 5;
        }
    }
    tcfg.bind_addr = bind_addr.c_str();
    tcfg.peer_addr = peer_addr.c_str();

    struct sigaction sa;
    std::memset(&sa, 0, sizeof(sa));
    sa.sa_handler = handle_signal;
    sigemptyset(&sa.sa_mask);
    (void)sigaction(SIGINT, &sa, nullptr);
    (void)sigaction(SIGTERM, &sa, nullptr);

    cord_link_transport_t transport;
    transport.ops = nullptr;
    transport.ctx = nullptr;
    int32_t rc = cord_link_sock_create(&transport, &tcfg);
    if (rc != CORD_OK) {
        std::fprintf(stderr, "cord-linkd: 创建传输失败 rc=%d\n", rc);
        return 1;
    }
    cord_linkd_core_t* core = nullptr;
    rc = cord_linkd_core_create(&core, &cfg, transport);
    if (rc != CORD_OK) {
        std::fprintf(stderr, "cord-linkd: 核心初始化失败 rc=%d (%s)\n", rc, cord_err_str(rc));
        cord_link_sock_destroy(&transport);
        return 1;
    }
    rc = cord_linkd_core_start(core);
    if (rc != CORD_OK) {
        std::fprintf(stderr, "cord-linkd: 核心启动失败 rc=%d\n", rc);
        cord_linkd_core_destroy(core);
        cord_link_sock_destroy(&transport);
        return 1;
    }
    if (have_isolated) {
        uint32_t offenders = 0u;
        int32_t vrc = linkd_verify_threads_avoid_isolated(&iso_mask, &offenders);
        if (vrc != CORD_OK) {
            std::fprintf(stderr, "cord-linkd: 检测到 %u 个线程落入隔离核，拒绝运行\n", offenders);
            (void)cord_linkd_core_shutdown(core, 1000u);
            cord_linkd_core_destroy(core);
            cord_link_sock_destroy(&transport);
            return 5;
        }
    }

    int32_t step_rc = CORD_OK;
    uint64_t prev_activity = 0u;
    uint64_t last_active_ns = cord_now_mono_ns();
    uint32_t next_timeout = CORD_LINKD_TIMEOUT_US(150u);
    while (g_stop_requested == 0) {
        step_rc = cord_linkd_core_step(core, next_timeout);
        if (step_rc != CORD_OK) {
            std::fprintf(stderr, "cord-linkd: 事件循环错误 rc=%d\n", step_rc);
            break;
        }
        const cord_linkd_stats_t* cur_st = cord_linkd_core_stats(core);
        const uint64_t cur_activity =
            (cur_st != nullptr) ? (cur_st->frames_tx + cur_st->frames_rx) : prev_activity;
        if (cur_activity != prev_activity) {
            prev_activity = cur_activity;
            last_active_ns = cord_now_mono_ns();
            /* 活跃突发期零休眠连拍，彻底消除 2ms 轮询地板 */
            next_timeout = 0u;
        } else {
            const uint64_t idle_ns = cord_now_mono_ns() - last_active_ns;
            /* 20ms 内有流量用 150us ppoll（入包 5us 内硬件唤醒、本地 SHM 导出最坏 <=150us）；长空闲退避至 1ms */
            next_timeout = (idle_ns < 20000000ULL) ? CORD_LINKD_TIMEOUT_US(150u) : CORD_LINKD_TIMEOUT_US(1000u);
        }
    }
    rc = cord_linkd_core_shutdown(core, 2000u);
    if (rc != CORD_OK) {
        std::fprintf(stderr, "cord-linkd: 优雅停机失败 rc=%d (%s)\n", rc, cord_err_str(rc));
    }
    const cord_linkd_stats_t* st = cord_linkd_core_stats(core);
    if (st != nullptr) {
        std::fprintf(
            stderr,
            "cord-linkd: stats tx=%llu rx=%llu drop=%llu crc_err=%llu order_drop=%llu "
            "rejected=%llu blob_tx=%llu blob_rx=%llu\n",
            static_cast<unsigned long long>(st->frames_tx), static_cast<unsigned long long>(st->frames_rx),
            static_cast<unsigned long long>(st->frames_dropped),
            static_cast<unsigned long long>(st->crc_errors), static_cast<unsigned long long>(st->order_drops),
            static_cast<unsigned long long>(st->rejected_wildcard),
            static_cast<unsigned long long>(st->blob_tx), static_cast<unsigned long long>(st->blob_rx));
    }
    cord_linkd_core_destroy(core);
    cord_link_sock_destroy(&transport);
    if (rc != CORD_OK) {
        return 4;
    }
    return (step_rc == CORD_OK) ? 0 : 1;
}
