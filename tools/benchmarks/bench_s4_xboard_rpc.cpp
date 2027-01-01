/**
 * @file bench_s4_xboard_rpc.cpp
 * @brief S4_XBOARD_RPC 压测：256B JSON SVC_RING 串行 + 多客户端并发 + SIGKILL 强杀槽回收与零槽位泄漏。
 */

#include "bench_stats.hpp"

#include <cord/service.h>

#include <atomic>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

constexpr uint32_t kRpcPayloadBytes = 256u;

}  // namespace

int main(int argc, char** argv) {
    uint32_t serial_iters = 500u;
    uint32_t concurrency = 7u; /* 槽 0 预留急停，普通并发槽位为 1..7 */
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--iters" && i + 1 < argc) {
            if (!cord::bench::parse_u32_arg(argv[++i], 10u, 50000u, serial_iters)) {
                return 2;
            }
        } else if (arg == "--concurrency" && i + 1 < argc) {
            if (!cord::bench::parse_u32_arg(argv[++i], 1u, 16u, concurrency)) {
                return 2;
            }
        } else {
            std::fprintf(stderr, "S4_XBOARD_RPC: unknown arg: %s\n", arg.c_str());
            return 2;
        }
    }

    cord::bench::ScopedRuntimeDir rt_dir("s4");
    const std::string svc_name = "cord/sys/bench_s4/rpc";

    cord_svc_t srv{};
    cord_svc_opts_t sopts CORD_SVC_OPTS_INIT;
    sopts.max_payload_bytes = kRpcPayloadBytes;
    if (cord_svc_create(&srv, svc_name.c_str(), &sopts) != CORD_OK) {
        std::fprintf(stderr, "S4_XBOARD_RPC: cord_svc_create failed\n");
        return 1;
    }

    /* 1. 先在单线程前测一次 SIGKILL 客户端强杀回收（避免多线程 fork UB） */
    uint64_t sigkill_reclaim_us = 0u;
    bool sigkill_reclaimed = false;
    {
        const pid_t child = ::fork();
        if (child < 0) {
            std::fprintf(stderr, "S4_XBOARD_RPC: fork failed\n");
            cord_svc_close(&srv);
            return 1;
        }
        if (child == 0) {
            cord_svc_t c{};
            cord_svc_opts_t copts CORD_SVC_OPTS_INIT;
            if (cord_svc_open(&c, svc_name.c_str(), &copts) == CORD_OK) {
                char req[kRpcPayloadBytes]{};
                std::snprintf(req, sizeof(req), "{\"op\":\"hold\",\"seq\":1}");
                char resp[kRpcPayloadBytes]{};
                uint32_t rlen = 0u;
                (void)cord_svc_call(&c, req, static_cast<uint32_t>(std::strlen(req)), resp, sizeof(resp),
                                    &rlen, 5000u);
            }
            ::_exit(0);
        }
        /* 等待服务端收到子进程请求，随后强杀子进程并回复释放槽位 */
        cord_svc_token_t tok CORD_SVC_TOKEN_INIT;
        char req[kRpcPayloadBytes]{};
        uint32_t req_len = 0u;
        for (int tries = 0; tries < 100; ++tries) {
            if (cord_svc_poll_req(&srv, &tok, req, sizeof(req), &req_len, 20u) == CORD_OK) {
                const uint64_t k0 = cord_now_mono_ns();
                (void)::kill(child, SIGKILL);
                int wst = 0;
                (void)::waitpid(child, &wst, 0);
                const char* ok_r = "{\"ok\":true}";
                if (cord_svc_reply(&srv, &tok, CORD_OK, ok_r, static_cast<uint32_t>(std::strlen(ok_r))) ==
                    CORD_OK) {
                    sigkill_reclaim_us = (cord_now_mono_ns() - k0) / 1000ull;
                    sigkill_reclaimed = true;
                }
                break;
            }
        }
        if (!sigkill_reclaimed) {
            (void)::kill(child, SIGKILL);
            int wst = 0;
            (void)::waitpid(child, &wst, 0);
            std::fprintf(stderr, "S4_XBOARD_RPC: sigkill reclaim handshake failed\n");
            cord_svc_close(&srv);
            return 1;
        }
    }

    /* 1b. 满 7 槽同时在途探活（槽 0 预留急停，普通槽 1..7 必须全部可同时占用，证实强杀后 0 槽位泄漏） */
    bool full_7slot_ok = false;
    {
        constexpr uint32_t kNormalSlots = 7u;
        std::atomic<uint32_t> inflight_ok{0u};
        std::vector<std::thread> probe_clients;
        probe_clients.reserve(kNormalSlots);
        for (uint32_t s = 0u; s < kNormalSlots; ++s) {
            probe_clients.emplace_back([&, s]() {
                cord_svc_t c{};
                cord_svc_opts_t copts CORD_SVC_OPTS_INIT;
                if (cord_svc_open(&c, svc_name.c_str(), &copts) != CORD_OK) {
                    return;
                }
                char req[kRpcPayloadBytes]{};
                const int n = std::snprintf(req, sizeof(req), "{\"op\":\"slot_probe\",\"idx\":%u}", s);
                char resp[kRpcPayloadBytes]{};
                uint32_t rlen = 0u;
                if (cord_svc_call(&c, req, static_cast<uint32_t>(n), resp, sizeof(resp), &rlen, 2000u) ==
                    CORD_OK) {
                    inflight_ok.fetch_add(1u, std::memory_order_relaxed);
                }
                cord_svc_close(&c);
            });
        }
        std::vector<cord_svc_token_t> held_tokens;
        held_tokens.reserve(kNormalSlots);
        char req_buf[kRpcPayloadBytes]{};
        const uint64_t probe_deadline = cord_now_mono_ns() + 1500000000ull;
        while (held_tokens.size() < kNormalSlots && cord_now_mono_ns() < probe_deadline) {
            cord_svc_token_t t CORD_SVC_TOKEN_INIT;
            uint32_t rlen = 0u;
            if (cord_svc_poll_req(&srv, &t, req_buf, sizeof(req_buf), &rlen, 10u) == CORD_OK) {
                held_tokens.push_back(t);
            }
        }
        const char* probe_ok = "{\"ok\":true}";
        uint32_t replied = 0u;
        for (const auto& t : held_tokens) {
            if (cord_svc_reply(&srv, &t, CORD_OK, probe_ok, static_cast<uint32_t>(std::strlen(probe_ok))) ==
                CORD_OK) {
                ++replied;
            }
        }
        for (std::thread& pt : probe_clients) {
            pt.join();
        }
        full_7slot_ok = (held_tokens.size() == kNormalSlots && replied == kNormalSlots &&
                         inflight_ok.load(std::memory_order_relaxed) == kNormalSlots);
    }

    /* 2. 启动常驻服务端线程 */
    std::atomic<bool> stop_srv{false};
    std::thread srv_thread([&]() {
        char req[kRpcPayloadBytes]{};
        const char* resp = "{\"ok\":true,\"status\":\"bench_s4_ok\"}";
        const uint32_t resp_len = static_cast<uint32_t>(std::strlen(resp));
        while (!stop_srv.load(std::memory_order_acquire)) {
            cord_svc_token_t tok CORD_SVC_TOKEN_INIT;
            uint32_t req_len = 0u;
            if (cord_svc_poll_req(&srv, &tok, req, sizeof(req), &req_len, 10u) == CORD_OK) {
                (void)cord_svc_reply(&srv, &tok, CORD_OK, resp, resp_len);
            }
        }
    });

    /* 3. 串行 RTT 基准 */
    cord::bench::SampleBuffer serial_samples(serial_iters);
    uint64_t serial_ok = 0u;
    {
        cord_svc_t cli{};
        cord_svc_opts_t copts CORD_SVC_OPTS_INIT;
        if (cord_svc_open(&cli, svc_name.c_str(), &copts) == CORD_OK) {
            char req[kRpcPayloadBytes]{};
            char resp[kRpcPayloadBytes]{};
            for (uint32_t i = 0u; i < serial_iters; ++i) {
                const int n = std::snprintf(req, sizeof(req),
                                            "{\"op\":\"diag\",\"seq\":%u,\"pad\":\"0123456789abcdef\"}", i);
                uint32_t rlen = 0u;
                const uint64_t t0 = cord_now_mono_ns();
                const int32_t rc =
                    cord_svc_call(&cli, req, static_cast<uint32_t>(n), resp, sizeof(resp), &rlen, 1000u);
                const uint64_t t1 = cord_now_mono_ns();
                if (rc == CORD_OK) {
                    serial_ok += 1u;
                    serial_samples.record_ns(t1 - t0);
                }
            }
            cord_svc_close(&cli);
        }
    }

    /* 4. 并发多客户端压测（验证 0 槽位泄漏；超过 7 槽争抢遇 BUSY 退避重试） */
    const uint32_t per_client = 40u;
    std::atomic<uint64_t> conc_ok{0u};
    std::atomic<uint64_t> conc_busy_retries{0u};
    std::vector<std::thread> clients;
    clients.reserve(concurrency);
    for (uint32_t cidx = 0u; cidx < concurrency; ++cidx) {
        clients.emplace_back([&, cidx]() {
            cord_svc_t cli{};
            cord_svc_opts_t copts CORD_SVC_OPTS_INIT;
            if (cord_svc_open(&cli, svc_name.c_str(), &copts) != CORD_OK) {
                return;
            }
            char req[kRpcPayloadBytes]{};
            char resp[kRpcPayloadBytes]{};
            for (uint32_t k = 0u; k < per_client; ++k) {
                const int n =
                    std::snprintf(req, sizeof(req), "{\"op\":\"diag\",\"cid\":%u,\"k\":%u}", cidx, k);
                uint32_t rlen = 0u;
                int32_t rc = CORD_ERR_BUSY;
                const uint64_t retry_deadline = cord_now_mono_ns() + 500000000ull; /* 500ms 退避预算 */
                for (uint32_t attempt = 0u;; ++attempt) {
                    rc = cord_svc_call(&cli, req, static_cast<uint32_t>(n), resp, sizeof(resp), &rlen, 1000u);
                    if (rc != CORD_ERR_BUSY || cord_now_mono_ns() >= retry_deadline) {
                        break;
                    }
                    conc_busy_retries.fetch_add(1u, std::memory_order_relaxed);
                    if (attempt < 32u) {
                        std::this_thread::yield();
                    } else {
                        ::usleep(50u);
                    }
                }
                if (rc == CORD_OK) {
                    conc_ok.fetch_add(1u, std::memory_order_relaxed);
                }
            }
            cord_svc_close(&cli);
        });
    }
    for (std::thread& t : clients) {
        t.join();
    }

    stop_srv.store(true, std::memory_order_release);
    srv_thread.join();
    cord_svc_close(&srv);

    const cord::bench::LatencySummary sum = serial_samples.compute();
    const uint64_t expected_conc = static_cast<uint64_t>(concurrency) * per_client;
    const cord::bench::HostEnvInfo env = cord::bench::collect_host_env();
    std::printf(
        "S4_XBOARD_RPC (local_shm) kernel=%s arch=%s affinity=%s serial=%llu/%u conc=%llu/%llu "
        "busy_retries=%llu sigkill_reclaim=%lluus full_7slot=%u\n"
        "  serial_rtt: p50=%.2fus p99=%.2fus p999=%.2fus max=%.2fus\n",
        env.kernel_release.c_str(), env.machine.c_str(), env.affinity_mask.c_str(),
        static_cast<unsigned long long>(serial_ok), serial_iters,
        static_cast<unsigned long long>(conc_ok.load()), static_cast<unsigned long long>(expected_conc),
        static_cast<unsigned long long>(conc_busy_retries.load()),
        static_cast<unsigned long long>(sigkill_reclaim_us), full_7slot_ok ? 1u : 0u, sum.p50_us, sum.p99_us,
        sum.p999_us, sum.max_us);

    return (sigkill_reclaimed && full_7slot_ok && serial_ok == serial_iters &&
            conc_ok.load() == expected_conc && serial_samples.overflow_count() == 0u)
               ? 0
               : 1;
}
