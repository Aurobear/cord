/**
 * @file bench_s1_100dof.cpp
 * @brief S1_100DOF 压测：100 轴拆 3 组（lower 1kHz / upper 500Hz / hands 200Hz）跨 3 域并发 +
 * 局部故障零连坐。
 */

#include "bench_stats.hpp"

#include <cord/channel.h>
#include <cord/pod/joint.h>
#include <cord/safety.h>

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

namespace {

struct GroupSpec {
    const char* name;
    const char* chan_name;
    uint32_t domain_id;
    uint32_t joints;
    uint32_t period_us;
    bool inject_local_fault;
};

struct GroupResult {
    uint64_t frames = 0u;
    uint64_t tears = 0u;
    uint64_t missed = 0u;
    uint64_t overflow = 0u;
    uint32_t saw_global_estop = 0u;
    uint32_t saw_peer_fault = 0u;
    uint32_t self_stay_run = 1u;
    bool safety_open_ok = false;
    cord::bench::LatencySummary lat{};
};

void run_domain_group(const GroupSpec& spec, const std::string& safety_name, uint64_t start_ns,
                      uint64_t warmup_end_ns, uint64_t stop_ns, GroupResult& out_res) {
    cord_chan_t wch{};
    cord_chan_opts_t wopts CORD_CHAN_OPTS_INIT;
    wopts.flags = CORD_CHAN_F_HAS_FUTEX;
    wopts.slot_stride_bytes = static_cast<uint32_t>(sizeof(cord_joint_state_t));
    wopts.slot_count = spec.joints;
    wopts.ring_depth = 16u;
    if (cord_chan_create(&wch, spec.chan_name, &wopts) != CORD_OK) {
        return;
    }

    cord_safety_t safety{};
    cord_safety_opts_t sopts CORD_SAFETY_OPTS_INIT;
    sopts.flags = CORD_SAFETY_F_WRITER_DOMAIN;
    sopts.domain_id = spec.domain_id;
    if (cord_safety_open(&safety, safety_name.c_str(), &sopts) != CORD_OK) {
        cord_chan_close(&wch);
        return;
    }
    out_res.safety_open_ok = true;

    const uint32_t payload_bytes = spec.joints * static_cast<uint32_t>(sizeof(cord_joint_state_t));
    std::atomic<bool> done{false};

    std::thread reader([&]() {
        cord_chan_t rch{};
        cord_chan_opts_t ropts CORD_CHAN_OPTS_INIT;
        if (cord_chan_open(&rch, spec.chan_name, &ropts) != CORD_OK) {
            return;
        }
        std::vector<cord_joint_state_t> rx_buf(spec.joints);
        const std::size_t cap =
            static_cast<std::size_t>((stop_ns - warmup_end_ns) / (spec.period_us * 1000ull)) + 1024u;
        cord::bench::SampleBuffer samples(cap);
        cord_cursor_t cur CORD_CURSOR_INIT;
        cord_frame_meta_t meta CORD_FRAME_META_INIT;
        uint32_t last_seq = 0u;

        while (!done.load(std::memory_order_acquire)) {
            uint32_t missed = 0u;
            const int32_t rc = cord_chan_read_next(&rch, &cur, rx_buf.data(), payload_bytes, &meta, &missed);
            if (rc == CORD_OK) {
                last_seq = meta.frame_seq;
                const uint64_t rx_ns = cord_now_mono_ns();
                if (rx_ns >= warmup_end_ns) {
                    out_res.frames += 1u;
                    out_res.missed += missed;
                    if (rx_buf.front().update_seq != rx_buf.back().update_seq) {
                        out_res.tears += 1u;
                    }
                    if (rx_ns >= rx_buf.front().stamp_mono_ns) {
                        samples.record_ns(rx_ns - rx_buf.front().stamp_mono_ns);
                    }
                }
            } else {
                (void)cord_chan_wait(&rch, last_seq, 2u);
            }
        }
        cord_chan_close(&rch);
        out_res.overflow = samples.overflow_count();
        out_res.lat = samples.compute();
    });

    std::vector<cord_joint_state_t> tx_buf(spec.joints);
    cord_frame_meta_t meta CORD_FRAME_META_INIT;
    uint32_t seq = 0u;
    uint64_t next_tick_ns = start_ns;
    const uint64_t fault_inject_ns = warmup_end_ns + ((stop_ns - warmup_end_ns) / 2u);

    while (cord_now_mono_ns() < stop_ns) {
        seq += 1u;
        const uint64_t now = cord_now_mono_ns();
        for (uint32_t j = 0u; j < spec.joints; ++j) {
            tx_buf[j].stamp_mono_ns = now;
            tx_buf[j].update_seq = seq;
            tx_buf[j].joint_id = j;
            tx_buf[j].q = static_cast<double>(seq) * 0.0005;
        }
        meta.write_mono_ns = now;
        (void)cord_chan_write(&wch, tx_buf.data(), payload_bytes, &meta);

        {
            const bool local_fault = spec.inject_local_fault && (now >= fault_inject_ns);
            cord_domain_safety_t dom CORD_DOMAIN_SAFETY_INIT;
            dom.domain_session_id = spec.domain_id + 1u;
            dom.active_epoch = 1u;
            dom.domain_fsm_state = local_fault ? CORD_FSM_FAULT : CORD_FSM_RUN;
            dom.domain_flags = CORD_DOM_F_ONLINE | (local_fault ? CORD_DOM_F_FAULT_ACTIVE : 0u);
            dom.fault_scope = CORD_FAULT_SCOPE_LOCAL;
            dom.heartbeat = seq;
            dom.heartbeat_timeout_ms = 500u;
            dom.last_update_mono_ns = now;
            dom.domain_revision = seq;
            (void)cord_safety_write_domain(&safety, spec.domain_id, &dom);

            if (!spec.inject_local_fault) {
                cord_safety_snapshot_t snap{};
                snap.struct_size = static_cast<uint32_t>(sizeof(snap));
                if (cord_safety_read(&safety, &snap) == CORD_OK) {
                    if (snap.global.global_estop_latch != 0u) {
                        out_res.saw_global_estop = 1u;
                    }
                    if ((snap.slot_valid_mask & (1u << 2)) != 0u &&
                        snap.domains[2].domain_fsm_state == CORD_FSM_FAULT) {
                        out_res.saw_peer_fault = 1u;
                    }
                    if ((snap.slot_valid_mask & (1u << spec.domain_id)) != 0u &&
                        snap.domains[spec.domain_id].domain_fsm_state != CORD_FSM_RUN) {
                        out_res.self_stay_run = 0u;
                    }
                }
            }
        }

        next_tick_ns += static_cast<uint64_t>(spec.period_us) * 1000ull;
        cord::bench::sleep_until_mono_ns(next_tick_ns);
    }

    done.store(true, std::memory_order_release);
    reader.join();
    cord_safety_close(&safety);
    cord_chan_close(&wch);
}

}  // namespace

int main(int argc, char** argv) {
    uint32_t duration_ms = 2000u;
    uint32_t warmup_ms = 500u;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--duration-ms") {
            if (i + 1 >= argc || !cord::bench::parse_u32_arg(argv[++i], 100u, 600000u, duration_ms)) {
                std::fprintf(stderr, "S1_100DOF: invalid --duration-ms\n");
                return 2;
            }
        } else if (arg == "--warmup-ms") {
            if (i + 1 >= argc || !cord::bench::parse_u32_arg(argv[++i], 0u, 60000u, warmup_ms)) {
                std::fprintf(stderr, "S1_100DOF: invalid --warmup-ms\n");
                return 2;
            }
        } else {
            std::fprintf(stderr, "S1_100DOF: unknown arg: %s\n", arg.c_str());
            return 2;
        }
    }

    cord::bench::ScopedRuntimeDir rt_dir("s1_100dof");
    /* 使用压测专属安全页名，避免与宿主可能运行的生产 cord/sys/safety/state 冲突 */
    const std::string safety_name = "cord/sys/s1_100dof/safety";

    /* 域 0(lower) 属 global_critical_mask；域 1(upper)/域 2(hands) 为局部非连坐域 */
    cord_safety_t safety_owner{};
    cord_safety_opts_t sopts CORD_SAFETY_OPTS_INIT;
    sopts.flags = CORD_SAFETY_F_WRITER_GLOBAL;
    sopts.active_domain_mask = (1u << 0) | (1u << 1) | (1u << 2);
    sopts.global_critical_mask = (1u << 0);
    sopts.estop_only_mask = 0u;
    if (cord_safety_create(&safety_owner, safety_name.c_str(), &sopts) != CORD_OK) {
        std::fprintf(stderr, "S1_100DOF: cord_safety_create failed\n");
        return 1;
    }

    /* 36 + 32 + 32 = 100 轴 */
    const GroupSpec specs[3] = {
        {"lower_1khz", "cord/actuator/lower_bench/state", 0u, 36u, 1000u, false},
        {"upper_500hz", "cord/actuator/upper_bench/state", 1u, 32u, 2000u, false},
        {"hands_200hz", "cord/actuator/hands_bench/state", 2u, 32u, 5000u, true},
    };
    GroupResult results[3]{};

    const uint64_t start_ns = cord_now_mono_ns();
    const uint64_t warmup_end_ns = start_ns + static_cast<uint64_t>(warmup_ms) * 1000000ull;
    const uint64_t stop_ns = warmup_end_ns + static_cast<uint64_t>(duration_ms) * 1000000ull;

    std::thread t0(run_domain_group, std::cref(specs[0]), std::cref(safety_name), start_ns, warmup_end_ns,
                   stop_ns, std::ref(results[0]));
    std::thread t1(run_domain_group, std::cref(specs[1]), std::cref(safety_name), start_ns, warmup_end_ns,
                   stop_ns, std::ref(results[1]));
    std::thread t2(run_domain_group, std::cref(specs[2]), std::cref(safety_name), start_ns, warmup_end_ns,
                   stop_ns, std::ref(results[2]));
    t0.join();
    t1.join();
    t2.join();
    cord_safety_close(&safety_owner);

    const cord::bench::HostEnvInfo env = cord::bench::collect_host_env();
    std::printf("S1_100DOF kernel=%s arch=%s affinity=%s total_dof=100 duration_ms=%u\n",
                env.kernel_release.c_str(), env.machine.c_str(), env.affinity_mask.c_str(), duration_ms);
    bool ok = true;
    for (int i = 0; i < 3; ++i) {
        std::printf(
            "  %s (%u dof): frames=%llu missed=%llu tears=%llu overflow=%llu p50=%.2fus p99=%.2fus "
            "p999=%.2fus max=%.2fus global_estop=%u saw_d2_fault=%u stay_run=%u\n",
            specs[i].name, specs[i].joints, static_cast<unsigned long long>(results[i].frames),
            static_cast<unsigned long long>(results[i].missed),
            static_cast<unsigned long long>(results[i].tears),
            static_cast<unsigned long long>(results[i].overflow), results[i].lat.p50_us,
            results[i].lat.p99_us, results[i].lat.p999_us, results[i].lat.max_us, results[i].saw_global_estop,
            results[i].saw_peer_fault, results[i].self_stay_run);
        if (!results[i].safety_open_ok || results[i].tears != 0u || results[i].frames == 0u ||
            results[i].overflow != 0u || results[i].saw_global_estop != 0u) {
            ok = false;
        }
        if (!specs[i].inject_local_fault &&
            (results[i].saw_peer_fault == 0u || results[i].self_stay_run == 0u)) {
            ok = false;
        }
    }
    return ok ? 0 : 1;
}
