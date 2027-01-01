/**
 * @file bench_s1_local_ctrl.cpp
 * @brief S1_LOCAL_CTRL 压测：1kHz 32 关节 4096B SNAPSHOT_RING，1 写 + 3 并发读（1kHz/1kHz/20Hz）。
 */

#include "bench_stats.hpp"

#include <cord/channel.h>
#include <cord/pod/joint.h>

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>

namespace {

constexpr uint32_t kJointCount = 32u;
constexpr uint32_t kPayloadBytes = kJointCount * static_cast<uint32_t>(sizeof(cord_joint_state_t));
static_assert(kPayloadBytes == 4096u, "S1_LOCAL_CTRL payload must be 4096B");

struct ReaderStats {
    uint64_t frames = 0u;
    uint64_t tears = 0u;
    uint64_t missed = 0u;
    uint64_t overflow = 0u;
    cord::bench::LatencySummary lat{};
};

void run_reader(const std::string& chan_name, uint32_t period_us, uint64_t warmup_end_ns, uint64_t stop_ns,
                std::size_t sample_cap, std::atomic<bool>& stop_flag, ReaderStats& out_stats) {
    cord_chan_t ch{};
    cord_chan_opts_t opts CORD_CHAN_OPTS_INIT;
    if (cord_chan_open(&ch, chan_name.c_str(), &opts) != CORD_OK) {
        return;
    }

    cord::bench::SampleBuffer samples(sample_cap);
    cord_joint_state_t frame[kJointCount]{};
    cord_cursor_t cur CORD_CURSOR_INIT;
    cord_frame_meta_t meta CORD_FRAME_META_INIT;
    uint32_t last_seq = 0u;

    while (!stop_flag.load(std::memory_order_acquire)) {
        const uint64_t now = cord_now_mono_ns();
        if (now >= stop_ns) {
            break;
        }
        int32_t rc = CORD_ERR_AGAIN;
        if (period_us <= 1000u) {
            uint32_t missed = 0u;
            rc = cord_chan_read_next(&ch, &cur, frame, kPayloadBytes, &meta, &missed);
            if (rc == CORD_OK) {
                const uint64_t rx_ns = cord_now_mono_ns();
                if (rx_ns >= warmup_end_ns) {
                    out_stats.frames += 1u;
                    out_stats.missed += missed;
                    if (frame[0].update_seq != frame[kJointCount - 1u].update_seq ||
                        frame[0].stamp_mono_ns != frame[kJointCount - 1u].stamp_mono_ns) {
                        out_stats.tears += 1u;
                    }
                    if (rx_ns >= frame[0].stamp_mono_ns) {
                        samples.record_ns(rx_ns - frame[0].stamp_mono_ns);
                    }
                }
            } else {
                (void)cord_chan_wait(&ch, last_seq, 2u);
            }
            if (rc == CORD_OK) {
                last_seq = meta.frame_seq;
            }
        } else {
            rc = cord_chan_read_latest(&ch, frame, kPayloadBytes, &meta);
            if (rc == CORD_OK) {
                const uint64_t rx_ns = cord_now_mono_ns();
                if (rx_ns >= warmup_end_ns) {
                    out_stats.frames += 1u;
                    if (frame[0].update_seq != frame[kJointCount - 1u].update_seq) {
                        out_stats.tears += 1u;
                    }
                }
            }
            cord::bench::sleep_until_mono_ns(now + static_cast<uint64_t>(period_us) * 1000ull);
        }
    }

    cord_chan_close(&ch);
    out_stats.overflow = samples.overflow_count();
    out_stats.lat = samples.compute();
}

}  // namespace

int main(int argc, char** argv) {
    uint32_t duration_ms = 2000u;
    uint32_t warmup_ms = 500u;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--duration-ms") {
            if (i + 1 >= argc || !cord::bench::parse_u32_arg(argv[++i], 100u, 600000u, duration_ms)) {
                std::fprintf(stderr, "S1_LOCAL_CTRL: invalid --duration-ms\n");
                return 2;
            }
        } else if (arg == "--warmup-ms") {
            if (i + 1 >= argc || !cord::bench::parse_u32_arg(argv[++i], 0u, 60000u, warmup_ms)) {
                std::fprintf(stderr, "S1_LOCAL_CTRL: invalid --warmup-ms\n");
                return 2;
            }
        } else {
            std::fprintf(stderr, "S1_LOCAL_CTRL: unknown arg: %s\n", arg.c_str());
            return 2;
        }
    }

    cord::bench::ScopedRuntimeDir rt_dir("s1");
    const std::string chan_name = "cord/actuator/s1_bench/state";

    cord_chan_t writer{};
    cord_chan_opts_t wopts CORD_CHAN_OPTS_INIT;
    wopts.flags = CORD_CHAN_F_HAS_FUTEX;
    wopts.slot_stride_bytes = static_cast<uint32_t>(sizeof(cord_joint_state_t));
    wopts.slot_count = kJointCount;
    wopts.ring_depth = 16u;
    if (cord_chan_create(&writer, chan_name.c_str(), &wopts) != CORD_OK) {
        std::fprintf(stderr, "S1_LOCAL_CTRL: cord_chan_create failed\n");
        return 1;
    }

    const uint64_t start_ns = cord_now_mono_ns();
    const uint64_t warmup_end_ns = start_ns + static_cast<uint64_t>(warmup_ms) * 1000000ull;
    const uint64_t stop_ns = warmup_end_ns + static_cast<uint64_t>(duration_ms) * 1000000ull;
    const std::size_t sample_cap = static_cast<std::size_t>(duration_ms) * 2u + 1024u;

    std::atomic<bool> stop_flag{false};
    ReaderStats r_wbc{};
    ReaderStats r_rec{};
    ReaderStats r_watch{};

    std::thread t_wbc(run_reader, chan_name, 1000u, warmup_end_ns, stop_ns, sample_cap, std::ref(stop_flag),
                      std::ref(r_wbc));
    std::thread t_rec(run_reader, chan_name, 1000u, warmup_end_ns, stop_ns, sample_cap, std::ref(stop_flag),
                      std::ref(r_rec));
    std::thread t_watch(run_reader, chan_name, 50000u, warmup_end_ns, stop_ns, 1024u, std::ref(stop_flag),
                        std::ref(r_watch));

    cord_joint_state_t tx_frame[kJointCount]{};
    cord_frame_meta_t meta CORD_FRAME_META_INIT;
    uint32_t seq = 0u;
    uint64_t next_tick_ns = start_ns;

    while (cord_now_mono_ns() < stop_ns) {
        seq += 1u;
        const uint64_t tx_ns = cord_now_mono_ns();
        for (uint32_t j = 0u; j < kJointCount; ++j) {
            tx_frame[j].stamp_mono_ns = tx_ns;
            tx_frame[j].update_seq = seq;
            tx_frame[j].joint_id = j;
            tx_frame[j].q = static_cast<double>(seq) * 0.001;
        }
        meta.write_mono_ns = tx_ns;
        (void)cord_chan_write(&writer, tx_frame, kPayloadBytes, &meta);
        next_tick_ns += 1000000ull;
        cord::bench::sleep_until_mono_ns(next_tick_ns);
    }

    stop_flag.store(true, std::memory_order_release);
    t_wbc.join();
    t_rec.join();
    t_watch.join();
    cord_chan_close(&writer);

    const cord::bench::HostEnvInfo env = cord::bench::collect_host_env();
    std::printf(
        "S1_LOCAL_CTRL kernel=%s arch=%s gov=%s affinity=%s duration_ms=%u warmup_ms=%u\n"
        "  wbc_1khz: frames=%llu missed=%llu tears=%llu overflow=%llu p50=%.2fus p99=%.2fus p999=%.2fus "
        "max=%.2fus\n"
        "  rec_1khz: frames=%llu missed=%llu tears=%llu overflow=%llu p50=%.2fus p99=%.2fus p999=%.2fus "
        "max=%.2fus\n"
        "  watch_20hz: frames=%llu tears=%llu\n",
        env.kernel_release.c_str(), env.machine.c_str(), env.cpu_governor.c_str(), env.affinity_mask.c_str(),
        duration_ms, warmup_ms, static_cast<unsigned long long>(r_wbc.frames),
        static_cast<unsigned long long>(r_wbc.missed), static_cast<unsigned long long>(r_wbc.tears),
        static_cast<unsigned long long>(r_wbc.overflow), r_wbc.lat.p50_us, r_wbc.lat.p99_us,
        r_wbc.lat.p999_us, r_wbc.lat.max_us, static_cast<unsigned long long>(r_rec.frames),
        static_cast<unsigned long long>(r_rec.missed), static_cast<unsigned long long>(r_rec.tears),
        static_cast<unsigned long long>(r_rec.overflow), r_rec.lat.p50_us, r_rec.lat.p99_us,
        r_rec.lat.p999_us, r_rec.lat.max_us, static_cast<unsigned long long>(r_watch.frames),
        static_cast<unsigned long long>(r_watch.tears));

    if (r_wbc.tears != 0u || r_rec.tears != 0u || r_watch.tears != 0u || r_wbc.frames == 0u ||
        r_rec.frames == 0u || r_watch.frames == 0u || r_wbc.overflow != 0u || r_rec.overflow != 0u) {
        return 1;
    }
    return 0;
}
