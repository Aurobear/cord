/**
 * @file bench_s2_local_blob.cpp
 * @brief S2_LOCAL_BLOB 压测：30Hz × 256KB（或 6MB 档），1 生产 + 2 零拷贝消费，统计 acquire 耗时与 RSS 增量。
 */

#include "bench_stats.hpp"

#include <cord/blob.h>

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>

namespace {

struct ConsumerResult {
    uint64_t frames = 0u;
    uint64_t evicted = 0u;
    uint64_t missed = 0u;
    uint64_t corrupt = 0u;
    cord::bench::LatencySummary acquire_lat{};
};

void run_consumer(const std::string& name, uint32_t expected_bytes, uint64_t warmup_end_ns, uint64_t stop_ns,
                  std::size_t cap, std::atomic<bool>& stop_flag, ConsumerResult& out) {
    cord_blob_t bh{};
    cord_blob_opts_t opts CORD_BLOB_OPTS_INIT;
    if (cord_blob_open(&bh, name.c_str(), &opts) != CORD_OK) {
        return;
    }

    cord::bench::SampleBuffer samples(cap);
    cord_cursor_t cur CORD_CURSOR_INIT;
    uint32_t last_seq = 0u;

    while (!stop_flag.load(std::memory_order_acquire) && cord_now_mono_ns() < stop_ns) {
        cord_blob_lease_t lease CORD_BLOB_LEASE_INIT;
        uint32_t missed = 0u;
        const uint64_t t0 = cord_now_mono_ns();
        const int32_t rc = cord_blob_acquire_next(&bh, &cur, &lease, &missed);
        const uint64_t t1 = cord_now_mono_ns();
        if (rc == CORD_OK) {
            const cord_blob_hdr_t* hdr = nullptr;
            const void* payload = nullptr;
            uint32_t bytes = 0u;
            const int32_t vrc = cord_blob_view(&bh, &lease, &hdr, &payload, &bytes);
            if (vrc == CORD_OK && hdr != nullptr && payload != nullptr && bytes == expected_bytes) {
                last_seq = cur.last_seq;
                const auto* p = static_cast<const uint8_t*>(payload);
                const uint8_t tag = static_cast<uint8_t>(hdr->frame_seq & 0xFFu);
                if (t1 >= warmup_end_ns) {
                    out.frames += 1u;
                    out.missed += missed;
                    if (p[0] != tag || p[bytes - 1u] != tag) {
                        out.corrupt += 1u;
                    }
                    samples.record_ns(t1 - t0);
                }
            } else if (vrc == CORD_ERR_LEASE_EVICTED) {
                out.evicted += 1u;
            }
            const int32_t rrc = cord_blob_release(&bh, &lease);
            if (rrc == CORD_ERR_LEASE_EVICTED) {
                out.evicted += 1u;
            }
        } else {
            (void)cord_blob_wait(&bh, last_seq, 5u);
        }
    }

    (void)cord_blob_close(&bh);
    out.acquire_lat = samples.compute();
}

}  // namespace

int main(int argc, char** argv) {
    uint32_t duration_ms = 2000u;
    uint32_t warmup_ms = 300u;
    uint32_t slot_bytes = 256u * 1024u;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--duration-ms") {
            if (i + 1 >= argc || !cord::bench::parse_u32_arg(argv[++i], 100u, 600000u, duration_ms)) {
                std::fprintf(stderr, "S2_LOCAL_BLOB: invalid --duration-ms\n");
                return 2;
            }
        } else if (arg == "--warmup-ms") {
            if (i + 1 >= argc || !cord::bench::parse_u32_arg(argv[++i], 0u, 60000u, warmup_ms)) {
                std::fprintf(stderr, "S2_LOCAL_BLOB: invalid --warmup-ms\n");
                return 2;
            }
        } else if (arg == "--slot-bytes") {
            if (i + 1 >= argc ||
                !cord::bench::parse_u32_arg(argv[++i], 4096u, 8u * 1024u * 1024u, slot_bytes)) {
                std::fprintf(stderr, "S2_LOCAL_BLOB: invalid --slot-bytes\n");
                return 2;
            }
        } else {
            std::fprintf(stderr, "S2_LOCAL_BLOB: unknown arg: %s\n", arg.c_str());
            return 2;
        }
    }

    cord::bench::ScopedRuntimeDir rt_dir("s2");
    const std::string blob_name = "cord/sensor/cam_bench/image";

    cord_blob_t prod{};
    cord_blob_opts_t opts CORD_BLOB_OPTS_INIT;
    opts.flags = CORD_BLOB_F_HAS_FUTEX;
    opts.slot_bytes = slot_bytes + static_cast<uint32_t>(sizeof(cord_blob_hdr_t));
    opts.ring_depth = 8u;
    opts.max_readers = 4u;
    opts.lease_timeout_ms = 500u;
    if (cord_blob_create(&prod, blob_name.c_str(), &opts) != CORD_OK) {
        std::fprintf(stderr, "S2_LOCAL_BLOB: cord_blob_create failed\n");
        return 1;
    }

    const uint64_t rss_before = cord::bench::read_rss_kib();
    const uint64_t start_ns = cord_now_mono_ns();
    const uint64_t warmup_end_ns = start_ns + static_cast<uint64_t>(warmup_ms) * 1000000ull;
    const uint64_t stop_ns = warmup_end_ns + static_cast<uint64_t>(duration_ms) * 1000000ull;
    const std::size_t cap = static_cast<std::size_t>(duration_ms / 10u) + 256u;

    std::atomic<bool> stop_flag{false};
    ConsumerResult c0{};
    ConsumerResult c1{};
    std::thread t0(run_consumer, blob_name, slot_bytes, warmup_end_ns, stop_ns, cap, std::ref(stop_flag),
                   std::ref(c0));
    std::thread t1(run_consumer, blob_name, slot_bytes, warmup_end_ns, stop_ns, cap, std::ref(stop_flag),
                   std::ref(c1));

    uint32_t seq = 0u;
    uint64_t next_tick_ns = start_ns;
    constexpr uint64_t kPeriod30HzNs = 33333333ull;
    while (cord_now_mono_ns() < stop_ns) {
        cord_blob_hdr_t* hdr = nullptr;
        void* payload = nullptr;
        uint32_t cap_bytes = 0u;
        if (cord_blob_begin_write(&prod, slot_bytes, &hdr, &payload, &cap_bytes) == CORD_OK &&
            hdr != nullptr && payload != nullptr && cap_bytes >= slot_bytes) {
            seq += 1u;
            const uint8_t tag = static_cast<uint8_t>(seq & 0xFFu);
            hdr->stamp_mono_ns = cord_now_mono_ns();
            hdr->frame_seq = seq;
            hdr->payload_bytes = slot_bytes;
            auto* p = static_cast<uint8_t*>(payload);
            p[0] = tag;
            p[slot_bytes - 1u] = tag;
            (void)cord_blob_commit_write(&prod, slot_bytes, 0u);
        }
        next_tick_ns += kPeriod30HzNs;
        cord::bench::sleep_until_mono_ns(next_tick_ns);
    }

    stop_flag.store(true, std::memory_order_release);
    t0.join();
    t1.join();
    const uint64_t rss_after = cord::bench::read_rss_kib();
    (void)cord_blob_close(&prod);

    const uint64_t rss_delta = (rss_after > rss_before) ? (rss_after - rss_before) : 0u;
    const cord::bench::HostEnvInfo env = cord::bench::collect_host_env();
    std::printf(
        "S2_LOCAL_BLOB kernel=%s arch=%s affinity=%s slot_bytes=%u duration_ms=%u rss_delta_kib=%llu\n"
        "  consumer_0: frames=%llu missed=%llu evicted=%llu corrupt=%llu acq_p50=%.2fus acq_p99=%.2fus "
        "acq_max=%.2fus\n"
        "  consumer_1: frames=%llu missed=%llu evicted=%llu corrupt=%llu acq_p50=%.2fus acq_p99=%.2fus "
        "acq_max=%.2fus\n",
        env.kernel_release.c_str(), env.machine.c_str(), env.affinity_mask.c_str(), slot_bytes, duration_ms,
        static_cast<unsigned long long>(rss_delta), static_cast<unsigned long long>(c0.frames),
        static_cast<unsigned long long>(c0.missed), static_cast<unsigned long long>(c0.evicted),
        static_cast<unsigned long long>(c0.corrupt), c0.acquire_lat.p50_us, c0.acquire_lat.p99_us,
        c0.acquire_lat.max_us, static_cast<unsigned long long>(c1.frames),
        static_cast<unsigned long long>(c1.missed), static_cast<unsigned long long>(c1.evicted),
        static_cast<unsigned long long>(c1.corrupt), c1.acquire_lat.p50_us, c1.acquire_lat.p99_us,
        c1.acquire_lat.max_us);

    if (c0.corrupt != 0u || c1.corrupt != 0u || c0.evicted != 0u || c1.evicted != 0u || c0.frames == 0u ||
        c1.frames == 0u) {
        return 1;
    }
    return 0;
}
