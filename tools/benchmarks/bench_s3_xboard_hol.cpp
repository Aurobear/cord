/**
 * @file bench_s3_xboard_hol.cpp
 * @brief S3_XBOARD_HOL 本地回环压测：单时钟 RTT/2 测量 1kHz 4096B CTRL 流叠加 30Hz 256KB BULK 干扰的 HoL
 * 劣化。
 *
 * 说明：严禁跨机裸减系统时钟；本程序执行同机双通道本地回环验证（CTRL_TX -> 回声 -> CTRL_RX），
 * 由单侧 CLOCK_MONOTONIC 计时统计 RTT/2，并叠加真实 30Hz×256KB BLOB_POOL 写+读流量检验隔离性。
 */

#include "bench_stats.hpp"

#include <cord/blob.h>
#include <cord/channel.h>
#include <cord/pod/joint.h>

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <string>
#include <thread>

namespace {

constexpr uint32_t kCtrlJoints = 32u;
constexpr uint32_t kCtrlBytes = kCtrlJoints * static_cast<uint32_t>(sizeof(cord_joint_state_t));
constexpr uint32_t kBulkBytes = 256u * 1024u;

struct PhaseResult {
    uint64_t sent = 0u;
    uint64_t recv = 0u;
    uint64_t tears = 0u;
    uint64_t seq_gaps = 0u;
    uint64_t overflow = 0u;
    cord::bench::LatencySummary half_rtt{};
};

PhaseResult run_ctrl_phase(cord_chan_t& tx_ch, cord_chan_t& rx_ch, uint32_t duration_ms, uint32_t warmup_ms) {
    PhaseResult res{};
    const uint64_t start_ns = cord_now_mono_ns();
    const uint64_t warmup_end_ns = start_ns + static_cast<uint64_t>(warmup_ms) * 1000000ull;
    const uint64_t stop_ns = warmup_end_ns + static_cast<uint64_t>(duration_ms) * 1000000ull;

    cord::bench::SampleBuffer samples(static_cast<std::size_t>(duration_ms) * 2u + 512u);
    cord_joint_state_t tx_buf[kCtrlJoints]{};
    cord_joint_state_t rx_buf[kCtrlJoints]{};
    cord_frame_meta_t meta CORD_FRAME_META_INIT;
    cord_cursor_t cur CORD_CURSOR_INIT;

    uint32_t seq = 0u;
    uint32_t last_rx_seq = 0u;
    uint64_t next_tick_ns = start_ns;

    while (cord_now_mono_ns() < stop_ns) {
        seq += 1u;
        const uint64_t t0 = cord_now_mono_ns();
        tx_buf[0].stamp_mono_ns = t0;
        tx_buf[0].update_seq = seq;
        tx_buf[kCtrlJoints - 1u].update_seq = seq;
        meta.write_mono_ns = t0;
        (void)cord_chan_write(&tx_ch, tx_buf, kCtrlBytes, &meta);
        const bool in_window = (t0 >= warmup_end_ns);
        if (in_window) {
            res.sent += 1u;
        }

        const uint64_t wait_deadline = t0 + 5000000ull; /* 单帧 5ms 回环上限 */
        while (cord_now_mono_ns() < wait_deadline) {
            uint32_t missed = 0u;
            cord_frame_meta_t rmeta CORD_FRAME_META_INIT;
            if (cord_chan_read_next(&rx_ch, &cur, rx_buf, kCtrlBytes, &rmeta, &missed) == CORD_OK) {
                const uint64_t t1 = cord_now_mono_ns();
                if (rx_buf[0].update_seq == seq) {
                    if (in_window) {
                        res.recv += 1u;
                        if (rx_buf[kCtrlJoints - 1u].update_seq != seq) {
                            res.tears += 1u;
                        }
                        if (last_rx_seq != 0u && seq > last_rx_seq + 1u) {
                            res.seq_gaps += (seq - last_rx_seq - 1u);
                        }
                        last_rx_seq = seq;
                        samples.record_ns((t1 - t0) / 2u);
                    }
                    break;
                }
            } else {
                (void)cord_chan_wait(&rx_ch, cur.last_seq, 1u);
            }
        }

        next_tick_ns += 1000000ull;
        cord::bench::sleep_until_mono_ns(next_tick_ns);
    }

    res.overflow = samples.overflow_count();
    res.half_rtt = samples.compute();
    return res;
}

}  // namespace

int main(int argc, char** argv) {
    uint32_t duration_ms = 1000u;
    uint32_t warmup_ms = 200u;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--duration-ms") {
            if (i + 1 >= argc || !cord::bench::parse_u32_arg(argv[++i], 100u, 600000u, duration_ms)) {
                std::fprintf(stderr, "S3_XBOARD_HOL: invalid --duration-ms\n");
                return 2;
            }
        } else if (arg == "--warmup-ms") {
            if (i + 1 >= argc || !cord::bench::parse_u32_arg(argv[++i], 0u, 60000u, warmup_ms)) {
                std::fprintf(stderr, "S3_XBOARD_HOL: invalid --warmup-ms\n");
                return 2;
            }
        } else {
            std::fprintf(stderr, "S3_XBOARD_HOL: unknown arg: %s\n", arg.c_str());
            return 2;
        }
    }

    cord::bench::ScopedRuntimeDir rt_dir("s3");
    const std::string ctrl_tx_name = "cord/actuator/s3_ctrl_tx/cmd";
    const std::string ctrl_rx_name = "cord/actuator/s3_ctrl_rx/state";
    const std::string bulk_name = "cord/sensor/s3_bulk/image";

    cord_chan_t ctrl_tx{};
    cord_chan_t ctrl_rx{};
    cord_chan_opts_t copts CORD_CHAN_OPTS_INIT;
    copts.flags = CORD_CHAN_F_HAS_FUTEX;
    copts.slot_stride_bytes = static_cast<uint32_t>(sizeof(cord_joint_state_t));
    copts.slot_count = kCtrlJoints;
    copts.ring_depth = 16u;
    if (cord_chan_create(&ctrl_tx, ctrl_tx_name.c_str(), &copts) != CORD_OK ||
        cord_chan_create(&ctrl_rx, ctrl_rx_name.c_str(), &copts) != CORD_OK) {
        std::fprintf(stderr, "S3_XBOARD_HOL: create ctrl channels failed\n");
        return 1;
    }

    cord_chan_t ctrl_rx_reader{};
    cord_chan_opts_t ropts CORD_CHAN_OPTS_INIT;
    if (cord_chan_open(&ctrl_rx_reader, ctrl_rx_name.c_str(), &ropts) != CORD_OK) {
        cord_chan_close(&ctrl_rx);
        cord_chan_close(&ctrl_tx);
        return 1;
    }

    /* 本地回声线程：将 ctrl_tx 立即回显到 ctrl_rx，实现单时钟 RTT/2 闭环 */
    std::atomic<bool> stop_echo{false};
    std::thread echo_thread([&]() {
        cord_chan_t r_tx{};
        if (cord_chan_open(&r_tx, ctrl_tx_name.c_str(), &ropts) != CORD_OK) {
            return;
        }
        cord_joint_state_t buf[kCtrlJoints]{};
        cord_cursor_t cur CORD_CURSOR_INIT;
        cord_frame_meta_t meta CORD_FRAME_META_INIT;
        while (!stop_echo.load(std::memory_order_acquire)) {
            uint32_t missed = 0u;
            if (cord_chan_read_next(&r_tx, &cur, buf, kCtrlBytes, &meta, &missed) == CORD_OK) {
                (void)cord_chan_write(&ctrl_rx, buf, kCtrlBytes, &meta);
            } else {
                (void)cord_chan_wait(&r_tx, cur.last_seq, 2u);
            }
        }
        cord_chan_close(&r_tx);
    });

    /* 阶段 1：无 BULK 干扰的基线 RTT/2 */
    const PhaseResult baseline = run_ctrl_phase(ctrl_tx, ctrl_rx_reader, duration_ms, warmup_ms);

    /* 阶段 2：叠加 30Hz × 256KB BULK 干扰流（slot_bytes 必须计入 128B cord_blob_hdr_t 帧头） */
    cord_blob_t bulk_prod{};
    cord_blob_opts_t bopts CORD_BLOB_OPTS_INIT;
    bopts.flags = CORD_BLOB_F_HAS_FUTEX;
    bopts.slot_bytes = kBulkBytes + static_cast<uint32_t>(sizeof(cord_blob_hdr_t));
    bopts.ring_depth = 8u;
    bopts.max_readers = 2u;
    bopts.lease_timeout_ms = 500u;
    if (cord_blob_create(&bulk_prod, bulk_name.c_str(), &bopts) != CORD_OK) {
        stop_echo.store(true, std::memory_order_release);
        echo_thread.join();
        cord_chan_close(&ctrl_rx_reader);
        cord_chan_close(&ctrl_rx);
        cord_chan_close(&ctrl_tx);
        return 1;
    }

    std::atomic<bool> stop_bulk{false};
    std::atomic<uint64_t> bulk_sent{0u};
    std::atomic<uint64_t> bulk_recv{0u};
    std::thread bulk_reader_thread([&]() {
        cord_blob_t r_blob{};
        cord_blob_opts_t r_opts CORD_BLOB_OPTS_INIT;
        if (cord_blob_open(&r_blob, bulk_name.c_str(), &r_opts) != CORD_OK) {
            return;
        }
        cord_cursor_t cur CORD_CURSOR_INIT;
        uint32_t last_seq = 0u;
        while (!stop_bulk.load(std::memory_order_acquire)) {
            cord_blob_lease_t lease CORD_BLOB_LEASE_INIT;
            uint32_t missed = 0u;
            if (cord_blob_acquire_next(&r_blob, &cur, &lease, &missed) == CORD_OK) {
                const cord_blob_hdr_t* hdr = nullptr;
                const void* payload = nullptr;
                uint32_t bytes = 0u;
                if (cord_blob_view(&r_blob, &lease, &hdr, &payload, &bytes) == CORD_OK && hdr != nullptr &&
                    payload != nullptr && bytes == kBulkBytes) {
                    last_seq = cur.last_seq;
                    bulk_recv.fetch_add(1u, std::memory_order_relaxed);
                }
                (void)cord_blob_release(&r_blob, &lease);
            } else {
                (void)cord_blob_wait(&r_blob, last_seq, 5u);
            }
        }
        (void)cord_blob_close(&r_blob);
    });
    std::thread bulk_thread([&]() {
        uint32_t seq = 0u;
        uint64_t next_ns = cord_now_mono_ns();
        while (!stop_bulk.load(std::memory_order_acquire)) {
            cord_blob_hdr_t* hdr = nullptr;
            void* payload = nullptr;
            uint32_t cap = 0u;
            if (cord_blob_begin_write(&bulk_prod, kBulkBytes, &hdr, &payload, &cap) == CORD_OK &&
                hdr != nullptr && payload != nullptr && cap >= kBulkBytes) {
                seq += 1u;
                hdr->stamp_mono_ns = cord_now_mono_ns();
                hdr->frame_seq = seq;
                hdr->payload_bytes = kBulkBytes;
                std::memset(payload, static_cast<int>(seq & 0xFFu), kBulkBytes);
                if (cord_blob_commit_write(&bulk_prod, kBulkBytes, 0u) == CORD_OK) {
                    bulk_sent.fetch_add(1u, std::memory_order_relaxed);
                }
            }
            next_ns += 33333333ull;
            cord::bench::sleep_until_mono_ns(next_ns);
        }
    });

    const PhaseResult loaded = run_ctrl_phase(ctrl_tx, ctrl_rx_reader, duration_ms, warmup_ms);

    stop_bulk.store(true, std::memory_order_release);
    bulk_thread.join();
    bulk_reader_thread.join();
    (void)cord_blob_close(&bulk_prod);

    stop_echo.store(true, std::memory_order_release);
    echo_thread.join();
    cord_chan_close(&ctrl_rx_reader);
    cord_chan_close(&ctrl_rx);
    cord_chan_close(&ctrl_tx);

    const uint64_t total_bulk_sent = bulk_sent.load(std::memory_order_relaxed);
    const uint64_t total_bulk_recv = bulk_recv.load(std::memory_order_relaxed);
    const double degrade_pct =
        (baseline.half_rtt.p99_us > 1e-6)
            ? (((loaded.half_rtt.p99_us - baseline.half_rtt.p99_us) / baseline.half_rtt.p99_us) * 100.0)
            : 0.0;
    const cord::bench::HostEnvInfo env = cord::bench::collect_host_env();
    std::printf(
        "S3_XBOARD_HOL (local_loopback) kernel=%s arch=%s affinity=%s duration_ms=%u bulk_sent=%llu "
        "bulk_recv=%llu\n"
        "  baseline: sent=%llu recv=%llu tears=%llu gaps=%llu overflow=%llu rtt2_p50=%.2fus rtt2_p99=%.2fus "
        "rtt2_p999=%.2fus\n"
        "  with_bulk: sent=%llu recv=%llu tears=%llu gaps=%llu overflow=%llu rtt2_p50=%.2fus rtt2_p99=%.2fus "
        "rtt2_p999=%.2fus p99_delta=%.1f%%\n",
        env.kernel_release.c_str(), env.machine.c_str(), env.affinity_mask.c_str(), duration_ms,
        static_cast<unsigned long long>(total_bulk_sent), static_cast<unsigned long long>(total_bulk_recv),
        static_cast<unsigned long long>(baseline.sent), static_cast<unsigned long long>(baseline.recv),
        static_cast<unsigned long long>(baseline.tears), static_cast<unsigned long long>(baseline.seq_gaps),
        static_cast<unsigned long long>(baseline.overflow), baseline.half_rtt.p50_us,
        baseline.half_rtt.p99_us, baseline.half_rtt.p999_us, static_cast<unsigned long long>(loaded.sent),
        static_cast<unsigned long long>(loaded.recv), static_cast<unsigned long long>(loaded.tears),
        static_cast<unsigned long long>(loaded.seq_gaps), static_cast<unsigned long long>(loaded.overflow),
        loaded.half_rtt.p50_us, loaded.half_rtt.p99_us, loaded.half_rtt.p999_us, degrade_pct);

    return (baseline.recv > 0u && loaded.recv > 0u && total_bulk_sent > 0u && total_bulk_recv > 0u &&
            baseline.tears == 0u && loaded.tears == 0u && baseline.overflow == 0u && loaded.overflow == 0u)
               ? 0
               : 1;
}
