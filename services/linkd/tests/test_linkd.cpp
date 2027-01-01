/**
 * @file test_linkd.cpp
 * @brief cord-linkd 96B 线头/防环判序/跨板双实例零改码闭环与安全页断流单测。
 */

#include "cord/blob.h"
#include "cord/channel.h"
#include "cord/error.h"
#include "cord/safety.h"
#include "cord/service.h"
#include "cord/shm_layout.h"
#include "cord/wire.h"
#include "linkd_core.h"
#include "linkd_proto.h"
#include "transport.h"

#include <arpa/inet.h>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <netinet/in.h>
#include <sched.h>
#include <signal.h>
#include <string>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

int g_failures = 0;

void check(bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "[FAIL] %s\n", msg);
        g_failures += 1;
    }
}

void sleep_ms(int ms) {
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

void set_runtime(const std::string& dir) {
    (void)setenv("CORD_RUNTIME_DIR", dir.c_str(), 1);
    (void)setenv("CORD_ALLOW_NON_TMPFS", "1", 1);
}

std::string exe_dir() {
    char buf[4096];
    const ssize_t n = readlink("/proc/self/exe", buf, sizeof(buf) - 1u);
    if (n <= 0) {
        return ".";
    }
    buf[n] = '\0';
    std::string path(buf);
    const std::size_t slash = path.find_last_of('/');
    return (slash == std::string::npos) ? "." : path.substr(0u, slash);
}

std::string daemon_path() {
    const char* env = std::getenv("CORD_LINKD_PATH");
    if (env != nullptr && env[0] != '\0') {
        return std::string(env);
    }
    return exe_dir() + "/cord-linkd";
}

pid_t spawn_daemon(const std::string& exe, const std::string& runtime, const std::vector<std::string>& args) {
    pid_t pid = fork();
    if (pid != 0) {
        return pid;
    }
    (void)setenv("CORD_RUNTIME_DIR", runtime.c_str(), 1);
    (void)setenv("CORD_ALLOW_NON_TMPFS", "1", 1);
    std::vector<char*> argv;
    argv.reserve(args.size() + 2u);
    argv.push_back(const_cast<char*>(exe.c_str()));
    for (const std::string& a : args) {
        argv.push_back(const_cast<char*>(a.c_str()));
    }
    argv.push_back(nullptr);
    execv(exe.c_str(), argv.data());
    _exit(127);
}

bool wait_exit(pid_t pid, int timeout_ms, int* out_status) {
    int elapsed = 0;
    while (elapsed < timeout_ms) {
        int status = 0;
        const pid_t r = waitpid(pid, &status, WNOHANG);
        if (r == pid) {
            if (out_status != nullptr) {
                *out_status = status;
            }
            return true;
        }
        sleep_ms(5);
        elapsed += 5;
    }
    return false;
}

void stop_process(pid_t pid) {
    int status = 0;
    if (pid <= 0) {
        return;
    }
    (void)kill(pid, SIGTERM);
    if (!wait_exit(pid, 2500, &status)) {
        (void)kill(pid, SIGKILL);
        (void)waitpid(pid, &status, 0);
    }
}

bool open_chan_retry(cord_chan_t* h, const char* name, const cord_chan_opts_t* opts, int timeout_ms) {
    int elapsed = 0;
    while (elapsed <= timeout_ms) {
        int32_t rc = cord_chan_open(h, name, opts);
        if (rc == CORD_OK) {
            return true;
        }
        sleep_ms(5);
        elapsed += 5;
    }
    return false;
}

bool open_blob_retry(cord_blob_t* h, const char* name, const cord_blob_opts_t* opts, int timeout_ms) {
    int elapsed = 0;
    while (elapsed <= timeout_ms) {
        int32_t rc = cord_blob_open(h, name, opts);
        if (rc == CORD_OK) {
            return true;
        }
        sleep_ms(5);
        elapsed += 5;
    }
    return false;
}

bool open_safety_retry(cord_safety_t* h, int timeout_ms) {
    int elapsed = 0;
    while (elapsed <= timeout_ms) {
        int32_t rc = cord_safety_open(h, "cord/sys/safety/state", nullptr);
        if (rc == CORD_OK) {
            return true;
        }
        sleep_ms(5);
        elapsed += 5;
    }
    return false;
}

bool open_svc_retry(cord_svc_t* h, int timeout_ms) {
    int elapsed = 0;
    while (elapsed <= timeout_ms) {
        cord_svc_opts_t opts;
        std::memset(&opts, 0, sizeof(opts));
        opts.struct_size = static_cast<uint32_t>(sizeof(opts));
        opts.flags = 0u;
        int32_t rc = cord_svc_open(h, "cord/sys/control/rpc", &opts);
        if (rc == CORD_OK) {
            return true;
        }
        sleep_ms(5);
        elapsed += 5;
    }
    return false;
}

bool wait_chan_payload(cord_chan_t* h, const void* expect, uint32_t expect_bytes, int timeout_ms) {
    uint8_t buf[512];
    int elapsed = 0;
    while (elapsed <= timeout_ms) {
        cord_frame_meta_t meta;
        std::memset(&meta, 0, sizeof(meta));
        int32_t rc = cord_chan_read_latest(h, buf, static_cast<uint32_t>(sizeof(buf)), &meta);
        if (rc == CORD_OK && meta.payload_bytes == expect_bytes &&
            std::memcmp(buf, expect, expect_bytes) == 0) {
            return true;
        }
        sleep_ms(5);
        elapsed += 5;
    }
    return false;
}

bool wait_blob_payload(cord_blob_t* h, uint32_t expect_bytes, uint8_t seed, uint32_t expect_session,
                       int timeout_ms) {
    int elapsed = 0;
    while (elapsed <= timeout_ms) {
        cord_blob_lease_t lease;
        std::memset(&lease, 0, sizeof(lease));
        lease.struct_size = static_cast<uint32_t>(sizeof(lease));
        int32_t rc = cord_blob_acquire_latest(h, &lease);
        if (rc == CORD_OK) {
            const cord_blob_hdr_t* bh = nullptr;
            const void* ptr = nullptr;
            uint32_t bytes = 0u;
            rc = cord_blob_view(h, &lease, &bh, &ptr, &bytes);
            bool ok = false;
            if (rc == CORD_OK && bytes == expect_bytes && bh != nullptr && ptr != nullptr &&
                bh->hal_session_id == expect_session) {
                const uint8_t* p = static_cast<const uint8_t*>(ptr);
                ok = true;
                for (uint32_t i = 0u; i < bytes; ++i) {
                    if (p[i] != static_cast<uint8_t>(seed + (i & 0xFFu))) {
                        ok = false;
                        break;
                    }
                }
                if (ok && bh->payload_crc32c != cord_wire_crc32c(ptr, static_cast<size_t>(bytes))) {
                    ok = false;
                }
            }
            (void)cord_blob_release(h, &lease);
            if (ok) {
                return true;
            }
        }
        sleep_ms(5);
        elapsed += 5;
    }
    return false;
}

bool wait_blob_metadata(cord_blob_t* h, uint32_t expect_bytes, uint8_t seed, uint32_t expect_session,
                        uint32_t expect_width, uint32_t expect_height, uint32_t expect_format,
                        uint32_t expect_media, uint32_t expect_sensor, uint64_t expect_stamp,
                        int timeout_ms) {
    int elapsed = 0;
    while (elapsed <= timeout_ms) {
        cord_blob_lease_t lease;
        std::memset(&lease, 0, sizeof(lease));
        lease.struct_size = static_cast<uint32_t>(sizeof(lease));
        int32_t rc = cord_blob_acquire_latest(h, &lease);
        if (rc == CORD_OK) {
            const cord_blob_hdr_t* bh = nullptr;
            const void* ptr = nullptr;
            uint32_t bytes = 0u;
            rc = cord_blob_view(h, &lease, &bh, &ptr, &bytes);
            bool ok = false;
            if (rc == CORD_OK && bytes == expect_bytes && bh != nullptr && ptr != nullptr &&
                bh->hal_session_id == expect_session && bh->width == expect_width &&
                bh->height == expect_height && bh->format == expect_format &&
                bh->media_kind == expect_media && bh->sensor_id == expect_sensor &&
                bh->stamp_mono_ns == expect_stamp) {
                const uint8_t* p = static_cast<const uint8_t*>(ptr);
                ok = true;
                for (uint32_t i = 0u; i < bytes; ++i) {
                    if (p[i] != static_cast<uint8_t>(seed + (i & 0xFFu))) {
                        ok = false;
                        break;
                    }
                }
                if (ok && bh->payload_crc32c != cord_wire_crc32c(ptr, static_cast<size_t>(bytes))) {
                    ok = false;
                }
            }
            (void)cord_blob_release(h, &lease);
            if (ok) {
                return true;
            }
        }
        sleep_ms(5);
        elapsed += 5;
    }
    return false;
}

bool wait_safety_condition(cord_safety_t* h, bool want_stale, uint32_t expect_session, int timeout_ms) {
    int elapsed = 0;
    while (elapsed <= timeout_ms) {
        cord_safety_snapshot_t snap;
        std::memset(&snap, 0, sizeof(snap));
        snap.struct_size = static_cast<uint32_t>(sizeof(snap));
        int32_t rc = cord_safety_read(h, &snap);
        if (rc == CORD_OK && snap.cl1_valid != 0u) {
            const bool stale = (snap.global.proxy_flags & CORD_SAFETY_F_PROXY_STALE) != 0u;
            if (stale == want_stale && snap.global.global_session_id == expect_session &&
                snap.global.global_estop_latch == 1u) {
                return true;
            }
        }
        sleep_ms(5);
        elapsed += 5;
    }
    return false;
}

void run_service_host(const std::string& runtime, int ready_fd) {
    set_runtime(runtime);
    cord_svc_opts_t opts;
    std::memset(&opts, 0, sizeof(opts));
    opts.struct_size = static_cast<uint32_t>(sizeof(opts));
    opts.flags = 0u;
    opts.max_payload_bytes = CORD_LINKD_DEFAULT_SVC_PAYLOAD;
    cord_svc_t srv;
    int32_t rc = cord_svc_create(&srv, "cord/sys/control/rpc", &opts);
    const char ready = (rc == CORD_OK) ? 'R' : 'E';
    const ssize_t wr = write(ready_fd, &ready, 1u);
    (void)wr;
    (void)close(ready_fd);
    if (rc != CORD_OK) {
        _exit(1);
    }
    static uint8_t req[65536];
    static uint8_t resp[65536];
    for (;;) {
        cord_svc_token_t tok;
        uint32_t req_bytes = 0u;
        std::memset(&tok, 0, sizeof(tok));
        rc = cord_svc_poll_req(&srv, &tok, req, static_cast<uint32_t>(sizeof(req)), &req_bytes, 50u);
        if (rc == CORD_ERR_TIMEOUT || rc == CORD_ERR_AGAIN) {
            continue;
        }
        if (rc == CORD_ERR_SESSION_CHANGED) {
            break;
        }
        if (rc != CORD_OK) {
            continue;
        }
        bool slow = false;
        for (uint32_t i = 0u; i + 4u <= req_bytes; ++i) {
            if (std::memcmp(req + i, "slow", 4u) == 0) {
                slow = true;
                break;
            }
        }
        if (slow) {
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
        }
        uint32_t n = 0u;
        if (req_bytes + 4u <= static_cast<uint32_t>(sizeof(resp))) {
            std::memcpy(resp, "ACK:", 4u);
            if (req_bytes > 0u) {
                std::memcpy(resp + 4u, req, req_bytes);
            }
            n = req_bytes + 4u;
        }
        (void)cord_svc_reply(&srv, &tok, CORD_OK, resp, n);
    }
    cord_svc_close(&srv);
    _exit(0);
}

int run_protocol_unit_tests() {
    CORD_STATIC_ASSERT(sizeof(cord_wire_hdr_t) == 96u, "wire hdr size");
    CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_wire_hdr_t) == 8u, "wire hdr align");
    CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, payload_crc32c) == 0x2Cu, "crc offset");
    CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, reserved) == 0x4Cu, "reserved offset");
    check(cord_wire_crc32c("123456789", 9u) == 0xE3069283u, "CRC32C Castagnoli known vector");

    cord_wire_hdr_t hdr;
    std::memset(&hdr, 0, sizeof(hdr));
    hdr.magic = CORD_WIRE_MAGIC;
    hdr.version = static_cast<uint8_t>(CORD_WIRE_VERSION);
    hdr.hop_count = 0u;
    hdr.origin_node_id = 55u;
    hdr.sender_session_id = 77u;
    hdr.source_seq = 1u;
    check(linkd_wire_validate(&hdr, 55u, 4u) == CORD_ERR_INVAL, "anti-echo rejects self origin");
    hdr.origin_node_id = 66u;
    hdr.hop_count = 4u;
    check(linkd_wire_validate(&hdr, 55u, 4u) == CORD_ERR_RANGE, "hop limit enforced");
    hdr.hop_count = 0u;
    hdr.magic = 0x12345678u;
    check(linkd_wire_validate(&hdr, 55u, 4u) == CORD_ERR_CORRUPT, "bad magic rejected");
    hdr.magic = CORD_WIRE_MAGIC;
    check(linkd_wire_validate(&hdr, 55u, 4u) == CORD_OK, "valid header accepted");

    linkd_dedup_table_t table;
    linkd_dedup_init(&table);
    check(linkd_dedup_check(&table, "cord/actuator/lower/state", 66u, 10u, 1u) == CORD_OK,
          "dedup first frame accepted");
    check(linkd_dedup_check(&table, "cord/actuator/lower/state", 66u, 10u, 1u) == CORD_ERR_AGAIN,
          "dedup duplicate dropped");
    check(linkd_dedup_check(&table, "cord/actuator/lower/state", 66u, 10u, 2u) == CORD_OK,
          "dedup in-order accepted");
    check(linkd_dedup_check(&table, "cord/actuator/lower/state", 66u, 10u, 1u) == CORD_ERR_AGAIN,
          "dedup reorder dropped");
    check(linkd_dedup_check(&table, "cord/actuator/lower/state", 66u, 11u, 1u) == CORD_OK,
          "dedup sender_session restart resets baseline");
    check(linkd_dedup_check(&table, "wrap/channel", 66u, 12u, 0xFFFFFFFEu) == CORD_OK,
          "dedup pre-wrap accepted");
    check(linkd_dedup_check(&table, "wrap/channel", 66u, 12u, 0xFFFFFFFFu) == CORD_OK,
          "dedup wrap max accepted");
    check(linkd_dedup_check(&table, "wrap/channel", 66u, 12u, 0u) == CORD_OK, "dedup uint32 wrap accepted");
    check(linkd_dedup_check(&table, "wrap/channel", 66u, 12u, 0xFFFFFFFFu) == CORD_ERR_AGAIN,
          "dedup post-wrap old seq dropped");

    auto valid_target = [](const char* s) {
        return linkd_payload_has_valid_target_session(reinterpret_cast<const uint8_t*>(s),
                                                      static_cast<uint32_t>(std::strlen(s)));
    };
    check(valid_target("{\"target_hal_session_id\":4660}") == 1, "nonzero target allowed");
    check(valid_target("{ \"target_hal_session_id\" : 1 }") == 1, "target 1 with spaces allowed");
    check(valid_target("{\"target_hal_session_id\":4294967295}") == 1, "target u32 max allowed");
    check(valid_target("{\"op\":\"state_set(estop)\",\"target_hal_session_id\":0}") == 0,
          "wildcard target 0 rejected");
    check(valid_target("{ \"target_hal_session_id\" : 0 }") == 0, "target 0 with spaces rejected");
    check(valid_target("{\"target_hal_session_id\":\"0\"}") == 0, "string zero target rejected");
    check(valid_target("{\"target_hal_session_id\":null}") == 0, "null target rejected");
    check(valid_target("{\"target_hal_session_id\":-0}") == 0, "negative zero target rejected");
    check(valid_target("{\"target_hal_session_id\":-1}") == 0, "negative target rejected");
    check(valid_target("{\"target_hal_session_id\":4294967296}") == 0, "overflow target rejected");
    check(valid_target("{\"target_hal_session_id\":abc}") == 0, "non-numeric target rejected");
    check(valid_target("{\"target_hal_session_id\":12abc}") == 0, "trailing garbage target rejected");
    check(valid_target("{\"op\":\"status\"}") == 0, "absent target rejected fail-closed");
    check(valid_target("") == 0, "empty payload target rejected fail-closed");
    return 0;
}

void test_fake_transport_shutdown(const std::string& dir_c) {
    set_runtime(dir_c);
    cord_blob_opts_t bopts;
    std::memset(&bopts, 0, sizeof(bopts));
    bopts.struct_size = static_cast<uint32_t>(sizeof(bopts));
    bopts.slot_bytes = 65536u;
    bopts.ring_depth = 8u;
    bopts.max_readers = 8u;
    bopts.lease_timeout_ms = 50u;
    cord_blob_t blob;
    int32_t rc = cord_blob_create(&blob, "cord/sensor/cam_head/color", &bopts);
    check(rc == CORD_OK, "fake shutdown test: blob pool created");
    if (rc != CORD_OK) {
        return;
    }
    cord_blob_hdr_t* bh = nullptr;
    void* dst = nullptr;
    uint32_t cap = 0u;
    rc = cord_blob_begin_write(&blob, 1024u, &bh, &dst, &cap);
    if (rc == CORD_OK) {
        uint8_t* p = static_cast<uint8_t*>(dst);
        for (uint32_t i = 0u; i < 1024u; ++i) {
            p[i] = static_cast<uint8_t>(i & 0xFFu);
        }
        bh->hal_session_id = 0x7777u;
        (void)cord_blob_commit_write(&blob, 1024u, 0u);
    }
    check(rc == CORD_OK, "fake shutdown test: blob frame written");

    cord_linkd_config_t cfg;
    cord_linkd_config_init(&cfg);
    cfg.node_id = 201u;
    std::snprintf(cfg.robot_id, sizeof(cfg.robot_id), "%s", "test_robot");
    std::snprintf(cfg.runtime_dir, sizeof(cfg.runtime_dir), "%s", dir_c.c_str());
    cfg.manifest_export = 0u;
    cfg.route_count = 1u;
    std::memset(&cfg.routes[0], 0, sizeof(cfg.routes[0]));
    std::snprintf(cfg.routes[0].name, sizeof(cfg.routes[0].name), "%s", "cord/sensor/cam_head/color");
    cfg.routes[0].direction = CORD_LINKD_DIR_EXPORT;
    cfg.routes[0].kind = CORD_LINKD_KIND_BLOB;
    cfg.routes[0].lane = CORD_LINKD_LANE_BULK;
    cfg.routes[0].slot_stride = 65536u;
    cfg.routes[0].ring_depth = 8u;
    cfg.routes[0].max_readers = 8u;
    cfg.routes[0].lease_timeout_ms = 50u;

    cord_link_fake_transport_t* fake = cord_link_fake_create();
    cord_link_transport_t ftr = cord_link_fake_as_transport(fake);
    check(fake != nullptr, "fake transport created");
    if (fake == nullptr) {
        (void)cord_blob_close(&blob);
        return;
    }
    cord_linkd_core_t* core = nullptr;
    rc = cord_linkd_core_create(&core, &cfg, ftr);
    check(rc == CORD_OK, "core created with fake transport");
    if (rc == CORD_OK) {
        check(cord_linkd_core_start(core) == CORD_OK, "core started with fake transport");
        check(cord_linkd_core_step(core, 0u) == CORD_OK, "core step sends blob lease to fake");
        check(cord_linkd_core_active_leases(core) == 1u,
              "fake transport holds one in-flight blob lease before close");
        check(ftr.ops->active_leases(ftr.ctx) == 1u, "fake transport active lease count is 1");
        rc = cord_linkd_core_shutdown(core, 1000u);
        check(rc == CORD_OK, "graceful shutdown drains leases via transport close first");
        check(cord_linkd_core_active_leases(core) == 0u, "all leases released on shutdown");
        check(ftr.ops->active_leases(ftr.ctx) == 0u, "fake transport callbacks fired on close");
        check(cord_link_fake_close_calls(fake) >= 1u, "transport close invoked");
        cord_linkd_core_destroy(core);
    }
    cord_link_fake_destroy(fake);
    rc = cord_blob_close(&blob);
    check(rc == CORD_OK, "blob writer close succeeds after graceful shutdown");
}

void test_cpu_affinity() {
    cpu_set_t allowed;
    CPU_ZERO(&allowed);
    check(sched_getaffinity(0, sizeof(allowed), &allowed) == 0, "sched_getaffinity works");
    int picked = -1;
    for (int cpu = 0; cpu < CPU_SETSIZE; ++cpu) {
        if (CPU_ISSET(static_cast<size_t>(cpu), &allowed)) {
            picked = cpu;
            break;
        }
    }
    check(picked >= 0, "found allowed CPU");
    if (picked < 0) {
        return;
    }
    cord_linkd_cpumask_t hk;
    cord_linkd_cpumask_t iso;
    std::memset(&hk, 0, sizeof(hk));
    std::memset(&iso, 0, sizeof(iso));
    const uint32_t p = static_cast<uint32_t>(picked);
    hk.words[p / 64u] |= (1ULL << (p % 64u));
    const uint32_t other = (p == 0u) ? 1u : 0u;
    iso.words[other / 64u] |= (1ULL << (other % 64u));
    check(linkd_pin_and_verify_cpus(&hk, &iso) == CORD_OK, "pin_and_verify to housekeeping CPU");
    uint32_t offenders = 99u;
    check(linkd_verify_threads_avoid_isolated(&iso, &offenders) == CORD_OK && offenders == 0u,
          "thread scan confirms no thread in isolated CPU");
    check(linkd_verify_threads_avoid_isolated(&hk, &offenders) == CORD_ERR_PERM && offenders > 0u,
          "thread scan detects thread in isolated CPU");
}

/* ------------------------------------------------------------------------- */
/* 模拟传输与 RPC 关联 ID / 白名单单测                                       */
/* ------------------------------------------------------------------------- */

struct MockFrame {
    std::string key;
    cord_wire_hdr_t hdr;
    std::vector<uint8_t> payload;
};

struct MockSent {
    std::string key;
    cord_wire_hdr_t hdr;
    std::vector<uint8_t> payload;
};

struct MockTransport {
    cord_link_transport_t tr;
    std::vector<MockFrame> rx;
    std::vector<MockSent> tx;
    uint32_t close_calls;
};

int32_t mock_start(void* ctx) {
    (void)ctx;
    return CORD_OK;
}

void mock_close(void* ctx) {
    MockTransport* m = static_cast<MockTransport*>(ctx);
    if (m != nullptr) {
        m->close_calls += 1u;
    }
}

int32_t mock_send_iov(void* ctx, uint32_t lane, const char* key, const cord_wire_hdr_t* hdr,
                      const cord_wire_iov_t* payload_iov, uint32_t payload_iov_count,
                      cord_link_on_drop_fn on_drop, void* on_drop_arg) {
    (void)lane;
    MockTransport* m = static_cast<MockTransport*>(ctx);
    if (m == nullptr || hdr == nullptr || key == nullptr) {
        if (on_drop != nullptr) {
            on_drop(on_drop_arg);
        }
        return CORD_ERR_INVAL;
    }
    MockSent sent;
    sent.key = key;
    sent.hdr = *hdr;
    for (uint32_t i = 0u; i < payload_iov_count; ++i) {
        if (payload_iov[i].base != nullptr && payload_iov[i].len > 0u) {
            const uint8_t* p = static_cast<const uint8_t*>(payload_iov[i].base);
            sent.payload.insert(sent.payload.end(), p, p + payload_iov[i].len);
        }
    }
    m->tx.push_back(std::move(sent));
    if (on_drop != nullptr) {
        on_drop(on_drop_arg);
    }
    return CORD_OK;
}

int32_t mock_recv_poll(void* ctx, uint32_t lane, uint32_t budget, uint32_t timeout_ms,
                       cord_link_frame_fn on_frame, void* frame_arg) {
    (void)timeout_ms;
    MockTransport* m = static_cast<MockTransport*>(ctx);
    uint32_t frames = 0u;
    if (m == nullptr || lane != CORD_LINKD_LANE_CTRL) {
        return 0;
    }
    while (frames < budget && !m->rx.empty()) {
        MockFrame frame = std::move(m->rx.front());
        m->rx.erase(m->rx.begin());
        const uint8_t* payload = frame.payload.empty() ? nullptr : frame.payload.data();
        int32_t rc = on_frame(frame_arg, lane, frame.key.c_str(), &frame.hdr, payload,
                              static_cast<uint32_t>(frame.payload.size()));
        (void)rc;
        frames += 1u;
    }
    return static_cast<int32_t>(frames);
}

uint32_t mock_active_leases(const void* ctx) {
    (void)ctx;
    return 0u;
}

uint32_t mock_is_connected(const void* ctx, uint32_t lane) {
    (void)ctx;
    (void)lane;
    return 1u;
}

const cord_link_transport_ops_t g_mock_ops = {
    "mock-test", mock_start, mock_close, mock_send_iov, mock_recv_poll, mock_active_leases, mock_is_connected,
};

cord_link_transport_t mock_as_transport(MockTransport* m) {
    cord_link_transport_t tr;
    memset(&tr, 0, sizeof(tr));
    m->tr.ops = &g_mock_ops;
    m->tr.ctx = m;
    tr = m->tr;
    return tr;
}

void mock_inject_resp(MockTransport* m, uint32_t origin_node, uint32_t session_id, uint32_t seq,
                      uint32_t req_id, int32_t status, const std::string& payload) {
    MockFrame frame;
    frame.key = "v1/rpc_unit/cord/sys/control/rpc";
    std::memset(&frame.hdr, 0, sizeof(frame.hdr));
    frame.hdr.magic = CORD_WIRE_MAGIC;
    frame.hdr.version = static_cast<uint8_t>(CORD_WIRE_VERSION);
    frame.hdr.flags = static_cast<uint16_t>(CORD_WIRE_F_SVC_RESP | CORD_WIRE_F_CTRL_QOS);
    frame.hdr.origin_node_id = origin_node;
    frame.hdr.sender_session_id = session_id;
    frame.hdr.source_seq = seq;
    frame.hdr.domain_id = CORD_WIRE_DOMAIN_GLOBAL;
    frame.hdr.payload_bytes = static_cast<uint32_t>(payload.size());
    frame.hdr.payload_crc32c = cord_wire_crc32c(payload.data(), payload.size());
    frame.hdr.rpc_status = status;
    frame.hdr.rpc_timeout_ms = 1000u;
    frame.hdr.reserved[0] = req_id;
    frame.payload.assign(payload.begin(), payload.end());
    m->rx.push_back(std::move(frame));
}

struct CallResult {
    int32_t rc = CORD_ERR_IO;
    uint32_t bytes = 0u;
    std::vector<uint8_t> resp;
};

bool run_client_call(cord_linkd_core_t* core, cord_svc_t* client, const std::string& req, uint32_t timeout_ms,
                     CallResult* out) {
    std::atomic<bool> done{false};
    std::thread th([&]() {
        uint8_t buf[2048];
        uint32_t bytes = 0u;
        int32_t rc = cord_svc_call(client, req.data(), static_cast<uint32_t>(req.size()), buf,
                                   static_cast<uint32_t>(sizeof(buf)), &bytes, timeout_ms);
        out->rc = rc;
        out->bytes = bytes;
        out->resp.assign(buf, buf + bytes);
        done.store(true, std::memory_order_release);
    });
    int elapsed = 0;
    const int limit = static_cast<int>(timeout_ms) + 1500;
    while (!done.load(std::memory_order_acquire) && elapsed < limit) {
        (void)cord_linkd_core_step(core, 1u);
        sleep_ms(1);
        elapsed += 1;
    }
    th.join();
    return done.load(std::memory_order_acquire);
}

void test_rpc_correlation_and_whitelist(const std::string& dir_d) {
    set_runtime(dir_d);
    cord_linkd_config_t cfg;
    cord_linkd_config_init(&cfg);
    cfg.node_id = 501u;
    std::snprintf(cfg.robot_id, sizeof(cfg.robot_id), "%s", "rpc_unit");
    std::snprintf(cfg.runtime_dir, sizeof(cfg.runtime_dir), "%s", dir_d.c_str());
    cfg.manifest_export = 0u;
    cfg.service_count = 1u;
    std::memset(&cfg.services[0], 0, sizeof(cfg.services[0]));
    std::snprintf(cfg.services[0].name, sizeof(cfg.services[0].name), "%s", "cord/sys/control/rpc");
    cfg.services[0].direction = CORD_LINKD_DIR_IMPORT;
    cfg.services[0].lane = CORD_LINKD_LANE_CTRL;
    cfg.services[0].max_payload_bytes = 65536u;

    MockTransport mock{};
    cord_link_transport_t tr = mock_as_transport(&mock);
    cord_linkd_core_t* core = nullptr;
    int32_t rc = cord_linkd_core_create(&core, &cfg, tr);
    check(rc == CORD_OK, "rpc unit core created");
    if (rc != CORD_OK) {
        return;
    }
    check(cord_linkd_core_start(core) == CORD_OK, "rpc unit core started");

    cord_svc_opts_t copts;
    std::memset(&copts, 0, sizeof(copts));
    copts.struct_size = static_cast<uint32_t>(sizeof(copts));
    copts.max_payload_bytes = 65536u;
    cord_svc_t client;
    rc = cord_svc_open(&client, "cord/sys/control/rpc", &copts);
    check(rc == CORD_OK, "rpc unit local client opened");
    if (rc == CORD_OK) {
        CallResult res;
        check(run_client_call(core, &client, "{\"op\":\"status\"}", 500u, &res) && res.rc == CORD_ERR_PERM,
              "rpc whitelist rejects missing target_hal_session_id");
        res = CallResult();
        check(run_client_call(core, &client, "{\"target_hal_session_id\":0}", 500u, &res) &&
                  res.rc == CORD_ERR_PERM,
              "rpc whitelist rejects zero target_hal_session_id");
        check(mock.tx.empty(), "rejected rpc never emitted SVC_REQ");

        res = CallResult();
        const std::string req1 = "{\"op\":\"slow\",\"target_hal_session_id\":4660}";
        check(run_client_call(core, &client, req1, 100u, &res) && res.rc == CORD_ERR_TIMEOUT,
              "rpc first call times out locally");
        for (int i = 0; i < 150; ++i) {
            (void)cord_linkd_core_step(core, 1u);
            sleep_ms(1);
        }
        check(mock.tx.size() == 1u, "rpc first SVC_REQ emitted once");
        uint32_t req_id1 = (mock.tx.size() >= 1u) ? mock.tx[0].hdr.reserved[0] : 0u;
        check(req_id1 != 0u, "rpc first request carries nonzero correlation id");

        const std::string req2 = "{\"op\":\"fast\",\"target_hal_session_id\":4660}";
        std::atomic<bool> done{false};
        CallResult res2;
        std::thread th([&]() {
            uint8_t buf[2048];
            uint32_t bytes = 0u;
            int32_t rrc = cord_svc_call(&client, req2.data(), static_cast<uint32_t>(req2.size()), buf,
                                        static_cast<uint32_t>(sizeof(buf)), &bytes, 1000u);
            res2.rc = rrc;
            res2.bytes = bytes;
            res2.resp.assign(buf, buf + bytes);
            done.store(true, std::memory_order_release);
        });
        int elapsed = 0;
        while (mock.tx.size() < 2u && elapsed < 1000) {
            (void)cord_linkd_core_step(core, 1u);
            sleep_ms(1);
            elapsed += 1;
        }
        check(mock.tx.size() >= 2u, "rpc second SVC_REQ emitted");
        uint32_t req_id2 = (mock.tx.size() >= 2u) ? mock.tx[1].hdr.reserved[0] : 0u;
        check(req_id2 != 0u && req_id2 != req_id1, "rpc second request has distinct correlation id");

        const uint64_t drop_before = cord_linkd_core_stats(core)->frames_dropped;
        mock_inject_resp(&mock, 600u, 999u, 1u, req_id1, CORD_OK, "STALE");
        for (int i = 0; i < 30; ++i) {
            (void)cord_linkd_core_step(core, 1u);
            sleep_ms(1);
        }
        check(!done.load(std::memory_order_acquire), "stale late response does not complete next rpc call");
        check(cord_linkd_core_stats(core)->frames_dropped > drop_before,
              "stale late response counted as dropped");

        mock_inject_resp(&mock, 600u, 999u, 2u, req_id2, CORD_OK, "GOOD");
        elapsed = 0;
        while (!done.load(std::memory_order_acquire) && elapsed < 1000) {
            (void)cord_linkd_core_step(core, 1u);
            sleep_ms(1);
            elapsed += 1;
        }
        th.join();
        check(done.load(std::memory_order_acquire) && res2.rc == CORD_OK && res2.bytes == 4u &&
                  std::memcmp(res2.resp.data(), "GOOD", 4u) == 0,
              "matched response completes next rpc call without cross-talk");
        cord_svc_close(&client);
    }
    check(cord_linkd_core_shutdown(core, 1000u) == CORD_OK, "rpc unit core shutdown");
    cord_linkd_core_destroy(core);
}

void test_cold_start_proxy(const std::string& dir, const std::string& exe, uint32_t port_base) {
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    set_runtime(dir);
    cord_safety_t writer;
    cord_safety_opts_t sopts;
    std::memset(&sopts, 0, sizeof(sopts));
    sopts.struct_size = static_cast<uint32_t>(sizeof(sopts));
    sopts.flags = CORD_SAFETY_F_WRITER_GLOBAL;
    sopts.active_domain_mask = 0xFFFu;
    sopts.global_critical_mask = 0xFFFu;
    sopts.estop_only_mask = 0u;
    int32_t rc = cord_safety_create(&writer, "cord/sys/safety/state", &sopts);
    check(rc == CORD_OK, "cold start safety page pre-created");
    if (rc == CORD_OK) {
        cord_global_safety_t gs;
        std::memset(&gs, 0, sizeof(gs));
        gs.struct_size = static_cast<uint32_t>(sizeof(gs));
        gs.global_session_id = 0xCAFEBABEu;
        gs.global_estop_latch = 1u;
        gs.estop_source_mask = 0x3u;
        gs.proxy_flags = 0u;
        gs.state_revision = 9u;
        (void)cord_safety_write_global(&writer, &gs);
        cord_safety_close(&writer);
    }
    const std::string ctrl = std::to_string(port_base);
    const std::string bulk = std::to_string(port_base + 1u);
    std::vector<std::string> args = {
        "--node-id",
        "301",
        "--robot-id",
        "cold_robot",
        "--runtime-dir",
        dir,
        "--bind-addr",
        "127.0.0.1",
        "--peer-addr",
        "127.0.0.1",
        "--ctrl-port",
        ctrl,
        "--bulk-port",
        bulk,
        "--peer-ctrl-port",
        std::to_string(port_base + 2u),
        "--peer-bulk-port",
        std::to_string(port_base + 3u),
        "--safety-proxy",
        "--safety-timeout-ms",
        "200",
        "--no-manifest-export",
    };
    pid_t pid = spawn_daemon(exe, dir, args);
    check(pid > 0, "cold start proxy daemon spawned");
    cord_safety_t reader;
    bool opened = open_safety_retry(&reader, 2000);
    check(opened, "cold start proxy safety page opened");
    if (opened) {
        check(wait_safety_condition(&reader, true, 0xCAFEBABEu, 150),
              "cold start sets PROXY_STALE immediately");
        {
            cord_safety_snapshot_t snap;
            std::memset(&snap, 0, sizeof(snap));
            snap.struct_size = static_cast<uint32_t>(sizeof(snap));
            int32_t rrc = cord_safety_read(&reader, &snap);
            check(rrc == CORD_OK && (snap.global.proxy_flags & CORD_SAFETY_F_PROXY_STALE) != 0u &&
                      snap.global.global_estop_latch == 1u && (snap.global.estop_source_mask & 0x3u) == 0x3u,
                  "cold start preserves existing estop latch/source mask with STALE");
        }
        sleep_ms(250);
        check(wait_safety_condition(&reader, true, 0xCAFEBABEu, 100),
              "cold start remains PROXY_STALE after timeout window");
        cord_safety_close(&reader);
    }
    stop_process(pid);
}

void test_half_packet_disconnect(const std::string& root, const std::string& exe, uint32_t port_base) {
    const std::string dir_a = root + "/half_a";
    const std::string dir_b = root + "/half_b";
    std::error_code ec;
    std::filesystem::create_directories(dir_a, ec);
    std::filesystem::create_directories(dir_b, ec);
    set_runtime(dir_a);
    cord_chan_t a_state;
    cord_chan_opts_t chan_opts;
    std::memset(&chan_opts, 0, sizeof(chan_opts));
    chan_opts.struct_size = static_cast<uint32_t>(sizeof(chan_opts));
    chan_opts.slot_stride_bytes = 256u;
    chan_opts.slot_count = 1u;
    chan_opts.ring_depth = 8u;
    bool a_state_open = (cord_chan_create(&a_state, "cord/actuator/lower/state", &chan_opts) == CORD_OK);
    check(a_state_open, "half packet board A state channel created");
    cord_safety_t a_safety;
    cord_safety_opts_t sopts;
    std::memset(&sopts, 0, sizeof(sopts));
    sopts.struct_size = static_cast<uint32_t>(sizeof(sopts));
    sopts.flags = CORD_SAFETY_F_WRITER_GLOBAL;
    sopts.active_domain_mask = 0xFFFu;
    sopts.global_critical_mask = 0xFFFu;
    sopts.estop_only_mask = 0u;
    bool a_safety_open = (cord_safety_create(&a_safety, "cord/sys/safety/state", &sopts) == CORD_OK);
    check(a_safety_open, "half packet board A safety page created");
    if (a_safety_open) {
        cord_global_safety_t gs;
        std::memset(&gs, 0, sizeof(gs));
        gs.struct_size = static_cast<uint32_t>(sizeof(gs));
        gs.global_session_id = 0x22223333u;
        gs.global_estop_latch = 1u;
        gs.estop_source_mask = 0x3u;
        gs.proxy_flags = 0u;
        gs.state_revision = 3u;
        (void)cord_safety_write_global(&a_safety, &gs);
        cord_safety_close(&a_safety);
        a_safety_open = false;
    }
    const std::string a_ctrl = std::to_string(port_base);
    const std::string a_bulk = std::to_string(port_base + 1u);
    const std::string b_ctrl = std::to_string(port_base + 2u);
    const std::string b_bulk = std::to_string(port_base + 3u);
    std::vector<std::string> args_a = {
        "--node-id",        "401",
        "--robot-id",       "half_robot",
        "--runtime-dir",    dir_a,
        "--bind-addr",      "127.0.0.1",
        "--peer-addr",      "127.0.0.1",
        "--ctrl-port",      a_ctrl,
        "--bulk-port",      a_bulk,
        "--peer-ctrl-port", b_ctrl,
        "--peer-bulk-port", b_bulk,
        "--route",          "export:chan:cord/actuator/lower/state",
        "--safety-export",  "--no-manifest-export",
    };
    std::vector<std::string> args_b = {
        "--node-id",
        "402",
        "--robot-id",
        "half_robot",
        "--runtime-dir",
        dir_b,
        "--bind-addr",
        "127.0.0.1",
        "--peer-addr",
        "127.0.0.1",
        "--ctrl-port",
        b_ctrl,
        "--bulk-port",
        b_bulk,
        "--peer-ctrl-port",
        a_ctrl,
        "--peer-bulk-port",
        a_bulk,
        "--route",
        "import:chan:cord/actuator/lower/state",
        "--safety-proxy",
        "--safety-timeout-ms",
        "200",
        "--no-manifest-export",
    };
    pid_t pid_a = spawn_daemon(exe, dir_a, args_a);
    pid_t pid_b = spawn_daemon(exe, dir_b, args_b);
    check(pid_a > 0 && pid_b > 0, "half packet daemons spawned");
    set_runtime(dir_b);
    cord_chan_t b_state;
    bool b_state_open = open_chan_retry(&b_state, "cord/actuator/lower/state", nullptr, 2000);
    check(b_state_open, "half packet board B shadow state opened");
    cord_safety_t b_safety;
    bool b_safety_open = open_safety_retry(&b_safety, 2000);
    check(b_safety_open, "half packet board B safety page opened");
    if (b_safety_open) {
        check(wait_safety_condition(&b_safety, false, 0x22223333u, 2000),
              "half packet board B safety synced before disconnect");
    }
    int raw_fd = socket(AF_INET, SOCK_STREAM, 0);
    check(raw_fd >= 0, "half packet raw socket created");
    if (raw_fd >= 0) {
        struct sockaddr_in addr;
        std::memset(&addr, 0, sizeof(addr));
        addr.sin_family = AF_INET;
        addr.sin_port = htons(static_cast<uint16_t>(port_base + 3u));
        (void)inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
        check(connect(raw_fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) == 0,
              "half packet raw socket connected to BULK port");
        uint8_t partial[100];
        std::memset(partial, 0, sizeof(partial));
        partial[0] = 0u;
        partial[1] = 0u;
        partial[2] = 0u;
        partial[3] = 8u;
        std::memcpy(partial + 4u, "testkey\0", 8u);
        const ssize_t sent = send(raw_fd, partial, sizeof(partial), 0);
        check(sent == static_cast<ssize_t>(sizeof(partial)), "half packet 100B partial frame sent");
        sleep_ms(20);
        if (a_state_open) {
            uint8_t payload[128];
            for (uint32_t i = 0u; i < sizeof(payload); ++i) {
                payload[i] = static_cast<uint8_t>(0x50u + (i & 0x3Fu));
            }
            cord_frame_meta_t meta;
            std::memset(&meta, 0, sizeof(meta));
            meta.write_mono_ns = cord_now_mono_ns();
            meta.payload_bytes = static_cast<uint32_t>(sizeof(payload));
            (void)cord_chan_write(&a_state, payload, meta.payload_bytes, &meta);
            set_runtime(dir_b);
            if (b_state_open) {
                check(wait_chan_payload(&b_state, payload, static_cast<uint32_t>(sizeof(payload)), 1000),
                      "CTRL lane still delivers while BULK has half-packet");
            }
        }
        int status_a = 0;
        (void)kill(pid_a, SIGTERM);
        bool a_exited = wait_exit(pid_a, 2500, &status_a);
        check(a_exited && WIFEXITED(status_a) && WEXITSTATUS(status_a) == 0,
              "half packet board A exits cleanly");
        if (a_exited) {
            pid_a = -1;
        }
        if (b_safety_open) {
            check(wait_safety_condition(&b_safety, true, 0x22223333u, 1500),
                  "PROXY_STALE set after peer loss with half-packet BULK connection");
        }
        (void)kill(pid_b, SIGTERM);
        int status_b = 0;
        bool b_exited = wait_exit(pid_b, 1000, &status_b);
        check(b_exited && WIFEXITED(status_b) && WEXITSTATUS(status_b) == 0,
              "half packet board B SIGTERM exits within 1s");
        if (b_exited) {
            pid_b = -1;
        }
        (void)close(raw_fd);
    }
    if (pid_a > 0) {
        stop_process(pid_a);
    }
    if (pid_b > 0) {
        stop_process(pid_b);
    }
    set_runtime(dir_b);
    if (b_safety_open) {
        cord_safety_close(&b_safety);
    }
    if (b_state_open) {
        cord_chan_close(&b_state);
    }
    set_runtime(dir_a);
    if (a_state_open) {
        cord_chan_close(&a_state);
    }
}

}  // namespace

int main() {
    run_protocol_unit_tests();

    const std::string root = "/tmp/cord-linkd-test-" + std::to_string(static_cast<long>(getpid()));
    const std::string dir_a = root + "/A";
    const std::string dir_b = root + "/B";
    const std::string dir_c = root + "/C";
    const std::string dir_d = root + "/D";
    std::error_code ec;
    std::filesystem::remove_all(root, ec);
    std::filesystem::create_directories(dir_a, ec);
    std::filesystem::create_directories(dir_b, ec);
    std::filesystem::create_directories(dir_c, ec);
    std::filesystem::create_directories(dir_d, ec);
    std::filesystem::create_directories(dir_b + "/manifest.d", ec);
    {
        std::ofstream ofs(dir_b + "/manifest.d/102.json", std::ios::trunc);
        ofs << "{\"local_shard\":true}";
    }

    const std::string exe = daemon_path();
    check(access(exe.c_str(), X_OK) == 0, "cord-linkd executable found");
    const uint32_t port_base = 20000u + (static_cast<uint32_t>(getpid()) % 1000u) * 4u;
    const std::string a_ctrl = std::to_string(port_base);
    const std::string a_bulk = std::to_string(port_base + 1u);
    const std::string b_ctrl = std::to_string(port_base + 2u);
    const std::string b_bulk = std::to_string(port_base + 3u);

    int ready_pipe[2] = {-1, -1};
    pid_t svc_host = -1;
    if (pipe(ready_pipe) == 0) {
        svc_host = fork();
        if (svc_host == 0) {
            (void)close(ready_pipe[0]);
            run_service_host(dir_a, ready_pipe[1]);
            _exit(0);
        }
        (void)close(ready_pipe[1]);
        char ready = 0;
        const ssize_t rd = read(ready_pipe[0], &ready, 1u);
        (void)rd;
        (void)close(ready_pipe[0]);
        check(ready == 'R', "local service host ready on board A");
    }

    /* A 板本机资源：state 写者、safety 全局写者、blob 写者 */
    set_runtime(dir_a);
    cord_chan_t a_state;
    cord_chan_opts_t chan_opts;
    std::memset(&chan_opts, 0, sizeof(chan_opts));
    chan_opts.struct_size = static_cast<uint32_t>(sizeof(chan_opts));
    chan_opts.slot_stride_bytes = 256u;
    chan_opts.slot_count = 1u;
    chan_opts.ring_depth = 8u;
    bool a_state_open = (cord_chan_create(&a_state, "cord/actuator/lower/state", &chan_opts) == CORD_OK);
    check(a_state_open, "board A state channel writer created");

    cord_safety_t a_safety;
    cord_safety_opts_t sopts;
    std::memset(&sopts, 0, sizeof(sopts));
    sopts.struct_size = static_cast<uint32_t>(sizeof(sopts));
    sopts.flags = CORD_SAFETY_F_WRITER_PROXY;
    sopts.active_domain_mask = 0xFFFu;
    sopts.global_critical_mask = 0xFFFu;
    sopts.estop_only_mask = 0u;
    bool a_safety_open = (cord_safety_create(&a_safety, "cord/sys/safety/state", &sopts) == CORD_OK);
    check(a_safety_open, "board A safety page created");
    if (a_safety_open) {
        cord_global_safety_t gs;
        std::memset(&gs, 0, sizeof(gs));
        gs.struct_size = static_cast<uint32_t>(sizeof(gs));
        gs.global_session_id = 0x11112222u;
        gs.global_estop_latch = 1u;
        gs.estop_source_mask = 0x3u;
        gs.proxy_flags = 0u;
        gs.state_revision = 7u;
        (void)cord_safety_write_global(&a_safety, &gs);
        for (uint32_t d = 0u; d < CORD_SAFETY_MAX_DOMAINS; ++d) {
            cord_domain_safety_t ds;
            std::memset(&ds, 0, sizeof(ds));
            ds.struct_size = static_cast<uint32_t>(sizeof(ds));
            ds.domain_session_id = 0x100u + d;
            ds.active_epoch = 5u + d;
            ds.domain_fsm_state = 3u;
            ds.domain_flags = CORD_DOM_F_ONLINE;
            ds.fault_summary_bits = 0u;
            ds.heartbeat = 10u + d;
            ds.heartbeat_timeout_ms = 50u;
            ds.last_update_mono_ns = cord_now_mono_ns();
            ds.domain_revision = d + 1u;
            (void)cord_safety_write_domain(&a_safety, d, &ds);
        }
    }

    cord_blob_t a_blob;
    cord_blob_opts_t bopts;
    std::memset(&bopts, 0, sizeof(bopts));
    bopts.struct_size = static_cast<uint32_t>(sizeof(bopts));
    bopts.slot_bytes = 65536u;
    bopts.ring_depth = 8u;
    bopts.max_readers = 8u;
    bopts.lease_timeout_ms = 50u;
    bool a_blob_open = (cord_blob_create(&a_blob, "cord/sensor/cam_head/color", &bopts) == CORD_OK);
    check(a_blob_open, "board A blob pool writer created");

    std::vector<std::string> args_a = {
        "--node-id",
        "101",
        "--robot-id",
        "biped_01",
        "--runtime-dir",
        dir_a,
        "--bind-addr",
        "127.0.0.1",
        "--peer-addr",
        "127.0.0.1",
        "--ctrl-port",
        a_ctrl,
        "--bulk-port",
        a_bulk,
        "--peer-ctrl-port",
        b_ctrl,
        "--peer-bulk-port",
        b_bulk,
        "--route",
        "export:chan:cord/actuator/lower/state",
        "--route",
        "import:chan:cord/actuator/lower/cmd",
        "--route",
        "export:blob:cord/sensor/cam_head/color:65536:8:8:50",
        "--service",
        "export:cord/sys/control/rpc:65536",
        "--safety-export",
        "--safety-timeout-ms",
        "200",
    };
    std::vector<std::string> args_b = {
        "--node-id",
        "102",
        "--robot-id",
        "biped_01",
        "--runtime-dir",
        dir_b,
        "--bind-addr",
        "127.0.0.1",
        "--peer-addr",
        "127.0.0.1",
        "--ctrl-port",
        b_ctrl,
        "--bulk-port",
        b_bulk,
        "--peer-ctrl-port",
        a_ctrl,
        "--peer-bulk-port",
        a_bulk,
        "--route",
        "import:chan:cord/actuator/lower/state",
        "--route",
        "export:chan:cord/actuator/lower/cmd",
        "--route",
        "import:blob:cord/sensor/cam_head/color:65536:8:8:50",
        "--service",
        "import:cord/sys/control/rpc:65536",
        "--safety-proxy",
        "--safety-timeout-ms",
        "200",
    };
    pid_t pid_a = spawn_daemon(exe, dir_a, args_a);
    pid_t pid_b = spawn_daemon(exe, dir_b, args_b);
    check(pid_a > 0 && pid_b > 0, "spawned board A/B cord-linkd daemons");

    /* 等待板 B/板 A 影子 SHM 出现 */
    set_runtime(dir_b);
    cord_chan_t b_state;
    bool b_state_open = open_chan_retry(&b_state, "cord/actuator/lower/state", nullptr, 2000);
    check(b_state_open, "board B zero-code shadow state opened");
    cord_chan_t b_cmd_writer;
    cord_chan_opts_t cmd_opts;
    std::memset(&cmd_opts, 0, sizeof(cmd_opts));
    cmd_opts.struct_size = static_cast<uint32_t>(sizeof(cmd_opts));
    cmd_opts.flags = CORD_CHAN_F_OPEN_WRITER;
    bool b_cmd_open = open_chan_retry(&b_cmd_writer, "cord/actuator/lower/cmd", &cmd_opts, 2000);
    check(b_cmd_open, "board B READER_OWNED cmd shadow opened by writer");
    cord_safety_t b_safety;
    bool b_safety_open = open_safety_retry(&b_safety, 2000);
    check(b_safety_open, "board B safety proxy page opened read-only");

    set_runtime(dir_a);
    cord_chan_t a_cmd_reader;
    bool a_cmd_open = open_chan_retry(&a_cmd_reader, "cord/actuator/lower/cmd", nullptr, 2000);
    check(a_cmd_open, "board A imported cmd shadow opened read-only");

    /* 1) 零改码双向闭环 */
    uint8_t state_payload[128];
    for (uint32_t i = 0u; i < sizeof(state_payload); ++i) {
        state_payload[i] = static_cast<uint8_t>(0x30u + (i & 0x3Fu));
    }
    {
        const uint32_t hs = 0xAAAABBBBu;
        const uint32_t ep = 0xCCCCDDDDu;
        std::memcpy(state_payload + 64u, &hs, sizeof(hs));
        std::memcpy(state_payload + 68u, &ep, sizeof(ep));
    }
    if (a_state_open) {
        cord_frame_meta_t meta;
        std::memset(&meta, 0, sizeof(meta));
        meta.write_mono_ns = cord_now_mono_ns();
        meta.payload_bytes = static_cast<uint32_t>(sizeof(state_payload));
        (void)cord_chan_write(&a_state, state_payload, meta.payload_bytes, &meta);
    }
    set_runtime(dir_b);
    if (b_state_open) {
        check(wait_chan_payload(&b_state, state_payload, static_cast<uint32_t>(sizeof(state_payload)), 1500),
              "board A state reaches board B zero-code with payload untouched");
    }
    /* 3) 写者重启 NOENT 空窗恢复：关闭并删除板 A a_state，等 60ms 后重建写新帧 */
    if (a_state_open) {
        cord_chan_close(&a_state);
        a_state_open = false;
        (void)std::remove((dir_a + "/shm/actuator.lower.state").c_str());
        sleep_ms(60);
        set_runtime(dir_a);
        a_state_open = (cord_chan_create(&a_state, "cord/actuator/lower/state", &chan_opts) == CORD_OK);
        check(a_state_open, "board A state channel recreated after NOENT gap");
        if (a_state_open) {
            uint8_t recovered[128];
            for (uint32_t i = 0u; i < sizeof(recovered); ++i) {
                recovered[i] = static_cast<uint8_t>(0x60u + (i & 0x3Fu));
            }
            cord_frame_meta_t meta;
            std::memset(&meta, 0, sizeof(meta));
            meta.write_mono_ns = cord_now_mono_ns();
            meta.payload_bytes = static_cast<uint32_t>(sizeof(recovered));
            (void)cord_chan_write(&a_state, recovered, meta.payload_bytes, &meta);
            set_runtime(dir_b);
            if (b_state_open) {
                check(wait_chan_payload(&b_state, recovered, static_cast<uint32_t>(sizeof(recovered)), 2000),
                      "board B recovers after writer restart NOENT gap");
            }
        }
    }
    uint8_t cmd_payload[96];
    for (uint32_t i = 0u; i < sizeof(cmd_payload); ++i) {
        cmd_payload[i] = static_cast<uint8_t>(0x80u + (i & 0x3Fu));
    }
    {
        const uint32_t hs = 0x12345678u;
        const uint32_t ep = 0x00000009u;
        std::memcpy(cmd_payload + 64u, &hs, sizeof(hs));
        std::memcpy(cmd_payload + 68u, &ep, sizeof(ep));
    }
    if (b_cmd_open) {
        cord_frame_meta_t meta;
        std::memset(&meta, 0, sizeof(meta));
        meta.write_mono_ns = cord_now_mono_ns();
        meta.payload_bytes = static_cast<uint32_t>(sizeof(cmd_payload));
        int32_t wrc = cord_chan_write(&b_cmd_writer, cmd_payload, meta.payload_bytes, &meta);
        check(wrc == CORD_OK, "board B app writes cmd into READER_OWNED shadow");
    }
    set_runtime(dir_a);
    if (a_cmd_open) {
        check(wait_chan_payload(&a_cmd_reader, cmd_payload, static_cast<uint32_t>(sizeof(cmd_payload)), 1500),
              "board B cmd reaches board A with hal_session_id/control_epoch untouched");
    }

    /* 2) BLOB_POOL 跨板 CRC32C 往返 + BULK/CTRL 双车道基础验证 */
    uint8_t blob_seed = 0x11u;
    const uint32_t blob_bytes = 4096u;
    if (a_blob_open) {
        cord_blob_hdr_t* bh = nullptr;
        void* dst = nullptr;
        uint32_t cap = 0u;
        int32_t rc = cord_blob_begin_write(&a_blob, blob_bytes, &bh, &dst, &cap);
        if (rc == CORD_OK) {
            uint8_t* p = static_cast<uint8_t*>(dst);
            for (uint32_t i = 0u; i < blob_bytes; ++i) {
                p[i] = static_cast<uint8_t>(blob_seed + (i & 0xFFu));
            }
            bh->hal_session_id = 0x5555u;
            bh->stamp_mono_ns = cord_now_mono_ns();
            (void)cord_blob_commit_write(&a_blob, blob_bytes, 0u);
        }
        check(rc == CORD_OK, "board A blob frame committed");
    }
    set_runtime(dir_b);
    cord_blob_t b_blob_reader;
    bool b_blob_open = open_blob_retry(&b_blob_reader, "cord/sensor/cam_head/color", nullptr, 2000);
    check(b_blob_open, "board B imported blob pool opened read-only");
    if (b_blob_open) {
        check(wait_blob_payload(&b_blob_reader, blob_bytes, blob_seed, 0x5555u, 1500),
              "blob crosses board with CRC32C valid and metadata preserved");
    }
    /* BLOB 128B 元数据透传回归 */
    if (a_blob_open) {
        const uint32_t meta_bytes = 1024u;
        const uint8_t meta_seed = 0x77u;
        const uint64_t meta_stamp = 1234567890123ULL;
        cord_blob_hdr_t* bh = nullptr;
        void* dst = nullptr;
        uint32_t cap = 0u;
        int32_t rc = cord_blob_begin_write(&a_blob, meta_bytes, &bh, &dst, &cap);
        if (rc == CORD_OK) {
            uint8_t* p = static_cast<uint8_t*>(dst);
            for (uint32_t i = 0u; i < meta_bytes; ++i) {
                p[i] = static_cast<uint8_t>(meta_seed + (i & 0xFFu));
            }
            bh->hal_session_id = 0x6666u;
            bh->stamp_mono_ns = meta_stamp;
            bh->hw_stamp_ns = 9876543210ULL;
            bh->width = 640u;
            bh->height = 480u;
            bh->format = 0x4E563132u;
            bh->media_kind = CORD_MEDIA_IMAGE;
            bh->sensor_id = 7u;
            bh->stride_bytes = 1280u;
            (void)cord_blob_commit_write(&a_blob, meta_bytes, 0u);
        }
        check(rc == CORD_OK, "board A blob metadata frame committed");
        set_runtime(dir_b);
        if (b_blob_open) {
            check(wait_blob_metadata(&b_blob_reader, meta_bytes, meta_seed, 0x6666u, 640u, 480u, 0x4E563132u,
                                     CORD_MEDIA_IMAGE, 7u, meta_stamp, 2000),
                  "blob 128B hdr metadata passthrough preserves width/height/format/sensor/stamp");
        }
    }
    /* 叠加 32KB BULK 大包后 CTRL 状态包仍按独立车道到达 */
    if (a_blob_open) {
        const uint32_t big_bytes = 32768u;
        cord_blob_hdr_t* bh = nullptr;
        void* dst = nullptr;
        uint32_t cap = 0u;
        if (cord_blob_begin_write(&a_blob, big_bytes, &bh, &dst, &cap) == CORD_OK) {
            uint8_t* p = static_cast<uint8_t*>(dst);
            for (uint32_t i = 0u; i < big_bytes; ++i) {
                p[i] = static_cast<uint8_t>(((0x40u) + (i & 0xFFu)));
            }
            bh->hal_session_id = 0x5555u;
            bh->stamp_mono_ns = cord_now_mono_ns();
            (void)cord_blob_commit_write(&a_blob, big_bytes, 0u);
        }
        uint8_t hol_state[128];
        for (uint32_t i = 0u; i < sizeof(hol_state); ++i) {
            hol_state[i] = static_cast<uint8_t>(0xA0u + (i & 0x0Fu));
        }
        cord_frame_meta_t meta;
        std::memset(&meta, 0, sizeof(meta));
        meta.write_mono_ns = cord_now_mono_ns();
        meta.payload_bytes = static_cast<uint32_t>(sizeof(hol_state));
        (void)cord_chan_write(&a_state, hol_state, meta.payload_bytes, &meta);
        set_runtime(dir_b);
        if (b_state_open) {
            check(wait_chan_payload(&b_state, hol_state, static_cast<uint32_t>(sizeof(hol_state)), 1500),
                  "CTRL state still delivered while BULK large frame in flight");
        }
        if (b_blob_open) {
            check(wait_blob_payload(&b_blob_reader, big_bytes, 0x40u, 0x5555u, 2000),
                  "32KB BULK frame delivered intact");
        }
    }

    /* 3) 跨板 RPC 路由与急停防通配 */
    set_runtime(dir_b);
    cord_svc_t b_rpc;
    bool b_rpc_open = open_svc_retry(&b_rpc, 2000);
    check(b_rpc_open, "board B RPC proxy client opened");
    if (b_rpc_open) {
        const char* req = "{\"op\":\"status\",\"target_hal_session_id\":4660}";
        const uint32_t req_len = static_cast<uint32_t>(std::strlen(req));
        uint8_t resp[512];
        uint32_t resp_bytes = 0u;
        int32_t rc = cord_svc_call(&b_rpc, req, req_len, resp, static_cast<uint32_t>(sizeof(resp)),
                                   &resp_bytes, 1500u);
        check(rc == CORD_OK && resp_bytes == req_len + 4u && std::memcmp(resp, "ACK:", 4u) == 0 &&
                  std::memcmp(resp + 4u, req, req_len) == 0,
              "cross-board RPC request/response forwarded end-to-end");
        const char* bad_list[] = {
            "{\"op\":\"status\"}",
            "{\"op\":\"state_set(estop)\",\"target_hal_session_id\":0}",
            "{\"target_hal_session_id\":\"0\"}",
            "{\"target_hal_session_id\":null}",
            "{\"target_hal_session_id\":4294967296}",
        };
        for (const char* bad : bad_list) {
            const uint32_t bad_len = static_cast<uint32_t>(std::strlen(bad));
            resp_bytes = 0u;
            rc = cord_svc_call(&b_rpc, bad, bad_len, resp, static_cast<uint32_t>(sizeof(resp)), &resp_bytes,
                               1000u);
            check(rc == CORD_ERR_PERM, "cross-board control whitelist rejects invalid target_hal_session_id");
        }
        cord_svc_close(&b_rpc);
    }

    /* 4) 12 域代理安全页断流保护 */
    bool stale_ok = false;
    bool recovered_ok = false;
    if (b_safety_open) {
        check(wait_safety_condition(&b_safety, false, 0x11112222u, 2000),
              "board B receives 12-domain safety snapshot without stale");
        {
            cord_safety_snapshot_t snap;
            std::memset(&snap, 0, sizeof(snap));
            snap.struct_size = static_cast<uint32_t>(sizeof(snap));
            int32_t rc = cord_safety_read(&b_safety, &snap);
            bool domains_ok = (rc == CORD_OK);
            if (domains_ok) {
                for (uint32_t d = 0u; d < CORD_SAFETY_MAX_DOMAINS; ++d) {
                    if (snap.domains[d].domain_session_id != 0x100u + d ||
                        snap.domains[d].active_epoch != 5u + d ||
                        snap.domains[d].domain_flags != CORD_DOM_F_ONLINE) {
                        domains_ok = false;
                        break;
                    }
                }
            }
            check(domains_ok, "all 12 safety domain slots proxied with sessions/epochs");
        }
        int status_a = 0;
        (void)kill(pid_a, SIGTERM);
        bool a_exited = wait_exit(pid_a, 2500, &status_a);
        check(a_exited && WIFEXITED(status_a) && WEXITSTATUS(status_a) == 0,
              "board A linkd graceful exit code 0");
        if (a_exited) {
            pid_a = -1;
        }
        stale_ok = wait_safety_condition(&b_safety, true, 0x11112222u, 1500);
        check(stale_ok, "safety heartbeat timeout sets PROXY_STALE and preserves estop latch");
        pid_a = spawn_daemon(exe, dir_a, args_a);
        check(pid_a > 0, "board A linkd restarted");
        recovered_ok = wait_safety_condition(&b_safety, false, 0x11112222u, 2500);
        check(recovered_ok, "safety sync recovery clears PROXY_STALE with refreshed session/epoch");
    }

    /* 5) manifest.d 跨板分片同步（不覆盖本机分片） */
    {
        std::string remote_shard;
        int elapsed = 0;
        while (elapsed <= 2500) {
            std::ifstream ifs(dir_b + "/manifest.d/101.json");
            if (ifs.good()) {
                std::string content((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
                if (content.find("\"node_id\":101") != std::string::npos) {
                    remote_shard = content;
                    break;
                }
            }
            sleep_ms(10);
            elapsed += 10;
        }
        check(!remote_shard.empty(), "remote manifest shard synced to manifest.d/101.json");
        std::ifstream local_ifs(dir_b + "/manifest.d/102.json");
        std::string local_content((std::istreambuf_iterator<char>(local_ifs)),
                                  std::istreambuf_iterator<char>());
        check(local_content == "{\"local_shard\":true}", "local manifest shard untouched");
        check(access((dir_b + "/locks/manifest.101.lock").c_str(), F_OK) == 0,
              "remote manifest lock file exists");
    }

    /* 优雅停机：B 仍可正常退出；清理句柄与临时目录 */
    if (pid_a > 0) {
        stop_process(pid_a);
    }
    if (pid_b > 0) {
        stop_process(pid_b);
    }
    if (svc_host > 0) {
        stop_process(svc_host);
    }
    set_runtime(dir_b);
    if (b_blob_open) {
        (void)cord_blob_close(&b_blob_reader);
    }
    if (b_safety_open) {
        cord_safety_close(&b_safety);
    }
    if (b_state_open) {
        cord_chan_close(&b_state);
    }
    if (b_cmd_open) {
        cord_chan_close(&b_cmd_writer);
    }
    set_runtime(dir_a);
    if (a_cmd_open) {
        cord_chan_close(&a_cmd_reader);
    }
    if (a_state_open) {
        cord_chan_close(&a_state);
    }
    if (a_safety_open) {
        cord_safety_close(&a_safety);
    }
    if (a_blob_open) {
        (void)cord_blob_close(&a_blob);
    }

    /* 6) 伪传输验证优雅停机顺序 + CPU 核亲和自检 */
    test_fake_transport_shutdown(dir_c);
    test_cpu_affinity();

    /* 7) RPC 关联 ID 防错配 + 白名单单测 */
    test_rpc_correlation_and_whitelist(dir_d);

    /* 8) 冷启动 PROXY_STALE 与 BULK 半包断链回归 */
    test_cold_start_proxy(root + "/cold", exe, port_base + 40u);
    test_half_packet_disconnect(root, exe, port_base + 80u);

    std::filesystem::remove_all(root, ec);
    if (g_failures != 0) {
        std::fprintf(stderr, "[linkd test] FAILED: %d check(s)\n", g_failures);
        return 1;
    }
    std::printf("[linkd test] ALL PASSED\n");
    return 0;
}
