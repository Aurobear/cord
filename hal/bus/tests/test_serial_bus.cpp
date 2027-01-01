// CordOS L2 Serial 总线族离线单测：真实 Linux PTY 全双工、RS-485 半双工停等轮询与 512B 背压。

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "cord/bus/serial_bus.hpp"

#include <cord/barrier.h>
#include <cord/error.h>
#include <cord/hal/bus.h>
#include <cord/hal/driver.h>

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <poll.h>
#include <stdlib.h>
#include <string>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>
#include <utility>

#define CHECK(cond)                                                                         \
    do {                                                                                    \
        if (!(cond)) {                                                                      \
            std::fprintf(stderr, "CHECK failed at %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            std::exit(1);                                                                   \
        }                                                                                   \
    } while (0)

namespace {

void sleep_for_ms(uint32_t ms) {
    timespec ts{};
    ts.tv_sec = static_cast<time_t>(ms / 1000u);
    ts.tv_nsec = static_cast<long>((ms % 1000u) * 1000000u);
    while (nanosleep(&ts, &ts) != 0 && errno == EINTR) {
    }
}

template <typename Pred>
bool wait_until(Pred pred, uint32_t timeout_ms) {
    const uint64_t deadline = cord_now_mono_ns() + static_cast<uint64_t>(timeout_ms) * 1000000ull;
    for (;;) {
        if (pred()) {
            return true;
        }
        if (cord_now_mono_ns() >= deadline) {
            return false;
        }
        sleep_for_ms(1u);
    }
}

int open_pty_master(std::string& slave_path) {
    const int master = posix_openpt(O_RDWR | O_NOCTTY);
    if (master < 0) {
        return -1;
    }
    if (grantpt(master) != 0 || unlockpt(master) != 0) {
        ::close(master);
        return -1;
    }
    char* name = ptsname(master);
    if (name == nullptr) {
        ::close(master);
        return -1;
    }
    slave_path.assign(name);
    return master;
}

bool write_all(int fd, const uint8_t* data, uint32_t len, uint32_t timeout_ms) {
    uint32_t off = 0u;
    const uint64_t deadline = cord_now_mono_ns() + static_cast<uint64_t>(timeout_ms) * 1000000ull;
    while (off < len) {
        const ssize_t n = ::write(fd, data + off, static_cast<std::size_t>(len - off));
        if (n > 0) {
            off += static_cast<uint32_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            if (cord_now_mono_ns() >= deadline) {
                return false;
            }
            sleep_for_ms(1u);
            continue;
        }
        return false;
    }
    return true;
}

/* 返回 1 读到字节，0 超时/暂无数据，-1 错误或挂断。 */
int poll_read_master(int fd, uint8_t* out, uint32_t cap, uint32_t timeout_ms, uint32_t& out_len) {
    out_len = 0u;
    pollfd pfd{};
    pfd.fd = fd;
    pfd.events = static_cast<short>(POLLIN);
    int rc = 0;
    do {
        rc = ::poll(&pfd, static_cast<nfds_t>(1), static_cast<int>(timeout_ms));
    } while (rc < 0 && errno == EINTR);
    if (rc < 0) {
        return -1;
    }
    if (rc == 0) {
        return 0;
    }
    if ((pfd.revents & static_cast<short>(POLLHUP | POLLERR | POLLNVAL)) != 0) {
        return -1;
    }
    if ((pfd.revents & static_cast<short>(POLLIN)) == 0) {
        return 0;
    }
    ssize_t n = 0;
    do {
        n = ::read(fd, out, static_cast<std::size_t>(cap));
    } while (n < 0 && errno == EINTR);
    if (n > 0) {
        out_len = static_cast<uint32_t>(n);
        return 1;
    }
    if (n == 0) {
        return 0;
    }
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
        return 0;
    }
    return -1;
}

bool read_exact_master(int fd, uint8_t* out, uint32_t len, uint32_t timeout_ms) {
    uint32_t got = 0u;
    const uint64_t deadline = cord_now_mono_ns() + static_cast<uint64_t>(timeout_ms) * 1000000ull;
    while (got < len) {
        uint32_t part = 0u;
        const int rc = poll_read_master(fd, out + got, len - got, 5u, part);
        if (rc < 0) {
            return false;
        }
        if (rc > 0) {
            got += part;
            continue;
        }
        if (cord_now_mono_ns() >= deadline) {
            return false;
        }
        sleep_for_ms(1u);
    }
    return true;
}

/* 测试侧模拟 RS-485 从机：读取请求后立即回包。 */
bool service_half_duplex_master(int fd) {
    uint8_t req[64]{};
    uint32_t req_len = 0u;
    const int rc = poll_read_master(fd, req, static_cast<uint32_t>(sizeof(req)), 2u, req_len);
    if (rc < 0) {
        return false;
    }
    if (rc == 0 || req_len == 0u) {
        return true;
    }
    uint8_t resp[64]{};
    uint32_t resp_len = 0u;
    if (req_len >= 2u && req[0] == static_cast<uint8_t>('D')) {
        resp[0] = static_cast<uint8_t>('R');
        resp[1] = req[1];
        resp[2] = static_cast<uint8_t>('!');
        resp_len = 3u;
    } else if (req[0] == static_cast<uint8_t>('T')) {
        resp[0] = static_cast<uint8_t>('t');
        for (uint32_t i = 1u; i < req_len; ++i) {
            resp[i] = req[i];
        }
        resp_len = req_len;
    } else {
        return true;
    }
    return write_all(fd, resp, resp_len, 500u);
}

class BlockingWriteTransport final : public cord::bus::ISerialTransport {
public:
    int32_t open(const cord::bus::SerialBusConfig&, std::string*) noexcept override { return CORD_OK; }
    void close() noexcept override {}
    void wake_io() noexcept override {}
    int32_t read_bytes(uint8_t*, uint32_t, uint32_t, uint32_t& out_read_bytes) noexcept override {
        out_read_bytes = 0u;
        return CORD_ERR_AGAIN;
    }
    int32_t write_bytes(const uint8_t*, uint32_t, uint32_t& out_written_bytes) noexcept override {
        out_written_bytes = 0u;
        return CORD_OK; /* 持续模拟 EAGAIN：积压永远排不空 */
    }
    int32_t drain_tx() noexcept override { return CORD_OK; }
};

void test_full_duplex_pty() {
    std::string slave_path;
    int master = open_pty_master(slave_path);
    CHECK(master >= 0);
    CHECK(!slave_path.empty());

    const cord_hal_bus_ops_t* ops = cord::bus::posix_serial_bus_ops();
    CHECK(ops != nullptr);
    CHECK(ops->struct_size == static_cast<uint32_t>(sizeof(cord_hal_bus_ops_t)));
    CHECK(ops->abi_version != 0u);
    CHECK(ops->cycle_rx == nullptr);
    CHECK(ops->cycle_tx == nullptr);

    cord::bus::SerialBusConfig cfg{};
    cord::bus::copy_cstr(cfg.bus_name, "test-pty-full");
    cord::bus::copy_cstr(cfg.device_path, slave_path.c_str());
    cfg.duplex_mode = cord::bus::SerialDuplexMode::kFullDuplex;
    cfg.baudrate_bps = 115200u;
    cfg.data_bits = 8u;
    cfg.stop_bits = 1u;
    cfg.parity = cord::bus::SerialParity::kNone;
    cfg.enable_rs485_ioctl = 0u;
    cfg.cycle_us = 1000u;
    cfg.rx_poll_timeout_ms = 5u;
    cfg.tx_backlog_cap_bytes = 512u;

    void* bus = nullptr;
    CHECK(ops->create(&cfg, &bus) == CORD_OK && bus != nullptr);

    cord::bus::DevRxMailbox rx_mb;
    cord::bus::DevTxMailbox tx_mb;
    uint32_t actual_mode = 0u;
    uint32_t disable_seq = 0u;
    uint32_t rx_seq = 0u;

    cord::bus::BusDeviceBind bind{};
    bind.device_index = 0u;
    bind.rx_mailbox = &rx_mb;
    bind.tx_mailbox = &tx_mb;
    bind.actual_sent_mode_out = &actual_mode;
    bind.tx_disable_seq_out = &disable_seq;
    bind.rx_seq_out = &rx_seq;
    CHECK(ops->attach(bus, &bind) == CORD_OK);
    CHECK(ops->attach(bus, &bind) != CORD_OK);

    cord_hal_pdo_map_t pdo{};
    CHECK(ops->configure(bus, &pdo) == CORD_OK);
    CHECK(pdo.struct_size == static_cast<uint32_t>(sizeof(cord_hal_pdo_map_t)));
    CHECK(ops->start(bus) == CORD_OK);

    const uint8_t rx_payload[7] = {'R', 'X', '-', 'P', 'I', 'N', 'G'};
    CHECK(write_all(master, rx_payload, 7u, 500u));
    cord_hal_frame_t got{};
    uint32_t got_seq = 0u;
    bool got_rx = false;
    CHECK(wait_until(
        [&]() {
            uint32_t seq = 0u;
            if (!rx_mb.try_read_latest(got, &seq)) {
                return false;
            }
            if (got.len != 7u || std::memcmp(got.data, rx_payload, 7u) != 0) {
                return false;
            }
            got_seq = seq;
            got_rx = true;
            return true;
        },
        1000u));
    CHECK(got_rx);
    CHECK(got.bus_kind == CORD_HAL_BUS_ASYNC_DUAL);
    CHECK(got.stamp_mono_ns != 0ull);
    CHECK(got_seq != 0u);
    CHECK(wait_until([&]() { return cord_load_u32(&rx_seq) == got_seq; }, 500u));

    const uint8_t tx_payload[5] = {'T', 'X', '-', '0', '1'};
    cord_hal_frame_t tx_frame{};
    tx_frame.len = 5u;
    std::memcpy(tx_frame.data, tx_payload, 5u);
    (void)tx_mb.publish(tx_frame, 0x5u, false);
    uint8_t master_buf[64]{};
    CHECK(read_exact_master(master, master_buf, 5u, 1000u));
    CHECK(std::memcmp(master_buf, tx_payload, 5u) == 0);
    CHECK(wait_until([&]() { return cord_load_u32(&actual_mode) == 0x5u; }, 500u));

    cord_hal_bus_diag_t diag{};
    CHECK(ops->get_diag(bus, &diag) == CORD_OK);
    CHECK(diag.struct_size == static_cast<uint32_t>(sizeof(cord_hal_bus_diag_t)));
    CHECK(diag.tx_frames >= 1ull);
    CHECK(diag.rx_frames >= 1ull);

    const uint8_t dis_payload[2] = {0xAAu, 0x55u};
    cord_hal_frame_t dis_frame{};
    dis_frame.len = 2u;
    std::memcpy(dis_frame.data, dis_payload, 2u);
    (void)tx_mb.publish(dis_frame, 0x6u, true);
    CHECK(read_exact_master(master, master_buf, 2u, 1000u));
    CHECK(wait_until([&]() { return cord_load_u32(&disable_seq) == 1u; }, 500u));

    CHECK(ops->quiesce_tx(bus) == CORD_OK);
    const uint8_t blocked[3] = {'N', 'O', 'P'};
    cord_hal_frame_t blocked_frame{};
    blocked_frame.len = 3u;
    std::memcpy(blocked_frame.data, blocked, 3u);
    (void)tx_mb.publish(blocked_frame, 0x7u, false);
    uint8_t silence[8]{};
    uint32_t silence_len = 0u;
    const int silence_rc = poll_read_master(master, silence, 8u, 120u, silence_len);
    CHECK(silence_rc == 0);
    CHECK(silence_len == 0u);

    ::close(master);
    master = -1;
    CHECK(wait_until(
        [&]() {
            cord_hal_bus_diag_t d{};
            if (ops->get_diag(bus, &d) != CORD_OK) {
                return false;
            }
            return d.bus_state == CORD_HAL_BUS_STATE_BUS_OFF;
        },
        1000u));

    const uint64_t stop_begin = cord_now_mono_ns();
    ops->stop(bus);
    const uint64_t stop_end = cord_now_mono_ns();
    CHECK(stop_end - stop_begin < 500000000ull);

    cord_hal_bus_diag_t stopped{};
    CHECK(ops->get_diag(bus, &stopped) == CORD_OK);
    CHECK(stopped.bus_state == CORD_HAL_BUS_STATE_STOPPED);
    CHECK(stopped.rx_errors >= 1ull);
    ops->stop(bus);
    char startup[64]{};
    CHECK(ops->collect_startup_diag(bus, startup, static_cast<uint32_t>(sizeof(startup))) == CORD_OK);
    ops->destroy(bus);
    if (master >= 0) {
        ::close(master);
    }
}

void test_half_duplex_pty() {
    std::string slave_path;
    int master = open_pty_master(slave_path);
    CHECK(master >= 0);

    const cord_hal_bus_ops_t* ops = cord::bus::posix_serial_bus_ops();
    CHECK(ops != nullptr);

    cord::bus::SerialBusConfig cfg{};
    cord::bus::copy_cstr(cfg.bus_name, "test-pty-485");
    cord::bus::copy_cstr(cfg.device_path, slave_path.c_str());
    cfg.duplex_mode = cord::bus::SerialDuplexMode::kHalfDuplex;
    cfg.baudrate_bps = 115200u;
    cfg.data_bits = 8u;
    cfg.stop_bits = 1u;
    cfg.parity = cord::bus::SerialParity::kNone;
    cfg.enable_rs485_ioctl = 1u;
    cfg.turnaround_delay_us = 50u;
    cfg.cycle_us = 1000u;
    cfg.rx_poll_timeout_ms = 5u;
    cfg.tx_backlog_cap_bytes = 512u;

    void* bus = nullptr;
    CHECK(ops->create(&cfg, &bus) == CORD_OK && bus != nullptr);

    cord::bus::DevRxMailbox rx0;
    cord::bus::DevRxMailbox rx1;
    cord::bus::DevTxMailbox tx0;
    cord::bus::DevTxMailbox tx1;
    uint32_t rx_seq0 = 0u;
    uint32_t rx_seq1 = 0u;
    uint32_t mode0 = 0u;
    uint32_t mode1 = 0u;
    uint32_t dis0 = 0u;
    uint32_t dis1 = 0u;

    cord::bus::BusDeviceBind bind0{};
    bind0.device_index = 0u;
    bind0.serial_addr = 1u;
    bind0.serial_poll_period_ms = 5u;
    bind0.serial_resp_timeout_ms = 100u;
    bind0.rx_mailbox = &rx0;
    bind0.tx_mailbox = &tx0;
    bind0.actual_sent_mode_out = &mode0;
    bind0.tx_disable_seq_out = &dis0;
    bind0.rx_seq_out = &rx_seq0;

    cord::bus::BusDeviceBind bind1{};
    bind1.device_index = 1u;
    bind1.serial_addr = 2u;
    bind1.serial_poll_period_ms = 5u;
    bind1.serial_resp_timeout_ms = 100u;
    bind1.rx_mailbox = &rx1;
    bind1.tx_mailbox = &tx1;
    bind1.actual_sent_mode_out = &mode1;
    bind1.tx_disable_seq_out = &dis1;
    bind1.rx_seq_out = &rx_seq1;

    CHECK(ops->attach(bus, &bind0) == CORD_OK);
    CHECK(ops->attach(bus, &bind1) == CORD_OK);
    cord_hal_pdo_map_t pdo{};
    CHECK(ops->configure(bus, &pdo) == CORD_OK);
    char startup[128]{};
    CHECK(ops->collect_startup_diag(bus, startup, static_cast<uint32_t>(sizeof(startup))) == CORD_OK);
    CHECK(ops->start(bus) == CORD_OK);

    const uint8_t req0[3] = {'D', '0', '?'};
    const uint8_t req1[3] = {'D', '1', '?'};
    cord_hal_frame_t frame0{};
    cord_hal_frame_t frame1{};
    frame0.len = 3u;
    frame1.len = 3u;
    std::memcpy(frame0.data, req0, 3u);
    std::memcpy(frame1.data, req1, 3u);
    (void)tx0.publish(frame0, 0x11u, false);
    (void)tx1.publish(frame1, 0x22u, false);

    cord_hal_frame_t got0{};
    cord_hal_frame_t got1{};
    bool have0 = false;
    bool have1 = false;
    const uint64_t poll_deadline = cord_now_mono_ns() + 2000000000ull;
    while ((!have0 || !have1) && cord_now_mono_ns() < poll_deadline) {
        CHECK(service_half_duplex_master(master));
        if (!have0) {
            uint32_t seq = 0u;
            if (rx0.try_read_latest(got0, &seq) && got0.len == 3u && std::memcmp(got0.data, "R0!", 3u) == 0) {
                have0 = true;
            }
        }
        if (!have1) {
            uint32_t seq = 0u;
            if (rx1.try_read_latest(got1, &seq) && got1.len == 3u && std::memcmp(got1.data, "R1!", 3u) == 0) {
                have1 = true;
            }
        }
        sleep_for_ms(1u);
    }
    CHECK(have0);
    CHECK(have1);
    CHECK(got0.bus_kind == CORD_HAL_BUS_ASYNC_HALF_DUPLEX);
    CHECK(got1.bus_kind == CORD_HAL_BUS_ASYNC_HALF_DUPLEX);
    CHECK(wait_until([&]() { return cord_load_u32(&rx_seq0) != 0u && cord_load_u32(&rx_seq1) != 0u; }, 500u));
    CHECK(
        wait_until([&]() { return cord_load_u32(&mode0) == 0x11u && cord_load_u32(&mode1) == 0x22u; }, 500u));

    cord::bus::BusTxnReq req{};
    req.op = cord::bus::TxnOp::kRawFrame;
    req.timeout_ms = 500u;
    req.data_bytes = 4u;
    const uint8_t txn_req[4] = {'T', 'X', '0', '1'};
    std::memcpy(req.data, txn_req, 4u);
    uint32_t req_id = 0u;
    CHECK(ops->submit_req(bus, &req, &req_id) == CORD_OK);
    CHECK(req_id != 0u);

    cord::bus::BusTxnResp resp{};
    bool txn_done = false;
    const uint64_t txn_deadline = cord_now_mono_ns() + 2000000000ull;
    while (!txn_done && cord_now_mono_ns() < txn_deadline) {
        CHECK(service_half_duplex_master(master));
        const int32_t prc = ops->poll_req(bus, req_id, &resp);
        if (prc == CORD_OK) {
            txn_done = true;
            break;
        }
        CHECK(prc == CORD_ERR_AGAIN);
        sleep_for_ms(1u);
    }
    CHECK(txn_done);
    CHECK(resp.struct_size == static_cast<uint32_t>(sizeof(cord::bus::BusTxnResp)));
    CHECK(resp.status == cord::bus::TxnStatus::kCompleted);
    CHECK(resp.err_code == CORD_OK);
    CHECK(resp.data_bytes == 4u);
    const uint8_t txn_expected[4] = {'t', 'X', '0', '1'};
    CHECK(std::memcmp(resp.data, txn_expected, 4u) == 0);

    cord_hal_bus_diag_t diag{};
    CHECK(ops->get_diag(bus, &diag) == CORD_OK);
    CHECK(diag.tx_frames >= 3ull);
    CHECK(diag.rx_frames >= 3ull);

    const uint64_t stop_begin = cord_now_mono_ns();
    ops->stop(bus);
    const uint64_t stop_end = cord_now_mono_ns();
    CHECK(stop_end - stop_begin < 500000000ull);
    ops->destroy(bus);
    if (master >= 0) {
        ::close(master);
    }
}

void test_tx_backlog_backpressure() {
    cord::bus::SerialBusConfig cfg{};
    cord::bus::copy_cstr(cfg.bus_name, "test-backpressure");
    cord::bus::copy_cstr(cfg.device_path, "stub");
    cfg.duplex_mode = cord::bus::SerialDuplexMode::kFullDuplex;
    cfg.cycle_us = 1000u;
    cfg.rx_poll_timeout_ms = 10u;
    cfg.tx_backlog_cap_bytes = 512u;

    std::unique_ptr<cord::bus::ISerialTransport> transport(new BlockingWriteTransport());
    cord::bus::SerialBusBase bus(cfg, std::move(transport));

    cord::bus::DevRxMailbox rx_mb;
    cord::bus::DevTxMailbox tx_mb;
    uint32_t rx_seq = 0u;
    uint32_t disable_seq = 0u;
    uint32_t actual_mode = 0u;
    cord::bus::BusDeviceBind bind{};
    bind.device_index = 0u;
    bind.rx_mailbox = &rx_mb;
    bind.tx_mailbox = &tx_mb;
    bind.rx_seq_out = &rx_seq;
    bind.tx_disable_seq_out = &disable_seq;
    bind.actual_sent_mode_out = &actual_mode;
    CHECK(bus.attach(bind) == CORD_OK);
    cord_hal_pdo_map_t pdo{};
    CHECK(bus.configure(&pdo) == CORD_OK);

    /* 先投递一帧安全失能帧到阻塞写传输：未真实刷出内核前绝不得伪造 tx_disable_seq_out。 */
    cord_hal_frame_t dis_frame{};
    dis_frame.len = 64u;
    (void)tx_mb.publish(dis_frame, 7u, true);
    CHECK(bus.pump_tx_once() == CORD_OK);
    CHECK(bus.tx_backlog_bytes() == 64u);
    CHECK(cord_load_u32(&disable_seq) == 0u);
    CHECK(cord_load_u32(&actual_mode) == 0u);

    constexpr uint32_t kFrameBytes = 64u;
    constexpr uint32_t kCapBytes = 512u;
    for (uint32_t i = 0u; i < 7u; ++i) {
        cord::bus::BusTxnReq req{};
        req.op = cord::bus::TxnOp::kRawFrame;
        req.timeout_ms = 1000u;
        req.data_bytes = kFrameBytes;
        for (uint32_t j = 0u; j < kFrameBytes; ++j) {
            req.data[j] = static_cast<uint8_t>((i + j) & 0xFFu);
        }
        uint32_t req_id = 0u;
        CHECK(bus.submit_req(req, req_id) == CORD_OK);
        CHECK(bus.pump_tx_once() == CORD_OK);
        cord::bus::BusTxnResp resp{};
        /* 写 0 字节时事务仍未刷出，绝不得伪造 kCompleted。 */
        CHECK(bus.poll_req(req_id, resp) == CORD_ERR_AGAIN);
    }
    CHECK(bus.tx_backlog_bytes() == kCapBytes);

    cord::bus::BusTxnReq overflow{};
    overflow.op = cord::bus::TxnOp::kRawFrame;
    overflow.timeout_ms = 1000u;
    overflow.data_bytes = kFrameBytes;
    for (uint32_t j = 0u; j < kFrameBytes; ++j) {
        overflow.data[j] = 0x5Au;
    }
    uint32_t overflow_id = 0u;
    CHECK(bus.submit_req(overflow, overflow_id) == CORD_OK);
    CHECK(bus.pump_tx_once() == CORD_OK);
    cord::bus::BusTxnResp overflow_resp{};
    CHECK(bus.poll_req(overflow_id, overflow_resp) == CORD_OK);
    CHECK(overflow_resp.status == cord::bus::TxnStatus::kFailed);
    CHECK(overflow_resp.err_code == CORD_ERR_BUSY);

    cord_hal_bus_diag_t diag{};
    CHECK(bus.get_diag(diag) == CORD_OK);
    CHECK(diag.dropped_frames > 0u);
    CHECK(diag.tx_frames == 0u);
    const uint32_t drops_before_mailbox = diag.dropped_frames;

    cord_hal_frame_t frame{};
    frame.len = kFrameBytes;
    for (uint32_t j = 0u; j < kFrameBytes; ++j) {
        frame.data[j] = static_cast<uint8_t>(j);
    }
    for (uint32_t i = 0u; i < 3u; ++i) {
        (void)tx_mb.publish(frame, 0u, false);
        CHECK(bus.pump_tx_once() == CORD_OK);
    }
    CHECK(bus.tx_backlog_bytes() <= kCapBytes);
    CHECK(bus.tx_backlog_bytes() == kCapBytes);
    CHECK(bus.get_diag(diag) == CORD_OK);
    CHECK(diag.dropped_frames > drops_before_mailbox);
    CHECK(diag.tx_frames == 0u);
}

}  // namespace

int main() {
    test_full_duplex_pty();
    test_half_duplex_pty();
    test_tx_backlog_backpressure();
    std::fprintf(stdout, "test_serial_bus: all tests passed\n");
    return 0;
}
