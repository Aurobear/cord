// CordOS L2 CAN 总线族离线单测：伪传输抽象验证、SocketCAN 注入 fd 纯 C ABI 全链路与非法配置。

#include "cord/bus/can_bus.hpp"

#include <cord/barrier.h>
#include <cord/error.h>
#include <cord/hal/bus.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <linux/can.h>
#include <linux/can/error.h>
#include <memory>
#include <poll.h>
#include <string>
#include <sys/socket.h>
#include <sys/types.h>
#include <thread>
#include <unistd.h>

namespace {

int g_failures = 0;

}  // namespace

#define CHECK(cond)                                                                      \
    do {                                                                                 \
        if (!(cond)) {                                                                   \
            std::fprintf(stderr, "CHECK failed %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++g_failures;                                                                \
        }                                                                                \
    } while (false)

namespace {

using cord::bus::BusDeviceBind;
using cord::bus::BusTxnReq;
using cord::bus::BusTxnResp;
using cord::bus::CanBusBase;
using cord::bus::CanBusConfig;
using cord::bus::CanRxPacket;
using cord::bus::DevRxMailbox;
using cord::bus::DevTxMailbox;
using cord::bus::ICanTransport;
using cord::bus::TxnOp;
using cord::bus::TxnStatus;

class FakeCanTransport final : public ICanTransport {
public:
    static constexpr uint32_t kMaxRx = 64u;
    static constexpr uint32_t kMaxTx = 128u;

    std::array<CanRxPacket, kMaxRx> rx_pkts{};
    uint32_t rx_count = 0u;
    uint32_t rx_next = 0u;
    std::array<cord_hal_frame_t, kMaxTx> sent_frames{};
    uint32_t sent_count = 0u;
    int32_t open_rc = CORD_OK;
    int32_t send_rc = CORD_OK;
    bool opened = false;
    uint32_t close_count = 0u;
    uint32_t wake_count = 0u;
    bool woke = false;

    int32_t open(const CanBusConfig& cfg, std::string* startup_diag) noexcept override {
        (void)cfg;
        opened = true;
        if (open_rc != CORD_OK && startup_diag != nullptr) {
            startup_diag->append("fake open failure");
        }
        return open_rc;
    }

    void close() noexcept override {
        opened = false;
        ++close_count;
    }

    void wake_rx() noexcept override {
        ++wake_count;
        woke = true;
    }

    int32_t recv_frame(CanRxPacket& out_pkt, uint32_t timeout_ms) noexcept override {
        (void)timeout_ms;
        if (woke) {
            woke = false;
            return CORD_ERR_AGAIN;
        }
        if (rx_next >= rx_count) {
            return CORD_ERR_AGAIN;
        }
        out_pkt = rx_pkts[rx_next];
        ++rx_next;
        return CORD_OK;
    }

    int32_t send_frame(const cord_hal_frame_t& frame) noexcept override {
        if (send_rc != CORD_OK) {
            return send_rc;
        }
        if (sent_count < kMaxTx) {
            sent_frames[sent_count] = frame;
            ++sent_count;
        }
        return CORD_OK;
    }

    void push_rx(const CanRxPacket& pkt) noexcept {
        if (rx_count < kMaxRx) {
            rx_pkts[rx_count] = pkt;
            ++rx_count;
        }
    }
};

CanBusConfig make_fake_cfg() {
    CanBusConfig cfg{};
    cord::bus::copy_cstr(cfg.bus_name, "fake-can");
    cfg.cycle_us = 1000u;
    cfg.rx_poll_timeout_ms = 5u;
    cfg.injected_fd = -1;
    return cfg;
}

CanBusConfig make_injected_cfg(int fd, bool can_fd) {
    CanBusConfig cfg{};
    cord::bus::copy_cstr(cfg.bus_name, "injected-can");
    cfg.injected_fd = fd;
    cfg.can_fd = can_fd ? 1u : 0u;
    cfg.cycle_us = 1000u;
    cfg.rx_poll_timeout_ms = 20u;
    cfg.tx_thread.rt_priority = 0;
    cfg.rx_thread.rt_priority = 0;
    return cfg;
}

BusDeviceBind make_bind(uint32_t device_index, uint32_t rx_id, uint32_t rx_mask) {
    BusDeviceBind bind{};
    bind.device_index = device_index;
    bind.can_rx_id = rx_id;
    bind.can_rx_mask = rx_mask;
    bind.can_tx_id = rx_id;
    return bind;
}

std::array<uint8_t, 64> make_pattern(uint32_t len, uint8_t base) {
    std::array<uint8_t, 64> out{};
    for (uint32_t i = 0u; i < len && i < 64u; ++i) {
        out[i] = static_cast<uint8_t>(base + static_cast<uint8_t>(i));
    }
    return out;
}

CanRxPacket make_data_pkt(uint32_t id, const std::array<uint8_t, 64>& payload, uint32_t len) {
    CanRxPacket pkt{};
    pkt.is_error_frame = false;
    pkt.error_bus_state = CORD_HAL_BUS_STATE_ERROR_ACTIVE;
    pkt.frame.id = id;
    pkt.frame.len = len;
    if (len > 0u && len <= 64u) {
        std::memcpy(pkt.frame.data, payload.data(), static_cast<std::size_t>(len));
    }
    return pkt;
}

CanRxPacket make_error_pkt(uint32_t state, uint32_t id) {
    CanRxPacket pkt{};
    pkt.is_error_frame = true;
    pkt.has_state_change = true;
    pkt.error_bus_state = state;
    pkt.frame.id = id;
    return pkt;
}

cord_hal_frame_t make_tx_frame(uint32_t id, const std::array<uint8_t, 64>& payload, uint32_t len) {
    cord_hal_frame_t frame{};
    frame.id = id;
    frame.len = len;
    if (len > 0u && len <= 64u) {
        std::memcpy(frame.data, payload.data(), static_cast<std::size_t>(len));
    }
    return frame;
}

/* ── 1) 伪传输注入：CAN 族抽象脱离 SocketCAN 独立验证 ── */

void test_fake_mask_routing() {
    auto transport = std::make_unique<FakeCanTransport>();
    FakeCanTransport* fake = transport.get();
    CanBusBase bus(make_fake_cfg(), std::move(transport));

    DevRxMailbox rx0;
    DevRxMailbox rx1;
    uint32_t rx_seq0 = 0u;
    uint32_t rx_seq1 = 0u;
    BusDeviceBind bind0 = make_bind(0u, 0x100u, 0x7F0u);
    bind0.rx_mailbox = &rx0;
    bind0.rx_seq_out = &rx_seq0;
    BusDeviceBind bind1 = make_bind(1u, 0x200u, 0x7FFu);
    bind1.rx_mailbox = &rx1;
    bind1.rx_seq_out = &rx_seq1;
    CHECK(bus.attach(bind0) == CORD_OK);
    CHECK(bus.attach(bind1) == CORD_OK);
    CHECK(bus.configure(nullptr) == CORD_OK);
    CHECK(fake->opened);

    const std::array<uint8_t, 64> payload = make_pattern(4u, 0x10u);
    fake->push_rx(make_data_pkt(0x105u, payload, 4u));
    CHECK(bus.pump_rx_once(0u) == CORD_OK);
    cord_hal_frame_t got{};
    uint32_t got_seq = 0u;
    CHECK(rx0.try_read_latest(got, &got_seq));
    CHECK(got.id == 0x105u);
    CHECK(got.len == 4u);
    CHECK(std::memcmp(got.data, payload.data(), 4u) == 0);
    CHECK(rx_seq0 == 1u);
    CHECK(!rx1.try_read_latest(got, &got_seq));
    CHECK(rx1.latest_seq() == 0u);
    CHECK(rx_seq1 == 0u);

    fake->push_rx(make_data_pkt(0x200u, payload, 2u));
    CHECK(bus.pump_rx_once(0u) == CORD_OK);
    CHECK(rx1.try_read_latest(got, &got_seq));
    CHECK(got.id == 0x200u);
    CHECK(got.len == 2u);
    CHECK(rx_seq1 == 1u);
    CHECK(rx_seq0 == 1u);

    const uint32_t rx0_before = rx0.latest_seq();
    const uint32_t rx1_before = rx1.latest_seq();
    fake->push_rx(make_data_pkt(0x205u, payload, 1u));
    CHECK(bus.pump_rx_once(0u) == CORD_OK);
    CHECK(rx0.latest_seq() == rx0_before);
    CHECK(rx1.latest_seq() == rx1_before);
}

void test_fake_error_frames_and_overflow() {
    auto transport = std::make_unique<FakeCanTransport>();
    FakeCanTransport* fake = transport.get();
    CanBusBase bus(make_fake_cfg(), std::move(transport));

    DevRxMailbox rx;
    BusDeviceBind bind = make_bind(0u, 0x100u, 0x7FFu);
    bind.rx_mailbox = &rx;
    CHECK(bus.attach(bind) == CORD_OK);
    CHECK(bus.configure(nullptr) == CORD_OK);

    cord_hal_bus_diag_t diag{};
    CHECK(bus.get_diag(diag) == CORD_OK);
    CHECK(diag.struct_size == static_cast<uint32_t>(sizeof(cord_hal_bus_diag_t)));
    CHECK(diag.bus_state == CORD_HAL_BUS_STATE_STOPPED);
    CHECK(diag.cap_flags == CORD_HAL_BUS_CAP_ASYNC_TXN);
    CHECK(diag.hw_watchdog_verified == 0u);

    fake->push_rx(make_error_pkt(CORD_HAL_BUS_STATE_WARNING, 0x100u));
    CHECK(bus.pump_rx_once(0u) == CORD_OK);
    CHECK(bus.get_diag(diag) == CORD_OK);
    CHECK(diag.bus_state == CORD_HAL_BUS_STATE_WARNING);
    CHECK(diag.rx_errors == 1u);
    CHECK(rx.latest_seq() == 0u);

    fake->push_rx(make_error_pkt(CORD_HAL_BUS_STATE_PASSIVE, 0x100u));
    CHECK(bus.pump_rx_once(0u) == CORD_OK);
    CHECK(bus.get_diag(diag) == CORD_OK);
    CHECK(diag.bus_state == CORD_HAL_BUS_STATE_PASSIVE);
    CHECK(diag.rx_errors == 2u);
    CHECK(rx.latest_seq() == 0u);

    fake->push_rx(make_error_pkt(CORD_HAL_BUS_STATE_BUS_OFF, 0x100u));
    CHECK(bus.pump_rx_once(0u) == CORD_OK);
    CHECK(bus.get_diag(diag) == CORD_OK);
    CHECK(diag.bus_state == CORD_HAL_BUS_STATE_BUS_OFF);
    CHECK(diag.rx_errors == 3u);
    CHECK(rx.latest_seq() == 0u);

    /* 非状态类错误帧（如 ACK 错，has_state_change == false）绝不得把 BUS_OFF 洗白为 ERROR_ACTIVE。 */
    CanRxPacket ack_err{};
    ack_err.is_error_frame = true;
    ack_err.has_state_change = false;
    ack_err.error_bus_state = CORD_HAL_BUS_STATE_ERROR_ACTIVE;
    fake->push_rx(ack_err);
    CHECK(bus.pump_rx_once(0u) == CORD_OK);
    CHECK(bus.get_diag(diag) == CORD_OK);
    CHECK(diag.bus_state == CORD_HAL_BUS_STATE_BUS_OFF);
    CHECK(diag.rx_errors == 4u);

    const std::array<uint8_t, 64> payload = make_pattern(2u, 0x20u);
    CanRxPacket overflow_pkt = make_data_pkt(0x7FFu, payload, 2u);
    overflow_pkt.rxq_overflow_delta = 5u;
    fake->push_rx(overflow_pkt);
    CHECK(bus.pump_rx_once(0u) == CORD_OK);
    CHECK(bus.get_diag(diag) == CORD_OK);
    CHECK(diag.dropped_frames == 5u);

    const uint32_t hb_before = diag.bus_heartbeat;
    CHECK(bus.pump_rx_once(0u) == CORD_ERR_AGAIN);
    CHECK(bus.get_diag(diag) == CORD_OK);
    CHECK(diag.bus_heartbeat == hb_before + 1u);
}

void test_fake_tx_receipts_and_quiesce() {
    auto transport = std::make_unique<FakeCanTransport>();
    FakeCanTransport* fake = transport.get();
    CanBusBase bus(make_fake_cfg(), std::move(transport));

    DevRxMailbox rx;
    DevTxMailbox tx;
    uint32_t actual_sent_mode = 0u;
    uint32_t tx_disable_seq = 0u;
    uint32_t rx_seq = 0u;
    BusDeviceBind bind = make_bind(0u, 0x100u, 0x7FFu);
    bind.rx_mailbox = &rx;
    bind.tx_mailbox = &tx;
    bind.actual_sent_mode_out = &actual_sent_mode;
    bind.tx_disable_seq_out = &tx_disable_seq;
    bind.rx_seq_out = &rx_seq;
    CHECK(bus.attach(bind) == CORD_OK);
    CHECK(bus.configure(nullptr) == CORD_OK);

    const std::array<uint8_t, 64> payload = make_pattern(4u, 0x30u);
    const cord_hal_frame_t frame = make_tx_frame(0x101u, payload, 4u);
    (void)tx.publish(frame, 3u, false);
    CHECK(bus.pump_tx_once() == CORD_OK);
    CHECK(fake->sent_count == 1u);
    CHECK(fake->sent_frames[0].id == 0x101u);
    CHECK(fake->sent_frames[0].len == 4u);
    CHECK(actual_sent_mode == 3u);
    CHECK(tx_disable_seq == 0u);

    CHECK(bus.pump_tx_once() == CORD_OK);
    CHECK(fake->sent_count == 1u);

    const cord_hal_frame_t disable_frame = make_tx_frame(0x102u, payload, 2u);
    (void)tx.publish(disable_frame, 2u, true);
    CHECK(bus.pump_tx_once() == CORD_OK);
    CHECK(fake->sent_count == 2u);
    CHECK(actual_sent_mode == 2u);
    CHECK(tx_disable_seq == 1u);

    (void)tx.publish(disable_frame, 1u, true);
    CHECK(bus.pump_tx_once() == CORD_OK);
    CHECK(fake->sent_count == 3u);
    CHECK(tx_disable_seq == 2u);

    cord_hal_bus_diag_t diag{};
    CHECK(bus.get_diag(diag) == CORD_OK);
    CHECK(diag.tx_frames == 3u);
    const uint32_t hb_before = diag.bus_heartbeat;

    CHECK(bus.quiesce_tx() == CORD_OK);
    (void)tx.publish(frame, 5u, false);
    CHECK(bus.pump_tx_once() == CORD_OK);
    CHECK(fake->sent_count == 3u);
    CHECK(bus.get_diag(diag) == CORD_OK);
    CHECK(diag.tx_frames == 3u);
    CHECK(diag.bus_heartbeat == hb_before + 1u);

    fake->push_rx(make_data_pkt(0x100u, payload, 4u));
    CHECK(bus.pump_rx_once(0u) == CORD_OK);
    CHECK(rx.latest_seq() == 1u);
    CHECK(rx_seq == 1u);
}

void test_fake_min_frame_gap() {
    CanBusConfig cfg = make_fake_cfg();
    cfg.min_frame_gap_us = 15000u;
    auto transport = std::make_unique<FakeCanTransport>();
    FakeCanTransport* fake = transport.get();
    CanBusBase bus(cfg, std::move(transport));

    DevTxMailbox tx;
    BusDeviceBind bind = make_bind(0u, 0x100u, 0x7FFu);
    bind.tx_mailbox = &tx;
    CHECK(bus.attach(bind) == CORD_OK);
    CHECK(bus.configure(nullptr) == CORD_OK);

    const std::array<uint8_t, 64> payload = make_pattern(1u, 0x40u);
    (void)tx.publish(make_tx_frame(0x110u, payload, 1u), 1u, false);
    CHECK(bus.pump_tx_once() == CORD_OK);
    (void)tx.publish(make_tx_frame(0x111u, payload, 1u), 1u, false);
    const uint64_t before_ns = cord_now_mono_ns();
    CHECK(bus.pump_tx_once() == CORD_OK);
    const uint64_t after_ns = cord_now_mono_ns();
    CHECK(fake->sent_count == 2u);
    CHECK(after_ns - before_ns >= 10000000ull);
}

void test_fake_txn_pool() {
    auto transport = std::make_unique<FakeCanTransport>();
    FakeCanTransport* fake = transport.get();
    CanBusBase bus(make_fake_cfg(), std::move(transport));
    CHECK(bus.configure(nullptr) == CORD_OK);

    BusTxnReq bad{};
    bad.struct_size = 4u;
    uint32_t req_id = 0u;
    CHECK(bus.submit_req(bad, req_id) == CORD_ERR_INVAL);

    BusTxnReq raw{};
    raw.op = TxnOp::kRawFrame;
    raw.can_id = 0x321u;
    raw.data_bytes = 4u;
    raw.data[0] = 0x11u;
    raw.data[1] = 0x22u;
    raw.data[2] = 0x33u;
    raw.data[3] = 0x44u;
    raw.timeout_ms = 500u;
    CHECK(bus.submit_req(raw, req_id) == CORD_OK);
    CHECK(req_id != 0u);
    BusTxnResp resp{};
    CHECK(bus.poll_req(req_id, resp) == CORD_ERR_AGAIN);
    CHECK(bus.pump_tx_once() == CORD_OK);
    CHECK(fake->sent_count == 1u);
    CHECK(fake->sent_frames[0].id == 0x321u);
    CHECK(fake->sent_frames[0].len == 4u);
    CHECK(fake->sent_frames[0].data[3] == 0x44u);
    CHECK(bus.poll_req(req_id, resp) == CORD_OK);
    CHECK(resp.status == TxnStatus::kCompleted);
    CHECK(resp.err_code == CORD_OK);
    CHECK(resp.data_bytes == 4u);
    CHECK(resp.data[1] == 0x22u);

    BusTxnReq read_req{};
    read_req.op = TxnOp::kRead;
    read_req.can_id = 0x322u;
    read_req.timeout_ms = 500u;
    CHECK(bus.submit_req(read_req, req_id) == CORD_ERR_UNSUPPORTED);

    BusTxnReq write_req{};
    write_req.op = TxnOp::kWrite;
    write_req.can_id = 0x323u;
    write_req.data_bytes = 2u;
    write_req.data[0] = 0xAAu;
    write_req.data[1] = 0xBBu;
    write_req.timeout_ms = 500u;
    CHECK(bus.submit_req(write_req, req_id) == CORD_OK);
    CHECK(bus.pump_tx_once() == CORD_OK);
    CHECK(fake->sent_count == 2u);
    CHECK(bus.poll_req(req_id, resp) == CORD_OK);
    CHECK(resp.status == TxnStatus::kCompleted);
    CHECK(fake->sent_frames[1].len == 2u);

    BusTxnReq timeout_req{};
    timeout_req.op = TxnOp::kRawFrame;
    timeout_req.can_id = 0x324u;
    timeout_req.data_bytes = 1u;
    timeout_req.timeout_ms = 1u;
    CHECK(bus.submit_req(timeout_req, req_id) == CORD_OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    CHECK(bus.poll_req(req_id, resp) == CORD_OK);
    CHECK(resp.status == TxnStatus::kTimedOut);
    CHECK(resp.err_code == CORD_ERR_TIMEOUT);

    BusTxnReq cancel_req{};
    cancel_req.op = TxnOp::kRawFrame;
    cancel_req.can_id = 0x325u;
    cancel_req.data_bytes = 1u;
    cancel_req.timeout_ms = 1000u;
    CHECK(bus.submit_req(cancel_req, req_id) == CORD_OK);
    bus.stop();
    CHECK(fake->close_count == 1u);
    CHECK(bus.poll_req(req_id, resp) == CORD_OK);
    CHECK(resp.status == TxnStatus::kFailed);
    CHECK(resp.err_code == CORD_ERR_IO);
}

/* ── 2) 真实 SocketcanTransport + 注入 fd + 纯 C ABI 线程全链路 ── */

bool send_raw(int fd, const void* buf, std::size_t len) {
    const ssize_t n = ::send(fd, buf, len, 0);
    return n == static_cast<ssize_t>(len);
}

bool send_error_frame(int fd, uint32_t can_id, uint8_t ctrl_bits) {
    struct can_frame frame{};
    frame.can_id = static_cast<canid_t>(can_id);
    frame.can_dlc = static_cast<decltype(frame.can_dlc)>(CAN_ERR_DLC);
    frame.data[1] = ctrl_bits;
    return send_raw(fd, &frame, sizeof(frame));
}

bool send_classic_frame(int fd, uint32_t can_id, const uint8_t* data, uint32_t len) {
    struct can_frame frame{};
    frame.can_id = static_cast<canid_t>(can_id);
    frame.can_dlc = static_cast<decltype(frame.can_dlc)>(len);
    if (len > 0u && len <= static_cast<uint32_t>(CAN_MAX_DLEN)) {
        std::memcpy(frame.data, data, static_cast<std::size_t>(len));
    }
    return send_raw(fd, &frame, sizeof(frame));
}

bool send_fd_frame(int fd, uint32_t can_id, const std::array<uint8_t, 64>& data, uint32_t len) {
    struct canfd_frame frame{};
    frame.can_id = static_cast<canid_t>(can_id);
    frame.len = static_cast<decltype(frame.len)>(len);
    if (len > 0u && len <= 64u) {
        std::memcpy(frame.data, data.data(), static_cast<std::size_t>(len));
    }
    return send_raw(fd, &frame, sizeof(frame));
}

ssize_t recv_with_timeout(int fd, void* buf, std::size_t cap, int timeout_ms) {
    struct pollfd pfd{};
    pfd.fd = fd;
    pfd.events = static_cast<decltype(pfd.events)>(POLLIN);
    const int prc = ::poll(&pfd, static_cast<nfds_t>(1), timeout_ms);
    if (prc <= 0) {
        return -1;
    }
    return ::recv(fd, buf, cap, 0);
}

bool wait_diag_bus_state(const cord_hal_bus_ops_t* ops, void* bus, uint32_t wanted, uint32_t timeout_ms) {
    const uint64_t deadline_ns = cord_now_mono_ns() + static_cast<uint64_t>(timeout_ms) * 1000000ull;
    while (cord_now_mono_ns() < deadline_ns) {
        cord_hal_bus_diag_t diag{};
        if (ops->get_diag(bus, &diag) == CORD_OK && diag.bus_state == wanted) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
}

bool wait_rx_seq(const DevRxMailbox& mailbox, uint32_t wanted_min, uint32_t timeout_ms) {
    const uint64_t deadline_ns = cord_now_mono_ns() + static_cast<uint64_t>(timeout_ms) * 1000000ull;
    while (cord_now_mono_ns() < deadline_ns) {
        if (mailbox.latest_seq() >= wanted_min) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
}

void run_threaded_c_abi_bus(bool can_fd) {
    int sv[2] = {-1, -1};
    CHECK(::socketpair(AF_UNIX, SOCK_SEQPACKET, 0, sv) == 0);
    if (sv[0] < 0 || sv[1] < 0) {
        return;
    }

    CanBusConfig cfg = make_injected_cfg(sv[1], can_fd);
    const cord_hal_bus_ops_t* ops = cord::bus::socketcan_bus_ops();
    CHECK(ops != nullptr);
    if (ops == nullptr) {
        (void)::close(sv[0]);
        (void)::close(sv[1]);
        return;
    }
    CHECK(ops->abi_version == CORD_HAL_ABI_VERSION);
    CHECK(ops->struct_size == static_cast<uint32_t>(sizeof(cord_hal_bus_ops_t)));
    CHECK(ops->cycle_rx == nullptr);
    CHECK(ops->cycle_tx == nullptr);

    void* bus_raw = nullptr;
    CHECK(ops->create(&cfg, &bus_raw) == CORD_OK);
    CHECK(bus_raw != nullptr);
    if (bus_raw == nullptr) {
        (void)::close(sv[0]);
        (void)::close(sv[1]);
        return;
    }

    DevRxMailbox rx;
    DevTxMailbox tx;
    uint32_t actual_sent_mode = 0u;
    uint32_t tx_disable_seq = 0u;
    uint32_t rx_seq_out = 0u;
    BusDeviceBind bind = make_bind(0u, 0x123u, 0x7FFu);
    bind.rx_mailbox = &rx;
    bind.tx_mailbox = &tx;
    bind.actual_sent_mode_out = &actual_sent_mode;
    bind.tx_disable_seq_out = &tx_disable_seq;
    bind.rx_seq_out = &rx_seq_out;
    CHECK(ops->attach(bus_raw, &bind) == CORD_OK);

    BusDeviceBind dup_bind = make_bind(0u, 0x223u, 0x7FFu);
    CHECK(ops->attach(bus_raw, &dup_bind) == CORD_ERR_BUSY);
    BusDeviceBind bad_bind = make_bind(2u, 0x323u, 0x7FFu);
    bad_bind.struct_size = 4u;
    CHECK(ops->attach(bus_raw, &bad_bind) == CORD_ERR_INVAL);

    cord_hal_pdo_map_t pdo{};
    pdo.entry_count = 7u;
    CHECK(ops->configure(bus_raw, &pdo) == CORD_OK);
    CHECK(pdo.struct_size == static_cast<uint32_t>(sizeof(cord_hal_pdo_map_t)));
    CHECK(pdo.entry_count == 0u);

    CHECK(ops->start(bus_raw) == CORD_OK);
    BusDeviceBind running_bind = make_bind(7u, 0x456u, 0x7FFu);
    CHECK(ops->attach(bus_raw, &running_bind) == CORD_ERR_BUSY);

    /* 错误帧：仅更新 5 态健康与错误计数，不进入设备接收邮箱。 */
    const uint32_t err_crtl = static_cast<uint32_t>(CAN_ERR_FLAG) | static_cast<uint32_t>(CAN_ERR_CRTL);
    CHECK(send_error_frame(sv[0], err_crtl, static_cast<uint8_t>(CAN_ERR_CRTL_RX_WARNING)));
    CHECK(wait_diag_bus_state(ops, bus_raw, CORD_HAL_BUS_STATE_WARNING, 300u));
    CHECK(send_error_frame(sv[0], err_crtl, static_cast<uint8_t>(CAN_ERR_CRTL_TX_PASSIVE)));
    CHECK(wait_diag_bus_state(ops, bus_raw, CORD_HAL_BUS_STATE_PASSIVE, 300u));
    CHECK(send_error_frame(sv[0], static_cast<uint32_t>(CAN_ERR_FLAG) | static_cast<uint32_t>(CAN_ERR_BUSOFF),
                           0u));
    CHECK(wait_diag_bus_state(ops, bus_raw, CORD_HAL_BUS_STATE_BUS_OFF, 300u));
    CHECK(rx.latest_seq() == 0u);

    /* RX 数据帧：经典 8B 或 CAN-FD 64B。 */
    const uint32_t data_len = can_fd ? 64u : 8u;
    const std::array<uint8_t, 64> rx_payload = make_pattern(data_len, 0x51u);
    if (can_fd) {
        CHECK(send_fd_frame(sv[0], 0x123u, rx_payload, data_len));
    } else {
        CHECK(send_classic_frame(sv[0], 0x123u, rx_payload.data(), data_len));
    }
    CHECK(wait_rx_seq(rx, 1u, 500u));
    cord_hal_frame_t got_rx{};
    uint32_t got_rx_seq = 0u;
    CHECK(rx.try_read_latest(got_rx, &got_rx_seq));
    CHECK(got_rx.id == 0x123u);
    CHECK(got_rx.len == data_len);
    CHECK(std::memcmp(got_rx.data, rx_payload.data(), static_cast<std::size_t>(data_len)) == 0);

    /* TX 数据帧：经 TX 线程在注入 fd 上写出。 */
    const std::array<uint8_t, 64> tx_payload = make_pattern(data_len, 0x91u);
    (void)tx.publish(make_tx_frame(0x321u, tx_payload, data_len), 5u, false);
    struct canfd_frame got_tx{};
    const ssize_t tx_n = recv_with_timeout(sv[0], &got_tx, sizeof(got_tx), 500);
    CHECK(tx_n == static_cast<ssize_t>(sizeof(struct canfd_frame)));
    CHECK(got_tx.can_id == 0x321u);
    CHECK(static_cast<uint32_t>(got_tx.len) == data_len);
    CHECK(std::memcmp(got_tx.data, tx_payload.data(), static_cast<std::size_t>(data_len)) == 0);
    const uint64_t mode_deadline = cord_now_mono_ns() + 200000000ull;
    while (cord_load_u32(&actual_sent_mode) != 5u && cord_now_mono_ns() < mode_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    CHECK(cord_load_u32(&actual_sent_mode) == 5u);
    CHECK(cord_load_u32(&tx_disable_seq) == 0u);

    /* quiesce_tx：TX 静默停发，RX 仍保持存活并可收帧。 */
    CHECK(ops->quiesce_tx(bus_raw) == CORD_OK);
    const std::array<uint8_t, 64> quiesced_payload = make_pattern(1u, 0x33u);
    (void)tx.publish(make_tx_frame(0x322u, quiesced_payload, 1u), 1u, false);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    struct pollfd quiet_pfd{};
    quiet_pfd.fd = sv[0];
    quiet_pfd.events = static_cast<decltype(quiet_pfd.events)>(POLLIN);
    CHECK(::poll(&quiet_pfd, static_cast<nfds_t>(1), 20) == 0);

    if (can_fd) {
        CHECK(send_fd_frame(sv[0], 0x123u, rx_payload, data_len));
    } else {
        CHECK(send_classic_frame(sv[0], 0x123u, rx_payload.data(), data_len));
    }
    CHECK(wait_rx_seq(rx, 2u, 500u));

    cord_hal_bus_diag_t diag{};
    CHECK(ops->get_diag(bus_raw, &diag) == CORD_OK);
    CHECK(diag.struct_size == static_cast<uint32_t>(sizeof(cord_hal_bus_diag_t)));
    CHECK(diag.bus_state == CORD_HAL_BUS_STATE_BUS_OFF);
    CHECK((diag.cap_flags & CORD_HAL_BUS_CAP_ASYNC_TXN) != 0u);
    CHECK(diag.hw_watchdog_verified == 0u);
    CHECK(diag.tx_frames >= 1u);
    CHECK(diag.rx_frames >= 2u);
    CHECK(diag.rx_errors >= 3u);
    CHECK(diag.bus_heartbeat > 0u);

    const uint64_t stop_before_ns = cord_now_mono_ns();
    ops->stop(bus_raw);
    const uint64_t stop_after_ns = cord_now_mono_ns();
    CHECK(stop_after_ns - stop_before_ns < 100000000ull);
    CHECK(cord_load_u32(&rx_seq_out) == 2u);

    CHECK(ops->get_diag(bus_raw, &diag) == CORD_OK);
    CHECK(diag.bus_state == CORD_HAL_BUS_STATE_STOPPED);

    char diag_buf[8];
    std::memset(diag_buf, 'X', sizeof(diag_buf));
    CHECK(ops->collect_startup_diag(bus_raw, diag_buf, 8u) == CORD_OK);
    CHECK(diag_buf[0] == '\0');
    CHECK(ops->collect_startup_diag(bus_raw, nullptr, 8u) == CORD_ERR_INVAL);
    CHECK(ops->collect_startup_diag(bus_raw, diag_buf, 0u) == CORD_ERR_INVAL);

    ops->destroy(bus_raw);
    (void)::close(sv[0]);
    (void)::close(sv[1]);
}

/* ── 3) 非法配置与边界错误码 ── */

void test_invalid_configs() {
    {
        CanBusConfig cfg{};
        cfg.injected_fd = -1;
        CanBusBase bus(cfg, cord::bus::make_socketcan_transport());
        CHECK(bus.configure(nullptr) == CORD_ERR_INVAL);
        char diag_buf[128];
        std::memset(diag_buf, 0, sizeof(diag_buf));
        CHECK(bus.collect_startup_diag(diag_buf, 128u) == CORD_OK);
        CHECK(diag_buf[0] != '\0');
        CHECK(bus.collect_startup_diag(nullptr, 128u) == CORD_ERR_INVAL);
        CHECK(bus.collect_startup_diag(diag_buf, 0u) == CORD_ERR_INVAL);
    }
    {
        CanBusConfig cfg{};
        cfg.injected_fd = -1;
        cord::bus::copy_cstr(cfg.ifname, "bad/name");
        CanBusBase bus(cfg, cord::bus::make_socketcan_transport());
        CHECK(bus.configure(nullptr) == CORD_ERR_INVAL);
    }
    {
        CanBusConfig cfg{};
        cfg.injected_fd = -1;
        cord::bus::copy_cstr(cfg.ifname, "abcdefghijklmnopqrst");
        CanBusBase bus(cfg, cord::bus::make_socketcan_transport());
        CHECK(bus.configure(nullptr) == CORD_ERR_INVAL);
    }
    {
        CanBusConfig cfg = make_fake_cfg();
        cfg.struct_size = 8u;
        auto transport = std::make_unique<FakeCanTransport>();
        CanBusBase bus(cfg, std::move(transport));
        CHECK(bus.configure(nullptr) == CORD_ERR_INVAL);
    }
    {
        auto transport = std::make_unique<FakeCanTransport>();
        CanBusBase bus(make_fake_cfg(), std::move(transport));
        BusDeviceBind bind0 = make_bind(1u, 0x100u, 0x7FFu);
        CHECK(bus.attach(bind0) == CORD_OK);
        BusDeviceBind same_index = make_bind(1u, 0x200u, 0x7FFu);
        CHECK(bus.attach(same_index) == CORD_ERR_BUSY);
        BusDeviceBind same_filter = make_bind(2u, 0x100u, 0x7FFu);
        CHECK(bus.attach(same_filter) == CORD_ERR_BUSY);
        BusDeviceBind bad_size = make_bind(3u, 0x300u, 0x7FFu);
        bad_size.struct_size = 7u;
        CHECK(bus.attach(bad_size) == CORD_ERR_INVAL);
        BusDeviceBind ok_bind = make_bind(4u, 0x400u, 0x7FFu);
        CHECK(bus.attach(ok_bind) == CORD_OK);
    }
    {
        int sv[2] = {-1, -1};
        CHECK(::socketpair(AF_UNIX, SOCK_SEQPACKET, 0, sv) == 0);
        if (sv[0] >= 0 && sv[1] >= 0) {
            CanBusConfig cfg = make_injected_cfg(sv[1], false);
            CanBusBase bus(cfg, cord::bus::make_socketcan_transport());
            DevTxMailbox tx;
            BusDeviceBind bind = make_bind(0u, 0x100u, 0x7FFu);
            bind.tx_mailbox = &tx;
            CHECK(bus.attach(bind) == CORD_OK);
            CHECK(bus.configure(nullptr) == CORD_OK);
            const std::array<uint8_t, 64> payload = make_pattern(9u, 0x10u);
            (void)tx.publish(make_tx_frame(0x100u, payload, 9u), 0u, false);
            CHECK(bus.pump_tx_once() == CORD_OK);
            cord_hal_bus_diag_t diag{};
            CHECK(bus.get_diag(diag) == CORD_OK);
            CHECK(diag.tx_errors == 1u);
            CHECK(diag.tx_frames == 0u);
            struct pollfd pfd{};
            pfd.fd = sv[0];
            pfd.events = static_cast<decltype(pfd.events)>(POLLIN);
            CHECK(::poll(&pfd, static_cast<nfds_t>(1), 0) == 0);
            (void)::close(sv[0]);
            (void)::close(sv[1]);
        }
    }
    {
        int sv[2] = {-1, -1};
        CHECK(::socketpair(AF_UNIX, SOCK_SEQPACKET, 0, sv) == 0);
        if (sv[0] >= 0 && sv[1] >= 0) {
            CanBusConfig cfg = make_injected_cfg(sv[1], true);
            CanBusBase bus(cfg, cord::bus::make_socketcan_transport());
            DevTxMailbox tx;
            BusDeviceBind bind = make_bind(0u, 0x100u, 0x7FFu);
            bind.tx_mailbox = &tx;
            CHECK(bus.attach(bind) == CORD_OK);
            CHECK(bus.configure(nullptr) == CORD_OK);
            const std::array<uint8_t, 64> payload = make_pattern(64u, 0x10u);
            (void)tx.publish(make_tx_frame(0x100u, payload, 65u), 0u, false);
            CHECK(bus.pump_tx_once() == CORD_OK);
            cord_hal_bus_diag_t diag{};
            CHECK(bus.get_diag(diag) == CORD_OK);
            CHECK(diag.tx_errors == 1u);
            CHECK(diag.tx_frames == 0u);
            (void)::close(sv[0]);
            (void)::close(sv[1]);
        }
    }
}

}  // namespace

int main() {
    test_fake_mask_routing();
    test_fake_error_frames_and_overflow();
    test_fake_tx_receipts_and_quiesce();
    test_fake_min_frame_gap();
    test_fake_txn_pool();
    run_threaded_c_abi_bus(false);
    run_threaded_c_abi_bus(true);
    test_invalid_configs();

    if (g_failures != 0) {
        std::fprintf(stderr, "test_can_bus: %d check(s) failed\n", g_failures);
        return 1;
    }
    std::fprintf(stdout, "test_can_bus: all checks passed\n");
    return 0;
}
