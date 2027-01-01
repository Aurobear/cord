// CordOS L2 SocketCAN 传输后端实现（真机 AF_CAN 与离线注入 fd 双模式）。
// 职责：负责非阻塞 AF_CAN/CAN-FD 帧级收发、只读网卡状态探测与错误帧健康态映射；
// 线程编排、邮箱路由与节拍控制由 CanBusBase 承担。

#include "cord/bus/can_bus.hpp"

#include <cord/error.h>

#include <array>
#include <cerrno>
#include <climits>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <memory>
#include <net/if.h>
#include <new>
#include <poll.h>
#include <string>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

namespace cord::bus {

namespace {

void append_diag(std::string* out_diag, const char* text) noexcept {
    if (out_diag == nullptr || text == nullptr || text[0] == '\0') {
        return;
    }
    try {
        if (!out_diag->empty()) {
            out_diag->append("; ");
        }
        out_diag->append(text);
    } catch (...) {
        /* 诊断文本追加失败不影响主流程 */
    }
}

bool validate_ifname(const char (&ifname)[kMaxDevPathBytes], std::size_t& out_len) noexcept {
    std::size_t len = 0u;
    while (len < kMaxDevPathBytes && ifname[len] != '\0') {
        ++len;
    }
    if (len == 0u || len >= static_cast<std::size_t>(IFNAMSIZ) || len >= kMaxDevPathBytes) {
        return false;
    }
    for (std::size_t i = 0u; i < len; ++i) {
        const unsigned char c = static_cast<unsigned char>(ifname[i]);
        const bool alpha = (c >= static_cast<unsigned char>('a') && c <= static_cast<unsigned char>('z')) ||
                           (c >= static_cast<unsigned char>('A') && c <= static_cast<unsigned char>('Z'));
        const bool digit = (c >= static_cast<unsigned char>('0') && c <= static_cast<unsigned char>('9'));
        if (!(alpha || digit || c == static_cast<unsigned char>('_') ||
              c == static_cast<unsigned char>('-'))) {
            return false;
        }
    }
    out_len = len;
    return true;
}

void fill_ifreq(struct ifreq& req, const char (&ifname)[kMaxDevPathBytes], std::size_t len) noexcept {
    std::memset(&req, 0, sizeof(req));
    std::memcpy(req.ifr_name, ifname, len);
    req.ifr_name[len] = '\0';
}

/* 仅当错误帧携带 BUSOFF/RESTARTED/CRTL 控制器状态位时返回 true，防非相关错误帧洗白故障态。 */
bool decode_error_bus_state(const struct canfd_frame& raw, uint32_t& out_state) noexcept {
    if ((raw.can_id & static_cast<canid_t>(CAN_ERR_BUSOFF)) != 0u) {
        out_state = CORD_HAL_BUS_STATE_BUS_OFF;
        return true;
    }
    if ((raw.can_id & static_cast<canid_t>(CAN_ERR_CRTL)) != 0u) {
        const uint32_t ctrl = static_cast<uint32_t>(raw.data[1]);
        const uint32_t passive_mask =
            static_cast<uint32_t>(CAN_ERR_CRTL_RX_PASSIVE) | static_cast<uint32_t>(CAN_ERR_CRTL_TX_PASSIVE);
        if ((ctrl & passive_mask) != 0u) {
            out_state = CORD_HAL_BUS_STATE_PASSIVE;
            return true;
        }
        const uint32_t warning_mask =
            static_cast<uint32_t>(CAN_ERR_CRTL_RX_WARNING) | static_cast<uint32_t>(CAN_ERR_CRTL_TX_WARNING);
        if ((ctrl & warning_mask) != 0u) {
            out_state = CORD_HAL_BUS_STATE_WARNING;
            return true;
        }
#ifdef CAN_ERR_CRTL_ACTIVE
        if ((ctrl & static_cast<uint32_t>(CAN_ERR_CRTL_ACTIVE)) != 0u) {
            out_state = CORD_HAL_BUS_STATE_ERROR_ACTIVE;
            return true;
        }
#endif
        return false;
    }
    if ((raw.can_id & static_cast<canid_t>(CAN_ERR_RESTARTED)) != 0u) {
        out_state = CORD_HAL_BUS_STATE_ERROR_ACTIVE;
        return true;
    }
    return false;
}

class SocketcanTransport final : public ICanTransport {
public:
    SocketcanTransport() noexcept = default;
    ~SocketcanTransport() noexcept override { close(); }

    SocketcanTransport(const SocketcanTransport&) = delete;
    SocketcanTransport& operator=(const SocketcanTransport&) = delete;

    int32_t open(const CanBusConfig& cfg, std::string* startup_diag) noexcept override {
        close();
        injected_ = cfg.injected_fd >= 0;
        is_can_fd_ = cfg.can_fd != 0u;

        if (injected_) {
            const int fd = ::fcntl(cfg.injected_fd, F_DUPFD_CLOEXEC, 0);
            if (fd < 0) {
                append_diag(startup_diag, "dup injected fd failed");
                close();
                return CORD_ERR_IO;
            }
            sock_fd_ = fd;
            return open_wake_fd(startup_diag);
        }
        return open_real_can(cfg, startup_diag);
    }

    void close() noexcept override {
        if (sock_fd_ >= 0) {
            (void)::close(sock_fd_);
            sock_fd_ = -1;
        }
        if (wake_fd_ >= 0) {
            (void)::close(wake_fd_);
            wake_fd_ = -1;
        }
        injected_ = false;
        is_can_fd_ = false;
        overflow_baseline_set_ = false;
        last_overflow_ = 0u;
    }

    void wake_rx() noexcept override {
        if (wake_fd_ < 0) {
            return;
        }
        const uint64_t one = 1ull;
        const ssize_t ignored = ::write(wake_fd_, &one, sizeof(one));
        (void)ignored;
    }

    int32_t recv_frame(CanRxPacket& out_pkt, uint32_t timeout_ms) noexcept override {
        if (sock_fd_ < 0) {
            return CORD_ERR_IO;
        }
        out_pkt = CanRxPacket{};
        const uint32_t clamped_ms = timeout_ms > 3600000u ? 3600000u : timeout_ms;
        const uint64_t deadline_ns = cord_now_mono_ns() + static_cast<uint64_t>(clamped_ms) * 1000000ull;

        for (;;) {
            const uint64_t now_ns = cord_now_mono_ns();
            const uint64_t remain_ns = deadline_ns > now_ns ? deadline_ns - now_ns : 0ull;
            const uint64_t remain_ms = (remain_ns + 999999ull) / 1000000ull;
            const int poll_timeout_ms =
                remain_ms > static_cast<uint64_t>(INT_MAX) ? INT_MAX : static_cast<int>(remain_ms);

            struct pollfd fds[2]{};
            fds[0].fd = sock_fd_;
            fds[0].events = POLLIN;
            fds[1].fd = wake_fd_;
            fds[1].events = POLLIN;

            const int prc = ::poll(fds, static_cast<nfds_t>(2), poll_timeout_ms);
            if (prc < 0) {
                if (errno == EINTR) {
                    continue;
                }
                return CORD_ERR_IO;
            }
            if (prc == 0) {
                if (remain_ns == 0ull) {
                    return CORD_ERR_AGAIN;
                }
                continue;
            }
            if (wake_fd_ >= 0 && (fds[1].revents & POLLIN) != 0) {
                uint64_t drained = 0u;
                const ssize_t ignored = ::read(wake_fd_, &drained, sizeof(drained));
                (void)ignored;
                return CORD_ERR_AGAIN;
            }
            if ((fds[0].revents & POLLIN) != 0) {
                return recv_one(out_pkt);
            }
            if ((fds[0].revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
                return CORD_ERR_IO;
            }
        }
    }

    int32_t send_frame(const cord_hal_frame_t& frame) noexcept override {
        if (frame.len > kMaxTxnPayloadBytes) {
            return CORD_ERR_RANGE;
        }
        if (!is_can_fd_ && frame.len > static_cast<uint32_t>(CAN_MAX_DLEN)) {
            return CORD_ERR_RANGE;
        }
        if (sock_fd_ < 0) {
            return CORD_ERR_IO;
        }

        const bool use_eff =
            ((frame.flags & kCanFrameFlagEff) != 0u) || (frame.id > static_cast<uint32_t>(CAN_SFF_MASK));
        canid_t can_id = use_eff ? ((static_cast<canid_t>(frame.id) & static_cast<canid_t>(CAN_EFF_MASK)) |
                                    static_cast<canid_t>(CAN_EFF_FLAG))
                                 : (static_cast<canid_t>(frame.id) & static_cast<canid_t>(CAN_SFF_MASK));

        /* ⚠ 必须带 MSG_DONTWAIT — CAN 断线无 ACK 时避免 TX 线程在内核永久阻塞导致 stop() 死锁。 */
        constexpr int kSendFlags = MSG_NOSIGNAL | MSG_DONTWAIT;
        if (injected_ || is_can_fd_) {
            struct canfd_frame raw{};
            raw.can_id = can_id;
            raw.len = static_cast<decltype(raw.len)>(frame.len);
            if ((frame.flags & kCanFrameFlagBrs) != 0u) {
                raw.flags |= static_cast<decltype(raw.flags)>(CANFD_BRS);
            }
            if (frame.len > 0u) {
                std::memcpy(raw.data, frame.data, static_cast<std::size_t>(frame.len));
            }
            const ssize_t sent = ::send(sock_fd_, &raw, sizeof(raw), kSendFlags);
            if (sent == static_cast<ssize_t>(sizeof(raw))) {
                return CORD_OK;
            }
            return (errno == EAGAIN || errno == EWOULDBLOCK || errno == ENOBUFS) ? CORD_ERR_AGAIN
                                                                                 : CORD_ERR_IO;
        }

        struct can_frame raw{};
        raw.can_id = can_id;
        raw.can_dlc = static_cast<decltype(raw.can_dlc)>(frame.len);
        if (frame.len > 0u) {
            std::memcpy(raw.data, frame.data, static_cast<std::size_t>(frame.len));
        }
        const ssize_t sent = ::send(sock_fd_, &raw, sizeof(raw), kSendFlags);
        if (sent == static_cast<ssize_t>(sizeof(raw))) {
            return CORD_OK;
        }
        return (errno == EAGAIN || errno == EWOULDBLOCK || errno == ENOBUFS) ? CORD_ERR_AGAIN : CORD_ERR_IO;
    }

private:
    int32_t open_wake_fd(std::string* startup_diag) noexcept {
        wake_fd_ = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
        if (wake_fd_ < 0) {
            append_diag(startup_diag, "eventfd create failed");
            close();
            return CORD_ERR_IO;
        }
        return CORD_OK;
    }

    int32_t open_real_can(const CanBusConfig& cfg, std::string* startup_diag) noexcept {
        std::size_t name_len = 0u;
        if (!validate_ifname(cfg.ifname, name_len)) {
            append_diag(startup_diag, "invalid ifname");
            return CORD_ERR_INVAL;
        }

        sock_fd_ = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
        if (sock_fd_ < 0) {
            append_diag(startup_diag, "socket(PF_CAN) failed");
            return CORD_ERR_IO;
        }

        auto set_opt = [this](int level, int optname, int value) noexcept -> bool {
            return ::setsockopt(sock_fd_, level, optname, &value, static_cast<socklen_t>(sizeof(value))) == 0;
        };
        /* 仅禁用自收回环，保留内核 CAN_RAW_LOOPBACK 以支持同机 candump 抓包排障。 */
        if (!set_opt(SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, 0) ||
            !set_opt(SOL_CAN_RAW, CAN_RAW_ERR_FILTER, static_cast<int>(CAN_ERR_MASK)) ||
            !set_opt(SOL_SOCKET, SO_RXQ_OVFL, 1)) {
            append_diag(startup_diag, "setsockopt CAN_RAW base options failed");
            close();
            return CORD_ERR_IO;
        }
        if (is_can_fd_ && !set_opt(SOL_CAN_RAW, CAN_RAW_FD_FRAMES, 1)) {
            append_diag(startup_diag, "setsockopt CAN_RAW_FD_FRAMES failed");
            close();
            return CORD_ERR_IO;
        }

        struct ifreq req{};
        fill_ifreq(req, cfg.ifname, name_len);
        if (::ioctl(sock_fd_, SIOCGIFINDEX, &req) != 0) {
            append_diag(startup_diag, "ioctl SIOCGIFINDEX failed");
            close();
            return CORD_ERR_IO;
        }
        const int ifindex = req.ifr_ifindex;

        struct ifreq flags_req{};
        fill_ifreq(flags_req, cfg.ifname, name_len);
        if (::ioctl(sock_fd_, SIOCGIFFLAGS, &flags_req) != 0 || (flags_req.ifr_flags & IFF_UP) == 0) {
            append_diag(startup_diag, "can interface is down or unreadable");
            close();
            return CORD_ERR_IO;
        }

        struct ifreq mtu_req{};
        fill_ifreq(mtu_req, cfg.ifname, name_len);
        if (::ioctl(sock_fd_, SIOCGIFMTU, &mtu_req) == 0 && is_can_fd_ &&
            mtu_req.ifr_mtu < static_cast<int>(CANFD_MTU)) {
            append_diag(startup_diag, "ifname MTU < CANFD_MTU");
        }

        struct sockaddr_can addr{};
        addr.can_family = static_cast<sa_family_t>(AF_CAN);
        addr.can_ifindex = ifindex;
        if (::bind(sock_fd_, reinterpret_cast<const struct sockaddr*>(&addr),
                   static_cast<socklen_t>(sizeof(addr))) != 0) {
            append_diag(startup_diag, "bind sockaddr_can failed");
            close();
            return CORD_ERR_IO;
        }
        return open_wake_fd(startup_diag);
    }

    uint32_t update_overflow_delta(uint32_t overflow_count) noexcept {
        if (!overflow_baseline_set_) {
            overflow_baseline_set_ = true;
            last_overflow_ = overflow_count;
            return 0u;
        }
        const uint32_t delta =
            overflow_count >= last_overflow_ ? (overflow_count - last_overflow_) : overflow_count;
        last_overflow_ = overflow_count;
        return delta;
    }

    int32_t recv_one(CanRxPacket& out_pkt) noexcept {
        struct canfd_frame raw{};
        struct iovec iov{};
        iov.iov_base = &raw;
        iov.iov_len = sizeof(raw);
        std::array<uint8_t, 256u> ctrl{};
        struct msghdr msg{};
        msg.msg_iov = &iov;
        msg.msg_iovlen = 1;
        msg.msg_control = ctrl.data();
        msg.msg_controllen = ctrl.size();

        const ssize_t n = ::recvmsg(sock_fd_, &msg, MSG_DONTWAIT);
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
                return CORD_ERR_AGAIN;
            }
            return CORD_ERR_IO;
        }
        if (n == 0) {
            return CORD_ERR_IO;
        }
        const bool is_classic_pkt = (n == static_cast<ssize_t>(sizeof(struct can_frame)));
        const bool is_fd_pkt = (n == static_cast<ssize_t>(sizeof(struct canfd_frame)));
        if (!is_classic_pkt && !is_fd_pkt) {
            return CORD_ERR_AGAIN;
        }

        for (struct cmsghdr* cmsg = CMSG_FIRSTHDR(&msg); cmsg != nullptr; cmsg = CMSG_NXTHDR(&msg, cmsg)) {
            if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SO_RXQ_OVFL &&
                cmsg->cmsg_len >= CMSG_LEN(sizeof(uint32_t))) {
                uint32_t overflow = 0u;
                std::memcpy(&overflow, CMSG_DATA(cmsg), sizeof(overflow));
                out_pkt.rxq_overflow_delta = update_overflow_delta(overflow);
            }
        }

        if ((raw.can_id & static_cast<canid_t>(CAN_ERR_FLAG)) != 0u) {
            out_pkt.is_error_frame = true;
            uint32_t mapped_state = CORD_HAL_BUS_STATE_ERROR_ACTIVE;
            out_pkt.has_state_change = decode_error_bus_state(raw, mapped_state);
            out_pkt.error_bus_state = mapped_state;
            out_pkt.frame.stamp_mono_ns = cord_now_mono_ns();
            out_pkt.frame.id = static_cast<uint32_t>(raw.can_id & ~static_cast<canid_t>(CAN_ERR_FLAG));
            out_pkt.frame.len = 0u;
            return CORD_OK;
        }

        const uint32_t data_len = static_cast<uint32_t>(raw.len);
        const uint32_t max_len =
            is_classic_pkt ? static_cast<uint32_t>(CAN_MAX_DLEN) : static_cast<uint32_t>(kMaxTxnPayloadBytes);
        if (data_len > max_len) {
            return CORD_ERR_AGAIN;
        }
        uint32_t frame_flags = is_fd_pkt ? kCanFrameFlagFd : 0u;
        if (is_fd_pkt && (raw.flags & static_cast<decltype(raw.flags)>(CANFD_BRS)) != 0u) {
            frame_flags |= kCanFrameFlagBrs;
        }
        uint32_t frame_id = static_cast<uint32_t>(raw.can_id);
        if ((raw.can_id & static_cast<canid_t>(CAN_EFF_FLAG)) != 0u) {
            frame_id &= static_cast<uint32_t>(CAN_EFF_MASK);
            frame_flags |= kCanFrameFlagEff;
        } else {
            frame_id &= static_cast<uint32_t>(CAN_SFF_MASK);
        }

        out_pkt.is_error_frame = false;
        out_pkt.has_state_change = false;
        out_pkt.error_bus_state = CORD_HAL_BUS_STATE_ERROR_ACTIVE;
        out_pkt.frame.stamp_mono_ns = cord_now_mono_ns();
        out_pkt.frame.id = frame_id;
        out_pkt.frame.flags = frame_flags;
        out_pkt.frame.len = data_len;
        if (data_len > 0u) {
            std::memcpy(out_pkt.frame.data, raw.data, static_cast<std::size_t>(data_len));
        }
        return CORD_OK;
    }

    int sock_fd_ = -1;
    int wake_fd_ = -1;
    bool injected_ = false;
    bool is_can_fd_ = false;
    bool overflow_baseline_set_ = false;
    uint32_t last_overflow_ = 0u;
};

}  // namespace

std::unique_ptr<ICanTransport> make_socketcan_transport() noexcept {
    return std::unique_ptr<ICanTransport>(new (std::nothrow) SocketcanTransport());
}

}  // namespace cord::bus
