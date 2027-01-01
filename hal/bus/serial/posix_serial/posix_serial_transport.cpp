// CordOS L2 POSIX 串口传输后端实现（UART / RS-232 / RS-485 / PTY）。
// 职责：负责 termios 原始模式配置、可选 TIOCSRS485 优雅降级、eventfd 唤醒与非阻塞字节收发；
// 线程调度、背压环与设备轮询由 SerialBusBase 承担。

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "cord/bus/serial_bus.hpp"

#include <cord/error.h>

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <linux/serial.h>
#include <memory>
#include <new>
#include <poll.h>
#include <string>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <sys/types.h>
#include <termios.h>
#include <unistd.h>

namespace cord::bus {

namespace {

void append_diag(std::string* diag, const char* text) noexcept {
    if (diag == nullptr || text == nullptr || text[0] == '\0') {
        return;
    }
    try {
        if (!diag->empty()) {
            diag->push_back(';');
        }
        diag->append(text);
    } catch (...) {
        /* 诊断文本不允许影响串口打开结果。 */
    }
}

int32_t map_open_error(int err) noexcept {
    if (err == ENOENT || err == ENODEV) {
        return CORD_ERR_NOENT;
    }
    if (err == EACCES || err == EPERM) {
        return CORD_ERR_PERM;
    }
    if (err == EBUSY) {
        return CORD_ERR_BUSY;
    }
    return CORD_ERR_IO;
}

bool lookup_baud(uint32_t bps, speed_t& out_speed) noexcept {
    switch (bps) {
    case 9600u:
        out_speed = static_cast<speed_t>(B9600);
        return true;
    case 19200u:
        out_speed = static_cast<speed_t>(B19200);
        return true;
    case 38400u:
        out_speed = static_cast<speed_t>(B38400);
        return true;
    case 57600u:
        out_speed = static_cast<speed_t>(B57600);
        return true;
    case 115200u:
        out_speed = static_cast<speed_t>(B115200);
        return true;
    case 230400u:
        out_speed = static_cast<speed_t>(B230400);
        return true;
    case 460800u:
        out_speed = static_cast<speed_t>(B460800);
        return true;
    case 500000u:
        out_speed = static_cast<speed_t>(B500000);
        return true;
    case 576000u:
        out_speed = static_cast<speed_t>(B576000);
        return true;
    case 921600u:
        out_speed = static_cast<speed_t>(B921600);
        return true;
    case 1000000u:
        out_speed = static_cast<speed_t>(B1000000);
        return true;
    case 1152000u:
        out_speed = static_cast<speed_t>(B1152000);
        return true;
    case 1500000u:
        out_speed = static_cast<speed_t>(B1500000);
        return true;
    case 2000000u:
        out_speed = static_cast<speed_t>(B2000000);
        return true;
    case 2500000u:
        out_speed = static_cast<speed_t>(B2500000);
        return true;
    case 3000000u:
        out_speed = static_cast<speed_t>(B3000000);
        return true;
    case 3500000u:
        out_speed = static_cast<speed_t>(B3500000);
        return true;
    case 4000000u:
        out_speed = static_cast<speed_t>(B4000000);
        return true;
    default:
        return false;
    }
}

}  // namespace

class PosixSerialTransport final : public ISerialTransport {
public:
    PosixSerialTransport() noexcept = default;
    ~PosixSerialTransport() noexcept override { close(); }

    PosixSerialTransport(const PosixSerialTransport&) = delete;
    PosixSerialTransport& operator=(const PosixSerialTransport&) = delete;

    int32_t open(const SerialBusConfig& cfg, std::string* startup_diag) noexcept override;
    void close() noexcept override;
    void wake_io() noexcept override;
    int32_t read_bytes(uint8_t* buf, uint32_t cap_bytes, uint32_t timeout_ms,
                       uint32_t& out_read_bytes) noexcept override;
    int32_t write_bytes(const uint8_t* buf, uint32_t len_bytes,
                        uint32_t& out_written_bytes) noexcept override;
    int32_t drain_tx() noexcept override;
    int32_t flush_rx() noexcept override;

private:
    int fd_ = -1;
    int wake_fd_ = -1;
};

int32_t PosixSerialTransport::open(const SerialBusConfig& cfg, std::string* startup_diag) noexcept {
    close();

    char path[kMaxDevPathBytes + 1u]{};
    for (std::size_t i = 0u; i < static_cast<std::size_t>(kMaxDevPathBytes); ++i) {
        path[i] = cfg.device_path[i];
        if (path[i] == '\0') {
            break;
        }
    }
    path[kMaxDevPathBytes] = '\0';
    if (path[0] == '\0') {
        return CORD_ERR_INVAL;
    }
    if (cfg.data_bits != 7u && cfg.data_bits != 8u) {
        return CORD_ERR_INVAL;
    }
    if (cfg.stop_bits != 1u && cfg.stop_bits != 2u) {
        return CORD_ERR_INVAL;
    }
    if (cfg.parity != SerialParity::kNone && cfg.parity != SerialParity::kOdd &&
        cfg.parity != SerialParity::kEven) {
        return CORD_ERR_INVAL;
    }
    speed_t speed = 0;
    if (!lookup_baud(cfg.baudrate_bps, speed)) {
        return CORD_ERR_INVAL;
    }

    const int fd = ::open(path, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        const int err = errno;
        append_diag(startup_diag, std::strerror(err));
        return map_open_error(err);
    }

    termios tio{};
    if (tcgetattr(fd, &tio) != 0) {
        const int err = errno;
        ::close(fd);
        append_diag(startup_diag, std::strerror(err));
        return CORD_ERR_IO;
    }
    cfmakeraw(&tio);
    tio.c_cflag |= static_cast<tcflag_t>(CLOCAL) | static_cast<tcflag_t>(CREAD);
#ifdef CRTSCTS
    tio.c_cflag &= ~static_cast<tcflag_t>(CRTSCTS);
#endif
    tio.c_cflag &= ~static_cast<tcflag_t>(CSIZE);
    tio.c_cflag |= (cfg.data_bits == 7u) ? static_cast<tcflag_t>(CS7) : static_cast<tcflag_t>(CS8);
    if (cfg.stop_bits == 2u) {
        tio.c_cflag |= static_cast<tcflag_t>(CSTOPB);
    } else {
        tio.c_cflag &= ~static_cast<tcflag_t>(CSTOPB);
    }
    if (cfg.parity == SerialParity::kNone) {
        tio.c_cflag &= ~static_cast<tcflag_t>(PARENB);
        tio.c_cflag &= ~static_cast<tcflag_t>(PARODD);
        tio.c_iflag &= ~static_cast<tcflag_t>(INPCK);
    } else {
        tio.c_cflag |= static_cast<tcflag_t>(PARENB);
        if (cfg.parity == SerialParity::kOdd) {
            tio.c_cflag |= static_cast<tcflag_t>(PARODD);
        } else {
            tio.c_cflag &= ~static_cast<tcflag_t>(PARODD);
        }
        tio.c_iflag |= static_cast<tcflag_t>(INPCK);
    }
    tio.c_cc[VMIN] = static_cast<cc_t>(0);
    tio.c_cc[VTIME] = static_cast<cc_t>(0);
    if (cfsetispeed(&tio, speed) != 0 || cfsetospeed(&tio, speed) != 0) {
        const int err = errno;
        ::close(fd);
        append_diag(startup_diag, std::strerror(err));
        return CORD_ERR_IO;
    }
    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
        const int err = errno;
        ::close(fd);
        append_diag(startup_diag, std::strerror(err));
        return CORD_ERR_IO;
    }
    (void)tcflush(fd, TCIOFLUSH);

    if (cfg.enable_rs485_ioctl != 0u) {
        serial_rs485 rs485{};
        rs485.flags = static_cast<__u32>(SER_RS485_ENABLED) | static_cast<__u32>(SER_RS485_RTS_ON_SEND);
        rs485.delay_rts_before_send = static_cast<__u32>(cfg.rs485_delay_rts_before_ms);
        rs485.delay_rts_after_send = static_cast<__u32>(cfg.rs485_delay_rts_after_ms);
        if (ioctl(fd, TIOCSRS485, &rs485) != 0) {
            const int err = errno;
            if (err == ENOTTY || err == EINVAL || err == EOPNOTSUPP || err == ENOSYS) {
                append_diag(startup_diag, "TIOCSRS485 unsupported; software turnaround");
            } else {
                ::close(fd);
                append_diag(startup_diag, std::strerror(err));
                return CORD_ERR_IO;
            }
        }
    }

    const int wake_fd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    if (wake_fd < 0) {
        const int err = errno;
        ::close(fd);
        append_diag(startup_diag, std::strerror(err));
        return CORD_ERR_IO;
    }
    fd_ = fd;
    wake_fd_ = wake_fd;
    return CORD_OK;
}

void PosixSerialTransport::close() noexcept {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    if (wake_fd_ >= 0) {
        ::close(wake_fd_);
        wake_fd_ = -1;
    }
}

void PosixSerialTransport::wake_io() noexcept {
    if (wake_fd_ < 0) {
        return;
    }
    const uint64_t one = 1u;
    const ssize_t ignored = ::write(wake_fd_, &one, sizeof(one));
    (void)ignored;
}

int32_t PosixSerialTransport::read_bytes(uint8_t* buf, uint32_t cap_bytes, uint32_t timeout_ms,
                                         uint32_t& out_read_bytes) noexcept {
    out_read_bytes = 0u;
    if (buf == nullptr || cap_bytes == 0u) {
        return CORD_ERR_INVAL;
    }
    if (fd_ < 0 || wake_fd_ < 0) {
        return CORD_ERR_IO;
    }

    const uint64_t deadline = cord_now_mono_ns() + static_cast<uint64_t>(timeout_ms) * 1000000ull;
    for (;;) {
        pollfd fds[2]{};
        fds[0].fd = fd_;
        fds[0].events = static_cast<short>(POLLIN);
        fds[1].fd = wake_fd_;
        fds[1].events = static_cast<short>(POLLIN);

        int poll_timeout = 0;
        if (timeout_ms > 0u) {
            const uint64_t now = cord_now_mono_ns();
            if (now < deadline) {
                const uint64_t rem_ns = deadline - now;
                const uint64_t rem_ms = (rem_ns + 999999ull) / 1000000ull;
                poll_timeout = rem_ms > 2147483647ull ? 2147483647 : static_cast<int>(rem_ms);
            }
        }

        const int rc = ::poll(fds, static_cast<nfds_t>(2), poll_timeout);
        if (rc < 0) {
            if (errno == EINTR) {
                continue;
            }
            return CORD_ERR_IO;
        }
        if (rc == 0) {
            return CORD_ERR_AGAIN;
        }
        if ((fds[1].revents & static_cast<short>(POLLIN)) != 0) {
            uint64_t counter = 0u;
            const ssize_t ignored = ::read(wake_fd_, &counter, sizeof(counter));
            (void)ignored;
            return CORD_ERR_AGAIN;
        }
        if ((fds[1].revents & static_cast<short>(POLLERR | POLLHUP | POLLNVAL)) != 0) {
            return CORD_ERR_IO;
        }
        if ((fds[0].revents & static_cast<short>(POLLIN)) != 0) {
            ssize_t n = 0;
            do {
                n = ::read(fd_, buf, static_cast<std::size_t>(cap_bytes));
            } while (n < 0 && errno == EINTR);
            if (n > 0) {
                out_read_bytes = static_cast<uint32_t>(n);
                return CORD_OK;
            }
            if (n == 0) {
                return CORD_ERR_IO;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                if ((fds[0].revents & static_cast<short>(POLLHUP | POLLERR | POLLNVAL)) != 0) {
                    return CORD_ERR_IO;
                }
                return CORD_ERR_AGAIN;
            }
            return CORD_ERR_IO;
        }
        if ((fds[0].revents & static_cast<short>(POLLHUP | POLLERR | POLLNVAL)) != 0) {
            return CORD_ERR_IO;
        }
    }
}

int32_t PosixSerialTransport::write_bytes(const uint8_t* buf, uint32_t len_bytes,
                                          uint32_t& out_written_bytes) noexcept {
    out_written_bytes = 0u;
    if (fd_ < 0) {
        return CORD_ERR_IO;
    }
    if (len_bytes == 0u) {
        return CORD_OK;
    }
    if (buf == nullptr) {
        return CORD_ERR_INVAL;
    }
    for (;;) {
        const ssize_t n = ::write(fd_, buf, static_cast<std::size_t>(len_bytes));
        if (n >= 0) {
            out_written_bytes = static_cast<uint32_t>(n);
            return CORD_OK;
        }
        const int err = errno;
        if (err == EINTR) {
            continue;
        }
        if (err == EAGAIN || err == EWOULDBLOCK) {
            out_written_bytes = 0u;
            return CORD_OK;
        }
        return CORD_ERR_IO;
    }
}

int32_t PosixSerialTransport::drain_tx() noexcept {
    if (fd_ < 0) {
        return CORD_ERR_IO;
    }
    for (;;) {
        const int rc = tcdrain(fd_);
        if (rc == 0) {
            return CORD_OK;
        }
        const int err = errno;
        if (err == EINTR) {
            continue;
        }
        if (err == ENOTTY || err == EINVAL || err == EOPNOTSUPP || err == ENOSYS) {
            return CORD_OK;
        }
        return CORD_ERR_IO;
    }
}

int32_t PosixSerialTransport::flush_rx() noexcept {
    if (fd_ < 0) {
        return CORD_ERR_IO;
    }
    if (tcflush(fd_, TCIFLUSH) == 0) {
        return CORD_OK;
    }
    const int err = errno;
    if (err == ENOTTY || err == EINVAL || err == EOPNOTSUPP || err == ENOSYS) {
        return CORD_OK;
    }
    return CORD_ERR_IO;
}

std::unique_ptr<ISerialTransport> make_posix_serial_transport() noexcept {
    return std::unique_ptr<ISerialTransport>(new (std::nothrow) PosixSerialTransport());
}

}  // namespace cord::bus
