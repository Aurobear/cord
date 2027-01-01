#pragma once

// CordOS L2 Serial 总线族通用抽象基类（SerialBusBase）与传输层接口（ISerialTransport）。
// 职责：同时承载全双工双线程（ASYNC_DUAL）与半双工单 IO 线程停等轮询（ASYNC_HALF_DUPLEX），
// 统一实现有界环形发送背压、基于真实刷出字节游标的安全回执确认、无锁非阻塞事务池、
// quiesce_tx 与 <cord/hal/bus.h> 纯 C ABI 桥接。

#include "cord/bus/bus_types.hpp"
#include "cord/bus/mailbox.hpp"
#include "cord/bus/txn_pool.hpp"

#include <cord/hal/bus.h>

#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <pthread.h>
#include <string>
#include <vector>

namespace cord::bus {

/* 串口物理传输抽象接口（POSIX termios / USB-RS485 / PTY / 测试桩统一实现此接口） */
class ISerialTransport {
public:
    virtual ~ISerialTransport() = default;

    [[nodiscard]] virtual int32_t open(const SerialBusConfig& cfg, std::string* startup_diag) noexcept = 0;
    virtual void close() noexcept = 0;
    /* 唤醒阻塞中的 read_bytes，确保 stop() 立即退出。 */
    virtual void wake_io() noexcept = 0;

    /* 阻塞最多 timeout_ms 读取字节块：>0 字节返 CORD_OK，超时返 CORD_ERR_AGAIN，拔线/POLLHUP/EIO 返
     * CORD_ERR_IO。 */
    [[nodiscard]] virtual int32_t read_bytes(uint8_t* buf, uint32_t cap_bytes, uint32_t timeout_ms,
                                             uint32_t& out_read_bytes) noexcept = 0;
    /* 写出字节块（支持部分写并返回实际写入字节数）；硬件断链返 CORD_ERR_IO。 */
    [[nodiscard]] virtual int32_t write_bytes(const uint8_t* buf, uint32_t len_bytes,
                                              uint32_t& out_written_bytes) noexcept = 0;
    /* 等待发送移位寄存器冲刷完成（RS-485 半双工切收前调用）。 */
    [[nodiscard]] virtual int32_t drain_tx() noexcept = 0;
    /* 排空接收 FIFO 残留字节（RS-485 半双工发帧前调用，防止上一从站晚到包/回显污染下一从站）。 */
    [[nodiscard]] virtual int32_t flush_rx() noexcept { return CORD_OK; }
};

/* Serial 总线族通用实现（支持 ASYNC_DUAL 与 ASYNC_HALF_DUPLEX） */
class SerialBusBase final {
public:
    static constexpr uint32_t kMaxChunkBytes = 64u;
    static constexpr uint32_t kMaxBacklogCapBytes = 4096u;
    static constexpr uint32_t kMaxPendingReceipts = 64u;

    /* ── 1. 生命周期 ── */
    SerialBusBase(const SerialBusConfig& cfg, std::unique_ptr<ISerialTransport> transport) noexcept;
    ~SerialBusBase() noexcept;

    SerialBusBase(const SerialBusBase&) = delete;
    SerialBusBase& operator=(const SerialBusBase&) = delete;
    SerialBusBase(SerialBusBase&&) = delete;
    SerialBusBase& operator=(SerialBusBase&&) = delete;

    [[nodiscard]] int32_t attach(const BusDeviceBind& bind) noexcept;
    [[nodiscard]] int32_t configure(cord_hal_pdo_map_t* out_pdo_map) noexcept;
    [[nodiscard]] int32_t start() noexcept;
    [[nodiscard]] int32_t quiesce_tx() noexcept;
    void stop() noexcept;

    /* ── 2. 非阻塞事务与诊断 ── */
    [[nodiscard]] int32_t submit_req(const BusTxnReq& req, uint32_t& out_req_id) noexcept;
    [[nodiscard]] int32_t poll_req(uint32_t req_id, BusTxnResp& out_resp) noexcept;
    [[nodiscard]] int32_t get_diag(cord_hal_bus_diag_t& out_diag) const noexcept;
    [[nodiscard]] int32_t collect_startup_diag(char* out_buf, uint32_t buf_cap) const noexcept;

    /* ── 3. 测试单步钩子（生产路径不调用） ── */
    [[nodiscard]] int32_t pump_rx_once(uint32_t timeout_ms) noexcept;
    [[nodiscard]] int32_t pump_tx_once() noexcept;
    [[nodiscard]] int32_t pump_half_duplex_once() noexcept;
    [[nodiscard]] uint32_t tx_backlog_bytes() const noexcept;

private:
    struct alignas(64) RxDeviceState {
        uint32_t rx_seq = 0u; /* 仅 RX 线程或半双工唯一 io_thread 读写 */
    };
    struct alignas(64) TxDeviceState {
        uint32_t last_tx_seq = 0u;       /* 仅 TX 线程或半双工唯一 io_thread 读写 */
        uint32_t disable_seq = 0u;       /* 仅 TX 线程或半双工唯一 io_thread 读写 */
        uint64_t next_poll_mono_ns = 0u; /* 仅半双工唯一 io_thread 读写 */
    };
    /* 延迟回执项：仅当对应字节全部从内核 write() 刷出后才推进 tx_disable_seq 与 txn 完成 */
    struct PendingFlushReceipt {
        uint64_t end_byte_offset = 0u;
        uint32_t device_idx = 0u;
        uint32_t mode_hint = 0u;
        uint32_t is_disable = 0u;
        uint32_t txn_req_id = 0u; /* 非 0 表示事务帧，0 表示设备帧 */
    };

    static void* rx_thread_entry(void* arg) noexcept;
    static void* tx_thread_entry(void* arg) noexcept;
    static void* half_duplex_thread_entry(void* arg) noexcept;

    void rx_loop() noexcept;
    void tx_loop() noexcept;
    void half_duplex_loop() noexcept;

    void enqueue_full_duplex_txns() noexcept;
    void enqueue_full_duplex_devices() noexcept;
    int32_t enqueue_tx_bytes(const uint8_t* data, uint32_t len_bytes) noexcept;
    int32_t flush_tx_backlog() noexcept;
    void settle_flushed_receipts() noexcept;
    void fail_pending_txns(int32_t err_code) noexcept;
    void reset_tx_backlog() noexcept;

    int32_t write_half_duplex_frame(const uint8_t* data, uint32_t len_bytes, uint32_t timeout_ms) noexcept;
    int32_t read_half_duplex_reply(uint8_t* out_buf, uint32_t cap_bytes, uint32_t first_byte_timeout_ms,
                                   uint32_t& out_len) noexcept;
    void process_half_duplex_txn() noexcept;
    int32_t poll_half_duplex_device(std::size_t idx, uint64_t now_mono_ns) noexcept;
    void record_startup_diag(const std::string& text) noexcept;

    SerialBusConfig cfg_{};
    std::unique_ptr<ISerialTransport> transport_;

    /* 仅 start() 前挂载；运行期严格只读 */
    std::vector<BusDeviceBind> device_binds_{};
    std::array<RxDeviceState, kMaxBusDevices> rx_states_{};
    std::array<TxDeviceState, kMaxBusDevices> tx_states_{};

    /* 固定容量 TX 积压环与延迟回执环（仅 TX 线程或半双工唯一 io_thread 独占，零运行期扩容） */
    std::vector<uint8_t> tx_backlog_{};
    uint32_t tx_backlog_head_ = 0u;
    uint32_t tx_backlog_size_ = 0u;
    uint32_t tx_backlog_cap_ = 512u;
    uint64_t enqueued_total_bytes_ = 0u;
    uint64_t flushed_total_bytes_ = 0u;
    std::array<PendingFlushReceipt, kMaxPendingReceipts> pending_receipts_{};
    uint32_t pending_receipt_head_ = 0u;
    uint32_t pending_receipt_count_ = 0u;

    TxnPool txn_pool_{};

    pthread_t io_thread_{};
    pthread_t rx_thread_{};
    bool configured_ = false;
    bool io_thread_started_ = false;
    bool rx_thread_started_ = false;

    /* 写: 控制面; 读: IO/RX 线程; 同步: barrier release/acquire */
    alignas(64) uint32_t running_ = 0u;
    alignas(64) uint32_t tx_quiesced_ = 0u;

    /* 写: RX/IO 线程; 读: get_diag; 同步: barrier release/acquire */
    alignas(64) uint32_t bus_state_ = CORD_HAL_BUS_STATE_STOPPED;
    alignas(64) uint32_t rx_heartbeat_ = 0u;
    alignas(64) uint64_t rx_frames_ = 0u;
    alignas(64) uint64_t rx_errors_ = 0u;
    alignas(64) uint32_t dropped_frames_ = 0u;

    /* 写: TX/IO 线程; 读: get_diag; 同步: barrier release/acquire */
    alignas(64) uint32_t tx_heartbeat_ = 0u;
    alignas(64) uint64_t tx_frames_ = 0u;
    alignas(64) uint64_t tx_errors_ = 0u;
    alignas(64) uint32_t backlog_bytes_snapshot_ = 0u;

    mutable std::mutex diag_mutex_{};
    std::string startup_diag_{};
};

/* POSIX 串口传输后端工厂与纯 C ABI 总线函数表入口 */
[[nodiscard]] std::unique_ptr<ISerialTransport> make_posix_serial_transport() noexcept;
[[nodiscard]] const cord_hal_bus_ops_t* posix_serial_bus_ops() noexcept;

}  // namespace cord::bus
