#pragma once

// CordOS L2 CAN 总线族通用抽象基类（CanBusBase）与传输层接口（ICanTransport）。
// 职责：将 CAN 族通用的双线程调度、CAN ID 路由分发、帧间节流、错误帧 5 态健康映射、
// 无锁非阻塞事务池、quiesce_tx 与 <cord/hal/bus.h> 纯 C ABI 桥接沉淀到基类；
// 具体物理传输（socketcan / slcan / USB-CAN 等）仅实现 ICanTransport。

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

/* 传输层单次接收产出（区分数据帧与错误帧诊断） */
struct CanRxPacket {
    cord_hal_frame_t frame{};
    bool is_error_frame = false;
    bool has_state_change = false; /* 仅当错误帧携带 BUSOFF/RESTARTED/CRTL 状态位时置 true */
    uint32_t error_bus_state = CORD_HAL_BUS_STATE_ERROR_ACTIVE;
    uint32_t rxq_overflow_delta = 0u;
};

/* CAN 物理传输抽象接口（子类仅负责帧级 IO 与链路状态探测，不含线程编排） */
class ICanTransport {
public:
    virtual ~ICanTransport() = default;

    [[nodiscard]] virtual int32_t open(const CanBusConfig& cfg, std::string* startup_diag) noexcept = 0;
    virtual void close() noexcept = 0;
    /* 唤醒阻塞中的 recv_frame，确保 stop() 可在毫秒内退出。 */
    virtual void wake_rx() noexcept = 0;

    /* 阻塞最多 timeout_ms 接收一帧：成功返 CORD_OK，超时/被中断返 CORD_ERR_AGAIN，断链返 CORD_ERR_IO。 */
    [[nodiscard]] virtual int32_t recv_frame(CanRxPacket& out_pkt, uint32_t timeout_ms) noexcept = 0;
    [[nodiscard]] virtual int32_t send_frame(const cord_hal_frame_t& frame) noexcept = 0;
};

/* CAN 总线族通用实现（CORD_HAL_BUS_ASYNC_DUAL） */
class CanBusBase final {
public:
    /* ── 1. 生命周期 ── */
    CanBusBase(const CanBusConfig& cfg, std::unique_ptr<ICanTransport> transport) noexcept;
    ~CanBusBase() noexcept;

    CanBusBase(const CanBusBase&) = delete;
    CanBusBase& operator=(const CanBusBase&) = delete;
    CanBusBase(CanBusBase&&) = delete;
    CanBusBase& operator=(CanBusBase&&) = delete;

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

    /* ── 3. 测试单步钩子（生产路径不调用，与线程体共用同一处理逻辑） ── */
    [[nodiscard]] int32_t pump_rx_once(uint32_t timeout_ms) noexcept;
    [[nodiscard]] int32_t pump_tx_once() noexcept;

private:
    struct alignas(64) RxDeviceState {
        uint32_t rx_seq = 0u; /* 仅 RX 线程读写 */
    };
    struct alignas(64) TxDeviceState {
        uint32_t last_tx_seq = 0u; /* 仅 TX 线程读写 */
        uint32_t disable_seq = 0u; /* 仅 TX 线程读写 */
    };

    static void* rx_thread_entry(void* arg) noexcept;
    static void* tx_thread_entry(void* arg) noexcept;

    void rx_loop() noexcept;
    void tx_loop() noexcept;
    int32_t handle_rx_packet(const CanRxPacket& pkt) noexcept;
    int32_t dispatch_tx_cycle() noexcept;
    void dispatch_device_tx_mailboxes() noexcept;
    void dispatch_pending_txn() noexcept;
    void enforce_min_frame_gap(uint64_t now_mono_ns) noexcept;
    void record_startup_diag(const std::string& text) noexcept;

    CanBusConfig cfg_{};
    std::unique_ptr<ICanTransport> transport_;

    /* 仅 start() 前由主线程写入，运行期 RX/TX 线程严格只读 */
    std::vector<BusDeviceBind> device_binds_{};
    /* RX/TX 可变状态按缓存行独立存放，消除双核 1kHz 伪共享 */
    std::array<RxDeviceState, kMaxBusDevices> rx_states_{};
    std::array<TxDeviceState, kMaxBusDevices> tx_states_{};

    TxnPool txn_pool_{};

    pthread_t rx_thread_{};
    pthread_t tx_thread_{};
    bool configured_ = false;
    bool rx_thread_started_ = false;
    bool tx_thread_started_ = false;

    /* 写: 控制面 start/stop/quiesce_tx; 读: RX/TX 线程; 同步: barrier release/acquire */
    alignas(64) uint32_t running_ = 0u;
    alignas(64) uint32_t tx_quiesced_ = 0u;

    /* 写: RX 线程; 读: get_diag; 同步: barrier release/acquire */
    alignas(64) uint32_t bus_state_ = CORD_HAL_BUS_STATE_STOPPED;
    alignas(64) uint32_t rx_heartbeat_ = 0u;
    alignas(64) uint64_t rx_frames_ = 0u;
    alignas(64) uint64_t rx_errors_ = 0u;
    alignas(64) uint32_t dropped_frames_ = 0u;

    /* 写: TX 线程; 读: get_diag; 同步: barrier release/acquire */
    alignas(64) uint32_t tx_heartbeat_ = 0u;
    alignas(64) uint64_t tx_frames_ = 0u;
    alignas(64) uint64_t tx_errors_ = 0u;
    uint64_t last_tx_mono_ns_ = 0u; /* 仅 TX 线程私有 */

    mutable std::mutex diag_mutex_{};
    std::string startup_diag_{};
};

/* SocketCAN 传输后端工厂与纯 C ABI 总线函数表入口 */
[[nodiscard]] std::unique_ptr<ICanTransport> make_socketcan_transport() noexcept;
[[nodiscard]] const cord_hal_bus_ops_t* socketcan_bus_ops() noexcept;

}  // namespace cord::bus
