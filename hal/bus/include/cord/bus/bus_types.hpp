#pragma once

// CordOS L2 物理总线层通用配置、设备绑定与非阻塞事务数据结构。
// 职责：定义 CAN / Serial / EtherCAT 三族总线共享的纯定长 POD 配置模型、邮箱挂载绑定与事务载荷，
// 跨 .so 插件边界严禁传递 STL 容器，严格单向依赖 <cord/*.h> 与 <cord/hal/{bus,driver}.h>。

#include <cord/error.h>
#include <cord/hal/bus.h>
#include <cord/hal/driver.h>

#include <cstddef>
#include <cstdint>

namespace cord::bus {

inline constexpr uint32_t kMaxBusNameBytes = 32u;
inline constexpr uint32_t kMaxDevPathBytes = 64u;
inline constexpr uint32_t kMaxBusDevices = 64u;
inline constexpr uint32_t kMaxTxnPayloadBytes = 64u;
inline constexpr uint32_t kMaxPdoEntries = 512u;
inline constexpr uint32_t kMaxStartupSdos = 128u;
inline constexpr uint32_t kMaxEcSlaves = 64u;
inline constexpr uint32_t kMaxEcSyncManagers = 4u;

/* CAN 帧标志位（与 cord_hal_frame_t.flags 对应） */
inline constexpr uint32_t kCanFrameFlagEff = (1u << 0);
inline constexpr uint32_t kCanFrameFlagBrs = (1u << 1);
inline constexpr uint32_t kCanFrameFlagFd = (1u << 2);

/* ---------- 线程调度与亲和性配置 ---------- */

struct ThreadConfig {
    int32_t cpu_core = -1;   /* 绑核编号，<0 表示不绑核 */
    int32_t rt_priority = 0; /* SCHED_FIFO 优先级（1..99），0 表示 SCHED_OTHER */
    uint32_t stack_prefault_bytes = 64u * 1024u;
    uint32_t enable_mlockall = 0u; /* 非 0 时启动期尝试 mlockall */
};

/* ---------- 通用非阻塞参数/SDO 事务模型（跨 .so 纯 POD，无 STL） ---------- */

enum class TxnOp : uint32_t {
    kRead = 0u,
    kWrite = 1u,
    kRawFrame = 2u,
};

enum class TxnStatus : uint32_t {
    kPending = 0u,
    kCompleted = 1u,
    kFailed = 2u,
    kTimedOut = 3u,
};

struct BusTxnReq {
    uint32_t struct_size = sizeof(BusTxnReq);
    TxnOp op = TxnOp::kRead;
    uint32_t device_index = 0u;
    uint16_t slave_alias = 0u;
    uint16_t slave_position = 0u;
    uint32_t can_id = 0u;
    uint16_t sdo_index = 0u;
    uint8_t sdo_subindex = 0u;
    uint8_t complete_access = 0u;
    uint32_t timeout_ms = 500u;
    uint32_t data_bytes = 0u;
    uint8_t data[kMaxTxnPayloadBytes]{};
};

struct BusTxnResp {
    uint32_t struct_size = sizeof(BusTxnResp);
    TxnStatus status = TxnStatus::kPending;
    int32_t err_code = CORD_OK;
    uint32_t abort_code = 0u;
    uint32_t data_bytes = 0u;
    uint8_t data[kMaxTxnPayloadBytes]{};
};

/* ---------- 设备通道绑定（attach 载荷，纯数据与观察者指针，无驱动反向回调） ---------- */

class DevRxMailbox;
class DevTxMailbox;

struct BusDeviceBind {
    uint32_t struct_size = sizeof(BusDeviceBind);
    uint32_t device_index = 0u;
    /* CAN 路由键 */
    uint32_t can_rx_id = 0u;
    uint32_t can_rx_mask = 0xFFFFFFFFu;
    uint32_t can_tx_id = 0u;
    /* 串口半双工设备地址与单次轮询超时 */
    uint32_t serial_addr = 0u;
    uint32_t serial_poll_period_ms = 20u;
    uint32_t serial_resp_timeout_ms = 15u;
    /* EtherCAT 过程数据切片（用于纯 C ABI 插件经邮箱同步 PDO 切片） */
    uint32_t ec_rx_pdo_offset_bytes = 0u;
    uint32_t ec_rx_pdo_bytes = 0u;
    uint32_t ec_tx_pdo_offset_bytes = 0u;
    uint32_t ec_tx_pdo_bytes = 0u;
    /* 可选输出：EtherCAT start() 激活后写入内核 domain 基址，供同进程直访零拷贝 */
    uint8_t** ec_domain_data_out = nullptr;
    /* 邮箱与无锁回执观察者指针（生命周期由调用方保证覆盖 stop() 之前） */
    DevRxMailbox* rx_mailbox = nullptr;
    DevTxMailbox* tx_mailbox = nullptr;
    /* 供总线线程发布实发回执的原子目标字，经 <cord/barrier.h> 写入 */
    uint32_t* actual_sent_mode_out = nullptr;
    uint32_t* tx_disable_seq_out = nullptr;
    uint32_t* rx_seq_out = nullptr;
};

/* ---------- CAN 族配置 ---------- */

struct CanBusConfig {
    uint32_t struct_size = sizeof(CanBusConfig);
    char bus_name[kMaxBusNameBytes]{};
    char ifname[kMaxDevPathBytes]{};
    uint32_t bitrate_bps = 1000000u;
    uint32_t data_bitrate_bps = 0u; /* >0 表示 CAN-FD 数据段速率 */
    uint32_t can_fd = 0u;
    uint32_t cycle_us = 1000u;
    uint32_t min_frame_gap_us = 0u;
    uint32_t rx_poll_timeout_ms = 20u;
    ThreadConfig tx_thread{};
    ThreadConfig rx_thread{};
    /* 仅用于离线确定性测试注入预建 fd（-1 表示按 ifname 打开真实 AF_CAN） */
    int32_t injected_fd = -1;
};

/* ---------- Serial 族配置 ---------- */

enum class SerialDuplexMode : uint32_t {
    kFullDuplex = CORD_HAL_BUS_ASYNC_DUAL,
    kHalfDuplex = CORD_HAL_BUS_ASYNC_HALF_DUPLEX,
};

enum class SerialParity : uint32_t {
    kNone = 0u,
    kOdd = 1u,
    kEven = 2u,
};

struct SerialBusConfig {
    uint32_t struct_size = sizeof(SerialBusConfig);
    char bus_name[kMaxBusNameBytes]{};
    char device_path[kMaxDevPathBytes]{};
    SerialDuplexMode duplex_mode = SerialDuplexMode::kFullDuplex;
    uint32_t baudrate_bps = 115200u;
    uint8_t data_bits = 8u;
    uint8_t stop_bits = 1u;
    SerialParity parity = SerialParity::kNone;
    uint32_t enable_rs485_ioctl = 0u;
    /* Linux TIOCSRS485 内核结构体原生单位为毫秒，严禁以微秒伪装精度 */
    uint32_t rs485_delay_rts_before_ms = 0u;
    uint32_t rs485_delay_rts_after_ms = 0u;
    uint32_t turnaround_delay_us = 200u;
    uint32_t inter_byte_timeout_us = 1000u; /* 半双工帧尾静默判定窗口（微秒） */
    uint32_t cycle_us = 2000u;
    uint32_t rx_poll_timeout_ms = 20u;
    uint32_t tx_backlog_cap_bytes = 512u;
    ThreadConfig io_thread{}; /* 半双工唯一 IO 线程，或全双工 TX 周期线程 */
    ThreadConfig rx_thread{}; /* 仅全双工使用 */
};

/* ---------- EtherCAT 族配置与 PDO 映射条目（跨 .so 纯 POD，无 STL） ---------- */

struct EcPdoEntrySpec {
    uint16_t slave_alias = 0u;
    uint16_t slave_position = 0u;
    uint32_t vendor_id = 0u;
    uint32_t product_code = 0u;
    uint16_t pdo_index = 0u;
    uint16_t entry_index = 0u;
    uint8_t entry_subindex = 0u;
    uint8_t bit_len = 0u;
    uint8_t sm_index = 0u;
    uint8_t is_tx_pdo = 0u; /* 0 = RxPDO (主站写从站), 1 = TxPDO (主站读从站) */
};

struct EcPdoMapEntry {
    uint16_t slave_position = 0u;
    uint16_t entry_index = 0u;
    uint8_t entry_subindex = 0u;
    uint8_t bit_len = 0u;
    uint8_t bit_position = 0u;
    uint8_t is_tx_pdo = 0u;
    uint32_t byte_offset = 0u;
};

struct EcStartupSdoSpec {
    uint16_t slave_alias = 0u;
    uint16_t slave_position = 0u;
    uint16_t index = 0u;
    uint8_t subindex = 0u;
    uint8_t complete_access = 0u;
    uint8_t data_bytes = 0u;
    uint8_t reserved[3]{};
    uint8_t data[8]{};
};

struct EcSlaveSpec {
    uint16_t alias = 0u;
    uint16_t position = 0u;
    uint32_t vendor_id = 0u;
    uint32_t product_code = 0u;
    uint16_t dc_assign_activate = 0u;
    uint16_t watchdog_divider = 2498u;   /* 默认 ~100us 基频 (2498 * 40ns) */
    uint16_t watchdog_intervals = 1000u; /* 默认 ~100ms SM 看门狗超时 */
    uint8_t sm2_watchdog_enable = 1u;    /* 非 0 时调用 ecrt_slave_config_watchdog 下发 */
    uint8_t reserved_pad = 0u;
    uint32_t dc_sync0_cycle_ns = 0u;
    int32_t dc_sync0_shift_ns = 0;
    uint32_t dc_sync1_cycle_ns = 0u;
    int32_t dc_sync1_shift_ns = 0;
};

struct EcBusConfig {
    uint32_t struct_size = sizeof(EcBusConfig);
    char bus_name[kMaxBusNameBytes]{};
    uint32_t master_index = 0u;
    uint32_t cycle_us = 1000u;
    uint32_t dc_enabled = 1u;
    uint32_t wkc_fault_cycles = 3u;
    uint32_t hw_watchdog_verified_by_config = 0u; /* 仅当物理台架实测过停发看门狗时置 1 */
    uint32_t slave_count = 0u;
    const EcSlaveSpec* slaves = nullptr;
    uint32_t pdo_entry_count = 0u;
    const EcPdoEntrySpec* pdo_entries = nullptr;
    uint32_t startup_sdo_count = 0u;
    const EcStartupSdoSpec* startup_sdos = nullptr;
};

/* ---------- 公共工具：定长 C 字符串安全拷贝 ---------- */

template <std::size_t N>
inline void copy_cstr(char (&dst)[N], const char* src) noexcept {
    static_assert(N > 0u, "destination buffer must be non-empty");
    for (std::size_t i = 0u; i < N; ++i) {
        dst[i] = '\0';
    }
    if (src == nullptr) {
        return;
    }
    std::size_t idx = 0u;
    while (idx + 1u < N && src[idx] != '\0') {
        dst[idx] = src[idx];
        ++idx;
    }
    dst[idx] = '\0';
}

}  // namespace cord::bus
