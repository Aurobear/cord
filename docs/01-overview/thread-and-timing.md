# 全系统线程模型、核隔离与时间域契约

> 唯一职责：定义 CordOS 进程与线程的 CPU 核隔离划分、调度策略、跨线程无锁通信边界、信号安全边界，以及全栈唯一单调时间域契约。
> 具体通道并发协议见 [libcord ABI 契约](../02-contracts/libcord-abi.md)；热路径编码红线见 [实时与安全编码规范](../04-standards/realtime-and-safety.md)。

![CordOS 线程模型、核隔离与无锁数据流图](images/thread-and-dataflow.svg)

---

## 1. 两类 CPU 分区硬边界（`deploy.yaml` `INV-12` 强检）

| 分区 | 配置字段 | 允许运行的线程与中断 | 调度与内存硬化 | 严禁落入 |
| :--- | :--- | :--- | :--- | :--- |
| **实时隔离核（Isolated CPUs）** | `cpu_layout.isolated_cpus` | `cord-hald` 每域 `MasterLoop`（1kHz）、同步 EC 周期与网卡 IRQ、`socketcan` RT RX/TX 与 CAN IRQ、1kHz 上层运控主线程 | `SCHED_FIFO`（优先级 88–95）、启动期 `mlockall(MCL_CURRENT \| MCL_FUTURE)` + 栈预触碰；EC 网卡关闭 GRO/LRO/TSO/EEE/中断合并 | `cord-linkd`（含 Tokio worker）、`cord-periphd`、`cord-record`、`cord-ros2d`、感知进程、`ControlServiceHost`、同步日志刷盘、普通 OS 杂务 |
| **杂务非隔离核（Housekeeping CPUs）** | `cpu_layout.housekeeping_cpus` | `ControlServiceHost`（RPC/标定落盘/日志导出）、`cord-periphd`、`cord-linkd`、`cord-record`、`cord-simd`、`cord-ros2d`、相机/雷达采集、`cordctl` | `SCHED_OTHER`（`cord-ros2d` 另加 `nice(+5)` 与 `MemoryMax`）；与 `isolated_cpus` 交集必须为空 | 与 `isolated_cpus` 共享核号或共享 EC 物理网卡 |

---

## 2. 核心进程内部线程拓扑与共享边界

| 进程 | 线程角色 | 核与优先级 | 独占状态 | 跨线程交互唯一通道 |
| :--- | :--- | :--- | :--- | :--- |
| **`cord-hald`** | `MasterLoop`（每 `HalDomain` 1 条） | 隔离核 `SCHED_FIFO 95` | 所属域 `SafetyCage`、`Transform`、零偏表、同步 EC PDO 缓冲 | 读 `DevRxMailbox` / `AppCmdPDI` / `HalCtrlQueue`；写 `DevTxMailbox` / `StatePDI` / `FaultJournal` / 安全页自身 Domain 槽（全程零互斥锁） |
| **`cord-hald`** | 异步总线 `rx_thread` / `tx_thread`（CAN / 全双工串口） | 隔离核 `SCHED_FIFO 88–91` | `rx_thread` 独占 `driver.rx_ctx`；`tx_thread` 独占 `driver.tx_ctx` | 经 4 槽无锁环 `DevRxMailbox` / `DevTxMailbox` 与回执字 `actual_sent_mode` / `tx_disable_seq` 同 `MasterLoop` 交互（用 `<cord/barrier.h>`，禁互斥锁） |
| **`cord-hald`** | `ControlServiceHost`（每进程 1 条） | 非隔离核 `SCHED_OTHER` | 8 槽 `SVC_RING`（槽 0 专留安全急停）、128 槽去重环、标定盘 5 步原子写、日志落盘 | 经每域 16 槽 SPSC `HalCtrlQueue` 向 `MasterLoop` 投递定长二进制请求；轮询每域独立无锁 SPSC `FaultJournal` 环拉取故障事件 |
| **`cord-hald`** | 槽 `0` 急停独立监控线程（M2，或 `MasterLoop` 固定非阻塞检查） | 隔离核最高优先级 `SCHED_FIFO`（或 `MasterLoop` 内固定步骤） | 仅消费 `SVC_RING` 槽 `0` 的 `CORD_SVC_F_EMERGENCY_SLOT` 急停/失能请求 | 直接无锁置位 `MasterLoop` 急停/安全降级标志；**不得排在可能执行 `fsync`/SDO 的单线程慢 handler 后面**；慢控制面 handler 禁长阻塞并带每槽超时回收 |
| **`cord-periphd`** | 每条半双工串口 1 条 `io_thread` + 控制面线程 | 非隔离核 `SCHED_OTHER` | `io_thread` 独占串口 fd 与无回读电源轨/IO 影子态 | 数据面单向写 `SNAPSHOT_RING`；控制面独占 `cord/sys/periph/rpc` |
| **`cord-linkd`** | `CTRL` 导出/导入线程、`BULK` 导出线程、`zenoh-c` Tokio workers | 非隔离核 `SCHED_OTHER`（`z_open()` 后自检 `/proc/self/task/*/status`） | Zenoh 双 Session（`:7447` / `:7448`）与去重序列表 | `BLOB_POOL` 跨线程 `acquire_next` + Tokio `on_drop` `release` 由句柄私有 `pthread_mutex_t` + `local_gen` ABA 防护保护 |
| **`cord-record`** | Reader 线程 + 后台压缩落盘线程 | 非隔离核 `SCHED_OTHER` | 64MB 预分配内存 SPSC 环 + `F_OFD_SETLK` 活跃分片锁 | Reader 线程无锁读 `SNAPSHOT_RING` / `BLOB_POOL` 写入内存 SPSC；写盘线程异步压缩写 MCAP |

---

## 3. 信号安全边界（Async-Signal-Safety）

- 所有守护进程在 `SIGINT` / `SIGTERM` 信号处理函数内**只允许执行异步信号安全操作**：置 `volatile sig_atomic_t` 停机标志或向自建 `eventfd` / `pipe` 写入 1 字节唤醒主控停机协程；
- **严禁**在信号处理函数内调用日志格式化、`malloc`/`free`、`pthread_mutex_lock`、`munmap` 或任何阻塞文件 I/O（防重入死锁与触发 RT 超时停机）；
- 收到停机信号后，由非 RT 协调路径发起标准**三段式静默排空**（停准入 → 结算在途失能帧与租约 → DAG 逆序释放）。

---

## 4. 全栈时间域契约

1. **唯一实时单调时钟**：Linux 侧所有超时、周期节拍、看门狗与 `stamp_mono_ns` 唯一绑定 **`CLOCK_MONOTONIC`**（通过 `cord_now_mono_ns()` 获取），与 `clock_nanosleep(TIMER_ABSTIME)` 及 `futex` 超时域严格同源；**严禁**使用 `CLOCK_REALTIME`（NTP / PTP 校时跳变会导致看门狗误触发或永不超时）。
2. **仅审计元数据允许墙钟**：`calibration.json` 的 `updated_at_utc`、日志前缀日期与 MCAP 文件名可使用 `CLOCK_REALTIME`（UTC），但不得参与任何控制或看门狗算术。
3. **跨核与跨板禁止直接相减时间戳**：
   - 不同板卡或 Linux↔RTOS 两端的 `CLOCK_MONOTONIC` 开机起点不同，直接做 `local_now - remote_stamp_ns` 必然产生大偏差或无符号下溢；
   - **唯一合法判活法**：在消费端记录对方单调 `heartbeat` 或 `write_seq` 最近一次变化时的**本机单调时刻**，再与本机 `cord_now_mono_ns()` 求差；
   - 跨板相对起播（如 `cord_action_chunk_hdr_t`）统一传输 `start_offset_us` 相对偏移，收端叠加本机 `rx_mono_ns` 换算；跨板延迟压测（`S3_XBOARD_HOL`）强制测单时钟 `RTT / 2`。
4. **仿真锁步时间注入**：`MockBackend` 单测与 `SimBridgeBackend` `lockstep` 模式下，所有看门狗与 `hal/core/safety/safety_interlock.h` 安全页心跳判活统一读取注入的 `cord_clock_t->now_mono_ns(ctx)`（`libcord` 的 `cord_safety_read()` 保持无状态纯原读，确保 CI 在慢容器中 100% 确定性通过，绝不按真墙钟误报 `ESTOP`，严禁写死真墙钟 `sleep()`）。
