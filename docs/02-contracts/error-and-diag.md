# 全栈错误码、严重度分级与结构化诊断规范

> 唯一职责：锁定 CordOS 两层错误码体系（`libcord` 负返回码 + 平台分层 32 位故障码）、四级严重度与状态机联动规则、厂商错误原码查表边界，以及热路径无锁日志与 `diag --json` 统一诊断口径。
> `libcord` C11 负返回码区间定义于 [libcord ABI 契约](libcord-abi.md#11-类-linux-的-6-条-abi-演进铁律we-do-not-break-userspace)；`SafetyCage` 故障处理路径见 [SafetyCage 契约](../03-modules/hal/safety-cage.md)。

---

## 1. 三层错误表达的分工（绝不混用）

| 层次 | 前缀与类型 | 适用场景 | 消费约定 |
| :--- | :--- | :--- | :--- |
| **1. API 同步返回码（`cord_err_t`）** | **`CORD_ERR_*`**（`int32_t` 负整数，`0`=`CORD_OK`，`-1..-299` 永久冻结） | 函数调用是否完成：参数非法、超时、队列满、ABI/哈希不匹配、对端死亡 | 所有返回 `cord_err_t` 的接口强制标 `CORD_NODISCARD`，调用方必须检查 |
| **2. 运行时故障码（`cord_fault_code_t`）** | **`CORD_FAULT_*`**（`uint32_t` 紧凑结构化码，`0` 无故障） | 写入 `cord_joint_state_t.fault_code`、`FaultJournal`、`cord/sys/safety/state` 与诊断输出 | 与 `vendor_error`（驱动器原始错误码，如 CiA402 `0x603F`）分离存储，不覆盖原码 |
| **3. 独立感知进程错误（`cord_dev_err_t`）** | **`CORD_DEV_ERR_*`**（`int32_t` 二分枚举：`TRANSIENT` / `CONFIG`） | 相机/雷达/触觉等独立感知进程内部公共节点 ↔ 厂商后端边界 | 仅区分“可重连瞬态故障（进 `FAULT` 重连）”与“配置非法（非 0 退出）”，不穿透至 `libcord` |

### `cord_err_t` 永久负返回码速查总表（与 `base/contracts/abi_slots.json` 闭锁）

| 区间 | 常量与数值 | 触发语义 |
| :--- | :--- | :--- |
| **成功** | `CORD_OK = 0` | 操作完成 |
| **通用/系统 (`-1..-99`)** | `CORD_ERR_INVAL (-1)` · `NOMEM (-2)` · `NOENT (-3)` · `PERM (-4)` · `IO (-5)` · `UNSUPPORTED (-6)` · `RANGE (-7)` | 参数/大小/权限/系统调用/未实现操作（如可选插件指针 `NULL` 或 RT 通道调 `wait`） |
| **并发/会话 (`-100..-199`)** | `CORD_ERR_BUSY (-101)` · `AGAIN (-102)` · `TIMEOUT (-103)` · `SESSION_CHANGED (-104)` · `POOL_EXHAUSTED (-105)` · `LEASE_EVICTED (-106)` · `PEER_DEAD (-107)` · `ACTIVE_LEASES (-108)` | 锁争用/10µs 自旋超时、无新帧、等待超时、旧 inode `superseded=1`、Blob 池满、租约被驱逐、服务端进程已死、未释放租约拒 `close` |
| **ABI/完整性 (`-200..-299`)** | `CORD_ERR_ABI_MISMATCH (-201)` · `INCOMPAT_FLAGS (-202)` · `LAYOUT_MISMATCH (-203)` · `SCHEMA_MISMATCH (-204)` · `CORRUPT (-205)` | 主版本/不兼容位/布局或结构指纹不匹配、CRC32C 或元数据损坏 |

---

## 2. 平台分层 32 位故障码编码规范（`cord_fault_code_t`）

统一按位段编码，既保证 32 位原子无锁传递，又可机械反解出归属子系统与严重度，且永不重编号：

```text
31    28 27        24 23          16 15                    0
+-------+------------+--------------+-----------------------+
|  SEV  |   SUBSYS   |    GROUP     |         CODE          |
| (4b)  |    (4b)    |     (8b)     |         (16b)         |
+-------+------------+--------------+-----------------------+
```

- **高 4 位 `SEV`（严重度，直接决定是否触发安全笼降级）**：
  - `0x1` (`INFO`)：状态里程碑/审计记录，仅入 `FaultJournal`，**不改 FSM、不置锁存**；
  - `0x2` (`WARNING`)：预警或非关键外设异常（RT 降级、温度预警、慢串口超时、可拆卸电池拔出），仅记诊断，**不改 FSM、不置 `CORD_DOM_F_FAULT_ACTIVE`/`ESTOP_ASSERTED`**；
  - `0x3` (`ERROR`)：可恢复运行故障（单轴过流/过速/慢漂跳闸、指令连续撞写、使能超时、`local` 域故障），锁存进 **`FAULT`** 态，须显式清错与五步原子恢复；
  - `0x4` (`FATAL`)：致命安全故障（关键总线断链、主 IMU 失联、硬件急停 `hw_estop`/`STO`、全局关键域心跳超时），无条件进无出边 **`ESTOP`** 终态。**例外口径**：`CORD_FAULT_RDT_CALIB_CORRUPT` 虽为 `FATAL` 级，但处理终态统一为启动阻断级永久锁死 **`DISABLED`** 锁存（不得自动回退出厂备份，不得进入 `HOLDING`/`RUN`），而非无出边 `ESTOP`。
- **次 4 位 `SUBSYS`（子系统归属，唯一码段）**：
  - `0x1` = `LIBCORD`（共享内存/租约/跨核通信异常）
  - `0x2` = `RDT`（配置/标定哈希/CRC 校验异常）
  - `0x3` = `BUS`（EtherCAT WKC/AL 态/DC、CAN、Serial 总线收发与心跳停摆）
  - `0x4` = `DRV`（设备协议解码、使能确认超时、驱动器报错）
  - `0x5` = `XFORM`（并联机构 FK/IK 奇异、超工作空间、未收敛）
  - `0x6` = `SAFETY`（`SystemFsm` / `AxisGuard` / `MechGroupGuard` / `WatchdogHub` / 多域联锁）
  - `0x7` = `PERIPH`（`cord-periphd` 电源板/BMS/IO Bank 异常）
  - `0x8` = `LINKD`（跨板断流、代理安全页 `PROXY_STALE`、CRC 校验失败、协议版本冲突）
  - `0x9` = `SIM`（`cord-simd` 锁步超时、仿真崩溃）
- **文本展示约定**：日志与 CLI 展示统一格式化为 `CORD-<SUBSYS>-<HEX8>`（如 `CORD-DRV-34010004`），人机共用同一码值，方便按故障码直接查表。

### 核心 `cord_fault_code_t`（`CORD_FAULT_*`）基准码表（按 `SEV|SUBSYS|GROUP|CODE` 编码，登记 `base/contracts/abi_slots.json`）

| 常量名 | 码值 (`hex`) | 级别 | 触发语义 |
| :--- | :---: | :---: | :--- |
| `CORD_FAULT_NONE` | `0x00000000` | — | 无故障 |
| `CORD_FAULT_RDT_CALIB_CORRUPT` | `0x42010001` | `FATAL` | `/var/lib/cord/calibration.json` CRC32C 或 `calibration_hash` 失败：**启动阻断级永久锁死 `DISABLED` 锁存**（不得自动回退出厂备份，不得进入 `HOLDING`/`RUN`；非无出边 `ESTOP`） |
| `CORD_FAULT_BUS_WKC_MISMATCH` | `0x43010001` | `FATAL` | 同步 EtherCAT WKC 连续超窗失配 |
| `CORD_FAULT_BUS_HEARTBEAT_LOST` | `0x43010002` | `FATAL` | 关键异步总线 `bus_heartbeat` 停摆 |
| `CORD_FAULT_BUS_PERIPH_STALE` | `0x23020001` | `WARNING` | 非关键外设慢串口/总线超时或 `cord-periphd` 进程失联（不连坐运控；主控须上报本告警并允许配置降级策略） |
| `CORD_FAULT_DRV_OFFLINE` | `0x34010001` | `ERROR` | 单从站断链超时（按 `offline_action` 可升 `0x44010001` `FATAL`） |
| `CORD_FAULT_DRV_ENABLE_TIMEOUT` | `0x34010002` | `ERROR` | 从站超过 `enable_confirm_timeout_ms` 未确认使能 |
| `CORD_FAULT_DRV_VENDOR_UNMAPPED` | `0x34010004` | `ERROR` | `vendor_error` 查静态厂商表未命中（保留原码，对应旧仓 `E2010304` 语义） |
| `CORD_FAULT_XFORM_SINGULARITY` | `0x35010001` | `ERROR` | 并联/肌腱 FK/IK 奇异、非有限或连续超工作空间 |
| `CORD_FAULT_SAFETY_AXIS_TRIP` | `0x36010001` | `ERROR` | 单轴力矩/速度/位置慢漂保护跳闸锁存 |
| `CORD_FAULT_SAFETY_CMD_STALE` | `0x36010002` | `ERROR` | `cmd_timeout_action == fault` 的执行器组指令断流或连续撞写 |
| `CORD_FAULT_SAFETY_HW_ESTOP` | `0x46010001` | `FATAL` | 硬件急停触点 `hw_estop_asserted` / `STO` 或全局急停联锁触发 |
| `CORD_FAULT_SAFETY_DOMAIN_LOST` | `0x46010002` | `FATAL` | `global_critical` 域心跳超时或连续 3 拍 `slot_busy` 防抖超限 |
| `CORD_FAULT_SAFETY_DEADLINE_WARN` | `0x26020001` | `WARNING` | 单拍耗时超过周期 75%（如 >750µs） |
| `CORD_FAULT_LINKD_PROXY_STALE` | `0x38010001` | `ERROR` | 跨板安全心跳断流，`CORD_SAFETY_F_PROXY_STALE` 置位 |
| `CORD_FAULT_SIM_LOCKSTEP_TIMEOUT` | `0x49010001` | `FATAL` | `cord-simd` 锁步握手超 500ms 挂死 |

### 厂商错误原码处理红线

1. **原码独立保存**：RT 主拍与驱动 `rx_decode` 只把驱动器原始错误码原样存入 `vendor_error`（`uint32_t`），**严禁在 RT 线程中查表或做字符串拼接**。
2. **仅真实原码查表**：以 CiA402 为例，仅在 `0x603F` 真实错误码非零时走 `lookup_vendor_error()` 查静态表；由 `statusword` 故障位兜底推得的默认码不查厂商表，避免误映射。
3. **未命中显式回退**：驱动表查不到该 `vendor_error` 时，平台故障码固定报 **`CORD_FAULT_DRV_VENDOR_UNMAPPED`**（`0x34010004`，`ERROR` 级），同时在诊断输出中完整保留 `vendor_error` 十六进制原码，绝不静默丢弃。

---

## 3. 日志与热路径观测红线

1. **唯一日志出口**：禁止业务代码散落裸 `printf`、`fprintf(stderr, ...)`、`std::cout`/`std::cerr`（CLI 工具 `cordctl` 的 stdout 正常结果输出除外）。
2. **RT 热路径禁同步格式化与落盘**：
   - 隔离核 `MasterLoop` 与总线 RX/TX 线程内严禁调用 `snprintf`/动态格式化/同步写文件；
   - 故障与状态变化写入固定容量的无锁 **`FaultJournal` 事件环**（只写定长结构体：时间戳 + `fault_code` + `device_id` + `vendor_error` + 2 个 `float` 现场值），由非 RT 核 `ControlServiceHost` 异步格式化落盘；
   - 事件环满时**丢弃新诊断事件并递增原子 `dropped` 计数**，严禁阻塞业务线程、严禁覆盖未读的首次根因事件（首错优先保留）。
3. **非 RT 周期日志限频**：非 RT 线程的循环体中，同一故障条件的重复日志必须限频（间隔 `>= 1s`）或仅在状态变化沿打印。

---

## 4. `diag --json` 最小结构化诊断契约

所有常驻守护进程（`cord-hald`、`cord-periphd`、`cord-linkd`）通过各自控制环的 `op=diag`（以及 `cordctl diag --json` 聚合输出）必须提供以下确定性只读诊断字段，方便现场排障与 CI 自动化门禁核验：

| 字段 | 类型 | 必填语义 |
| :--- | :--- | :--- |
| `process` / `pid` / `uptime_ms` | string / u32 / u64 | 守护进程身份与运行时长 |
| `layout_hash` / `hal_session_id` | hex string / u32 | 当前加载布局指纹与运行会话 ID |
| `threads[]` | array | 每条线程的 `name`、`tid`、`cpu_affinity`、`sched_policy`、`sched_priority`、`mlockall_ok`（供核隔离自动核验） |
| `domains[]`（`cord-hald`） | array | 每域 `domain_id`、`fsm_state`、`active_epoch`、`cycle_p50_us`、`cycle_p99_us`、`cycle_max_us`、`overrun_count`、`fault_dropped_count` |
| `buses[]`（`cord-hald`/`periphd`） | array | 每条总线的 `name`、`online`、`wkc_mismatch_count`、`rx_stale_count`、`tx_disable_seq`、`bus_heartbeat` |
| `linkd`（`cord-linkd`） | object | `ctrl_connected`、`bulk_connected`、`proxy_stale`、`net_seq_gaps`、`blob_active_leases`、`blob_evicted_count` |
