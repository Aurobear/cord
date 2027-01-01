# 硬件抽象层（HAL）与安全笼（SafetyCage）

> 本文概括 `hal/` 的三层解耦边界、通用运行时设备模型 `cord_hal_device_t`、`cord-hald` 1kHz 9 步闭环与 `SafetyCage` 状态机。插件完整 C 结构体与签名见 [HAL 插件 ABI 规范](../reference/hal-plugin-abi.md)。

## 1. 三层隔离与严格单向头文件

硬件栈按可移植性与运行环境拆分为三层：

| 层级 | 目录 | 依赖约束 | 复用范围 |
| :--- | :--- | :--- | :--- |
| **L1 纯核心** | `hal/include/cord/hal/`、`hal/core/{device,safety,transforms}/`、`hal/drivers/` | **零 POSIX**（禁 `<pthread.h>`、`<sys/*>`、`<unistd.h>`、`<dlfcn.h>`、`<linux/*>`）、零堆分配、零全局可变单例 | Linux `cord-hald`、`cord-periphd`、`cord-simd` 以及 RTOS（`ports/rtos/`）同源编译 |
| **L2 OS 总线** | `hal/bus/{common,ethercat/igh,can/socketcan,serial/posix_serial}/` | 封装 Linux 总线收发与异步邮箱；`libcord-bus-igh.so` 是唯一动态链接 `libethercat.so` 的 LGPL 防火墙模块 | `cord-hald`、`cord-periphd` |
| **L3 守护进程壳** | `services/hald/{include/cord/hald/backend.h,src/,backends/{real,mock,sim_bridge}/}` | 承载 `MasterLoop`、`ControlServiceHost` 与三种 `HardwareBackend` | 仅限 Linux `cord-hald` |

**头文件单向依赖链**：
```text
hal/include/cord/hal/bus.h
        │
        ▼
hal/include/cord/hal/driver.h
        │
        ├──▶ hal/include/cord/hal/device.h     (通用运行时设备对象 cord_hal_device_t)
        └──▶ hal/include/cord/hal/transform.h  (并联/肌腱同步变换接口)

services/hald/include/cord/hald/backend.h      (仅属 hald 进程壳，不回流 hal/)
```

### 通用运行时设备模型（`cord_hal_device_t`）
借鉴 Linux 设备驱动模型，`hal/core/device/device_core.c` 提供静态拓扑匹配（`compatible` + 总线类型）、依赖排序与统一生命周期（`probe → init → start → stop → destroy`）。`cord_hal_device_t` 统一持有设备驱动 `ops`、读写分离上下文（`rx_ctx` / `tx_ctx` / `ro_shared`）、所属总线与错误计数，由 `cord-hald`、`cord-periphd` 和 `ports/rtos` 共同复用。

## 2. `cord-hald` 1kHz 单拍 9 步闭环

每个硬件域由独立 `MasterLoop` 线程驱动，每拍通过 `cord_clock_t::wait_next_tick()` 对齐节拍、排空非 RT 控制队列（`HalCtrlQueue`），并经 `<cord/hald/backend.h>` 严格顺序执行 9 步：

| 步序 | 阶段 | 关键行为与安全不变量 |
| :---: | :--- | :--- |
| **1** | 物理读 + 回执 + `ddq` | `backend->read_all()` 与 `get_tx_receipts()` 获取机械原域反馈和实发回执（`actual_sent_mode`、`tx_disable_seq`、`rx_seq`）；叠加 `sign`/`zero_offset`；仅在 `rx_seq` 推进时按真实 `dt` 差分 `ddq` |
| **2** | 同步 FK | 并联机构调用 `transform->fk()`；奇异或非有限结果立即置 `fk_valid=false` 并记入本域无锁 `FaultJournal` |
| **3** | 保护与多域联锁 | 检查 WKC、离线、IMU、慢总线 `bus_heartbeat` 与硬件急停输入；调用 `cord_safety_read()`（遇 `CORD_ERR_SESSION_CHANGED` 立刻安全失能），输入纯核心 `safety_interlock.h` 计算心跳判活、3 拍防抖与两级联锁 |
| **4** | 发布 `StatePDI` | 经 `cord_chan_write()` 发布各 `Actuator Group` 快照；WKC 异常槽冻结序号与时间戳并置 `CORD_JSTATE_F_WKC_INVALID` |
| **5** | 读取 `AppCmdPDI` | 零 syscall 读取预创建的下行指令通道，校验超时、`cmd_flags` 与 `active_epoch` |
| **6** | 关节限幅与三态裁决 | 拦截 `NaN`/`Inf`/负增益；`MechGroupGuard` 强检并联组模式一致；三态限位（`kInside / kRejected / kAlreadyOutside`）防软限位自锁 |
| **7** | 同步 IK 与关节空间 MIT | 并联机构调用 `transform->ik()`；奇异时整组 `hold-last`，连续失败转 `FAULT` 并级联失能 |
| **8** | 电机限幅与统一软件 MIT | 跳闸闸门、前馈准入、电机软限位二次夹持；直驱与 `bypass` 统一以 Step 1 新鲜反馈算软件 MIT；`tripped` 或 `CMD_INHIBIT` 强制安全失能；逆换算回机械原域 |
| **9** | 物理写与三段式静默 | `backend->write_all()` 发帧并采样 `pll_delta_ns`；`ESTOP` 时按每条总线确认 `tx_disable_seq` 推进 ≥3 或达超时上限 `max(3 * bus_cycle_ms, 100ms)` 后调用 `quiesce_tx()` |

## 3. `SafetyCage` 状态机与 6 个零锁子模块

![SafetyCage 状态机与多域两级联锁图](images/safety-fsm-interlock.svg)

`SafetyCage` 全部 6 个子模块归属各自 `MasterLoop` 单线程，零互斥锁：
1. **`SystemFsm`**：管理 6 态（`INIT / DISABLED / HOLDING / RUN / FAULT / ESTOP`）与 3 组确认子态（`DISABLING_PENDING → DISABLED_CONFIRMED`、`FAULT_DISABLING → FAULT_CONFIRMED`、`ENABLING_PENDING → HOLDING_READY`）；`ESTOP` 为无出边终态，须排查后重启 `cord-hald`。
2. **`AxisGuard`**：单轴力矩（20 ms）、速度（10 ms）、位置（5% 深度 + 向外速度/力矩 + 200 ms 慢漂满窗 5 ms）保护，按 `joint_type` 区分 `revolute`/`prismatic`/`continuous`。
3. **`MechGroupGuard`**：机构独占、三态限位、形态切换、IK 奇异整组 `hold-last` 与级联失能。
4. **`WatchdogHub`**：三维度监控——Alive（域心跳 / WKC / 从站 / IMU / `bus_heartbeat`）、Deadline（周期 >75% 记 `WARNING`，连续超周期触发停机）、Logical（Step 1→9 执行序校验）。任何进入 `FAULT` 的故障**禁止自动自愈**，必须走显式 `fault_clear` 与五步原子恢复。
5. **`CalibrationTx`**：两阶段原子标零（校验前置失能 → 写临时文件 + `fsync` + `rename` + CRC 校验 → 损坏锁定拒启，不静默回退）。
6. **`FaultJournal`**：每域独立无锁 SPSC 诊断环，热路径只入环不落盘，由后台线程异步刷盘与对外暴露。

### `SystemFsm` 合法状态转移速查

| 当前态 \ 目标态 | `INIT` | `DISABLED` | `HOLDING` | `RUN` | `FAULT` | `ESTOP` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **`INIT`** | — | 启动与标定校验通过 | 拒 | 拒 | 装配错 | 致命错 / 急停 |
| **`DISABLED`** | 拒 | 幂等 | `DISABLED_CONFIRMED` + 五步前检通过 | 拒 | `ERROR` | 任意时刻无条件 |
| **`HOLDING`** | 拒 | 降级失能 | 幂等 | `HOLDING_READY` 且无锁存 | 跳闸 / 超时 | 任意时刻无条件 |
| **`RUN`** | 拒 | 降级失能 | 悬停接管 | 幂等 | 跳闸 / 撞写 | 任意时刻无条件 |
| **`FAULT`** | 拒 | `FAULT_CONFIRMED` + `fault_clear` | 仅支持 `FaultReset` 驱动清错后转入 | 拒 | 幂等 | 任意时刻无条件 |
| **`ESTOP`** | 拒 | 拒 | 拒 | 拒 | 拒 | 终态（须重启） |

## 4. 两级多域联锁与控制面防误操作

- **两级联锁隔离**：局部外设或 `fault_scope: local` 组（如灵巧手）故障仅置本组 `TRIPPED` 并失能本组，**不置全局急停**，承重下肢/主控域保持 `RUN`；只有全局关键域故障、硬件急停或安全页 `estop_only_mask` 命中时才触发全系统 `ESTOP`。
- **防误急停与幂等控制面**：经 `SVC_RING` 发起的使能/失能/清错/标零请求均携带 `request_id`、`expected_epoch` 与 `target_hal_session_id`；`cord-hald` 拒绝旧纪元指令，跨机转发的急停若会话不匹配将被拦截。槽 0 专用于 `ESTOP` 与降级指令，避免被慢控制请求饿死。

## 延伸阅读

- [HAL 插件 ABI 规范](../reference/hal-plugin-abi.md)
- [错误码与诊断索引](../reference/error-codes.md)
- [RDT 配置规范](../reference/rdt-config.md)
