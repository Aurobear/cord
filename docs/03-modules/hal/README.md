# `hal/core/` · `hal/bus/` · `services/hald/` · 硬件与安全域总览与主拍契约（`cord-hald`）

> 唯一职责：锁定 `cord-hald` 的模块约束卡、多域 `HalDomain` 显式作用域与内部子模块边界、L1 纯核心与 L2/L3 OS 宿主壳物理目录隔离红线，以及 `MasterLoop` 1kHz 单拍 9 步闭环。
> 配套专题：[4 套纯 C 插件 ABI](plugin-abi.md) · [SafetyCage、状态机与 48 项保护](safety-cage.md) · [错误码与诊断规范](../../02-contracts/error-and-diag.md) · [线程与时间域模型](../../01-overview/thread-and-timing.md)。

## 代码入口（M2a/M2b 落地锚点）

- 插件公共 ABI（L1）：`hal/include/cord/hal/{bus,device,driver,transform}.h`
- 平台无关纯核心（L1，整树零 POSIX）：`hal/core/safety/`、`hal/core/transforms/`、`hal/drivers/{common,actuator,imu,ft,hand,periph}/`、`hal/tests/`
- Linux 物理总线（L2）：`hal/bus/{igh,socketcan,serial}/`
- Linux 守护进程壳（L3）：`services/hald/{src,backends,tests}/`（`MockBackend` 48 项保护与多域故障注入）

## 模块约束卡

| 维度 | 强制约束 |
| :--- | :--- |
| **实现语言与编译档位** | C++20；`hal/{core/{safety,transforms},drivers}` 强制 **`rt_pure_core`**（`-fno-exceptions -fno-rtti -Wall -Wextra -Wconversion -Werror`）；`hal/bus/` 与 `services/hald/` 走 **`rt_os_shell`**；对外插件头 `hal/include/cord/hal/*.h` 走 **`c11_abi_headers`**（C11/C++20 双编 `-Wpadded -Werror`） |
| **允许依赖** | 纯核心：仅 `<stdint.h>`、`<stddef.h>`、`<math.h>`、`<cord/*.h>`、`<cord/hal/*.h>`；OS 壳：加 `libcord.so.[01]`、基础系统库、`libdl`；仅 `libcord-bus-igh.so` 允许动态链接 `libethercat.so` |
| **严禁项** | 纯核心严禁 `#include <pthread.h>`/`<sys/epoll.h>`/`<dlfcn.h>`/`<unistd.h>`、异常、RTTI、堆分配、递归、VLA、全局可变单例；`cord-hald` 严禁链接 `libzenohc`/`libethercat`/`libfastdds`/`librclcpp`/`libmujoco`；严禁以插件 Hook 拦截或改写 `SafetyCage` 裁决 |
| **线程与核归属** | 每 `HalDomain` 独占 1 条隔离核 `SCHED_FIFO` `MasterLoop` 线程（启动期 `mlockall` + 栈预触碰，单拍零内部互斥锁/零 syscall/零堆分配）；`ControlServiceHost` 锁非隔离核 `housekeeping_cpus`，经 16 槽 SPSC `HalCtrlQueue` 通信 |
| **必过门禁** | `cord-rdtc --emit-abi-check`（覆盖 `<cord/hal/*.h>`）、`check_style.sh`（纯核心无 POSIX include + 热路径无分配/锁）、`check_link_purity.sh`、`MockBackend` 48 项保护 + 多域局部故障 0 连坐回归 |

---

## 1. 模块边界与线程所有权总览

```text
                +--------------------------------------------------------------------------+
                |       libcord 统一底座 (/run/cord/{shm,locks}/)                          |
                | cord/sys/safety/state | StatePDI(N=16~64) | AppCmdPDI(常驻N=16) | Svc    |
                +-----------^-----------^----------|------------------|--------------------+
                            | 写Slot0   | 写       | 读(零syscall)     | 单环RPC(cord/sys/control/rpc)
+===========================|==================|==================|===========================+
| cord-hald 进程 (services/hald/) |            v                  v                           |
|                           |      +--------------------+   +-----------------------------+   |
|  [RT 主拍线程 · 1kHz]     |      | MasterLoop (1kHz)  |<--| ControlServiceHost (非RT核) |   |
|  隔离核 SCHED_FIFO        |      | 单线程独占SafetyCage|   | JSON幂等校验(急停豁免)+     |   |
|  零内部互斥锁 · 零堆分配   |------+ 1. SystemFsm       |   | 5步原子写标定盘+刷日志+SDO  |   |
|                           |      | 2. AxisGuard       |   +--------------+--------------+   |
|  Step1 物理读 -> Step2 FK |      | 3. MechGroupGuard  |                  | 16槽 SPSC        |
|  Step3 保护 -> Step4 发PDI|      | 4. WatchdogHub     |<-----------------+ HalCtrlQueue     |
|  Step5 读Cmd -> Step6 关节|      | 5. CalibrationTx   |                  |                  |
|  Step7 IK -> Step8 电机/  |      | 6. FaultJournal ---+--(无锁事件环)--->+                  |
|  软件MIT -> Step9 物理写  |      +----------+---------+                                     |
|                           |                 | 同步调用 FK / IK / ik_zero_pose               |
|                           |      +----------v---------+                                     |
|                           |      | cord_hal_transform (并联机构变换 · SI域)                 |
|                           |      +----------+---------+                                     |
|                           |                 | 执行器/传感器机械 SI 域                       |
|                           |      +----------v---------+                                     |
|                           |      | HardwareBackend    | (接缝位于 transform 之下、总线之上) |
|                           |      +----+-----------+---+                                     |
|      +--------------------+-----------+           +--------------------+                    |
|      | [RealBackend]                                                   | [Mock / Sim]       |
|      |  |- 同步主总线: libcord-bus-igh.so (唯一动态.so, 链libethercat)  |  |- MockBackend    |
|      |  `- 异步慢总线: socketcan / serial (静态注册同纯 C ABI)          |  `- SimBridge      |
|      |       |- DevRxMailbox(4槽环) <-- [RX线程独占 driver.rx_ctx]      |     Backend        |
|      |       `- DevTxMailbox(4槽环) --> [TX线程独占 driver.tx_ctx]      |    (私有SimPlantPDI|
|      |            `- 回执原子字: actual_sent_mode / tx_disable_seq      |    +cord_clock_t)  |
|      +-----------------------------------------------------------------+         |          |
+==================================================================================|==========+
                                                                                   v
                                                                             cord-simd
```

### 五条核心所有权与多域铁律

1. **`HalDomain` 显式作用域（零全局单例，一图统一小机与百轴多域）**：
   - 每个 `HalDomain` 实例独占 1 条绑定隔离核的 `MasterLoop`、1 套局部 `SafetyCage`、其归属的 `Actuator Group` 通道（`1 Group` 严格归属 `1 Domain`）与 `cord/sys/safety/state` 中唯一 1 条 64B Domain 槽；
   - 小机仅实例化 1 个 `main` Domain（零额外复杂度）；百轴多主站可在同进程派生多个绑核 `HalDomain` 线程，或拆为多个 `cord-hald --domain <name>` 独立进程，与未来车规级异构域控上的 RTOS 实时核对等执行域共用同一套多域联锁模型；
   - `SafetyCage` 全状态由所属 `MasterLoop` 单线程独占（零内部互斥锁）：非 RT `ControlServiceHost`（监听单环 `cord/sys/control/rpc` 按 `domain` + `op` 路由）仅通过每域独立的 16 槽 SPSC `HalCtrlQueue` 投递定长二进制操作，主拍线程做二次门禁复查，根除旧仓 R5 写锁优先级反转。
2. **零偏与方向（`sign`/`zero_offset`）由 `MasterLoop` 统一持有**：驱动 `rx_decode` 只吐机械原域 SI，避免驱动层与安全层两处叠零偏；极性唯一来源为 `robot.yaml`（计入 `calibration_hash`），标零 `CAL_COMMIT` 只需主拍单线程原子替换。
3. **驱动双上下文硬分离**：每设备创建只读 `ro_shared` + RX 独占 `rx_ctx` + TX 独占 `tx_ctx`，公共头严禁裸 `_Atomic`（跨线程状态字均用定宽 `uint32_t` + `<cord/barrier.h>` 读写），彻底消灭 CAN 双线程数据竞争。
4. **全局统一安全真相源（`1024B` `cord/sys/safety/state`）、`/run/cord/manifest.d/` 与常驻下行通道**：主协调进程启动生成唯一非零 32 位 `hal_session_id`，幂等创建 `cord/sys/safety/state`（单线程独占写 `CL1` 含 `state_revision`），各守护进程独立原子写 `/run/cord/manifest.d/<producer>.json`；各 `HalDomain` 使用 `CORD_CHAN_F_CREATE_READER_OWNED` 预创建常驻映射的下行 `cord/actuator/<group>/cmd`（单组默认 `cord/actuator/main/cmd`）；上层写者用 `CORD_CHAN_F_OPEN_WRITER` 抢写权并递增 `writer_session_id`，保证 1kHz 主拍永远零 `open`/`mmap` 系统调用。高层意图通道（`cord/motion/policy/action_chunk`、`cord/motion/locomotion/twist`）由上层策略/运控进程创建与消费，不进入 `cord-hald` 主拍。
5. **纯核心与 OS 宿主壳目录级硬隔离 + 零隐式全局单例**：底层硬件栈按目录物理拆为三层——**L1 平台无关纯核心**（`hal/{core/{safety,transforms},drivers}`，整树禁用 `pthread`/`epoll`/`dlopen`/文件系统/异常/RTTI/堆分配，仅依赖 `<stdint.h>` 与 `<cord/*.h>`，供 `hald`/`periphd`/`simd` 与未来 RTOS 固件平等复用）、**L2 OS 物理总线**（`hal/bus/`）与 **L3 Linux 守护进程壳**（`services/hald/{src,backends}`）；全库严禁 `static` 可变全局设备表或 `getInstance()` 单例，构造半途失败按 DAG 逆序回滚。

---

## 2. `MasterLoop` 1kHz 单拍 9 步闭环与多速率交汇

每拍先 `clock->wait_next_tick()` 对齐节拍并排空 `HalCtrlQueue`（二次门禁复查），全程**仅通过 `<cord/hal/backend.h>` 接缝交互**（不直接访问 `RealBackend` 私有邮箱或总线指针），严格串行执行 9 步：

| 步序 | 操作 | 关键安全与实时不变量 |
| :---: | :--- | :--- |
| **1** | **物理读 + 回执 + `ddq`** | 调 `backend->read_all()` + `backend->get_tx_receipts()` 取机械原域 SI 与实发回执（`actual_sent_mode`/`tx_disable_seq`/`rx_seq`）；叠加 `sign`/`zero_offset`；仅在 `rx_seq != prev_rx_seq` 时用真实 `dt` 算软件 `ddq` |
| **2** | **同步 FK** | 并联机构调 `transform->fk()`；奇异/非有限立置 `fk_valid=false` 并写本域 `FaultJournal`（每域独立无锁 SPSC 环） |
| **3** | **保护与多域联锁** | 细则见下方 **§2.1**；两级联锁公式唯一归属 [SafetyCage 契约 §2.1](safety-cage.md#21-两级多域组联锁公式全仓唯一权威归属-oscoresafetysafety_interlockh) |
| **4** | **归拢写 `StatePDI`** | 经 `cord_chan_write()` 写本域各 `Actuator Group` N 槽快照环；WKC 异常槽冻结 `update_seq`/`stamp_mono_ns` 并置 `CORD_JSTATE_F_WKC_INVALID` |
| **5** | **读 `AppCmdPDI` 与裁决** | 细则见下方 **§2.2**；零 syscall 读常驻下行通道，按组超时与 `cmd_flags` 裁决 |
| **6** | **关节限幅与三态裁决** | NaN/Inf/负增益拦截；`MechGroupGuard` 强检同一 `transform` 输出槽模式一致；三态限位 `kInside / kRejected / kAlreadyOutside` 防锁死 |
| **7** | **同步 IK 与关节空间 MIT** | 并联机构调 `transform->ik()`；`solved` 并联机构在 `MIT` 下先在关节空间算各向异性 PD + 前馈得 $\tau_j$ 再经 $J^T$ 映射；奇异整组 `hold-last`，连续失败转 `FAULT` 级联失能 |
| **8** | **电机限幅 + 统一软件 MIT** | 跳闸闸门（排除位置越界）、前馈准入、电机软限位二次夹持、**直驱与 `bypass` 统一在 Step 8 用 Step 1 新鲜反馈执行软件 MIT** 并 clamp；若 `tripped` 或 `CMD_INHIBIT` 强制安全失能；逆换算 `sign/zero_offset` 输出机械原域指令 |
| **9** | **物理写 + 独立静默** | 调 `backend->write_all()` 发指令并取 `pll_delta_ns`；`ESTOP` 静默按每条总线独立判据（`tx_disable_seq` 推进 ≥3 或硬超时 `max(3 * bus_cycle_ms, 100ms)`，死总线立即跳过）调 `backend->quiesce_tx(bus_idx)` |

### 2.1 Step 3 保护与联锁分步要点
- **看门狗与离散输入**：`WatchdogHub` 检 WKC（3–5 拍）、离线（50ms + 使能宽限）、IMU（5s 首帧 + 50ms）、`bus_heartbeat` 停摆及 `backend->read_safety_din()`（`hw_estop_asserted`/`sto_active`）；
- **安全页原读与联锁**：调 `cord_safety_read(&h, &snap)`（若返 `CORD_ERR_SESSION_CHANGED` 立即按 [重绑协议](safety-cage.md#22-多进程安全页重绑协议与离线---replay-锚定规则) 进安全失能），喂入 `hal/core/safety/safety_interlock.h`（配合 `clock->now_mono_ns(ctx)` 完成心跳判活、3 拍 `slot_busy` 防抖、`CORD_SAFETY_F_PROXY_STALE` 与两级联锁）；
- **轴/组/机构隔离**：`AxisGuard` 按 `actual_sent_mode != DISABLE` 门控位置保护（`continuous` 旁路）；`MechGroupGuard` 故障同拍级联整组失能；同域 `fault_scope == local` 组故障仅对该组发 `DISABLE`、置 `CORD_JSTATE_F_TRIPPED` 与域 `fault_summary_bits`（不置 `CORD_DOM_F_FAULT_ACTIVE`），保持同域 `global` 承重组运行；`SystemFsm` 遇 `ERROR`/`FATAL` 递增 `active_epoch` 并写本域安全槽。

### 2.2 Step 5 下行指令裁决要点
- **状态门禁与会话校验**：非 `RUN` 态由 FSM 强制生成 `DISABLE`/`HOLDING` 悬停帧（进 `RUN` 首拍用 `HOLDING` 锚点初始化 `last_valid_cmd`）；`RUN` 态零 syscall 读常驻下行通道（连续 `>2` 拍撞写锁存 `FAULT`），强校验 `hal_session_id == Slot[d].domain_session_id && control_epoch == active_epoch && active_epoch != 0`，写者变更（`writer_session_id` 递增）须切回 `HOLDING` 或首帧携 `HOLD_CURRENT` 防无缝劫持；
- **按组超时策略**：`cmd_timeout_action == fault` 立即保护停机；`cmd_timeout_action == hold` 仅在超时上升沿采样一次当前位置转内部悬停；
- **逐槽 `cmd_flags` 语义**：① `CORD_JCMD_F_VALID == 0` 在 `CSP`/`MIT` 保持上拍 `q_des` 且清零 `dq_des`/`tau_ff`，在 `CSV`/`CST` 自动将速度/力矩目标归零；② `CORD_JCMD_F_HOLD_CURRENT == 1` 为 `0→1` 上升沿锁存单次 `hold_q = q_fb`（防满载臂重力下溜）；③ 显式 `mode == CORD_ACT_MODE_DISABLE` 失能卸力，且禁止在 `RUN` 态内把已 `DISABLE` 单槽直接切回 `CSP`/`MIT`。

- **纯 CAN 同频四足优化**：可启用主拍定时器同步批量触发同频 CAN `tx_commit()`，全部 CAN RX 合并至单绑核 `epoll` 线程，消除多 TX 线程滑拍。
