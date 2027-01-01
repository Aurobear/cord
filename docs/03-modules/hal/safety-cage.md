# `hal/core/safety/` · SafetyCage 状态机、控制面幂等与 48 项保护契约

> 唯一职责：锁定 `SafetyCage` 6 个零锁子模块、`SystemFsm` 6×6 状态转移矩阵、两级多域联锁、五步原子恢复、三段式静默排空、控制面 JSON 幂等信封，以及旧仓 48 项保护与 R1–R5 全量追溯映射。
> 总览与主拍归属见 [HAL 模块总览](README.md)；风险台账见 [risks.md](../../05-tracking/risks.md)。

## 代码入口

- 安全纯核心：`hal/core/safety/{system_fsm,axis_guard,mech_group_guard,watchdog_hub,calibration_tx,fault_journal}.*`
- 控制面托管与队列：`services/hald/src/{control_service_host,hal_ctrl_queue}.*`
- 故障注入单测：`services/hald/tests/`

![SafetyCage 状态机与多域两级联锁图](images/safety-fsm-interlock.svg)

---

## 1. 6 个零锁子模块（全部归所属 `MasterLoop` 单线程）

1. **`SystemFsm`**：管理 6 态（`INIT / DISABLED / HOLDING / RUN / FAULT / ESTOP`）与 3 组内部过渡子态：
   - `DISABLED` 内 `DISABLING_PENDING → DISABLED_CONFIRMED`（等各活跃总线 `tx_disable_seq` 推进 ≥2 拍，**单总线超时上限 `max(3 * bus_cycle_ms, 100ms)`**，超时记错升级 `FAULT`/`ESTOP` 防死锁）；
   - `FAULT` 内 `FAULT_DISABLING → FAULT_CONFIRMED`（同上，带 `max(3 * bus_cycle_ms, 100ms)` 有界超时，确认失能落总线后才允许执行异步清错或标零前置退回，死总线不阻塞清错/停机）；
   - `HOLDING` 内 `ENABLING_PENDING → HOLDING_READY`（按 **per-device `enable_confirm_timeout_ms`** 等硬件使能确认到位，任一关键轴超自身超时或报硬件错即提前退 `FAULT`，不再空等最慢轴）。
   - `ESTOP` 为**无出边终态**，须排查后重启 `cord-hald`。**严禁向 `SafetyCage` 引入绕过软限位/无标定使能的撞限位寻零状态机**。

### `SystemFsm` 6×6 合法状态转移矩阵（其余边一律 `state_rejected`）

| 当前态 \ 目标态 | `INIT` | `DISABLED` | `HOLDING` | `RUN` | `FAULT` | `ESTOP` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **`INIT`** | — | 启动装配与标定校验通过 | 拒 | 拒 | 装配/非致命初始化错 | 致命故障 / 急停 |
| **`DISABLED`** | 拒 | 幂等 | 须 `DISABLED_CONFIRMED` + 五步恢复前检通过 | 拒（须经 `HOLDING_READY`） | `ERROR` 级事件 | 任意时刻无条件 |
| **`HOLDING`** | 拒 | 降级失能 | 幂等 | 须 `HOLDING_READY` 且无锁存/急停 | 关键轴超时/跳闸/`ERROR` | 任意时刻无条件 |
| **`RUN`** | 拒 | 降级失能 | 悬停接管（保新鲜位置） | 幂等 | 跳闸/`ERROR`/指令撞写 | 任意时刻无条件 |
| **`FAULT`** | 拒 | 须 `FAULT_CONFIRMED` + `fault_clear` 完成 | 仅自带 `FaultReset` 驱动在 `FAULT_CONFIRMED` + 回落限值 + `fault_clear` 后转 `ENABLING_PENDING` | 拒 | 幂等（追加记录） | 任意时刻无条件 |
| **`ESTOP`** | 拒 | 拒 | 拒 | 拒 | 拒 | 终态（无出边，须重启） |

2. **`AxisGuard`**：单轴指令门禁/限幅 + `ProtectMonitor`（力矩 20ms / 速度 10ms / 位置 5% 深度 + 向外速度 0.5x / 向外力矩 1.0x / 200ms 指数基线慢漂满窗 5ms，锁存至使能上升沿解锁；**慢漂阈值与 `v_still` 按 `joint_type` 配置：`revolute` 默认 `0.01 rad`，`prismatic` 默认 `0.001 m`，`continuous` 自动旁路位置保护**）。
3. **`MechGroupGuard`**：机构独占、三态限位与整组 `hold-last`、形态切换、`ik` 奇异保护、输入故障同拍级联失能。
4. **`WatchdogHub` 与三维度健康监控（借鉴 AUTOSAR `ara::phm`）**：
   - **三维度监控**：① **Alive（活体）**：监控各域 `heartbeat`、WKC、从站与 IMU 断链、异步总线 `bus_heartbeat`；② **Deadline（周期截止期）**：测量每拍 Step 1→9 实际耗时，超过周期 75%（如 1kHz 下 >750µs）记 `WARNING` 告警，连续超周期阈值（>1000µs 满窗）触发保护停机；③ **Logical（执行序）**：按位校验每拍 Step 1→9 检查点完整按序通过，防异常提前返回或跳步；
   - **四级严重度**：`INFO` / `WARNING`（如 RT 降级、Deadline 预警、温度预警、非关键外设离线）仅记 `FaultJournal`、**不改 FSM、不置 `CORD_DOM_F_FAULT_ACTIVE`/`ESTOP_ASSERTED`**；`ERROR` 进 `FAULT` 锁存；`FATAL` 进 `ESTOP` 终态。
   - **离线分级与禁止自愈**：关键总线、主 IMU 或同一 `rt` 总线 ≥2 台关键从站同时离线强制 `ESTOP`；总线健康时单关键从站离线按 `robot.yaml` 显式配置 `offline_action: estop|fault`（默认 `estop`）。**任何进入 `FAULT` 的故障永久锁存，绝不因重新收到帧而自动恢复使能**，必须走显式清错与五步原子恢复。
   - **慢总线停摆看门狗**：按 `rt` vs `peripheral` 域监控异步总线 `bus_heartbeat`——`rt` 关键总线停摆进 `ESTOP`，`peripheral` 非关键慢总线停摆仅标离线 + 记 `WARNING`/`FaultJournal`，绝不拖垮行走运控。
5. **`CalibrationTx`**：跨线程两阶段标零事务——`CAL_PREPARE`（主拍校验 `DISABLED_CONFIRMED && hasRx && fresh(<=50ms) && |vel|<v_still && error==0`，置 `cal_tx_busy=true` 阻断使能）→ 非 RT `ControlServiceHost` 执行 5 步断电原子写（`.tmp+crc32+calibration_hash → fsync → .bak → rename → fsync(dir)` 至 `/var/lib/cord/calibration.json`）→ `CAL_COMMIT / CAL_ABORT`。
   - **增量标定粒度门禁**：仅对 `source: direct` 直驱关节开放单轴增量合并标定；凡归属 `transforms[]` 的并联机构，**强制拒绝单电机孤立标零**，只允许整组调 `ik_zero_pose()` 原子更新全部关联电机。
   - **启动损坏必锁**：`/var/lib/cord/calibration.json` 优先于 `/etc/cord/factory-calib/` 出厂备份；文件存在但校验失败（`CORD_FAULT_RDT_CALIB_CORRUPT`）处理终态统一为**启动阻断级永久锁死 `DISABLED` 锁存**（不得自动回退出厂备份，不得进入 `HOLDING`/`RUN`，严禁归零），而非无出边 `ESTOP`。
6. **`FaultJournal`（每域独立无锁 SPSC 环）**：每个 `HalDomain` 独占 1 条固定容量无锁 SPSC 事件环（单域 `MasterLoop` 唯一写者、非 RT `ControlServiceHost` 轮询消费，杜绝多域并发竞争）；环满丢新记 `dropped` 不覆盖首错 + `ESTOP` 一次性冻结黑匣子快照 + 使能未到位名单变化沿检测。

---

## 2. 两级多域联锁、五步原子恢复、重绑协议与控制面信封

### 2.1 两级多域/组联锁公式（全仓唯一权威，归属 `hal/core/safety/safety_interlock.h`）

`libcord` 的 `cord_safety_read()` 仅提供无状态原读；心跳变化沿观测、防抖计数与两级联锁全部由 `hal/core/safety/safety_interlock.h` 的纯函数实现（调用方持有 12 域观测态 `last_hb[12]`、`last_change_mono_ns[12]`、`seen[12]`、`busy_streak[12]` 及从 `resolved_rdt.json` 载入的 `cascade_from_mask`），并输入 `cord_clock_t->now_mono_ns(ctx)`：
- **心跳判活与防抖（禁跨机/跨核时间相减）**：首次观测某域 `ONLINE`（`seen[j] == 0`）仅记录基准时刻不判超时；非零注入时钟须单调非减；超过 `Slot[j].heartbeat_timeout_ms` 心跳未递增判 `heartbeat_timeout(j)`。单拍 `slot_busy_mask & (1u << j)` 仅沿用 `MasterLoop` 上拍快照并递增 `busy_streak[j]`，连续达 **3 拍**（与各域周期匹配）方置 `slot_busy_fault(j)`；
- **两级联锁公式**：
  1. **终态急停联锁**：`effective_estop = CL1.global_estop_latch || hw_estop_asserted || ((CL1.proxy_flags & CORD_SAFETY_F_PROXY_STALE) != 0) || any(j ∈ global_critical_mask: (Slot[j].domain_flags & CORD_DOM_F_ESTOP_ASSERTED) || ((Slot[j].domain_flags & CORD_DOM_F_ONLINE) && (heartbeat_timeout(j) || slot_busy_fault(j)))) || any(k ∈ estop_only_mask: (Slot[k].domain_flags & CORD_DOM_F_ESTOP_ASSERTED))`；
  2. **可恢复故障联锁**（仅在自身处于 `HOLDING`/`RUN` 时评估）：`any(j ∈ global_critical_mask ∪ cascade_from_mask: (Slot[j].domain_flags & CORD_DOM_F_FAULT_ACTIVE))` 命中则同步降级可恢复 `FAULT`（未使能 `INIT`/`DISABLED` 仅置 `CMD_INHIBIT`，绝不误触发他域跳闸）；
  3. **单主站组级 `fault_scope: local` 故障可见性**：同 Domain 内 `local` 组故障仅对该组发 `DISABLE`、置组内各槽 `CORD_JSTATE_F_TRIPPED` 并置位 `Slot[d].fault_summary_bits` 的组故障位，**不置位 `CORD_DOM_F_FAULT_ACTIVE`**，确保同域 `global` 承重组继续运行且上层 1ms 可观测。

### 2.2 多进程安全页重绑协议与离线 `--replay` 锚定规则

- **`CORD_ERR_SESSION_CHANGED` 非 RT 重绑协议**：多进程域（`cord-hald --domain <name>`）在 1kHz 热路径调 `cord_safety_read()`/`write_domain()` 遇 `CORD_ERR_SESSION_CHANGED`（主控重启换 inode）时，**热路径严禁调用 `open`/`mmap`**：立即对本域置位内部 `CMD_INHIBIT`、强制输出安全失能帧，并置非 RT 通知标志，由非 RT 协调线程按策略二选一处理——① 排空停机后重开新安全页 inode 再重新装配；或 ② fail-safe 退出交由 `systemd` 按依赖顺序拉起恢复（默认推荐 ②，语义最干净）。
- **离线 `--replay <raw.mcap>` 会话/纪元重写规则**：开发机执行 `cord-hald --backend mock --replay <raw.mcap>` 时，`MockBackend` 在回放注入点将录制原包中的 `hal_session_id` 与 `control_epoch` 锚定重写为当前回放实例的活跃会话与纪元（其余关节目标、标志、传感原值与故障时序 100% 位级保留），并自动走注入的 `cord_clock_t` 仿真时钟，确保 Step 5 严格会话门禁与离线复现互不冲突。

### 2.3 五步原子恢复、三段式静默排空与控制面 JSON 幂等信封

- **五步原子恢复**：① 检实测 `|vel|`/`|tau|` 回落限值内（排除位置越界）；② 确认异步清错完成（`FC_IN_PROGRESS` 拒使能）；③ `SystemFsm` 递增 `active_epoch`，写当前新鲜反馈位置悬停帧（零前馈）；④ 确认悬停帧落位后再清除 `CMD_INHIBIT` / `FAULT_ACTIVE`；⑤ `ENABLING_PENDING` 等全部关键关节硬件确认到位后入 `HOLDING_READY`，方可显式切 `RUN`。
- **三段式静默排空（Quiescent Teardown，替代原两阶段退出）**：启动半途失败按已创建资源 DAG 逆序回滚；正常或异常退出严格串行三步，任一步报错不得跳过后续释放：
  1. **停准入（Stop Admission）**：停外部控制面入口（`ControlServiceHost`）与 `AppCmdPDI` 消费，递增 `active_epoch` 并置位 `CMD_INHIBIT`；
  2. **结算在途消费者（Settle while Dependencies Alive）**：保持总线与 SHM 映射存活，按每条活跃总线独立等 `tx_disable_seq` 推进 ≥2 拍（上限 `max(3 * bus_cycle_ms, 100ms)`，死总线立即跳过），等待所有关联 `BLOB_POOL` 在途租约 `active_leases == 0`；
  3. **DAG 逆序释放（Reverse Drain & Release）**：按装配逆序停线程 → 停总线 → `munmap` 释放 SHM → 刷盘并关日志。
- **同代 `Update` vs 换代 `Era Swap`**：唯一权威轮换矩阵见 [术语表 §2](../../01-overview/glossary.md#2-会话纪元与状态版本术语事件--字段唯一轮换矩阵)（本文不重复定义）。
- **控制面 JSON 公共信封（一进程一控制环，仅限非 RT `ControlServiceHost` 与 `cordctl`，不侵入 [libcord-abi.md](../../02-contracts/libcord-abi.md) 纯 C11 底座）**：
  - **服务端隔离与急停专用槽**：主 `cord-hald` 独占 `cord/sys/control/rpc`，独立外设进程 `cord-periphd` 独占 `cord/sys/periph/rpc`，独立进程域各自独占 `cord/sys/hal_<domain>/rpc`；各控制环路径登记在 `/run/cord/manifest.d/<producer>.json`；**`SVC_RING` 槽 `0` 固定专留 `CORD_SVC_F_EMERGENCY_SLOT` 安全降级调用**（7 个慢请求在途时急停仍立即可达），同时服务端统一按 `deploy.yaml` 校验细粒度 `op` 白名单；
  - **槽 `0` 急停独立消费路径（M2 硬契约）**：`SVC_RING` 槽 `0` 急停**不得排在可能执行 `fsync`/SDO 的单线程慢 handler 后面**——M2 `cord-hald` 须为槽 `0` 急停提供独立轻量监控线程（或由 `MasterLoop` 固定非阻塞检查），直接置位无锁安全降级/急停标志；慢控制面 handler 禁长阻塞并带每槽超时回收（超时未配对 `reply` 的槽按 `timeout_ms` 回收，不得阻塞槽 `0`）；
  - 请求公共字段：`op`（统一名词+动词词序：`manifest_get`/`state_get`/`state_set`/`calibrate`/`fault_list`/`fault_clear`/`fault_snapshot`/`sdo_read`/`sdo_write`/`param_read`/`param_write`/`power_rail`/`diag`/`effort_limit_set`/`mech_mode_set`）、`domain`（可选，默认 `"all"` 或单域 `"main"`）、`request_id`（客户端唯一单调/UUID）、`target_hal_session_id`（单域传 `domain_session_id`、`domain="all"` 传 `global_session_id`）、可选 `expected_revision`（单域比对 `domain_revision`、`domain="all"` 比对 `state_revision`）；
  - **多域协同使能规则**（`domain="all"` 且 `op=state_set(holding)`）：若任一 `fault_scope == global` 的核心域使能超时或失败，全部已使能域立即协同回退 `FAULT` 卸力；若仅 `fault_scope == local` 的辅助域（如臂/手）未就绪，保持承重 `global` 域稳定悬停并在应答明细中报告局部域失败原因；
  - 应答公共字段：`accepted`(bool)、`reason_code`（固定词表：`ok` / `invalid_argument` / `state_rejected` / `revision_conflict` / `session_mismatch` / `not_supported` / `busy` / `hardware_fault`）、`current_revision`、`message`（仅诊断，调用方不得解析）；
  - **固定有界去重环**：`ControlServiceHost` 维护固定容量（`128` 条）环形去重缓存，防长时运行内存泄漏；
  - **最高优先级安全豁免与防跨板旧包误杀铁律**：`ESTOP`、`DISABLED`、`SHUTDOWN_BEGIN` 等安全降级命令**走槽 `0` 强制跳过 `expected_revision` 与幂等去重拦截**；**本机直连（`local_shm`）允许传 `target_hal_session_id == 0` 通配无条件一拍即停**，而**经 `cord-linkd` 转发的跨板控制包严禁使用 `0` 通配，必须携带非零会话 ID 并匹配当前会话**。

---

## 3. 旧仓 48 项保护与 R1–R5 全量追溯映射（对照 `src/hardware/docs/specs/保护机制清单.md` & `risks.md`）

| 旧仓条目 | 归属模块 / 执行点 | 落实方式 |
| :--- | :--- | :--- |
| **#1–#4, #6–#12**（跳闸闸门、机构占用、有限性、负增益、前馈准入、模式门禁、力矩/速度/位置限幅、跳闸强失能） | `AxisGuard` (Step 6 / Step 8) | 全部在单线程主拍执行，保持排除位置越界解锁、悬停精确相等豁免、软件 MIT 统一 Step 8 出帧 clamp |
| **#5, #13, #25(插值), #28, #46**（内置轨迹插值 `duration` 与 `traj` 中止/回滚） | **明确上移至上层运控**（不入 `cord-hald`） | `cord-hald` 专注 1kHz 确定性伺服与安全笼（`cord_joint_cmd_t` 不含 `duration`）；轨迹生成、时长校验与故障中止回滚由上层运控监听 `cord/sys/safety/state` 与 `StatePDI` 负责 |
| **#14–#16**（50ms+200ms 断链、厂商码沿、悬停门禁） | `AxisGuard` + `WatchdogHub` + `FaultJournal` | 厂商码未命中默认报 `CORD_FAULT_DRV_VENDOR_UNMAPPED`（`0x34010004`）+ 原码；`FC_IN_PROGRESS` 拒使能 |
| **#17–#21**（力矩/速度/位置慢漂跳闸、锁存与使能沿解锁） | `AxisGuard` (Step 3) | 位置跳闸严格按实发回执 `actual_sent_mode != DISABLE` 门控；满窗锁存不自解 |
| **#22–#24, #26–#27, #29–#32**（机构限位/hold-last/增益/维度/占用/未就绪沿/级联失能/形态切换/标零/悬停预查） | `MechGroupGuard` + `CalibrationTx` | 含 `kAlreadyOutside` 防锁死、`ik_zero_pose` 原子回滚（禁并联单电机孤立标零）、同拍级联失能，以及经 `cord/sys/control/rpc` `op=mech_mode_set` 切换 `solved`/`bypass` |
| **#33–#41**（Fault 聚合、离线分级、IMU 失联、Estop 链、Error/Halt 周期断言、6×6 受理矩阵、使能确认门禁、总线断链/DC 打码、EC 12s 上线超时） | `SystemFsm` + `WatchdogHub` + `bus_igh` | 按 §1 6×6 转移矩阵执行；`FAULT` 与 `DISABLED` 均具失能确认子态；`ESTOP` 发足 ≥3 拍失能后 `quiesce_tx` 交硬件看门狗，无出边 |
| **#42–#45, #47–#48**（RT 降级告警、装配 fail-fast、帧门禁/整机构 hold-last、RPC 复查、`effort_limit_set` 截断、默认 `effort_limit` 降级） | `cord-rdtc` + `HalCtrlQueue` + `AxisGuard` | 装配不变量前移到 `cord-rdtc` 18 条硬检；`HalCtrlQueue` 在主拍二次复查 `#45`；`op=effort_limit_set` 走 `cord/sys/control/rpc` 受控截断 |
| **R1**（失能态需发全零帧维持反馈的 CAN MIT 驱动器） | `cord_hal_drv_base_ops_t` | 固化为能力位 `CORD_HAL_DRV_CAP_POLL_ON_DISABLE` + 回归单测 |
| **R2 / R3**（失能滑行与冻结帧标零风险） | `CalibrationTx` + `SystemFsm` | 强制 `DISABLED_CONFIRMED(≥2 拍)` + `hasRx` + `fresh(≤50ms)` + `|vel| < v_still` |
| **R4**（缺失 `torque_limit` 静默零力矩） | `cord-rdtc` (`INV-06`) | 启动前硬校验拒绝缺/非法 `torque_limit` 且强检软限位嵌套在物理限位内 |
| **R5**（cmd 槽写锁优先级反转） | `MasterLoop` + `HalCtrlQueue` | `SafetyCage` 全面单线程零互斥锁，根除 R5 |
