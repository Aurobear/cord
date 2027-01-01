# `services/periphd/` · 独立非 RT 本体外设守护进程（`cord-periphd`）

> 唯一职责：锁定独立非 RT 本体外设守护进程 `cord-periphd` 的模块约束卡、通道与独占控制环分工、半双工共享串口影子态归属，以及安全页 `estop_only_mask` 不连坐边界。
> 通道与 POD 布局见 [libcord ABI 契约](../02-contracts/libcord-abi.md)；共享串口协议接口见 [HAL 插件 ABI](hal/plugin-abi.md#2-cordhalbush物理总线与统一非阻塞事务池)。

## 代码入口（M2b/M3 落地锚点）

- 守护进程入口：`services/periphd/src/`
- 向下复用的纯核心与总线：`hal/drivers/periph/`（电源板、BMS、通用 IO Bank 编解码）+ `hal/bus/serial/`

## 模块约束卡

| 维度 | 强制约束 |
| :--- | :--- |
| **实现语言与编译档位** | C++20；编译档位 **`non_rt_app`**（`-Wall -Wextra -Wconversion -Werror`，边界 `try-catch` 拦截第三方异常） |
| **允许依赖** | `libcord.so.[01]`、基础系统库、向下静态复用 `hal/drivers/periph/`（纯核心编解码）+ `hal/bus/serial/`（半双工共享串口 IO）+ 静态 `yyjson`（写独占 `manifest.d` 分片与解析 `cord/sys/periph/rpc`） |
| **严禁项** | 严禁链接 `libzenohc`/`libethercat`/`libfastdds`/`librclcpp`/`libmujoco`/`libpython`；严禁争抢 `cord/sys/control/rpc`；严禁将自身安全页槽位挂入 `global_critical_mask`；**严禁作为唯一硬急停源**；严禁在半双工串口外再开并行写线程 |
| **线程与核归属** | 全部线程绑定非隔离核 `housekeeping_cpus`、`SCHED_OTHER`；每条半双工共享串口仅由唯一 `io_thread` 分时轮询并独占影子状态 |
| **必过门禁** | `check_link_purity.sh`、模拟 485 拔线/阻塞注入测试确认 1kHz `cord-hald` 零抖动牵连、强杀 `cord-periphd` 不触发承重下肢急停 |

---

## 1. 职责与通道边界

- 承载 `domain == peripheral` 的全部本体运维外设：电源分配板、多块 BMS 电池、通用 `cord_io_bank_t` 继电器/气泵/吸盘/灯带/风扇、非力控开关夹爪，与 1kHz 运动 `HalDomain` 彻底物理进程隔离。
- **数据面**：经 `SNAPSHOT_RING` 发布 `cord/periph/power_main/state`、`cord/periph/battery_l/state`、`cord/periph/io_aux/state` 并消费 `cord/periph/io_aux/cmd`；启动时先锁定独立持久锁 `/run/cord/locks/manifest.periphd.lock` 再原子写入 `/run/cord/manifest.d/periphd.json`。
- **控制面**：独占独立服务环 **`cord/sys/periph/rpc`** 受理 `power_rail`、`diag` 等低频命令，绝不与 `cord-hald` 争抢 `cord/sys/control/rpc` 的 `SVC_RING` 字节 8 服务端活体锁。

---

## 2. 半双工共享串口与故障隔离边界

1. **半双工单 IO 线程影子态**：一板多外设共享一条 `ASYNC_HALF_DUPLEX` RS-485 串口时，由单一 `io_thread` 按配置周期停等轮询；对于无硬件回读的电源轨/继电器状态，其影子状态（`rail_known_mask` / `desired`）仅归该 `io_thread` 私有维护并单向发布到 `SNAPSHOT_RING`，杜绝跨线程竞态。
2. **急停联锁、防连坐与安全页重连边界（避免“非 RT 隔离”与“硬急停看护”冲突）**：
   - **安全页接入纪律与槽位来源**：`cord-periphd` 从 `resolved_rdt.json:safety_page.periphd_safety_slot` 读取编译期分配的唯一槽号（见 `INV-18`），启动仅允许调用 **`cord_safety_open(&h, "cord/sys/safety/state", &opts)`**（置 `CORD_SAFETY_F_WRITER_DOMAIN` 与 `opts.domain_id = periphd_safety_slot`，核对 `cord_safety_get_info()` 掩码一致，遇 `CORD_ERR_NOENT` 退避重试，**绝不调用 `cord_safety_create()`**）；调用 `cord_safety_write_domain()` 遇 **`CORD_ERR_SESSION_CHANGED`**（主 `cord-hald` 重启置 `CL1.superseded = 1` 换 inode）时，必须立即关闭旧句柄并重开新 inode，防止孤儿空写；
   - **禁止 `cord-periphd` 作为唯一硬急停源**：硬急停/STO 物理回路必须直连 RT 域（`cord-hald` 经 `read_safety_din` 1ms 落锁，或硬件/RTOS 安全岛），不得仅依赖 `cord-periphd` 上报；
   - 若某机型必须由 `cord-periphd` 读取电源板急停信号或主电池严重欠压，其安全页槽位挂入 **`estop_only_mask`**（而非 `global_critical_mask`）——仅在其显式置位 `CORD_DOM_F_ESTOP_ASSERTED` 时触发全局 `ESTOP` 联锁，**`cord-periphd` 仅作为辅助软件/电源板上报通路**；`cord-periphd` 自身卡顿或崩溃绝不因心跳超时连坐 1kHz 运控域；
   - **`cord-periphd` 进程失联降级**：`cord-periphd` 进程失联时主控（`cord-hald` 安全页联锁/`cordctl`）须上报 **`CORD_FAULT_BUS_PERIPH_STALE`** 告警，并允许按配置降级策略处理（如仅告警/禁用外设指令/降级外设域），不连坐 1kHz 运控域；
   - 慢串口超时、风扇/灯带/可拆卸电池异常仅标记 `CORD_SENSOR_F_STALE` / `CORD_SENSOR_F_REMOVABLE_ABSENT` 并记 `WARNING` 级诊断，严禁误升级整机停机。
