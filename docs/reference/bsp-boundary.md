# 外部 BSP 仓与 CordOS 职责边界契约

> 唯一职责：锁定外部 BSP 仓与 CordOS 平台之间的职责边界、`deploy.yaml` 逻辑 `bsp_profile` 声明方式，以及启动期只读环境核验与失配处置规则。
> 配置语法与 18 条硬不变量见 [RDT 配置规范](rdt-config.md)；跨核 `ic_shm` 物理窗口与屏障契约见 [libcord ABI 契约](libcord-abi.md)。

---

## 1. 职责划分（单一所有权，不越界）

### 1.1 外部 BSP 仓负责（板级与内核层）

| 范畴 | BSP 仓交付物与责任 |
| :--- | :--- |
| **实时内核** | `PREEMPT_RT` / Cobalt 内核补丁、内核配置（`defconfig`/fragment）、内核 flavor 标识（如 `-rt` / `PREEMPT_RT`）与内核包 |
| **板级描述** | DTS / board layer、设备树覆盖、引脚复用、时钟与外设节点 |
| **启动参数** | `isolcpus`、`nohz_full`、`rcu_nocbs`、`irqaffinity` 等内核命令行参数与引导加载配置 |
| **硬件驱动与内核模块** | 网卡/总线/串口/看门狗/GPIO/电源管理等内核驱动与模块加载顺序 |
| **RTOS 固件与跨核窗口** | RTOS 实时核固件、硬件门铃/OpenAMP 配置，以及 `ic_shm` 物理窗口基址/长度与 `/dev/cord_ic_shm0` 字符设备驱动（`pgprot_writecombine` `mmap`） |
| **硬件安全岛** | 硬件看门狗、硬急停/STO 物理回路与安全继电器等板级安全机制 |

### 1.2 CordOS 负责（平台与运行时层）

| 范畴 | CordOS 交付物与责任 |
| :--- | :--- |
| **逻辑 profile 声明** | `deploy.yaml` 仅声明逻辑 `bsp_profile` 名称（如 `generic_arm64_rt`），**不写死内核补丁、DTS 路径或板级二进制** |
| **启动只读核验** | 启动时只读检查 `/proc/cmdline`、`/sys/devices/system/cpu/isolated`、`/proc/irq/*/smp_affinity` 与当前内核 flavor |
| **失配处置** | 按配置执行 `fail-fast` 拒启，或输出 RT 降级告警（`WARNING` / `CORD_FAULT_SAFETY_DEADLINE_WARN` 等诊断）并进入显式降级态 |
| **运行时契约** | 进程编排、线程绑核、`mlockall`、`SCHED_FIFO` 设置、安全页与 `manifest.d` 自省、`ic_shm` 目录与安全页布局 |

---

## 2. `deploy.yaml` 声明方式

- `deploy.bsp_profile` 只填逻辑名称（受 `^[a-z][a-z0-9_]{0,31}$` 约束），用于选择核验策略与告警文案，不携带内核补丁、DTS 或板级私有路径。
- 示例：

```yaml
deploy:
  robot_id: "biped_01"
  node_id: "ctrl_node"
  robot_model: "tpl_mixed_bus_biped"
  bsp_profile: "generic_arm64_rt"
  backend: real
```

- BSP 仓可提供与逻辑 `bsp_profile` 同名的说明文档或构建产物，但 CordOS 运行时不解析 BSP 私有格式，也不在运行时下载/应用内核补丁或 DTS。

---

## 3. 启动期只读核验与失配处置

启动阶段（`cord-hald` / `cordctl` 启动前）按 `bsp_profile` 声明的期望策略执行以下**只读**核验，严禁修改内核参数、IRQ 亲和性或设备树：

| 核验项 | 只读来源 | 期望判据（按 profile 配置） |
| :--- | :--- | :--- |
| **内核命令行** | `/proc/cmdline` | 包含期望的 `isolcpus` / `nohz_full` / `rcu_nocbs` / `irqaffinity` 等参数，且与 `deploy.yaml` 的 `cpu_layout` 一致 |
| **隔离核集合** | `/sys/devices/system/cpu/isolated` | 与 `deploy.yaml:isolated_cpus` 一致（或为其超集），且与 `housekeeping_cpus` 无交集 |
| **IRQ 亲和性** | `/proc/irq/*/smp_affinity` | RT 总线与 EC/CAN 设备 IRQ 落在隔离核集合内 |
| **内核 flavor** | 内核版本/flavor 标识（如 `/proc/version`、`uname -r`、`/sys/kernel/...` 只读属性） | 匹配 profile 期望的 `PREEMPT_RT` / Cobalt 实时内核 |

- **失配处置策略（按 `deploy.yaml` 配置，默认 `fail-fast`）**：
  1. **`fail-fast`**：任一硬核验项不满足即拒绝启动并输出明确诊断（指出失配项、实际值与期望值），不得带病进入 1kHz 硬实时主拍；
  2. **RT 降级告警**：仅对允许降级的软核验项（如非关键 IRQ 亲和性或可选启动参数）输出 `WARNING` 级 RT 降级告警并记入 `FaultJournal`/诊断，明确标记当前处于降级态，不得宣称已满足硬实时隔离。
- 核验结果随 `diag --json` 输出（含 `bsp_profile`、各项实际值与通过/降级状态），供 CI 与现场排障复核。
