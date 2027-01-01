# CordOS 架构、契约与工程规范文档总导览

> 项目名：**CordOS** · 唯一技术词根：**`cord`** · 适用分支：`feat/robot-os-v2`
> 维护原则：**同一工程契约只在唯一权威文档定义，其余文档仅做链接引用，不复制正文。**
> 依赖方向（单向）：`04-standards/playbooks` & `03-modules/*` → `02-contracts/*` & `04-standards/*` → `01-overview/*`。

## 初次阅读路径

1. 先看 [CordOS 总体架构](01-overview/architecture.md)（内含全景 SVG 架构图）与 [全栈统一术语表](01-overview/glossary.md)，建立“两层一底座”与三正交抽象的整体心智模型；
2. 再读 [线程模型、核隔离与时间域契约](01-overview/thread-and-timing.md)（内含线程与无锁数据流 SVG）与 [libcord 纯 C11 ABI 契约](02-contracts/libcord-abi.md)，理解通信与安全真相源；
3. 动手写码前，先读目标模块的 `03-modules/<mod>` 顶部**“模块约束卡”**、对应 `04-standards/` 规范与任务范式（`04-standards/playbooks/`），并扫一遍 [风险台账](05-tracking/risks.md) 与 [技术债台账](05-tracking/TODO.md)。

---

## 01 · 认识 CordOS（`01-overview/`）

| 文档 | 唯一权威职责 | 面向读者 |
| :--- | :--- | :--- |
| [architecture.md](01-overview/architecture.md) | 两层一底座、三正交抽象、全 Linux 一等形态与异构域控可选扩展、四级命名、四档插件、4 条生命周期铁律、目录树与 M1–M4 路线图（附 `cordos-architecture.svg`） | 全体成员 |
| [glossary.md](01-overview/glossary.md) | 全栈核心术语、唯一词根与常见误用禁区 | 全体成员 |
| [thread-and-timing.md](01-overview/thread-and-timing.md) | 隔离核/非隔离核划分、各守护进程线程拓扑、信号安全边界与单调时间域契约（附 `thread-and-dataflow.svg`） | 底座 / HAL / 网桥 / 工具 |

## 02 · 跨模块稳定契约（`02-contracts/`）

| 文档 | 唯一权威职责 | 面向读者 |
| :--- | :--- | :--- |
| [rdt-spec.md](02-contracts/rdt-spec.md) | `robot.yaml` / `deploy.yaml` / 标定分级 / `abi_slots.json` / `resolved_rdt.json` 与 18 条启动前硬不变量 | 配置 / 驱动 / 整机集成 |
| [libcord-abi.md](02-contracts/libcord-abi.md) | `<cord/*.h>` 纯 C11 ABI、类 Linux 6 条演进纪律、37 个核心 API、192B 通道头 + 1024B 12 域安全页 + 全套 POD 与 12 个控制结构体、三大并发协议与 `ic_shm` | 底座 / 运控 / 跨核 / 工具 |
| [error-and-diag.md](02-contracts/error-and-diag.md) | 两层错误表达、平台分层 32 位故障码段、四级严重度与 FSM 映射、厂商错误查表红线、热路径无锁日志与 `diag --json` 契约 | 全体开发者 / 排障与测试 |
| [bsp-contract.md](02-contracts/bsp-contract.md) | 外部 BSP 仓与 CordOS 的职责边界：内核/DTS/启动参数/驱动/RTOS 固件与 `ic_shm` 物理窗口归 BSP，CordOS 仅声明逻辑 `bsp_profile` 并启动只读核验 | 整机集成 / BSP / 平台 |

## 03 · 模块设计与专属约束卡（`03-modules/`）

| 模块文档 | 对应源码 | 唯一权威职责 |
| :--- | :--- | :--- |
| [libcord.md](03-modules/libcord.md) | `base/libcord/` | 统一通信底座约束卡、内部文件分工、三端屏障与无 RMW 落盘细则 |
| [rdt.md](03-modules/rdt.md) | `base/rdt/` | 原生 `cord-rdtc` 约束卡、跨架构二进制确定性哈希与交叉引导 |
| [hal/README.md](03-modules/hal/README.md) | `hal/core/` + `hal/bus/` + `services/hald/` | 硬件与安全域约束卡（L1 纯核心 vs L2/L3 OS 壳）、多域 `HalDomain` 铁律与 `MasterLoop` 1kHz 9 步闭环 |
| [hal/plugin-abi.md](03-modules/hal/plugin-abi.md) | `hal/include/cord/hal/` | 4 套纯 C 插件 ABI（`driver.h` / `bus.h` / `transform.h` / `backend.h`） |
| [hal/safety-cage.md](03-modules/hal/safety-cage.md) | `hal/core/safety/` | `SafetyCage` 6 子模块、6×6 状态机（附 `safety-fsm-interlock.svg`）、控制面 JSON 幂等信封与 48 项保护映射 |
| [linkd.md](03-modules/linkd.md) | `services/linkd/` | `cord-linkd` 约束卡、96B 线协议、12 域代理安全页 `PROXY_STALE`、双车道防 HoL 与 Tokio 核锁死 |
| [periphd.md](03-modules/periphd.md) | `services/periphd/` | `cord-periphd` 约束卡、半双工单 IO 线程影子态与 `estop_only_mask` 不连坐边界 |
| [tools.md](03-modules/tools.md) | `tools/` | `cordctl` 确定性退出码与编排、`cord-record` 纯 C11 CDR1 与防爆盘 MCAP |
| [sim-and-bridges.md](03-modules/sim-and-bridges.md) | `bridges/{simd,ros2d}/` | 独立感知进程规范、`cord-simd` 多物理引擎可插拔架构与 `cord-ros2d` 旁路隔离 |

## 04 · 开发规范、工程门禁与开发范式（`04-standards/`）

| 文档 | 唯一权威职责 |
| :--- | :--- |
| [interface-and-style.md](04-standards/interface-and-style.md) | 接口与数据语义（`design-*`）、双语命名、物理量单位后缀、三层注释法与魔数/硬编码判据 |
| [coding-c11.md](04-standards/coding-c11.md) | C11 规范（浅嵌套、`goto` 逆序单出口清理、公共头纯净度、屏障封装、禁递归/VLA） |
| [coding-cpp20.md](04-standards/coding-cpp20.md) | C++20 规范（`rt_pure_core` 禁异常/RTTI、头文件分层、类声明台阶、RAII 与厂商 `sdk/` 密封） |
| [realtime-and-safety.md](04-standards/realtime-and-safety.md) | 热/冷路径分级、零分配与隐式分配清查、拷贝预算、缓存行防伪共享、`mlockall`、`NaN`/回绕/对齐/信号安全、原子落盘与输入零信任 |
| [engineering-gates.md](04-standards/engineering-gates.md) | 编译器硬化档位、`.clang-format`/`.clang-tidy`/`check_style.sh`、Sanitizer、许可证防火墙、`abidiff`/`DT_NEEDED`/`RUNPATH`、五档验收与 `S1–S4` 压测基线 |
| [review-and-testing.md](04-standards/review-and-testing.md) | 评审两道分工、全量规则四态对照、Critical 触发路径、测试防假绿与假时钟故障注入 |
| [doc-writing-guide.md](04-standards/doc-writing-guide.md) | 文档读者优先序、L1–L4 深度、代码入口前置、移除案例自检、对外配置注释边界与 SVG 图文同步 |
| **任务开发范式（`playbooks/`）** | [新增机型与 RDT 装配](04-standards/playbooks/add-robot-and-rdt.md) · [接入新驱动或插件](04-standards/playbooks/add-driver-or-plugin.md) · [演进 libcord ABI](04-standards/playbooks/evolve-abi.md) · [高频链路性能排障](04-standards/playbooks/optimize-hot-path.md) |

## 05 · 动态工程台账（`05-tracking/`）

| 文档 | 唯一权威职责 |
| :--- | :--- |
| [risks.md](05-tracking/risks.md) | 全局高危防回退风险台账（R1–R10） |
| [TODO.md](05-tracking/TODO.md) | 全局技术债与待办台账（三问范式，按里程碑清理） |

---

## 变更纪律

1. 修改任何 POD 结构体字段、通道偏移、哈希口径、故障码段或插件函数表前，必须先更新 `02-contracts/` / `03-modules/` 权威文档与 `abi_slots.json`，再改代码；
2. 任何实现不得绕过 [engineering-gates.md](04-standards/engineering-gates.md) 中的编译硬化、`check_style.sh`、`DT_NEEDED`、`abidiff` 与安全故障注入验收；
3. 修改架构分层、线程隔离或状态机转移时，同一变更必须同步核对对应 SVG 图与本导览索引；
4. 长期架构与规范文档仅引用文件路径与符号名，不写死易漂移的源码行号。
