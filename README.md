# CordOS（`cord` · 通用开源分布式机器人操作系统）

> **AI 是大脑，CordOS 是机器人的脊髓。**
> 开源协议：**Apache-2.0**（见 [LICENSE](LICENSE)） · 协同生态：[cord](https://github.com/Aurobear/cord) · [cord-bsp](https://github.com/Aurobear/cord-bsp) · [cord-firmware](https://github.com/Aurobear/cord-firmware)
> 状态：六大根域（`base/`、`hal/`、`services/`、`bridges/`、`ports/`、`tools/`）全部核心模块已就位，通过 x86_64/ASan/TSan/ARM64/`ports/rtos` 离线门禁与 `frdm-imx95`（`PREEMPT_RT`）实板联调与压测。

面向分布式异构机器人的通用开源统一平台：**硬件与上层彻底解耦、全栈纯 C11/C++20 零 Python、单机 / 跨核 / 跨板只暴露唯一一套稳定 C ABI（`libcord`）、1kHz 硬实时零网络污染。**

完整架构与模块级约束文档入口：**[docs/README.md](docs/README.md)**。

---

## 快速上手：根目录构建与门禁（容器内 x86_64 / ARM64 交叉编译）

以下命令均直接在仓库根目录执行（构建产物落在 `build/cord/`，不污染源码树）：

```sh
# x86_64 原生配置、编译、单测与门禁
make x86_dev_defconfig
make build                      # cmake + ninja，产物位于 build/cord/x86_64
make test                       # ctest（含 base/hal/services/bridges/tools 全套单测）
sh scripts/check_style.sh       # 零 Python / 零堆分配 / 裸 assert 等轻量规范巡检
sh scripts/check_link_purity.sh build/cord/x86_64/install

# 一键串联配置 + 构建 + 安装 + ctest + 两个门禁脚本
make check

# ARM64 交叉编译（需容器内已安装 aarch64-linux-gnu 交叉工具链）
make frdm_imx95_defconfig
make install-arm64              # 先编宿主 cord-rdtc，再交叉编译并安装至 build/cord/arm64/install
                                # 末尾自动执行 check_link_purity.sh build/cord/arm64/install
```

> 交叉构建时 `--emit-abi-check` 等代码生成步骤由宿主机原生 `cord-rdtc` 执行（`make arm64` 自动注入 `CORD_RDTC_HOST_BIN`），不会直接运行 ARM64 ELF。

---

## 一、五层长期技术演进蓝图（北极星）

| 演进层级 | 未来终态架构 | 解决的核心痛点 | 当前工程现实与过渡方案 |
| :--- | :--- | :--- | :--- |
| **1. 硬件与通信层** | 车规级单芯片异构域控（大算力 NPU/GPU + 大核 CPU + 实时核）+ TSN 一网到底 + 关节模组自描述即插即用 | 消灭“x86 + 算力盒”跨机延迟，终结 EtherCAT / CAN / 485 总线割裂与手动配表 | 分层混用：关节层 3–5 年内继续用低成本、生态成熟的 **IgH EtherCAT + SocketCAN/CAN-FD + Serial**；TSN 优先用于板间/多机骨干网；x86 + Orin 双板向高算力单域控演进 |
| **2. 基础内核层** | AMP / Hypervisor 混合关键级架构：Linux（AI 与应用域）+ RTOS（硬实时控制与安全域）物理隔离，核间走零拷贝共享内存 | 彻底隔离 Linux 内核抖动、中断干扰和崩溃风险，实现安全降级与秒级启动 | **纯 Linux（`PREEMPT_RT` + `isolcpus`）为一等默认形态**（覆盖当前主流单机/双板全 Linux 分层部署）；面向未来车规级高算力异构域控可选开 `CONFIG_CORD_IC_SHM=y`，由 RTOS 实时核经 **门铃/OpenAMP + Non-Cacheable 共享区（`ic_shm`）** 与 Linux 协同（本仓以 `frdm-imx95` 作低成本跨核机制验证板） |
| **3. 机器人应用层 OS / 跨机运行时** | 统一分布式通信底座 + 确定性硬件安全域（RDT 设备树 + 无锁共享内存 + 透明跨机透传 + 全局安全守护） | 彻底解耦异构硬件、电机数量与上层业务；消灭 ROS 2 / DDS 内部性能开销与多套 SDK 割裂，实现单机/跨核/跨机无缝切换 | **自主研发 CordOS“两层一底座”（零 AimRT / 零 Python 依赖）**：底层用原生 C/C++ `cord-rdtc` + `alignas(64)` 128B/256B 对齐无锁共享内存（`local_shm` / 可选 `ic_shm`）吞掉总线差异；跨板用非隔离核 **C11 + `zenoh-c` 纯字节透传（`cord-linkd`）** 替代 DDS，ROS 2 退居旁路（`cord-ros2d`）作为外部 SDK 桥接 |
| **4. 算法与控制层** | 快慢双系统隐空间原生融合（LLM/JEPA 慢思考 + 高频 RL/WBC 快执行）+ 确定性“安全笼”（数学/硬件级防撞限幅） | 打破大模型几百毫秒延迟与底层 1kHz 运控的频率鸿沟，防止神经网络“幻觉”带来的物理安全风险 | 三级异步流水线：上层 VLA/JEPA（10–30Hz）输出 `Action Chunk` → 底层 RL/WBC（50–500Hz）跟踪 → 共享内存 + 伺服（1kHz+）执行；中间硬加 **`SafetyCage` 安全笼**与基于单调序号的陈旧数据看门狗 |
| **5. 研发与编译范式** | 仿真与世界模型成为“跨平台编译器”：输入本体模型（URDF）与任务目标，自动蒸馏生成适配该本体的端侧策略权重 | 解决硬件构型异构导致“换一台机器就要重写驱动适配与重调运控参数”的顽疾 | 配置驱动 + Sim2Real：底层靠 RDT + 统一 `libcord` 实现换机与真机/多引擎仿真（`cord-simd`）切换免改代码；上层逐步用仿真强化学习替代部分手工编写的传统运控代码 |

---

## 二、CordOS 架构总览（“两层一底座”）

![CordOS 全景分层与配置驱动架构图](docs/01-overview/images/cordos-architecture.svg)

```text
================================================================================
[上层应用与工具层]  全员只认唯一入口 libcord (Channel + Service)，不绑架 main()
================================================================================
  |-- 1kHz 硬实时运控 (WBC / MPC / 高频 RL)     C11 / C++20 / Rust，进程内零网络库
  |-- 10-200Hz AI / VLA / 视觉 / 雷达 / 规划    C++20 直连（核心零 Python；外部语言可按 C ABI 自行绑定）
  |-- 标配工具、外设与旁路桥                    cordctl / cord-record(MCAP) / cord-periphd / cord-ros2d
        |
        |   唯一稳定 C ABI: <cord/*.h> (Channel + Service + 1024B 多域安全页 + manifest 自省)
        v
================================================================================
[统一通信与状态底座]  base/libcord/ —— 通信语义与传输介质彻底解耦
================================================================================
  |-- local_shm    /run/cord/{shm,locks}/ 纯 C11 无锁 SHM (192B头 / 1024B多域安全页 / Actuator Groups / Blob / 8槽RPC)
  |-- ic_shm       Linux <-> 实时核 RTOS 同布局 (可选 CONFIG_CORD_IC_SHM=y，面向车规级异构域控，无 RMW 32位屏障)
  `-- cord-linkd   独立进程 services/linkd/ · 非隔离核可选 · C11+zenoh-c 双车道纯字节透传(零翻译 + manifest 同步)
        ^
        v
================================================================================
[确定性多域硬件安全域]  Peer Domains: services/hald/ (Linux，默认) <-> ports/rtos/ (可选 RTOS 实时核)
================================================================================
  |-- RDT 与原生编译器      base/rdt/: robot.yaml(domains/groups/profiles) + deploy.yaml + C++20 cord-rdtc + 原子标定盘
  |-- HalDomain / SafetyCage 每域独立 6 态 FSM + local/global 联锁 + 48 项保护 + 三段式静默排空
  |-- 统一硬件抽象层 (hal/)  单向头 bus.h -> driver.h -> device.h(cord_hal_device_t) -> transform.h + drivers/ + bus/
  `-- HardwareBackend 接缝  RealBackend(igh/socketcan/serial) | MockBackend | SimBridgeBackend -> bridges/simd/ (cord-simd)
```

---

## 三、约束文档导航与演进阶段

| 目录 / 文档 | 权威内容 |
| :--- | :--- |
| [docs/README.md](docs/README.md) | 唯一文档总导览、初次阅读路径与变更纪律 |
| [docs/01-overview/](docs/01-overview/architecture.md) | 总体架构（`architecture.md` + 全景 SVG）、[术语表](docs/01-overview/glossary.md)、[线程与时间域模型](docs/01-overview/thread-and-timing.md)（+ 线程数据流 SVG） |
| [docs/02-contracts/](docs/02-contracts/libcord-abi.md) | 跨模块稳定契约：[RDT 配置规范](docs/02-contracts/rdt-spec.md)（18 条不变量）、[libcord 纯 C11 ABI](docs/02-contracts/libcord-abi.md)（37 API / POD / 安全页）、[全栈错误码与诊断](docs/02-contracts/error-and-diag.md)、[BSP 职责边界契约](docs/02-contracts/bsp-contract.md) |
| [docs/03-modules/](docs/03-modules/hal/README.md) | 按 6 大根域模块一一对应的设计与约束卡：[libcord](docs/03-modules/libcord.md) · [rdt](docs/03-modules/rdt.md) · [hal](docs/03-modules/hal/README.md)（含 [plugin-abi](docs/03-modules/hal/plugin-abi.md) & [safety-cage](docs/03-modules/hal/safety-cage.md) + 状态机 SVG）· [linkd](docs/03-modules/linkd.md) · [periphd](docs/03-modules/periphd.md) · [tools](docs/03-modules/tools.md) · [sim-and-bridges](docs/03-modules/sim-and-bridges.md) |
| [docs/04-standards/](docs/04-standards/engineering-gates.md) | 全仓规范与门禁：[接口与风格](docs/04-standards/interface-and-style.md) · [C11](docs/04-standards/coding-c11.md) · [C++20](docs/04-standards/coding-cpp20.md) · [实时与安全](docs/04-standards/realtime-and-safety.md) · [工程门禁与压测](docs/04-standards/engineering-gates.md) · [评审与测试](docs/04-standards/review-and-testing.md) · [文档编写约定](docs/04-standards/doc-writing-guide.md) 及 4 篇任务开发范式 |
| [docs/05-tracking/](docs/05-tracking/risks.md) | 动态工程台账：[风险台账](docs/05-tracking/risks.md)（R1–R10）· [全局技术债](docs/05-tracking/TODO.md) |

- 机器格式与静态分析基线：[.clang-format](.clang-format) · [.clang-tidy](.clang-tidy)
- 构建环境与仓库执行约束：[AGENTS.md](AGENTS.md)
- 版本管理：默认主分支 `main`，许可协议见 [LICENSE](LICENSE)；`build/`、本地环境和凭据不提交。
