# CordOS (`cord`)

> **AI 是大脑，CordOS 是机器人的脊髓。**
> 面向分布式异构机器人的开源实时通信与硬件安全底座：全栈纯 C11/C++20 零 Python、单机 / 跨核 / 跨板统一稳定 C ABI（`libcord`）、1kHz 硬实时路径零网络污染。

[![License: Apache-2.0](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](LICENSE)

协同开源生态：**[cord](https://github.com/Aurobear/cord)**（核心 OS 与通信底座，本仓） · **[cord-bsp](https://github.com/Aurobear/cord-bsp)**（Linux 跨核内核模块与板级支持） · **[cord-firmware](https://github.com/Aurobear/cord-firmware)**（Zephyr RTOS 实时核固件）

---

## 为什么选择 CordOS

1. **硬件与上层彻底解耦**：用声明式 RDT（`robot.yaml` + `deploy.yaml`）和统一 `hal/` 设备模型屏蔽 EtherCAT、SocketCAN、Serial 与电机/构型差异；换机器人或切换真机/仿真，上层控制与 AI 进程零改码。
2. **本地无锁共享内存，消灭 DDS 热路径开销**：1kHz 关节/IMU/力传感器走 `SNAPSHOT_RING`（单写多读无锁快照），相机/点云走 `BLOB_POOL`（同机端到端零整帧拷贝），控制面走 8 槽 `SVC_RING`（槽 0 专留急停，崩溃自动清槽）。
3. **跨形态唯一 C ABI**：单机 `local_shm`、Linux ↔ RTOS 跨核 `ic_shm`（零 ARM64 RMW 指令）、跨板 `cord-linkd`（纯 C11 双车道 UDP CTRL + TCP BULK/SVC），全部暴露同一套 `<cord/*.h>` 接口，不绑架应用 `main()`。
4. **确定性安全笼（`SafetyCage`）**：多域独立 6 态 FSM、局部故障不连坐承重域、`ESTOP` 终态无出边、故障禁止自愈、两阶段原子标零。
5. **零 Python、易打包部署**：原生 C++20 `cord-rdtc` 编译器 + 纯 CMake/Ninja 构建 + `libcord.pc` / `find_package(cord)` + 一键生成 `.tar.gz` 与 `.deb`。

---

## 架构总览

![CordOS 全景分层与配置驱动架构图](docs/architecture/images/cordos-architecture.svg)

```text
cord/
├── base/        # contracts (ABI 真相源) · libcord (C11 通信库) · rdt (cord-rdtc 编译器与示例)
├── hal/         # 单向头 bus->driver->device/transform · core (零 POSIX 纯核心) · drivers · bus
├── services/    # cord-hald (1kHz 硬件安全域) · cord-periphd (非 RT 外设) · cord-linkd (跨板网桥)
├── bridges/     # cord-simd (仿真进程) · cord-ros2d (可选旁路 ROS 2 桥，默认关闭)
├── ports/       # rtos/ (芯片无关 RTOS 导出，含 zephyr/module.yml)
├── tools/       # cordctl (观测/解码/RPC) · cord-record (MCAP 录包) · benchmarks (S1–S4 压测)
├── examples/    # 下游独立接入示例 (hello_joint_reader C11 · minimal_pd_ctrl C++20)
└── packaging/   # systemd · tmpfiles.d · udev · CPack (.tar.gz / .deb)
```

---

## 实板性能摘要（NXP FRDM-i.MX95 · ARM64 `PREEMPT_RT`）

以下数据均在真实硬件（6× Cortex-A55，`Linux 7.2.8-rt5+ PREEMPT_RT`，CPU 5 隔离核，真实 `/dev/shm` tmpfs）实测获得；完整测试条件与容器基线见 [tools/benchmarks/BASELINE.md](tools/benchmarks/BASELINE.md)。

| 场景 | 工况 | 完整性 | 实测延迟分位（P50 / P99 / Max） |
| :--- | :--- | :--- | :--- |
| **本机 1kHz 运控（S1 30s）** | 32 关节（4KB）1kHz 稳态 30,000 帧 | 0 missed · 0 tears | `wbc`: **28.7 / 61.7 / 106.6 µs** |
| **100 自由度三域隔离（S1）** | 36 轴 1kHz + 32 轴 500Hz + 32 轴 200Hz，注入局部 `FAULT` | 0 missed · 局部故障零连坐 | `lower_1khz`: **59.7 / 152.8 / 188.7 µs** |
| **6 MB 图像零拷贝（S2）** | 6 MB × 30 Hz 双消费者零拷贝租约 | 0 missed · 0 corrupt · 零堆增长 | `acquire`: **2.5–3.2 / 3.1–3.8 µs** |
| **本机 8 槽 RPC（S4）** | 1000 次串行 + 7/8 线程并发 + `SIGKILL` 槽回收 | 0 BUSY · 0 泄漏 | 串行 RTT: **32.0 / 44.5 / 65.8 µs** |
| **1 Gbps 有线跨机 `cord-linkd`** | Ubuntu x86_64 ↔ FRDM-i.MX95（直连网线 ping 150 µs） | 1000× RPC + 3000× CTRL + 256KB×30Hz BULK 零丢帧 | 跨机 RPC RTT: **672.8 / 924.2 / 1263.9 µs**（单向 P50 **336 µs**） |
| **A55 ↔ M7 跨核 `ic_shm`** | Cortex-M7 Zephyr 1024 Hz → A55 `/dev/cord_ic_shm0` | 5,000 帧 1023.95 Hz · 0 missed · 0 RMW | 帧间隔 **0.977 / 0.980 ms**（跨核 p99 抖动 **3 µs**） |
| **三端 1 Gbps 联调** | M7 1024 Hz → A55 `cord-linkd` → Ubuntu x86_64 | 3,000 帧 1024.0 Hz · 0 missed · 0 crc_err | 帧间隔 **0.969 / 1.19 ms** |

---

## 5 分钟快速上手

### 1. 编译、安装与运行门禁

```sh
# 原生 x86_64 配置、编译、安装与全套单测
make x86_dev_defconfig
make check

# 生成可分发安装压缩包与 Debian 包（.tar.gz + .deb）
make package-x86

# 交叉编译并打包 ARM64（需要 aarch64-linux-gnu 工具链）
make frdm_imx95_defconfig
make install-arm64
make package-arm64
```

### 2. 跑一个本地 1kHz `Mock` 闭环

```sh
export CORD_RUNTIME_DIR=/dev/shm/cord-demo
export PATH=$PWD/build/cord/x86_64/install/bin:$PATH
mkdir -p "$CORD_RUNTIME_DIR" /tmp/cord-demo/cfg
cp -r base/rdt/examples/minimal_quadruped/* /tmp/cord-demo/cfg/
sed -i 's/backend: real/backend: mock/g' /tmp/cord-demo/cfg/deploy.yaml

# 1. 编译内置 12 轴四足示例配置
cord-rdtc compile \
  --robot /tmp/cord-demo/cfg/robot.yaml \
  --deploy /tmp/cord-demo/cfg/deploy.yaml \
  --abi-slots base/contracts/abi_slots.json \
  --out /tmp/cord-demo/resolved_rdt.json

# 2. 启动 1kHz Mock 硬件安全域（另一个终端执行下方观测命令）
cord-hald --rdt /tmp/cord-demo/resolved_rdt.json --backend mock

# 3. 实时观测安全页、通道帧率与解码后的关节状态
cordctl status
cordctl chan list
cordctl chan hz cord/actuator/main/state --window 1000 --count 3
cordctl watch cord/actuator/main/state --decode --count 2
```

### 3. 下游应用接入示例

安装完成后，任意外部 C11 / C++20 工程可直接通过 `find_package(cord CONFIG REQUIRED)` 或 `pkg-config libcord` 链接，参见两个独立可编译示例：
- [examples/hello_joint_reader](examples/hello_joint_reader/)（C11 零拷贝读取关节状态与安全页）
- [examples/minimal_pd_ctrl](examples/minimal_pd_ctrl/)（C++20 最小闭环 PD 控制写入）

---

## 文档导航

完整索引见 **[docs/README.md](docs/README.md)**：

| 主题 | 文档 |
| :--- | :--- |
| **上手与部署** | [5 分钟快速上手](docs/guide/quickstart.md) · [安装、打包与部署](docs/guide/install-deploy.md) · [上层应用接入](docs/guide/app-integration.md) |
| **组网与跨核** | [多机跨板通信（`cord-linkd`）](docs/guide/networking.md) · [异构跨核与 RTOS（`ic_shm`）](docs/guide/intercore-rtos.md) |
| **架构与安全** | [总体架构与术语](docs/architecture/overview.md) · [HAL 与安全笼](docs/architecture/hal-and-safety.md) · [守护进程与工具](docs/architecture/daemons-tools.md) |
| **契约参考** | [libcord C11 ABI](docs/reference/libcord-abi.md) · [RDT 配置规范](docs/reference/rdt-config.md) · [HAL 插件 ABI](docs/reference/hal-plugin-abi.md) · [错误码索引](docs/reference/error-codes.md) · [BSP 边界](docs/reference/bsp-boundary.md) |
| **参与贡献** | [CONTRIBUTING.md](CONTRIBUTING.md) · [编码规范与门禁](docs/contributing/coding-and-gates.md) · [扩展开发指南](docs/contributing/extending.md) · [工程状态与风险](docs/contributing/status-and-risks.md) |

---

## 许可协议

本项目采用 [Apache License 2.0](LICENSE) 开源；其中可选 EtherCAT 插件 `libcord-bus-igh.so` 仅在启用 IgH 时以动态库方式经 `dlopen` 加载 `libethercat.so`（LGPLv2.1），核心代码不链接任何 GPL/LGPL 静态代码。
