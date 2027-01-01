# 总体架构、线程模型与术语

> 本文说明 CordOS 的核心分层、六大顶层目录职责、线程与时间域模型，以及全仓统一术语。详细二进制契约与接口签名见 [docs/reference/](../README.md)。

## 1. 设计目标与“两层一底座”

CordOS 面向分布式异构机器人，核心解决三个工程问题：
1. **硬件与上层解耦**：换电机、换总线（EtherCAT / SocketCAN / Serial）、换构型（人形 / 四足 / 机械臂）或切换真机与仿真时，上层控制与 AI 应用无需改代码。
2. **1kHz 硬实时路径零网络污染**：本地控制与状态全部走无锁共享内存，不引入 DDS 序列化与发布放大；跨板网桥与 ROS 2 桥均在独立进程物理隔离。
3. **跨形态唯一稳定 C ABI**：单机、Linux ↔ RTOS 跨核、跨板网络均只暴露同一套 `<cord/*.h>` 接口，不绑架应用 `main()`。

![CordOS 全景分层与配置驱动架构图](images/cordos-architecture.svg)

| 层级 | 核心组件 | 职责边界 |
| :--- | :--- | :--- |
| **上层应用与生态** | 用户控制/AI 进程、`cordctl`、`cord-record`、`cord-ros2d` | 只依赖 `<cord/*.h>` 与 `libcord.so`；按 Channel / Service / 安全页交互 |
| **统一通信底座** | `base/libcord`、`services/linkd` | 提供 `SNAPSHOT_RING`、`BLOB_POOL`、`SVC_RING` 与 1024B 多域安全页；跨板由 `cord-linkd` 在独立进程透明透传 |
| **确定性硬件与安全域** | `base/rdt`、`hal/`、`services/hald`、`services/periphd`、`bridges/simd`、`ports/rtos` | `cord-rdtc` 编译配置；`hal/` 提供零 POSIX 纯核心与 OS 总线；`cord-hald` 承载 1kHz `MasterLoop` 与 `SafetyCage`；RTOS 侧复用同一套纯核心 |

## 2. 六大顶层域布局

```text
cord/
├── base/        # 底座与契约：contracts/ (ABI 真相源)、libcord/ (C11 通信库)、rdt/ (配置编译器与示例)
├── hal/         # 统一硬件抽象：include/cord/hal/ (单向头)、core/ (零 POSIX 纯核心)、drivers/、bus/
├── services/    # 核心守护进程：hald/ (1kHz 硬件安全域)、periphd/ (非 RT 本体外设)、linkd/ (跨板网桥)
├── bridges/     # 可选外围生态：simd/ (多引擎仿真后端)、ros2d/ (可选旁路 ROS 2 桥)
├── ports/       # 跨平台导出：rtos/ (芯片无关 RTOS 导出模块，含 zephyr/module.yml)
├── tools/       # 运维与基准：cordctl/、cord-record/ (MCAP 录制)、benchmarks/ (S1–S4 压测)
├── examples/    # 下游最小接入示例（C11 读状态 + C++20 PD 控制）
└── packaging/   # systemd、tmpfiles.d、udev 与打包支持
```

**强制依赖方向（无环 DAG）**：
- `base/libcord` 不依赖 `hal/`、`services/`、`bridges/`，且严格零 JSON 依赖；
- `hal/include/`、`hal/core/`、`hal/drivers/` 严格零 POSIX 头文件，仅依赖 `<stdint.h>` 与 `<cord/*.h>`；
- `hal/include/cord/hal/` 内部严格单向：`bus.h` → `driver.h` → `device.h` / `transform.h`；进程后端接缝 `backend.h` 归属 `services/hald/include/cord/hald/backend.h`，不得回流 `hal/`；
- `bridges/ros2d` 与 `services/linkd` 均物理隔离在独立进程中，默认构建不污染核心 RT 进程。

## 3. 线程、调度与时间域模型

![CordOS 线程与数据流模型图](images/thread-and-dataflow.svg)

| 路径级别 | 代表线程 | 调度与核亲和 | 核心约束 |
| :--- | :--- | :--- | :--- |
| **L0 硬实时热路径** | `cord-hald` `MasterLoop`（每域 1 线程）、高频 WBC | 隔离核（`isolcpus` + `nohz_full` + `rcu_nocbs`），`SCHED_FIFO` + `mlockall` | 零堆分配、零文件 I/O、零互斥锁等待、有界自旋（≤10 µs）、RT 通道禁用 futex 唤醒 |
| **L1 异步 I/O 线程** | SocketCAN / Serial 收发线程、`ControlServiceHost`、`FaultJournal` 落盘 | 非隔离核，常规或中低实时优先级 | 经无锁双缓冲邮箱与 `MasterLoop` 交汇；控制面与慢 I/O 绝不阻塞 1kHz 主拍 |
| **L2 跨板与生态进程** | `cord-linkd`、`cord-periphd`、`cord-record`、`cord-simd`、`cord-ros2d` | 非隔离核，普通调度 | `cord-linkd` 采用 `CTRL`（UDP + DSCP EF）与 `BULK/SVC`（TCP）双车道物理分离，防止大包阻塞控制流 |

**时间域约定**：
- 所有同机时间戳均使用 `CLOCK_MONOTONIC` 纳秒（`stamp_mono_ns`），严禁使用 `CLOCK_REALTIME` 计算周期或超时；
- 跨核（`ic_shm`）与跨板（`cord-linkd`）场景下，禁止直接拿远端节点时间戳与本机时钟相减判超时——远端活体以接收端观测到的单调序号推进与本机 `CLOCK_MONOTONIC` 到达间隔为准；
- 仿真锁步模式下，`MasterLoop` 通过 `cord_clock_t` 虚拟时钟推进，业务逻辑与真机保持同一时序接口。

## 4. 核心术语表

| 术语 | 含义 |
| :--- | :--- |
| **RDT** | Robot Device Tree，由 `robot.yaml`（本体拓扑与安全限值）与 `deploy.yaml`（部署、核绑定、跨板路由）组成，经 `cord-rdtc` 编译为 `resolved_rdt.json` |
| **Domain（硬件域）** | 独立的实时控制与故障隔离单元（最多 12 个，安全页每域占 64B 独立缓存行）；单域或 `local` 组故障不连坐承重域 |
| **Actuator Group** | 执行器分组（如 `main`、`left_arm`、`hand`），对应一组 `cord/actuator/<group>/{state,cmd}` 通道与独立超时策略 |
| **SafetyPage** | 1024B 多域安全状态页（`cord/sys/safety/state`），包含 64B 全局行（`CL1`）与 12 个 64B 域槽；`libcord` 仅提供原语，策略归属 `SafetyCage` |
| **SNAPSHOT_RING** | 单写多读无锁快照环（`seqlock` + `cord_pdi_copy_words32`），用于 1kHz 关节/IMU/力传感器状态与指令 |
| **BLOB_POOL** | 多槽租约零拷贝大对象池（Dekker 屏障 + 读者位图），用于同机相机图像/深度/点云零整帧拷贝 |
| **SVC_RING** | 8 槽请求/应答控制面环（槽 0 专留 `ESTOP`/降级，OFD 文件锁自动回收崩溃客户端槽位） |
| **ic_shm** | 面向异构多核（如 Linux A55 ↔ Zephyr M7）的非缓存共享内存通道，严格零 ARM64 RMW 指令 |
| **manifest.d** | `/run/cord/manifest.d/<producer>.json` 分片自省目录，供 `cordctl` 与 `cord-record` 发现活跃通道 |

## 延伸阅读

- [硬件抽象层与安全笼设计](hal-and-safety.md)
- [通信底座、守护进程与工具](daemons-tools.md)
- [libcord C11 ABI 规范](../reference/libcord-abi.md) · [RDT 配置规范](../reference/rdt-config.md)
