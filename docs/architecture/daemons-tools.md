# 通信底座、守护进程与工具

> 本文汇总 `base/`、`services/`、`bridges/`、`ports/`、`tools/` 各核心组件的职责、入口与边界，方便快速定位源码与排查问题。

## 1. 底座层（`base/`）

### `base/contracts/`
- 存放跨模块与跨语言的二进制布局真相源：`abi_slots.json`、`hal_abi_slots.json` 以及 JSON Schema。
- `cord-rdtc --emit-abi-check` 直接消费这些文件生成 `sizeof`/`offsetof`/`alignof` 断言测试，确保文档、C11 头与 C++20 头零偏移漂移。

### `base/libcord/`（`libcord.so`）
- **定位**：全系统唯一的纯 C11 无锁通信库（零堆分配、零 JSON、零网络依赖，符号可见性由 `base/libcord/src/libcord.map` 严格冻结）。
- **核心原语**：
  - `local_shm`：`/run/cord/{shm,locks}/` 原子建文件、OFD 文件锁、单写者互斥与 `superseded` 会话替换检测；
  - `snapshot_ring`：N 槽无锁快照环 + `cord_pdi_copy_words32()` 确定性拷贝；
  - `blob_pool`：多槽租约 + Dekker 屏障零拷贝大对象池；
  - `svc_ring`：8 槽双半区请求/应答环（槽 0 专留 `ESTOP`/降级，写后读全屏障，崩溃客户端自动清槽）；
  - `safety_page`：1024B 多域安全页原子原读/原写原语；
  - `ic_shm`：跨核共享内存读者（ARM64 强制 `-mno-outline-atomics`，零 RMW 指令）。
- **权威规范**：[libcord C11 ABI 规范](../reference/libcord-abi.md)。

### `base/rdt/`（`cord-rdtc`）
- **定位**：原生 C++20 配置编译器（内置轻量 YAML/JSON 解析与 SHA-256，零 Python 依赖）。
- **职责**：将 `robot.yaml` + `deploy.yaml` 展开 `profiles` 模板，强检 18 条安全/拓扑/隔离不变量（含 `--cluster` 跨板路由环路检测），产出确定性哈希的 `resolved_rdt.json` 与 ABI 断言代码。
- **权威规范**：[RDT 配置规范](../reference/rdt-config.md)。

## 2. 核心守护进程（`services/`）

| 进程 | 源码目录 | 核心职责 | 关键边界 |
| :--- | :--- | :--- | :--- |
| **`cord-hald`** | `services/hald/` | 1kHz 硬实时多域硬件安全域，承载 `MasterLoop`、`SafetyCage`、`ControlServiceHost` 与 `Real`/`Mock`/`SimBridge` 三后端 | 唯一写全局安全页 `CL1` 与预创建执行器下行通道；严禁引入网络库 |
| **`cord-periphd`** | `services/periphd/` | 非 RT 本体外设守护进程（电源板、BMS、低速 IO Bank、外设串口） | 直接复用 `hal/core/device`、`hal/drivers/periph` 与 `hal/bus/serial`；通过保留安全槽上报外设急停，绝不阻塞 `cord-hald` |
| **`cord-linkd`** | `services/linkd/` | 独立进程跨板纯字节网桥，按 `deploy.yaml` 的 `routes` 在本地预创建远端影子 SHM，让上层应用跨机零改码 | 纯 C11 双车道：`CTRL` 走 UDP（DSCP EF）保实时，`BULK`/`SVC` 走 TCP（512 KiB 缓冲 + 非阻塞尾续写 + `TCP_QUICKACK` + 150 µs 自适应 `ppoll`）防队头阻塞；零业务逻辑翻译 |

## 3. 可选外围生态（`bridges/`）

| 进程 | 源码目录 | 开关 | 职责与隔离 |
| :--- | :--- | :--- | :--- |
| **`cord-simd`** | `bridges/simd/` | `CONFIG_CORD_SIMD` | 引擎无关仿真进程（内置运动学后端，可扩展 MuJoCo 等物理引擎），经私有 `SimPlantPDI` 与 `cord-hald --backend sim_bridge` 锁步同步，与真机共用同一套 `SafetyCage` 和并联变换 |
| **`cord-ros2d`** | `bridges/ros2d/` | `CONFIG_CORD_BRIDGE_ROS2`（默认 `n`） | 可选旁路 ROS 2 桥，仅做 `libcord` SHM 与外部 ROS 2 Topic/Service 的边缘桥接，不进入核心控制闭环 |

## 4. 跨平台导出（`ports/`）

- **`ports/rtos/`**：芯片无关的通用 RTOS 纯 C/C++ 核心导出入口（`cord_rtos`），内含 `zephyr/module.yml`，允许 `cord-firmware` 等外部 RTOS 仓库以零 Python 方式直接引入公共头文件、变换、驱动与安全纯核心；支持 `CORD_RTOS_ENABLE_CXX=OFF` / `CORD_RTOS_ENABLE_DRIVERS=OFF` 以兼容 `CONFIG_MINIMAL_LIBC`。
- **详细集成指南**：[异构跨核与 RTOS 指南](../guide/intercore-rtos.md)。

## 5. 运维工具与压测（`tools/`）

| 工具 | 源码目录 | 核心能力 |
| :--- | :--- | :--- |
| **`cordctl`** | `tools/cordctl/` | 现场排障与观测 CLI：`status`（活动分片与控制服务）、`state get`（1024B 安全页）、`chan list`、`chan info`、`chan hz`（帧率与分位抖动）、`watch --decode`（原生 POD 字段解码）、`diag --json` |
| **`cord-record`** | `tools/cord-record/` | 直读 SHM 零代理录制 `.mcap` 文件，内置磁盘水位防爆盘与分片保护，取代传统脚本管道 |
| **`benchmarks/`** | `tools/benchmarks/` | `S1_LOCAL_CTRL`、`S1_100DOF`、`S2_LOCAL_BLOB`、`S3_XBOARD_HOL`、`S4_XBOARD_RPC` 纯 C/C++ 压测套件，实测记录见 [BASELINE.md](../../tools/benchmarks/BASELINE.md) |
