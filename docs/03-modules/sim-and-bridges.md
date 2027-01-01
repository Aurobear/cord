# `bridges/{simd,ros2d}/` · 通用仿真守护进程、ROS 2 旁路桥与感知进程规范

> 唯一职责：锁定引擎无关仿真守护进程 `cord-simd`（多物理引擎可插拔后端）、可选旁路 ROS 2 桥 `cord-ros2d`，以及独立外围感知采集进程的模块约束卡、隔离边界与接缝契约。
> `SimBridgeBackend` 与 `cord_clock_t` 锁步契约见 [HAL 插件 ABI](hal/plugin-abi.md#4-cordhalbackendh完整-rt-硬件后端接缝回执与-cord_clock_t-锁步)。

## 代码入口（M4 落地锚点）

- 通用仿真守护进程：`bridges/simd/`（`cord-simd`，向下静态复用 `hal/core/transforms/`，物理引擎通过纯 C ABI `cord_sim_backend_ops_t` 插拔在 `backends/{kinematic,mujoco,...}/`）
- ROS 2 旁路桥：`bridges/ros2d/`（默认 `CONFIG_CORD_BRIDGE_ROS2=n`）

## 模块约束卡

| 维度 | 强制约束 |
| :--- | :--- |
| **实现语言与编译档位** | C++20（后端插件 ABI 头纯 C11/C++20 兼容）；编译档位 **`non_rt_bridge`**（边界 `try-catch` 拦截厂商/ROS 2/物理引擎异常，绝不穿透至 C ABI） |
| **允许依赖** | `cord-simd` 核心：`libcord.so.[01]` + 静态 `libcord_transforms` + `libdl`（默认内置零依赖 `backends/kinematic/`）；各物理引擎动态插件（如 `libcord-sim-mujoco.so`）各自独立链接对应引擎库（`libmujoco.so` 等）；`cord-ros2d`：`libcord.so.[01]` + ROS 2 `rclcpp`/`rmw`；感知进程：`libcord.so.[01]` + 各自密封 `sdk/` 厂商驱动 |
| **严禁项** | 严禁把 MuJoCo / Isaac / Gazebo / ROS 2 / 相机 SDK 塞入 `base/libcord/`、`hal/core/`、`services/hald/` 或 `cord-simd` 主二进制；`cord-simd` 严禁抢占上沿 `StatePDI`/`AppCmdPDI` 绕过 `SafetyCage`；外围进程严禁自动解除 `ESTOP`；严禁让 `rclcpp` 线程落入 `isolated_cpus` |
| **线程与核归属** | 全部运行在非隔离核 `housekeeping_cpus`；`cord-ros2d` 强制 `nice(+5)`、`MemoryMax=512M`、`OOMScoreAdjust=500` |
| **必过门禁** | `check_link_purity.sh`、`cord-hald + SimBridgeBackend + cord-simd` 完成双构型（人形+四足）、跳闸/复位与动态插件加载全量复测 |

---

## 1. 独立感知与输入进程通用规范（不塞入 `hal/core/` 或 `services/hald/`）

- 相机、激光雷达、触觉阵列等独立感知进程遵循**“公共节点（状态机 + `BLOB_POOL` 发布 + 控制服务）+ 厂商后端（`open/start/stop/close`）”**分层：
  - 跨边界错误严格用 **C 错误码枚举二分**（归属 [error-and-diag.md §1](../02-contracts/error-and-diag.md#1-三层错误表达的分工绝不混用) 第 3 层）：`CORD_DEV_ERR_TRANSIENT` → 进 `FAULT` 周期自动重连，不杀进程；`CORD_DEV_ERR_CONFIG` → 配置/型号非法，非 0 退出；
  - 厂商 C++ SDK 异常必须在适配层内部捕获翻译，严禁跨 ABI 传播；厂商 SDK 原味源码放入独立 `sdk/` 密封目录并登记 `SDK_VERSION.txt`（见 [C++20 编码规范](../04-standards/coding-cpp20.md)）。
- **按需重编解码**：仅适用于非 RT `perception` 域的 `BLOB_POOL` 软件转码/JPEG 压缩路径（无活跃读者且无显式强制取流时跳过编码，M3 配合 `cord-linkd` 懒开实现跨板节能）。
- **安全只读隔离**：外围感知与外部输入进程监听到 `FAULT`/`ESTOP` 时仅停发控制意图或维持只读监测，不因此异常退出；**严禁任何外部输入源自动解除 `ESTOP`**。

---

## 2. `cord-simd`（`bridges/simd/`）

- 引擎无关的独立仿真守护进程，通过私有 **`SimPlantPDI`**（`/run/cord/shm/sim_plant_<id>` + 独立锁 `/run/cord/locks/sim_plant_<id>.lock`，属于 `SimBridgeBackend ↔ cord-simd` 内部私有 SHM，**显式豁免 `INV-17` 公开四级命名**；头部携带 `magic='CSIM'`、`abi_version`、`layout_hash` 与 `sim_tick_req/ack` 握手字）挂接在 `cord-hald` 的 `SimBridgeBackend` 之下。
- **多物理引擎可插拔架构（与 `hal/bus/<family>/<backend>` 同构）**：
  - 核心进程 `cord-simd` 独占 `SimPlantPDI` 锁步/墙钟驱动、`cord/sys/sim/rpc` 与 `libcord_transforms` 同源变换；
  - 物理引擎统一实现纯 C ABI **`cord_sim_backend_ops_t`**（`<cord/sim_backend.h>`，唯一导出符号 `cord_sim_backend_plugin_entry`），支持内置零依赖 **`backends/kinematic/`**（CI 与无头锁步默认）、动态插件 **`backends/mujoco/`**（`libcord-sim-mujoco.so` 物理隔离 `libmujoco.so`），以及后续零改码扩展 `backends/{isaac,gazebo,genesis}/`，运行期通过 `--backend <name>` 或 `--backend-plugin <path>` 切换且 `SimBridgeBackend` 与 `cord-hald` 零感知。
- **启动期 fail-fast 与并联机构串联模型桥接**：
  - 启动强校验全部 active 槽均绑定唯一关节与执行器，缺一拒启；无显示器自动回退无头模式；
  - 静态链接与 `cord-hald` 完全同源的 **`libcord_transforms`**——当仿真模型仅建模串联关节时，`cord-simd` 对来自 `cord-hald` 的电机空间指令做 `Plant FK → backend->step → Plant IK → 回写电机空间反馈`，确保真机 `SafetyCage`、`cord_hal_transform`、零偏和电机限幅被 100% 端到端检验（闭环电机模型配 `native_motor` 即旁路）。
- **双时钟与复位互锁**：
  - 支持 `wall_realtime`（独立墙钟 + 可选低频 GUI，仿真崩溃照常触发 `cord-hald` 断链保护）与 `lockstep`（`sim_tick_req/ack` + `futex` + 500ms 超时，专供 CI 确定性回归）；
  - `Service cord/sys/sim/rpc` 仅在 `cord-hald` 全部活跃域处于 `DISABLED` 后放行复位，防瞬移飞车，且 `SimBridgeBackend` 保持单调时钟不倒流。

---

## 3. `cord-ros2d`（`bridges/ros2d/`）

- 可选旁路构建（`CONFIG_CORD_BRIDGE_ROS2=y`，默认 `n`），核心仓库零 ROS 2 依赖；
- **最小映射**：`/joint_states`（50–200Hz `SensorDataQoS`）、`/imu`（100–200Hz）、`/tf` & `/tf_static`（仅发 `odom→base_link` 与静态外参，连杆交给 `robot_state_publisher`）、`/cmd_vel`（可选受控开启，超时 300ms 停更绝不重放旧速度）；
- **隔离配置**：调用 `rclcpp::init()` 前锁死非隔离核 + `nice(+5)`，配套 `systemd` unit 声明 `CPUAffinity`、`MemoryMax=512M`、`OOMScoreAdjust=500`。

> **外部多语言接入边界**：本仓库不内置 Python 绑定或 Python 运行时；外部 AI/VLA 业务仓如需其他语言接入，可按 [libcord ABI 契约](../02-contracts/libcord-abi.md) 的纯 C ABI 自行加载 `libcord.so.[01]`。
