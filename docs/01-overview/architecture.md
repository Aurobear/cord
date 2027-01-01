# CordOS 总体架构与统一工程规范

> 唯一职责：锁定 **CordOS** 的“两层一底座”顶层架构、纯 C11/C++20 零 Python 分工、内核式 `defconfig`/CMake 构建编排与运行编排、全栈统一 `cord` 命名、目录树、FHS 安装布局与 M1–M4 演进路线。
> 五层长期演进蓝图见 [项目首页](../../README.md)。各子系统细化契约与开发规范见 [文档总导览](../README.md)，全栈词义见 [术语表](glossary.md)。

![CordOS 全景分层与配置驱动架构图](images/cordos-architecture.svg)

---

## 1. 核心架构：面向分布式异构机器人的“两层一底座”

现代机器人普遍按 **“硬件驱动与安全 / 高频运控 / 上层感知与智能”** 分层解耦，且平台异构是常态：当前行业与量产主流多为**全 Linux 部署**（单机 x86/高性能 ARM Linux `PREEMPT_RT`，或 Linux 运控机 + Orin/Thor Linux 算力盒双板分工），中长期则向**高算力车规级单芯片异构域控**（大核 Linux + 硬实时核 RTOS 安全岛）演进。**CordOS（Spinal Cord，机器人的脊髓）** 坚持 Linux 内核的 **“只提供机制，坚决不做运控策略（Mechanism, not Policy）”** 哲学，采用**“外围微内核服务化 + 底层硬件安全域宏内核同步闭环”**混合架构，并以 **“两层一底座 + 三个正交底座抽象”** 统一从小机到百轴多域的全部形态：

- **唯一 SDK**：全系统（1kHz 运控、AI/VLA、相机/雷达、CLI、录包、仿真、ROS 2 桥）只认唯一入口 **`libcord`**（`<cord/*.h>`）；
- **仅 2 个交互原语 + 1 个多域安全页 + 只读自省**：**`Channel`**（连续状态/指令/大包流）+ **`Service`**（一进程一控制环 8 槽控制面 RPC：主 `cord-hald` 独占 `cord/sys/control/rpc`，独立 `cord-periphd` 独占 `cord/sys/periph/rpc`，独立进程域独占 `cord/sys/hal_<domain>/rpc`），配合全系统唯一只读镜像的多域安全页 **`cord/sys/safety/state`**（`1024B`，最多 12 个 Domain 64B 独立槽）与类 Linux `sysfs` 的运行时只读拓扑自省目录 **`/run/cord/manifest.d/<producer>.json`**（每进程独占分片 + `F_OFD_SETLK` 活体锁，读端扫目录聚合，兼 `op=manifest_get` 跨板拉取）；
- **三个正交底座抽象（小机配 `1 Domain + 1 Group` 零额外负担，大机零改码横向扩展）**：
  1. **`Hardware Domain`（对等硬件执行与安全域）**：最小“独立主时钟 + 独立局部 `SafetyCage` + 独立安全页 64B 槽”单元，支持 `fault_scope: local | global` 故障隔离，一图统一单机全 Linux 单域、百轴多主站（同进程多绑核线程或 `--domain <name>` 多进程）、双板全 Linux 分布式，以及未来车规级异构域控的 Linux + RTOS 实时核对等执行域（Peer Domains）；
  2. **`Actuator Group`（可配置执行器组通道）**：统一复用 `128B` `cord_joint_state_t` / `cord_joint_cmd_t`，按部位与自然频率实例化为 `1..N` 组独立通道（`cord/actuator/<group>/state` 与 `cord/actuator/<group>/cmd`，单组默认实例名为 `main`：`cord/actuator/main/state` 与 `cord/actuator/main/cmd`），每组严格归属唯一 Domain（禁止跨核混写同一张 `ic_shm` 表），支持按组配置 `cmd_timeout_action: fault | hold` 与单槽 `VALID==0`/`HOLD_CURRENT`；
  3. **外设三层分级**：`rt_sensor`（主 IMU/六维力，归所属 RT Domain 走 `SNAPSHOT_RING`）、`peripheral`（电源/BMS/通用 `cord_io_bank_t` 继电器/风扇/灯带/气泵，由独立非 RT 守护进程 `cord-periphd` 物理隔离承载）、`perception`（相机/雷达/触觉阵列，独立进程走 `BLOB_POOL` + `cord-linkd` `BULK` 懒开）；
- **仅 1 套数据模型 & 3 种透明传输介质**：热路径定长小端 POD（大包为 128B 头 + 原始字节切片），控制面 UTF-8 JSON；底层透明支持 `local_shm`、`ic_shm`（可选 Linux↔RTOS 实时核共享区，默认 `CONFIG_CORD_IC_SHM=n`）与非隔离核可选 `cord-linkd`（C11 + `zenoh-c` 零翻译双车道纯字节透传）。

```text
================================================================================
[上层应用与工具层]  全员只认唯一入口 libcord (Channel + Service)，不绑架 main()
================================================================================
  |-- 1kHz/500Hz/200Hz 运控 (腿控/臂控/手控/WBC/MPC/RL)   C11 / C++20 / Rust，进程内零网络库
  |-- 10-200Hz 智能与感知 (VLA / 视觉 / 雷达 / 规划)       C++20 (核心零 Python；外部语言按 C ABI 自绑)
  `-- 标配工具、外设与旁路桥 (全部直连唯一 libcord)
        |-- cordctl        统一 CLI (rdt/up/down/manifest/state/watch/calibrate/fault/mech/limit/sdo/power/diag/record)
        |-- cord-record    1kHz 无锁直读录 MCAP (内置纯 C11 CDR1，防爆盘，Foxglove 免插件直看)
        |-- cord-periphd   非 RT 本体外设守护进程 (电源板/BMS/IO Bank/风扇/灯带/气泵，物理隔离运控域)
        `-- cord-ros2d     可选旁路 ROS 2 / RViz2 守护进程 (严格锁死非隔离核)
        |
        |   唯一稳定 C ABI: <cord/*.h> (零裸 _Atomic，C11 / C++20 / Rust / RTOS 与外部 FFI 共用)
        v
================================================================================
[统一通信与状态底座]  base/libcord/ (target: cord::cord · 纯 C11 · 零重依赖)
================================================================================
  |-- local_shm    /run/cord/{shm,locks}/ (192B通道头 / 1024B 12域安全页 / Actuator Groups / Blob / 一进程一8槽RPC)
  |-- manifest.d   /run/cord/manifest.d/<producer>.json (类 sysfs 分片自省 + F_OFD_SETLK 活体锁 + op=manifest_get + linkd 同步)
  |-- ic_shm       Linux <-> 实时核 RTOS 同布局 (可选 CONFIG_CORD_IC_SHM=y，面向车规级异构域控)
  `-- cord-linkd   独立进程 services/linkd/ · 非隔离核可选 · C11 + zenoh-c 96B 线协议双车道(CTRL/BULK)透传
        ^
        v
================================================================================
[确定性多域硬件安全域]  Peer Domains: services/hald/ (Linux，默认) <-> ports/rtos/ (可选 RTOS 实时核)
================================================================================
  |-- RDT 与原生编译器 (base/rdt/)   robot.yaml(domains/groups/profiles) + deploy.yaml + 原生 cord-rdtc + 原子标定盘
  |-- HalDomain (每域独立作用域)     独立 MasterLoop + SafetyCage (6 态/local|global 联锁/48 项保护/三段式静默排空)
  |-- 统一硬件抽象层 (hal/)          单向头 bus.h -> driver.h -> device.h(cord_hal_device_t) -> transform.h + bus/
  `-- HardwareBackend 接缝           位于 services/hald/ 内部（SafetyCage 与 transform 之下）:
        |-- RealBackend              复用 hal/core/device + hal/drivers + hal/bus (igh .so / socketcan / serial)
        |-- MockBackend              CI 无硬件全故障注入与锁步时钟回归
        `-- SimBridgeBackend         经私有 SimPlantPDI SHM 驱动外部独立仿真进程 bridges/simd/ (cord-simd)
```

### 1.1 全 Linux 一等默认形态与车规级异构域控（Linux + RTOS）边界

CordOS 以**全 Linux 机器人（单机 x86/ARM64 或双板全 Linux 分层部署）为默认一等形态**，同时为未来**车规级高算力异构域控（大核 Linux + RTOS 硬实时安全核，如 Cortex-R52/M7）**保留同源零重写扩展能力，绝不为迁就 RTOS 增加纯 Linux 复杂度：

```text
+===================================================================================+
| [cord / CordOS]  芯片无关通用平台（纯 C11/C++20，全栈零 Python）              |
|  · RDT: robot.yaml + deploy.yaml -> resolved_rdt.json (+ 可选 cord_rdt_layout.h)  |
|  · libcord: 纯 C11 底座（默认仅 local_shm；跨核域控可选开 CONFIG_CORD_IC_SHM=y）   |
|  · HAL 纯核心: hal/core/ + hal/drivers/（零 POSIX 依赖，可经                       |
|    ports/rtos/ 导出源码供任意 RTOS 固件仓引入，不向本仓引入 west/Python）         |
+=========================+======================================+==================+
                          | 默认全 Linux（M1–M3 主流形态）        | M4 可选车规异构域控扩展
                          v                                      v
+---------------------------------------------+  +---------------------------------------+
| [x86_64 / ARM64 · Linux]  cord-hald         |  | [实时核 · RTOS / Zephyr 固件]         |
|  直管 host_core==linux 的物理总线            |  |  直管 host_core==rtos 的物理总线      |
|  单机下仅启用 cord/sys/safety/state Slot 0   |  |  独占写 cord/sys/safety/state 域槽    |
+--------------------+------------------------+  +------------------+--------------------+
                     |  数据面: Non-Cacheable 跨核共享区 ic_shm  |
                     |  唤醒/重连: 硬件门铃 / OpenAMP RPMsg 互补 |
+====================v===========================================v==================+
| [板级 BSP 层]  启动链 / DTB / 硬件域隔离(TRDC等) / 硬件看门狗 / 实时核外设划分     |
+===================================================================================+
```

> **开发验证板说明**：现役复杂人形机器人对运控与通信算力要求高，当前主流采用高性能 x86/ARM64 Linux 运控机 + 算力盒，中长期面向高算力车规级异构域控；本仓在 M1–M4 阶段使用 `frdm-imx95`（配合 `cord-bsp`/`cord-firmware`）**仅作为低成本 ARM64 交叉编译与 Linux+Zephyr 跨核机制验证板**，并非量产运控推荐芯片，平台架构严禁绑定特定 SoC。

- **三态统一部署模型（仅靠 `deploy.yaml` 两个可选字段切换，全 Linux 默认可省略）**：
  1. **全 Linux 单机/双板（M1–M3 默认主流）**：`CONFIG_CORD_IC_SHM=n`，`safety_master=linux`，全部总线归 `linux`，硬件层、运控层、上层智能各自解耦运行，零跨核代码与运行开销；
  2. **车规级异构混合域（M4 可选扩展）**：Linux `cord-hald` 与 RTOS 实时核固件是**对等执行域（Peer Domains）**而非中心转发——按总线声明 `host_core: linux | rtos`，谁物理接总线就由哪个核直管，各自独占 `cord/sys/safety/state` 中一个 64B Domain 槽，按 `domain_latch == 1 || heartbeat_timeout` 实现 1ms 双向联锁卸力；**优先从实时核独立硬看护（硬件看门狗 + 硬急停继电器）与整类外设（电源板/IMU）切入，不在早期强行做“半边关节电机拆核同步”**；
  3. **实时核全接管（终态 AMP）**：全部实时总线与 `safety_master` 切至 `rtos`，上层运控、`cordctl`、`cord-record`、`cord-linkd` 零改码。

### 1.2 内核插件化四档边界与底座生命周期四条铁律

#### 四档插件边界（接口全部插件化，克制使用运行期 `.so`）
| 档位 | 适用模块 | 原则与原因 |
| :--- | :--- | :--- |
| **1. 核心不动产**（绝不做插件） | `base/libcord/`、`SafetyCage` | 通信契约与物理安全底线必须强一致、强审计、不可被外部插件绕过或拦截 |
| **2. 编译期静态插件**（默认首选：`CONFIG_CORD_*=y` + 纯 C 接口表 + `CORD_EXTRA_MODULES`） | 电机/传感器协议驱动（`hal/drivers/`）、并联变换（`hal/core/transforms/`）、`socketcan`/`serial`、`Real`/`Mock`/`SimBridge` 后端 | 代码彻底解耦且支持树外私有驱动零改主仓挂接，同时**同一份代码无缝静态编进 Linux 与 RTOS（`ports/rtos/`）** |
| **3. 运行期动态 `.so` 插件**（克制使用：`CONFIG_CORD_*=m` + `dlopen`） | `libcord-bus-igh.so`（默认唯一）、未来第三方闭源商业总线/驱动 SDK（仅 Linux） | 仅对两类刚需开放：① 开源许可或系统库隔离（`libethercat.so` LGPLv2.1）；② 外部闭源二进制交付 |
| **4. 独立进程隔离**（不做进程内插件） | `services/{periphd,linkd}/`、`bridges/{simd,ros2d}/`、相机/雷达采集进程 | 依赖重、易崩、非硬实时的模块全放独立进程，经 `libcord` 通信，崩溃绝不拖垮 1kHz 运动安全域 |

#### 硬件与通信底座 4 条生命周期铁律（借魂不借形）
仅作用于编译期、启动期、控制面与退出期，零运行期开销：
1. **显式所有权与零隐式全局单例**：`base/libcord/`、`hal/` 与 `services/hald/` 严禁进程级可变全局单例（无 `static` 全局设备表与 `getInstance()`）；每个执行域（Domain）显式持有其总线、`cord_hal_device_t` 实例集合、`SafetyCage` 与 `MasterLoop`，保障多域并存、并发单测与 RTOS 下沉零串扰。
2. **依赖图驱动装配**：硬件内部按显式 DAG 装配（`Bus → Driver → Transform → SafetyCage → MasterLoop`），进程编排按显式 DAG 启动（`cord/sys/safety/state` 由主控幂等创建 → `cord-hald`（及可选独立进程域 `cord-hald --domain <name>`）→ `cord-periphd` → `cord-linkd` / `cord-record` / `cord-simd`）；缺关键依赖 fail-fast，缺非关键外设收敛至显式降级态。
3. **可逆副作用与三段式静默排空**：启动半途失败按逆序全量回滚；退出卸载严格串行三步——① **停准入**（拒新 RPC / 置 `CORD_DOM_F_CMD_INHIBIT` 并递增 `active_epoch`）→ ② **结算在途消费者**（保持依赖存活，等各活跃总线发足 ≥2 拍 `DISABLE` 帧、等 `BLOB_POOL` 在途租约全部 `release()` 至 `active_leases==0`）→ ③ **DAG 逆序释放**（停线程 → 关总线 → `munmap` SHM → 关日志，单步出错不跳过后续释放）。
4. **严格区分同代 `Update` 与换代 `Era Swap`**：精确轮换口径统一见 [术语表 §2](glossary.md#2-会话纪元与状态版本术语事件--字段唯一轮换矩阵)（同代仅递增 `state_revision`/`domain_revision`；换代按事件分别刷新 `active_epoch`、`writer_session_id` 或 `shm_instance_id`+`session_id`）。
- **反面红线（含车机与机器人开源标杆避坑约束）**：
  1. 绝不向底座引入运行期动态 DI/IoC 容器、托管式应用框架（不抄 AimRT 接管 `main()`、异步回调闭包与跨 `.so` 传 C++ STL）；
  2. 不支持 `RUN` 态热插拔 1kHz 硬件核心驱动/总线，禁止任何插件以 Hook 方式改写 `SafetyCage` 裁决；
  3. 不抄 Zephyr 的链接器段魔法（`STRUCT_SECTION_ITERABLE` 在 `dlopen` `.so` 下越界失效）、不用 Kconfig 条件编译改变公开结构体布局，也不用 `sensor_value` 定点数替代 64 位 SI `double`；
  4. 不抄 AUTOSAR / 车机生态的重型 ARXML 代码生成链与历史 BSW 兼容层，坚持轻量化 `robot.yaml` + 原生 `cord-rdtc`。

---

## 2. 语言选型与 ABI 分工（性能与工程平衡）

同等 `-O2/-O3` 优化下，C11、C++20 与 Rust 的硬实时机器码性能处于同一量级。语言边界按**可移植性、ABI 稳定性和工具链统一性**划分：

| 模块 | 实现语言 | 约束与原因 |
| :--- | :--- | :--- |
| **公共 ABI 头文件**（`<cord/*.h>`、`<cord/hal/*.h>`） | **C11 / C++20 双兼容纯 C ABI** | 唯一跨编译器、跨语言（C/C++/Rust/Zephyr M7 及外部业务 FFI）稳定边界；**严禁出现裸 `_Atomic`、STL 类型与异常** |
| **`base/libcord/`**（共享内存环、跨核屏障、RPC 槽） | **C11** | 代码精炼、零 `libstdc++` 依赖、原生同时编进 Linux x86_64/ARM64 与通用 RTOS 固件 |
| **`base/rdt/`**（`cord-rdtc` 编译器） | **原生 C/C++20 单二进制** | 零外部依赖自包含 C++20 YAML/JSON/SHA-256 实现，天然支持 **x86_64 原生与 ARM64 交叉编译**，板端原地重编 YAML |
| **`hal/` + `services/hald/`**（统一硬件层 / `cord-hald`） | **C11 / C++20**（`hal/core/`、`hal/drivers/` 禁异常/RTTI/POSIX/堆分配） | 强类型、零开销抽象、统一 `cord_hal_device_t` 设备模型；外部插件边界（`libcord-bus-igh.so`）严格走纯 C ABI |
| **`services/linkd/`**（`cord-linkd` 跨板透传网桥） | **C11 + `zenoh-c`** | 保持全栈纯 C/C++ 工具链统一，同时支持 x86_64 与 ARM64 交叉编译；物理隔离在独立目录与独立进程 |
| **`services/periphd/` · `bridges/{simd,ros2d}/` · `tools/`** | **C11 / C++20** | 全部单向组装 `base/libcord` + 按需复用的 `hal/` 公共库，零横向掏目录 |
| **仓库核心与工具链禁 Python 红线** | **100% 禁止引入 Python** | 核心运行、配置编译、构建/交叉编译、单元测试、门禁脚本与进程编排均不得依赖 Python（无 `bindings/python/`、无 `west`、无 `kconfiglib`、无 `launch.py`）；外部 AI 业务仓若需 Python，可在树外按 `<cord/*.h>` 纯 C ABI 自行加载 `libcord.so.0` |

---

## 3. 上层支持边界与两类编排规范（构建编排 + 运行编排）

### 3.1 上层支持边界（支持什么 / 不做什么）
- **正式支持的 4 类客户端**：① 1kHz 硬实时运控（C/C++/Rust 直连 `libcord.so.0`）；② 10–200Hz AI/VLA/感知（C++20 直连或树外 FFI 绑定 `libcord.so.0`，单机/跨板零改码）；③ 标配运维录包工具（`cordctl`、`cord-record` MCAP → Foxglove）；④ 外部 ROS 2 生态（旁路 `cord-ros2d`）与多引擎仿真（`cord-simd`）。
- **明确不做的 3 件事**：① 不内置具体机型的 MPC/WBC/RL 算法与训练框架；② 不造托管式应用微内核去接管业务 `main()`；③ 不重复造可视化/标注 GUI（直接对接 Foxglove 与 RViz2）。

### 3.2 构建与配置编排（融合 Linux 内核纯 C Kconfig + Zephyr 模块化 CMake，零 Python）
全平台严格区分 **编译期功能裁剪（`defconfig`/Kconfig）**、**构建产线（模块化 CMake + 顶层薄 `Makefile`）** 与 **运行期硬件拓扑（RDT `robot.yaml`）**：

| 层次 | 机制 | 职责边界 |
| :--- | :--- | :--- |
| **编译期裁剪** | `configs/*_defconfig` + 片段 `configs/fragments/*.conf` → `.config` → `cord_autoconf.h` | 采用内核标准 `CONFIG_CORD_*=y/m/n` 命名；只决定编进哪些模块/驱动/插件与平台开关，**严禁将机型关节数、减速比、从站号等 RDT 拓扑写入 Kconfig**（防换机重编）。由原生 `cmake/CordKconfig.cmake` 零 Python 解析叠加，后续可无缝挂接纯 C `Kconfig`/`mconf`（`make menuconfig`），配置格式与 C/C++ 代码 100% 向后兼容 |
| **构建引擎与扩展** | 模块化 CMake（`cmake/*.cmake`）+ 树外模块 `CORD_EXTRA_MODULES` | 借鉴内核/Zephyr 的模块化 CMake 拆解与 `module.yml` 思想：负责 x86_64/ARM64 隔离构建、`INSTALL_RPATH`、`find_package(cord)` 导出、CTest 与树外私有驱动挂接（无需修改开源主仓） |
| **人类快捷入口** | 顶层极薄 `Makefile`（~55 行，不写编译规则） | 提供 `make x86_dev_defconfig`、`make frdm_imx95_defconfig`、`make`、`make arm64`、`make test`、`make check`、`make install-arm64`，全部转发给 CMake / CTest / POSIX `sh` |

### 3.3 运行期进程编排（零 Python，拒绝 `launch.py` 模式）
- **开发与联调期**：由原生 C/C++ 单二进制 `cordctl up / down / status` 读取 `deploy.yaml`，按确定顺序拉起、保活与优雅停机（`cord-hald` → `cord-linkd` → `cord-record` / `cord-simd`）。
- **板端部署与生产期**：直接托管给 Linux 原生 **`systemd` unit**（`cord-hald.service`、`cord-linkd.service` 等），在 unit 中声明 `CPUAffinity`、`CPUSchedulingPolicy=fifo`、`MemoryMax` 与重启策略。

---

## 4. 全栈统一命名、CLI 与 FHS 布局规范

全仓收敛到**唯一技术词根 `cord`**（开源品牌 **CordOS**，避免泛化 `robot` 在多软件共存宿主机上命名冲突）：

| 维度 | 强制规范 | 标准示例 |
| :--- | :--- | :--- |
| **守护进程（常驻服务）** | `cord-<role>d`（统一带 `d`，对应同名 systemd unit） | `cord-hald`、`cord-periphd`、`cord-linkd`、`cord-simd`、`cord-ros2d` |
| **CLI 与独立工具** | 主入口 **`cordctl`**；辅助工具 `cord-<tool>`（无脚本后缀） | `cordctl`、`cord-rdtc`、`cord-record` |
| **公开库与动态插件** | M1–M2b 为 `libcord.so.0`（`CORD_0.1`），实机跨板验证后冻结 `libcord.so.1`（`CORD_1.0`）；插件 `libcord-<kind>-<name>.so` | `libcord-bus-igh.so`（放 `<prefix>/lib/cord/plugins/`） |
| **头文件与命名空间** | 公开 `<cord/*.h>`；HAL 插件 `<cord/hal/*.h>`；C `cord_`/`CORD_`；HAL `cord_hal_`；C++ `cord::` | `<cord/channel.h>`、`<cord/pod/joint.h>`、`cord_joint_state_t` |
| **编译配置符号** | 内核式 `CONFIG_CORD_<SUBSYS>_<NAME>`（`y`/`m`/`n`），生成 `<cord_autoconf.h>` | `CONFIG_CORD_BUS_IGH=m`、`CONFIG_CORD_LINKD=y`、`CONFIG_CORD_IC_SHM=n`（跨核板级按需 `y`） |
| **通道与服务命名** | **严格四级 `cord/<category>/<instance>/<endpoint>`**（总长 `<= 47B` 匹配 `channel_name[48]`，仅允许小写字母/数字/下划线，禁止 `.` 与 `-`，确保本地 SHM `/run/cord/shm/<category>.<instance>.<endpoint>` 一一映射；`cord-rdtc` 编译期 `INV-17` 强检） | `cord/sys/safety/state`、`cord/sys/control/rpc`、`cord/sys/sim/rpc`、`cord/actuator/lower/state`、`cord/actuator/lower/cmd`、`cord/sensor/imu_torso/state`、`cord/sensor/cam_head/color`、`cord/periph/io_aux/state`、`cord/motion/policy/action_chunk`、`cord/app/<module>/<endpoint>` |
| **CMake Package / Targets** | `find_package(cord CONFIG REQUIRED)`；导出 `cord::*` | `cord::abi`、`cord::hal_abi`（纯 C 插件接口头）、`cord::cord`、`cord::hal_safety`、`cord::hal_core`、`cord::bus_igh` |
| **RUNPATH 与 FHS 路径** | 按安装深度分级：`bin/*` 用 `$ORIGIN:$ORIGIN/../lib:$ORIGIN/../lib/cord`；`lib/libcord*.so*` 用 `$ORIGIN:$ORIGIN/cord`；`lib/cord/plugins/*.so` 用 `$ORIGIN:$ORIGIN/..:$ORIGIN/../..` | 配置 `/etc/cord/`；标定 `/var/lib/cord/calibration.json`（只读出厂备份 `/etc/cord/factory-calib/`）；自省 `/run/cord/manifest.d/<producer>.json`；SHM 与锁 **`/run/cord/{shm,locks}/`**（支持 `CORD_*_DIR` 覆盖）；CMake 导出放 `lib/cmake/cord/` |

### 严格四级通道与服务命名规范（冻结约束）

所有 `Channel` 与 `Service` 路径统一采用 **4 级固定语法 `cord/<category>/<instance>/<endpoint>`**（严禁 2/3/5 级混用，文档与配置严禁花括号简写）：
1. **L1 根前缀**：恒为 `cord`；
2. **L2 封闭类别 `<category>`（共 6 词）**：
   - **5 个平台保留域**（受 `cord-rdtc` `INV-17` 强检）：`sys`（系统安全/控制面/仿真复位）、`actuator`（一切关节与灵巧手执行器组）、`sensor`（实时传感器与高带宽感知：IMU/六维力/相机/雷达）、`periph`（慢速本体外设：电源板/电池/通用 IO 组）、`motion`（上层规划与策略运动意图：`action_chunk`/`twist`）；
   - **1 个树外开放域**：`app`（专供树外用户态算法/VLA/任务编排模块自由命名，如 `cord/app/vla/target`，仅校语法与长度）；
3. **L3 对象实例 `<instance>`**（`[a-z][a-z0-9_]{0,19}`）：明确是哪一组/哪一个设备（单组默认 `main`，多域/多设备如 `lower`/`upper`/`hand_r`/`imu_torso`/`cam_head`/`power_main`/`io_aux`）；
4. **L4 端点动作 `<endpoint>`**（`[a-z][a-z0-9_]{0,15}`）：标准语义词为 `state`（只读状态输出）、`cmd`（控制指令输入）、`rpc`（`SVC_RING` 服务）、`diag`（诊断）；感知多流可使用 `color`/`depth`/`compressed`/`points`/`info`，高层意图可使用 `action_chunk`/`twist`。

### 统一 `cordctl` 命令树

```text
cordctl
|-- rdt        {compile | validate | show}        # 委托 cord-rdtc（原生 C/C++ 单二进制）
|-- up / down / status [-c deploy.yaml]           # 本地开发期进程编排（板端生产走 systemd）
|-- manifest   show [--json]                      # 只读拓扑自省（扫 /run/cord/manifest.d/*.json 或跨板 op=manifest_get）
|-- state      {get | set <disabled|holding|run|estop>} [--domain <name|all>]
|-- watch      [<channel>] [--hz 10] [--joints ...]
|-- calibrate  {zero | verify | restore-factory | backup-list} [--domain <name>]
|-- fault      {list | clear | snapshot} [--domain <name|all>]
|-- mech       {get | set <name> <solved|bypass>}
|-- limit      set <joint> <torque_nm>
|-- sdo        {read | write} <dev> <idx> <subidx> --type <t> [--val <v>]
|-- power      {status | rail <name> <on|off>}
|-- diag       [--full] [--linkd] [--domain <name|all>]
`-- record     [委托 cord-record --mode foxglove|raw ...]
```

---

## 5. 精炼目录结构（根工程 6 大清晰域，严格单向分层）

```text
cord/                                # CordOS 独立 C11/C++20 根工程（支持 x86_64/ARM64，零 Python）
|-- README.md / AGENTS.md                 # 项目总门面 + 仓库构建与执行约束
|-- Makefile                              # 顶层极薄快捷入口（make *_defconfig / make / make test / make check）
|-- CMakeLists.txt                        # 顶层 CMake 编排（消费 .config + CORD_EXTRA_MODULES）
|-- configs/                              # 内核式板级预设（x86_dev_defconfig / frdm_imx95_defconfig）
|-- cmake/                                # CordHardening / CordKconfig / CordInstall / CordPlugin / toolchains/
|-- scripts/                              # 纯 POSIX sh 门禁脚本（check_style.sh / check_link_purity.sh，零 Python）
|-- third_party/                          # 第三方依赖占位（按需引入并登记）
|-- docs/                                 # 架构、契约、模块约束卡、规范与跟踪台账
|   |-- 01-overview/                      #   总览、术语表、线程与时间域模型 + 全景 SVG
|   |-- 02-contracts/                     #   跨模块稳定契约（RDT / libcord ABI / 错误码 / BSP）
|   |-- 03-modules/                       #   按模块一一对应的设计与约束卡
|   |-- 04-standards/                     #   编码 / 实时 / 门禁 / 评审 / 文档规范与开发范式
|   `-- 05-tracking/                      #   风险台账与全局技术债
|
|-- base/                                 # 【L0 契约、通信底座与设备树编译器】
|   |-- contracts/                        #   abi_slots.json + hal_abi_slots.json（唯一 ABI 真相源）
|   |-- libcord/                          #   唯一公开纯 C11 通信底座（cord::cord：local_shm/ic_shm/safety/blob/svc）
|   `-- rdt/                              #   原生 C++20 cord-rdtc 编译器 + 5 套匿名机器人构型样板
|
|-- hal/                                  # 【L1+L2 统一硬件抽象、设备模型、协议驱动与物理总线】
|   |-- include/cord/                     #   严格单向头：hal/{bus.h -> driver.h -> device.h -> transform.h} + core/*.hpp
|   |-- core/                             #   L1 平台无关纯核心（整树零 POSIX/异常/堆分配，Linux & RTOS 同源）:
|   |   |-- device/                       #     通用 cord_hal_device_t 实例生命周期 + BusType/DriverDesc 匹配 + 拓扑排序
|   |   |-- safety/                       #     SafetyCage 6 子模块（SystemFsm/AxisGuard/MechGroupGuard/WatchdogHub/CalibTx/Journal）
|   |   `-- transforms/                   #     同步并联/肌腱变换（hald 与 simd 静态共享 libcord_transforms）
|   |-- drivers/                          #   L1 纯 C11 协议驱动（rx_ctx/tx_ctx 硬隔离）:
|   |   |-- common/                       #     cia402 / modbus_rtu / mit_can 公共纯 C 编解码 helper
|   |   |-- actuator/                     #     执行器驱动（cia402 / mit_can）
|   |   |-- imu/ · ft/ · hand/ · periph/  #     IMU / 六维力 / 灵巧手 / 电源板+BMS+IO 驱动
|   |-- bus/                              #   L2 OS 物理总线实现（common + ethercat/igh .so + can/socketcan + serial/posix_serial）
|   `-- tests/                            #   L1 通用设备模型、协议驱动、安全笼与变换单测
|
|-- services/                             # 【L3 核心运行守护进程 · 严格单向组装 base/ + hal/】
|   |-- hald/                             #   cord-hald（自有 include/cord/hald/backend.h + MasterLoop + backends/{real,mock,sim_bridge}）
|   |-- periphd/                          #   cord-periphd（非 RT 本体外设进程：复用 hal/core/device + hal/drivers/periph + hal/bus/serial）
|   `-- linkd/                            #   cord-linkd（物理隔离 zenoh-c 的跨板纯字节双车道网桥）
|
|-- bridges/                              # 【L3 可选外围生态桥接与仿真进程 · 与核心物理隔离】
|   |-- simd/                             #   cord-simd（引擎无关仿真守护进程 + backends/{kinematic,mujoco,...} 可插拔物理引擎）
|   `-- ros2d/                            #   cord-ros2d（可选旁路 ROS 2 桥，默认 CONFIG_CORD_BRIDGE_ROS2=n）
|
|-- ports/                                # 【跨平台 / 通用 RTOS 导出适配层】
|   `-- rtos/                             #   芯片与内核无关的 cord_rtos 导出（CMakeLists.txt + zephyr/module.yml，可扩展 freertos/）
|
`-- tools/                                # 【L4 用户态工具与性能基准压测】
    |-- cordctl/                          #   统一 CLI 与 SHM 实时观测
    |-- cord-record/                      #   1kHz 防爆盘 MCAP 录包工具
    `-- benchmarks/                       #   纯 C++20 S1–S4 / S1_100DOF 压测套件 + BASELINE.md
```

---

## 6. 分阶段演进路线图（架构终态一步定型，实现按阶段稳步交付）

| 阶段 | 核心交付 | 关键退出判据 |
| :--- | :--- | :--- |
| **M1** | `Makefile` + `CMakeLists.txt` + `configs/*_defconfig` + `base/contracts/abi_slots.json` + 原生 C/C++ `cord-rdtc`（18 条 INV + `--emit-abi-check`）+ `base/libcord/`（`libcord.so.0` `CORD_0.1` + `1024B` 12 域安全页 + `cord_io_bank_t` + 3 种协议）+ 双构型样板 | 同一二进制免重编加载人形+四足；7 项本地并发/SIGKILL/双开/跨线程 Blob ABA/Service 槽 0 急停单测全绿（第 8 项 `ic_shm` 随 `CONFIG_CORD_IC_SHM=y` 条件验证）；`readelf -d` + `abidiff` + `-Wpadded` 零污染；全链零 Python |
| **M2a** | `cord-hald`（`HalDomain` 作用域，先启用单 Domain + 1..2 Groups + `SafetyCage` 6 子模块 + `/run/cord/manifest.d/*.json`）+ `MockBackend` + `cordctl` + `cord-record`（防爆盘 MCAP） | 两档退出：M2a-1 状态机+最小保护闭环；M2a-2 48 项故障注入全量回归（跳闸重使能零尖峰、`VALID==0` 不失能、三段式静默排空、标零断电恢复、离线 `--replay` 重演）；Foxglove 免插件直开 MCAP |
| **M2b** | `libcord-bus-igh.so` + `socketcan` + `serial` + 首批驱动 + **开启多 `HalDomain` / 多 `Actuator Group` 与独立 `cord-periphd`** + 纯 C `Kconfig`/`mconf` + `PREEMPT_RT` 中断绑核 | 1kHz IgH + 50Hz 拔线 485 并发零抖动牵连；`local` 域故障绝不连坐 `global` 承重下肢；`make menuconfig` 与既有 `defconfig` 100% 兼容；板端 `/opt/cord` 裸跑无 `not found` |
| **M3** | `cord-linkd`（C11 + `zenoh-c` 96B 线协议双车道 + 跨板本地影子 SHM 托管 + 12 域代理安全页 `CORD_SAFETY_F_PROXY_STALE` + `manifest.d` 跨板同步 + Zenoh matching 懒开）+ `S1–S4`/`S1_100DOF` 纯 C/C++ 压测套件；**经 M2b+M3 验证后正式冻结 `libcord.so.1`（`CORD_1.0`）** | **同一 App 二进制、同一四级通道名跨板读写 `cord/actuator/lower/{state,cmd}` 零改码闭环**；算力盒零本地 YAML 依赖；跨板重使能拦截旧纪元；`S3_XBOARD_HOL` 叠加 30Hz 256KB 后控制流 P99 劣化 < 15% |
| **M4** | `SimBridgeBackend` + `cord-simd`（`kinematic`/`mujoco` 等多引擎插件）+ `cord-ros2d` + Linux↔RTOS 实时核 `ic_shm` 对等执行域（面向车规级异构域控，当前先在 `frdm-imx95` 开发板验证安全岛看护与整条总线迁移机制） | 真机↔多引擎仿真一键切换并 100% 复测 `SafetyCage`；跨核 1kHz 回环与 Linux Panic 后实时核独立卸力 |
