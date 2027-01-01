# 跨阶段工程门禁、编译器硬化、依赖治理与压测验收标准

> 唯一职责：锁定 CordOS 的编码/ABI/实时/零 Python 自动化门禁、CMake 编译器硬化档位、`.clang-format`/`.clang-tidy`/`check_style.sh`/Sanitizer 流水线、第三方依赖与许可证防火墙、双架构构建与 `readelf -d`/`abidiff` 门禁、废弃演进窗口、板端五档验收口径，以及 `S1–S4` 压测基线。
> 宿主机与容器环境事实详见 [AGENTS.md](../../AGENTS.md)。

---

## 1. 六条不可绕过的工程红线

1. **热路径零分配零阻塞**：`base/libcord/` 全库及 `cord-hald` 1kHz `MasterLoop` 内严禁 `malloc`/`new`/隐式堆分配、文件 I/O、同步日志格式化、互斥锁或无界自旋（细则见 [realtime-and-safety.md](realtime-and-safety.md)）。
2. **纯 C ABI 公共头与自动断言门禁**：`<cord/*.h>` 与 `<cord/hal/*.h>` 必须同时被 `gcc -std=c11 -Wall -Wextra -Wpadded -Werror` 与 `g++ -std=c++20 -Wall -Wextra -Wpadded -Werror` 零告警编译通过；严禁裸 `_Atomic`、`bool`、`enum`（在 SHM POD 布局中）、`size_t`/`long`、STL 类型与异常；`cord_shm_hdr_t`（`192B`）、`cord_safety_page_t`（`1024B`）、5 个内部控制头、12 个公开控制结构体、2 个值对象、全部设备 POD、栈句柄、`<cord/hal/*.h>` 插件表、`SimPlantPDI` 头与 `cord_wire_hdr_t` 必须由 **`cord-rdtc --emit-abi-check`** 从中立真相源 **`base/contracts/abi_slots.json`** 自动生成全字段 `offsetof`/`sizeof`/`CORD_ALIGNOF` 断言单测并接入 `ctest`，杜绝手工偏移漂移。
3. **跨核无 RMW 与纯核心可移植门禁**：开启 `CONFIG_CORD_IC_SHM=y` 时，`base/libcord/src/ic_shm.c` 与公共无锁原语的 ARM64 交叉编译必须显式加 **`-mno-outline-atomics`**，同时通过 `objdump` 与 `nm -u` 双检查——严禁出现任何 LL/SC 或 LSE 原子指令（`ld[a]?x[rp]`、`stl?x[rp]`、`cas[al]?`、`swp[al]?`、`ld(add|clr|eor|set|smax|smin|umax|umin)[al]?`）及 `__aarch64_*` 外部原子辅助符号；`hal/{core/{safety,transforms},drivers}` 纯核心目录整树严禁直接 `#include` Linux/POSIX 专有头（如 `<pthread.h>`、`<sys/epoll.h>`、`<dlfcn.h>`、`<unistd.h>`），保证纯 Linux 确定性单测与未来 Zephyr 下沉零阻力。
4. **开源许可防火墙**：核心静态编入代码仅允许宽容许可（MIT / BSD / Apache-2.0 / Public Domain）；`libcord-bus-igh.so` 是唯一允许链接 `libethercat.so`（LGPLv2.1）的目标，且必须动态链接；`cord-hald` 仅经 `dlopen` 加载，不直接链接 `libethercat.so`；**严禁任何 GPL 代码编入或链接进目标运行时产物**（宿主开发期独立工具如 M2b 可选 `mconf` 与目标运行时产物物理隔离）。
5. **全栈零 Python 红线**：`os/` 下全部核心代码、配置编译（`cord-rdtc`）、构建与交叉编译（`Makefile` + CMake + `CordKconfig.cmake` / M2 纯 C `mconf`）、门禁脚本（POSIX `sh`）、单元测试、压测套件及进程编排（`cordctl` + `systemd`）均**严禁依赖 Python**（不使用 `west`、`kconfiglib`、`launch.py` 或任何 `.py` 产物）。
6. **零隐式全局单例与可逆生命周期红线**：`base/libcord/`、`hal/core/`、`hal/bus/` 与 `services/hald/` 严禁进程级可变全局单例（无 `static` 全局设备表、无 `getInstance()`），所有执行域显式持有作用域实例；任何资源获取必须配对逆序释放器，停机严格走三段式静默排空。

---

## 2. 机器门禁体系（让规范在编译期和 CI 自动生效）

### 2.1 CMake 编译器硬化档位（`cmake/CordHardening.cmake`，M1 首日落地）

| 档位 | 适用模块 | 强制编译标志 |
| :--- | :--- | :--- |
| **`c11_abi`（实现源码）** | `base/libcord/src/*.c` | `-std=c11 -fvisibility=hidden -Wall -Wextra -Wshadow -Wconversion -Wsign-conversion -Wundef -Wformat=2 -Wstrict-prototypes -Werror`（**不含 `-Wpadded`**，避免误伤 `pthread_mutex_t`/`struct stat` 等内部实现；`ic_shm.c` 另加 `-mno-outline-atomics`） |
| **`c11_abi_headers`（公共头校验）** | `abi_check_c11.c` / `abi_check_cpp20.cpp` / `hal_abi_check_c11.c` / `wire_check.c` | 在上述标志基础上**强制追加 `-Wpadded -Werror`**，并同步过 `gcc -std=c11` 与 `g++ -std=c++20` 双编校验 |
| **`rt_pure_core`** | `hal/{core/{safety,transforms},drivers}` | `-std=c++20 -fno-exceptions -fno-rtti -Wall -Wextra -Wshadow -Wconversion -Wsign-conversion -Wdouble-promotion -Wundef -Wformat=2 -Werror` |
| **`rt_os_shell`** | `hal/bus/`、`services/hald/` | `-std=c++20 -Wall -Wextra -Wshadow -Wconversion -Wsign-conversion -Wundef -Wformat=2 -Werror` |
| **`non_rt_app` / `non_rt_tool` / `non_rt_net` / `non_rt_bridge`** | `base/rdt/`、`services/{periphd,linkd,simd,ros2d}/`、`tools/` | `-Wall -Wextra -Wshadow -Wconversion -Wundef -Wformat=2 -Werror`（按 C11 或 C++20 区分） |

### 2.2 静态分析、格式化与 Sanitizer 流水线

1. **格式统一**：仓库根目录 [.clang-format](../../.clang-format) 作为唯一排版基准，CI 执行 `clang-format --dry-run --Werror`；
2. **静态分析**：仓库根目录 [.clang-tidy](../../.clang-tidy) 启用 `bugprone-*`、`performance-*`、`clang-analyzer-*`、`readability-function-cognitive-complexity`、`cppcoreguidelines-narrowing-conversions` 等高信噪比规则；各模块可在子目录放置覆写 `.clang-tidy` 进一步收紧；
3. **轻量规范巡检脚本（`scripts/check_style.sh`，纯 POSIX `sh`）**：自动扫查——
   - `hal/core/`（`safety/`、`transforms/`、`drivers/`）整树无禁用 POSIX/Linux `#include`；
   - 热路径源文件无未豁免的 `malloc`/`calloc`/`realloc`/`new`/`std::mutex`/`printf`/`std::cout`；
   - 无 `../` 相对上跳 `#include`；
   - 单测目录无会被 `NDEBUG` 清空的裸 `assert(`；
   - `os/` 下无 `.py` 文件；
4. **Sanitizer 必跑项（x86_64 容器 `ctest`）**：
   - **`ASan + UBSan`**：覆盖 `base/libcord/`、`base/rdt/`、`hal/core/` 与 `services/hald/` 全部单测（抓越界、UAF、未对齐、有符号溢出）；
   - **`TSan`**：覆盖 `base/libcord/` 多线程并发与 `BLOB_POOL` 跨线程 `acquire`/`release` ABA 回归测试。

---

## 3. 构建、交叉编译、第三方依赖与 `readelf -d` / `abidiff` 门禁

### 3.1 内核式 `defconfig` + 模块化 CMake + 顶层薄 `Makefile`
- **双架构支持与交叉宿主机工具引导**：独立工程 `CMakeLists.txt` 默认支持 **x86_64 原生构建**（Ubuntu 26.04 开发容器，覆盖主流 x86 运控机）与 **ARM64 交叉编译**（`cmake/toolchains/aarch64-linux-gnu.cmake`，覆盖 ARM64 域控/算力板；当前本地交叉验证板为 `frdm-imx95`，仅作机制验证板）。ARM64 交叉编译运行 `--emit-abi-check` 等代码生成步骤时，强制经 **`-DCORD_RDTC_HOST_BIN=<path>`** 调用宿主机原生 `cord-rdtc`（由顶层 `Makefile` 的 `make arm64` 自动先编宿主工具，禁止在 x86 容器里直接执行 ARM64 ELF）。
- **配置管理（K2 路线）**：
  - M1 采用标准 Kconfig 语法的板级预设 `configs/{x86_dev,frdm_imx95}_defconfig` 与可选片段 `configs/fragments/*.conf`，统一命名 `CONFIG_CORD_*=y/m/n`（如 `CONFIG_CORD_BUS_IGH=m`、`CONFIG_CORD_LINKD=y`、`CONFIG_CORD_SIM_MUJOCO=n`、`CONFIG_CORD_BRIDGE_ROS2=n`、**`CONFIG_CORD_IC_SHM=n` 默认关闭，纯 Linux 机器零跨核编译与运行开销**），由原生 `cmake/CordKconfig.cmake` 零 Python 解析并生成 `cord_autoconf.h`；
  - M2b 驱动数量超过 10 个后，在各子目录补 `Kconfig` 并接入纯 C `conf`/`mconf`（`make menuconfig`），既有 `defconfig`、`.config`、`cord_autoconf.h` 与业务代码 100% 兼容；
  - 预留 `CORD_EXTRA_MODULES` 树外驱动挂接机制（借鉴 Zephyr `module.yml` 精简思路），私有驱动无需改主仓即可纳入构建。
- **顶层薄 `Makefile` 入口**：仅做命令别名转发（`make x86_dev_defconfig` / `make frdm_imx95_defconfig` / `make` / `make arm64` / `make test` / `make check` / `make install-arm64`），全部工具（含原生 C/C++ 单二进制 `cord-rdtc`、`cordctl`、`cord-record`）随双架构经 `cmake --install` 安装。

### 3.2 第三方依赖与工具链落位清单（双架构确定性供给，全程零 Python）

所有外部依赖的版本、许可证与校验值统一登记在 **`third_party/deps.lock.json`**，需要联网下载预编译件或源码包时由纯 POSIX `sh` 脚本 **`scripts/fetch_deps.sh`**（仅调用 `curl` + `sha256sum` + `tar`）执行，绝不依赖 Python：

| 依赖 / 工具 | 消费模块 | 许可 | x86_64 容器供给 | ARM64 交叉供给 |
| :--- | :--- | :---: | :--- | :--- |
| **自包含 C++20 YAML/JSON/SHA-256** | `cord-rdtc` | 项目内实现 | 零外部依赖，内置于 `base/rdt/compiler/`（`third_party/` 当前为 M1 占位，无外部 vendored 依赖） | 同源交叉编译 |
| **`mcap`**（官方 header-only C++） | `cord-record` | Apache-2.0 | 未来按需引入并登记 `deps.lock.json`（当前 `third_party/` 为 M1 占位） | 同源交叉编译 |
| **`liblz4` / `libzstd`** | `cord-record` | BSD-2 / BSD-3 | 容器 apt `liblz4-dev` / `libzstd-dev` 或源码子构建 | 源码子构建静态链接或 ARM64 sysroot 随包安装至 `<prefix>/lib/cord/` |
| **`zenoh-c` (1.x)** | `cord-linkd`（M3） | EPL-2.0 / Apache-2.0 | `fetch_deps.sh` 按 `deps.lock.json` 拉取预编译或容器内编，落 `<prefix>/lib/cord/` | 同左；校验 `GLIBC_*` 符号 `<= frdm-imx95`，超限则在容器交叉编 |
| **`libethercat.so`** | `libcord-bus-igh.so`（M2b） | LGPLv2.1 | 仅容器交叉/编译头（严禁静态链接） | 动态引用板端系统 `/usr/lib/libethercat.so`（满足 LGPLv2.1 隔离） |
| **`abidiff` (`abigail-tools`)** | CI ABI 门禁（M1 起） | Apache-2.0 | 纳入构建容器镜像（Ubuntu 26.04，安装 `abigail-tools`）；宿主无此工具时全部在容器内执行 `make check` | 容器内用 `abidiff` 对 ARM64 产物离线比对 |

### 3.3 `scripts/check_link_purity.sh` 自动化检查（纯 POSIX `sh`，双架构 `cmake --install` 后必跑）

1. **分目录深度 `RUNPATH` 核验**：
   - **自研可执行文件**（`<install>/bin/*`）：精确 `DT_RUNPATH = $ORIGIN:$ORIGIN/../lib:$ORIGIN/../lib/cord`；
   - **自研顶层共享库**（`<install>/lib/libcord*.so*`）：精确 `DT_RUNPATH = $ORIGIN:$ORIGIN/cord`；
   - **自研动态插件**（`<install>/lib/cord/plugins/*.so`）：精确 **`DT_RUNPATH = $ORIGIN:$ORIGIN/..:$ORIGIN/../..`**（向上退两级解析 `<install>/lib/libcord.so.*` 与 `<install>/lib/cord/`）；三类均严禁 `DT_RPATH` 或 `/home/`、`/build/`、`/tmp/` 残留；
   - **随包分发的第三方预编译 `.so`**（`libzenohc.so`、`libmujoco.so`）：采用负向黑名单检查——严禁 `DT_RPATH` 或构建机绝对路径残留，且裸环境 `ldd` 零 `not found`（不强行篡改上游二进制去套精确 `RUNPATH`；`libethercat.so` 为板端系统库，仅验 `libcord-bus-igh.so` 动态引用正确）。
2. **`libcord` 与 `<cord/hal/*.h>` ABI 符号白名单与防漂移**：
   - `nm -D --defined-only` 核验 `libcord.so.[01]` 导出符号 100% 落在 `libcord.map`（`CORD_0.1`，冻结后 `CORD_1.0`）的 `cord_*` 白名单内，零内部符号泄漏；
   - 配套 **`abidiff`（libabigail）** 对比基线 ABI XML（覆盖 `libcord.so.[01]` 及 M2b 起的 `<cord/hal/*.h>` 空引用编译单元与 `cord_wire_hdr_t`；M1–M2b `CORD_0.1` 仅作演进审计，M3 冻结 `CORD_1.0` 后任何破坏性变更直接阻断 CI）。
3. **`DT_NEEDED` 隔离矩阵（任一违规即 CI 失败，SONAME 随阶段匹配 `libcord.so.[01]`）**：

| 产物 | 允许的核心/三方 `DT_NEEDED` | **严禁出现** |
| :--- | :--- | :--- |
| `libcord.so.[01]` | `libc`, `libpthread`, `librt`, `libm` | `libstdc++`, `libzenohc`, `libethercat`, `libfastdds`, `librclcpp`, `libmujoco`, `libpython` |
| `cord-rdtc` | 基础系统库（自包含 C++20 YAML/JSON/SHA-256，零外部依赖） | `libzenohc`, `libethercat`, `libfastdds`, `librclcpp`, `libmujoco`, `libpython`, `libcrypto` |
| `cord-hald` | `libcord.so.[01]`, 基础系统库, `libdl` | `libzenohc`, `libethercat`, `libfastdds`, `librclcpp`, `libmujoco` |
| `cord-periphd` | `libcord.so.[01]`, 基础系统库 | `libzenohc`, `libethercat`, `libfastdds`, `librclcpp`, `libmujoco`, `libpython` |
| `libcord-bus-igh.so` | `libcord.so.[01]`, `libethercat.so`（动态链） | `libzenohc`, `libfastdds`, `librclcpp`, `libmujoco` |
| `cordctl` | `libcord.so.[01]`, 基础系统库 | `libzenohc`, `libethercat`, `libfastdds`, `librclcpp`, `libmujoco` |
| `cord-record` | `libcord.so.[01]`, `liblz4` / `libzstd` | `libzenohc`, `libethercat`, `libfastdds`, `librclcpp`, `libmujoco` |
| `cord-linkd` | `libcord.so.[01]`, `libzenohc.so` | `libethercat`, `libfastdds`, `librclcpp`, `libmujoco` |
| `cord-simd` | `libcord.so.[01]`, 基础系统库, `libdl`（各物理引擎由 `libcord-sim-*.so` 动态隔离） | `libzenohc`, `libethercat`, `libfastdds`, `librclcpp`, `libmujoco`, `libpython` |
| `libcord-sim-mujoco.so` | `libmujoco.so`, 基础系统库 | `libzenohc`, `libethercat`, `libfastdds`, `librclcpp`, `libpython` |
| `cord-ros2d` | `libcord.so.[01]`, ROS 2 `rclcpp`/`rmw` | `libzenohc`, `libethercat`, `libfastdds`, `libmujoco` |

4. **ARM64 glibc 符号上限**：`readelf -sV` 提取全部 `GLIBC_*` 版本最大值，必须 `<= frdm-imx95` 板端实测 glibc 版本。
5. **CMake 下游导出与 `systemd` unit 离线验证**：独立最小下游工程执行 `find_package(cord CONFIG REQUIRED)` 同时验证链接 `cord::cord` 回环与链接 `cord::hal_abi` 编译最小树外插件通过（导出落点 `<prefix>/lib/cmake/cord/`）；M2b 起用纯 POSIX `sh` 将 `systemd` unit 离线语法与路径一致性挂入 `ctest`（无 PID 1 容器内不依赖运行的 `systemd` daemon）。

---

## 4. ABI 与配置废弃演进纪律

- **演进分期**：M1–M2b 为 `CORD_0.1`（允许在更新 `02-contracts/` + `abi_slots.json` 后受控演进，`abidiff` 输出审计报告）；M3 完成跨板验证后正式冻结 **`libcord.so.1`（`CORD_1.0`）**，此后只允许向后兼容追加（`CORD_1.1`），`abidiff` 检出破坏性变更直接阻断合入；
- **配置键与 CLI 参数废弃**：废弃某个 YAML 键或 CLI 参数时，先标记 `DEPRECATED` 并在 `cord-rdtc` / `cordctl` 输出迁移提示，至少保留兼容一个大版本周期，绝不静默改变旧配置键的运行行为。

---

## 5. 板端部署与五档诚实验收口径

报告状态时必须严格拆分并如实标注以下五档，严禁混称“验收通过”：
1. **编过**：x86_64 容器与 ARM64 交叉编译通过 + `check_style.sh` + `check_link_purity.sh` + `abidiff` 通过；
2. **单测过**：`ctest` 全绿（含 `ASan+UBSan`/`TSan`、`base/libcord/` 8 项并发/崩溃单测、`cord-rdtc --emit-abi-check` 生成断言单测，以及 `hal/tests/` 与 `services/hald/tests/` `MockBackend` 全量故障注入回归，M2b 起含“局部 Domain 故障绝不连坐承重下肢”多域用例）；
3. **仿真过**：`cord-hald` + `SimBridgeBackend` + `cord-simd` 完成双构型、跳闸/复位与可插拔物理引擎闭环；
4. **板端无动作烟测过**（仅部署 `build/cord/arm64/install/` 至 `/opt/cord`）：
   - 裸 shell（无 `LD_LIBRARY_PATH`）对 `/opt/cord/bin/*` 执行 `ldd` 确认 `not found == 0`；
   - `cordctl rdt validate` 与 `cordctl rdt compile` 板端原地执行 exit `0`；
   - `cord-hald --backend mock` + `cord-record --duration 10 --mode foxglove` 确认 `shm_missed == 0`、`disk_dropped == 0` 且 Foxglove 直开；
   - `cordctl diag --json` 校验所有 RT/非 RT 线程 CPU 亲和性及 `mlockall_ok` 状态正确；
5. **实机总线过**：真机挂接 IgH EtherCAT / CAN / Serial，核验 `/sys/devices/system/cpu/isolated`、网卡/CAN `irq/*` 与 `ksoftirqd` 绑核提优、`ethtool` 卸载关闭，以及 1kHz EC + 50Hz 拔线 485 并发抖动与实机跳闸卸力。

---

## 6. `S1–S4` 统一压测基线口径（`tools/benchmarks/`）

M3 前从 `dev` 分支提取旧 Fast DDS 验收口径归档至 `tools/benchmarks/BASELINE.md`。新平台全部压测剔除前 1s 预热、热循环内零堆分配，时间戳统一使用 `CLOCK_MONOTONIC`（与 `cord_now_mono_ns()` 一致），并附内核版本、CPU governor（`performance`）、绑核掩码与网卡速率：

| 场景 | 载荷与并发 | 测试拓扑 | 测量口径 | 目标阈值（待实测验证） |
| :--- | :--- | :--- | :--- | :--- |
| **`S1_LOCAL_CTRL`** | 1kHz 32 关节 POD (4096B)，1 写 + 3 并发读（`wbc` 1kHz + `cord-record` 1kHz + `watch` 20Hz），60s | 同机 `local_shm`（x86_64 运控机 & ARM64 域控板隔离核） | `rx_mono_ns - tx_mono_ns` 单向延迟 P50/P99/P99.9/Max、撕裂、掉帧、CPU% | 板端 P99 < 15 µs（设计目标，待目标机实测）、P99.9 < 40 µs、0 撕裂、0 掉帧 |
| **`S1_100DOF`** | 100 轴拆 3 个 `Actuator Group`（`lower` 1kHz / `upper` 500Hz / `hands` 200Hz）跨 3 个 `HalDomain` 并发，60s（M2b/M3） | 同机多核 `local_shm` + `1024B` 安全页联锁 | 各组单向延迟 P99/P99.9、`local` 域注入故障时 `global` 域 0 抖动与 0 误卸力 | `lower` P99 < 20 µs、0 撕裂、局部故障 0 连坐 |
| **`S2_LOCAL_BLOB`** | 30Hz × 256KB（另测 1080p 6MB 压力档），1 生产 + 2 消费（C++20 Blob 消费者 + `cord-record`），60s | 同机 `local_shm` Blob 池 | `acquire` 零拷贝耗时、RSS 增量、`LEASE_EVICTED` 计数 | 256KB 档 P99 < 50 µs、0 额外整帧拷贝、常规 0 驱逐 |
| **`S3_XBOARD_HOL`** | 1kHz 4096B `CTRL` 流 **叠加** 30Hz 256KB `BULK` 干扰流，60s | 双板有线 GbE（如 x86 运控机 ↔ 算力盒，或宿主 ↔ ARM64 验证板，`cord-linkd` 双车道） | **严禁跨机裸减系统时钟**；单时钟回环 `RTT / 2` 统计 `CTRL` P50/P99/P99.9 + 劣化幅度 + `net_seq_gaps` | `CTRL` RTT/2 P99 < 1.5 ms，叠加 `BULK` 后劣化 < 15%，丢包 < 0.01% |
| **`S4_XBOARD_RPC`** | 256B JSON `Service` RPC，1000 次串行 + 8 客户端并发 + `SIGKILL` 注入 | 同机 & 跨板 `cord-linkd` | 端到端 RTT P50/P99/Max、强杀回收耗时、槽位泄露数 | 跨板 P99 < 5 ms、0 槽位泄露 |
