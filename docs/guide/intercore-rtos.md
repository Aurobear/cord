# 异构跨核与 RTOS 协同指南（`ic_shm` + `ports/rtos`）

CordOS 将 Linux 与实时核（Cortex-M / Cortex-R / RISC-V 运行 Zephyr、FreeRTOS 等 RTOS）的通信统一在同一套共享内存契约 `ic_shm` 下：**实时核写共享 DDR，Linux 侧通过 `/dev/cord_ic_shm0` 零改码直读**，并可经 `cord-linkd` 直接透传至远端算力机。

## 1. 三仓库分工

| 仓库 | 职责 |
| :--- | :--- |
| [cord](https://github.com/Aurobear/cord)（本仓） | 通信契约 `base/libcord`（`ic_shm.c` 零 RMW 读者）、芯片无关纯核心导出模块 `ports/rtos/`（含 `zephyr/module.yml`） |
| [cord-bsp](https://github.com/Aurobear/cord-bsp) | Device Tree 预留共享物理内存（`no-map`）、内核字符设备模块 `modules/cord-ic-shm/`（暴露 `/dev/cord_ic_shm0`，`pgprot_writecombine`） |
| [cord-firmware](https://github.com/Aurobear/cord-firmware) | 协处理器 Zephyr 节点固件（`apps/node`），引入 `cord/ports/rtos` 并在共享区发布实时通道与安全页心跳 |

## 2. 冻结共享物理内存布局（零 RMW 约束）

以 `FRDM-i.MX95`（DT 预留 `/reserved-memory/firmware-data@88300000`，29 MiB `no-map`）为例：

```text
物理起始地址 0x88300000（Linux 侧 pgprot_writecombine / M7 侧 Non-Cacheable）
├── +0x0000 .. +0x003F (64B)   : BSP / 固件控制头（ic_region_hdr，CordOS 绝不触碰）
├── +0x0040 .. +0x0FFF (保留)   : 4 KiB 隔离带（前 4096B 只读隔离）
├── +0x1000 .. +0x1FFF (4 KiB) : cord_ic_dir_t（跨核目录，M7 启动一次性写入，A55 只读解析）
├── +0x2000 .. +0x23FF (1 KiB) : cord_safety_page_t（多域安全页，M7 定期更新本域心跳槽）
└── +0x3000 ..                 : SNAPSHOT_RING 等实时通道（如 cord/actuator/m7/state）
```

**跨核硬红线**：
- Linux 侧 `mmap` 必须使用 `pgprot_writecombine`（ARM64 Normal Non-Cacheable），避免 Cache 一致性失效与 Device-nGnRnE 非对齐异常；
- 两侧对共享区严禁产生 LL/SC 或 LSE RMW 原子指令，统一用 `copy_words32()` + `cord_barrier_ic_load()` / `cord_barrier_ic_store()`（`scripts/check_link_purity.sh` 对 ARM64 `libcord.so` 自动执行零 RMW 汇编审计）。

## 3. RTOS 侧复用 `ports/rtos/`

在任意 Zephyr 应用的 `CMakeLists.txt` 中引入 `cord/ports/rtos` 即可导出零 POSIX 的纯核心静态库 `cord_rtos`：

```cmake
set(CONFIG_CORD_IC_SHM "y")
list(APPEND ZEPHYR_EXTRA_MODULES /path/to/cord/ports/rtos)
```

对于采用 `CONFIG_MINIMAL_LIBC`（无完整 C++ 标准库 / `libm`）的超小 TCM 固件，可通过以下选项裁剪为极简 C11 跨核子集：

```sh
-DCORD_RTOS_ENABLE_CXX=OFF -DCORD_RTOS_ENABLE_DRIVERS=OFF
```

独立静态编译自检（零 POSIX 验证）：

```sh
cmake -S ports/rtos -B /tmp/cord-rtos-verify -G Ninja -DCONFIG_CORD_IC_SHM=y
cmake --build /tmp/cord-rtos-verify -j$(nproc)
```

## 4. 板端联调速查（FRDM-i.MX95 A55 + M7）

```sh
# 1. 加载跨核字符设备驱动（来自 cord-bsp/modules/cord-ic-shm）
sudo insmod cord_ic_shm.ko
ls -l /dev/cord_ic_shm0

# 2. 经 remoteproc0 启动 M7 固件（来自 cord-firmware apps/node）
echo cord-node-m7.elf | sudo tee /sys/class/remoteproc/remoteproc0/firmware
echo start | sudo tee /sys/class/remoteproc/remoteproc0/state

# 3. Linux 侧零改码直接用 cordctl 读取 M7 的 1024 Hz 状态通道与安全页
#    （本地 /run/cord/shm 无同名文件时，libcord 自动回退至 /dev/cord_ic_shm0）
cordctl chan info cord/actuator/m7/state
cordctl chan hz cord/actuator/m7/state --window 1000 --count 5
cordctl watch cord/actuator/m7/state --decode --count 2
cordctl state get
```

实板数据（FRDM-i.MX95 Cortex-M7 `k_timer(K_TICKS(1))` → A55 Linux）：连续 5,000 帧 **`1023.95 Hz`、`P50 0.977 ms / P99 0.980 ms`（跨核 P99 抖动 3 µs）、`shm_missed = 0`**，停核后安全页心跳立即可测冻结。若再配合 A55 上的 `cord-linkd --route export:chan:cord/actuator/m7/state:128:4:8 --safety-export`，可将 M7 实时流直通远端算力机。
