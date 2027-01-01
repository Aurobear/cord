# 安装、打包与生产部署指南

CordOS 安装树默认启用相对 `$ORIGIN` `DT_RUNPATH`，不残留任何构建机路径，可直接重定位到 `/opt/cord` 或 `/usr/local`，无需配置 `LD_LIBRARY_PATH`。

## 1. 本地编译与自定义安装前缀

```sh
# 方式 A：安装到仓库内构建目录（默认）
make x86_dev_defconfig
make install

# 方式 B：系统级安装到 /opt/cord（或 /usr/local）
cmake -S . -B build/cord/x86_64 -G Ninja \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DCMAKE_INSTALL_PREFIX=/opt/cord \
  -DCORD_CONFIG_FILE=$PWD/configs/x86_dev_defconfig
cmake --build build/cord/x86_64 -j$(nproc)
sudo cmake --install build/cord/x86_64
```

安装树产物结构：

```text
<prefix>/
├── bin/          # cord-rdtc, cord-hald, cord-periphd, cord-linkd, cordctl, cord-record, (可选 cord-simd/cord-ros2d)
├── lib/          # libcord.so.0.1.0 + libcord.so.0 + libcord.so + cmake/cord/ + pkgconfig/libcord.pc
├── include/cord/ # 纯 C11 公共头与可选 C++20 薄封装 cord.hpp
└── share/cord/   # packaging/ 系统集成模板（systemd / tmpfiles.d / udev）
```

## 2. 一键打包（`.tar.gz` 便携包 + `.deb` 安装包）

CordOS 内置原生 CMake CPack 配置（[cmake/CordPackage.cmake](../../cmake/CordPackage.cmake)，零 Python）：

```sh
# x86_64 打包（产物位于 build/cord/x86_64/packages/）
make package-x86
# 生成 cord-0.1.0-linux-x86_64.tar.gz 与 cord_0.1.0_amd64.deb

# ARM64 交叉打包（产物位于 build/cord/arm64/packages/）
make package-arm64
# 生成 cord-0.1.0-linux-arm64.tar.gz 与 cord_0.1.0_arm64.deb
```

### 在目标板卡上部署

- **Debian / Ubuntu 目标板（推荐 `.deb`）**：
  ```sh
  sudo apt install ./cord_0.1.0_arm64.deb
  ```
- **任意 Linux 目标板（绿色 `.tar.gz`）**：
  ```sh
  sudo mkdir -p /opt/cord
  sudo tar -xzf cord-0.1.0-linux-arm64.tar.gz --strip-components=1 -C /opt/cord
  ```

安装后可用裸 `ldd` 验纯净（不得出现缺失依赖或构建机路径）：

```sh
env -i PATH=/usr/bin:/bin ldd /opt/cord/bin/cord-hald /opt/cord/bin/cordctl
```

## 3. 配置权限、tmpfs 与 `systemd` 服务

1. 创建运行组并将运维账号加入该组：
   ```sh
   sudo groupadd -f cord
   sudo usermod -aG cord "$USER"
   ```
2. 部署运行时目录（`/run/cord` tmpfs）与设备权限规则：
   ```sh
   sudo install -m 0644 /opt/cord/share/cord/packaging/tmpfiles.d/cord.conf /etc/tmpfiles.d/cord.conf
   sudo systemd-tmpfiles --create /etc/tmpfiles.d/cord.conf

   # 如启用跨核共享内存 (/dev/cord_ic_shm0)，同时安装 udev 规则
   sudo install -m 0644 /opt/cord/share/cord/packaging/udev/99-cord-ic-shm.rules /etc/udev/rules.d/
   sudo udevadm control --reload-rules
   ```
3. 部署并按机型定制 `systemd` 服务：
   ```sh
   sudo install -m 0644 /opt/cord/share/cord/packaging/systemd/*.service /etc/systemd/system/
   sudo systemctl daemon-reload
   ```
   上线前请务必核对：
   - `/etc/cord/resolved_rdt.json` 已由 `cord-rdtc compile` 生成；
   - `cord-hald@.service` 中的 `CPUAffinity` 与内核启动参数 `isolcpus` 严格一致；
   - `cord-linkd.service` 与 `cord-periphd.service` 绑定在**非隔离** housekeeping 核上（严禁落入隔离核）。

## 4. 实时内核推荐启动参数（Linux `PREEMPT_RT`）

以 6 核 ARM64 平台（CPU 5 专用硬实时隔离核）为例：

```text
isolcpus=5 nohz_full=5 rcu_nocbs=5 irqaffinity=0-4 cpuidle.off=1
```

在 `FRDM-i.MX95`（`7.2.8-rt5+ PREEMPT_RT`）CPU 5 隔离核与 `SCHED_FIFO 80` 实测中，32 关节 1 kHz 稳态 30 秒 30,000 帧读延迟可达 `P50 28.7 µs / P99 61.7 µs / Max 106.6 µs`（0 丢帧、0 撕裂），详见 [压测基线记录](../../tools/benchmarks/BASELINE.md)。

## 5. 可选模块开关（Kconfig 预设）

预设位于 `configs/`（`x86_dev_defconfig` / `frdm_imx95_defconfig`）：

| 配置键 | 默认值（x86 / ARM64） | 说明 |
| :--- | :---: | :--- |
| `CONFIG_CORD_IC_SHM` | `y` / `y` | 启用 `/dev/cord_ic_shm0` 跨核共享内存自动回退 |
| `CONFIG_CORD_BUS_IGH` | `n` / `n` | 可选编译 LGPL 隔离的 IgH EtherCAT 后端插件（`dlopen` 加载） |
| `CONFIG_CORD_SIMD` | `y` / `n` | 可选独立多引擎仿真守护进程 `cord-simd` |
| `CONFIG_CORD_BRIDGE_ROS2` | `n` / `n` | 可选旁路 ROS 2 桥 `cord-ros2d`（核心零 ROS 依赖） |
| `CORD_BUILD_BENCHMARKS` | `OFF` | CMake `-DCORD_BUILD_BENCHMARKS=ON` 开启 S1–S4 纯 C++20 压测套件 |
