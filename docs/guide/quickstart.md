# 5 分钟快速上手

本指南带你零硬件、零 Python 在本机完成 CordOS 的构建、虚拟四足启动、实时通道观测、MCAP 录包以及运行第一个下游 C11 示例。

## 1. 环境准备

- Linux（推荐 Ubuntu 24.04/26.04、Debian 12+ 或 Arch Linux）
- `gcc` / `g++`（支持 C11 / C++20）、`cmake >= 3.22`、`ninja-build`、`pkg-config`

```sh
# Ubuntu / Debian 示例
sudo apt-get update && sudo apt-get install -y build-essential cmake ninja-build pkg-config
```

## 2. 编译与安装

```sh
make x86_dev_defconfig
make install            # 默认构建并安装到 build/cord/x86_64/install
make test               # 运行全量 ctest 单测
```

> 若所在环境 `/tmp` 或默认目录不在 `tmpfs` 上跑单测，可设置 `CORD_ALLOW_NON_TMPFS=1 make test`；生产与压测请务必把 `CORD_RUNTIME_DIR` 指向真正的 `tmpfs`（如 `/dev/shm/cord` 或 `/run/cord`）。

## 3. 启动虚拟 1 kHz 四足并实时观测

打开一个终端，使用安装树里的 `cord-rdtc` 编译内置示例，再以 Mock 后端拉起 `cord-hald`：

```sh
export PATH="$PWD/build/cord/x86_64/install/bin:$PATH"
export CORD_RUNTIME_DIR=/dev/shm/cord-demo
mkdir -p "$CORD_RUNTIME_DIR" /tmp/cord-demo/cfg
cp -r base/rdt/examples/minimal_quadruped/* /tmp/cord-demo/cfg/
sed -i 's/backend: real/backend: mock/g' /tmp/cord-demo/cfg/deploy.yaml

# 编译 RDT 配置（执行 18 条启动前不变量校验）
cord-rdtc compile \
  --robot /tmp/cord-demo/cfg/robot.yaml \
  --deploy /tmp/cord-demo/cfg/deploy.yaml \
  --abi-slots base/contracts/abi_slots.json \
  --out /tmp/cord-demo/resolved_rdt.json

# 启动 1 kHz 确定性硬件安全域（Mock 后端）
cord-hald --rdt /tmp/cord-demo/resolved_rdt.json --backend mock
```

在另一个终端，用 `cordctl` 像操作常规系统工具一样观测共享内存通信与安全页：

```sh
export PATH="$PWD/build/cord/x86_64/install/bin:$PATH"
export CORD_RUNTIME_DIR=/dev/shm/cord-demo

cordctl status                                              # 查看活动分片与控制服务
cordctl chan list                                           # 列出所有通道、几何与写者 PID
cordctl chan info cord/actuator/main/state                  # 查看通道元信息与最新帧序号
cordctl chan hz cord/actuator/main/state --window 1000 --count 3
cordctl watch cord/actuator/main/state --decode --count 2   # 自动按 POD 解码 12 关节状态
cordctl state get                                           # 读取 1024B 多域全局安全页
```

## 4. 录制防爆盘 MCAP 诊断包

```sh
mkdir -p /tmp/cord-demo/mcap
cord-record --channels cord/actuator/main/state \
  --out-dir /tmp/cord-demo/mcap \
  --duration-ms 3000
ls -lh /tmp/cord-demo/mcap/
```

`cord-record` 直接零序列化从 SHM 读帧并按 Foxglove MCAP 格式落盘（带磁盘空间与 inode 下限保护）。

## 5. 编译并运行第一个下游 C11 程序

```sh
cmake -S examples/hello_joint_reader -B /tmp/cord-ex-reader -G Ninja \
  -DCMAKE_PREFIX_PATH="$PWD/build/cord/x86_64/install"
cmake --build /tmp/cord-ex-reader

CORD_RUNTIME_DIR=/dev/shm/cord-demo /tmp/cord-ex-reader/hello_joint_reader --count 5
```

接下来可以继续阅读：
- [安装与生产部署指南](install-deploy.md)（打包 `.tar.gz`/`.deb`、ARM64 交叉编译、`systemd` 与实时核配置）
- [下游应用接入指南](app-integration.md)（用 C11/C++20 接入控制环、大帧零拷贝与 RPC）
- [双板跨机通信指南](networking.md)（用 `cord-linkd` 在千兆网线下实现亚毫秒级跨机透传）
