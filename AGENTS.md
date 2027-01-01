# cord (CordOS) 项目约定（agent 用）

本文件记录 CordOS 仓库的**目录结构、构建事实与验证门禁**，不重复全局规则。

## 1. 六大顶层域布局

```text
cord/
├── CMakeLists.txt / Makefile     # 根级构建与快捷入口（零 Python）
├── cmake/ configs/ scripts/ third_party/
├── docs/                         # 文档（guide / architecture / reference / contributing）
├── examples/                     # 下游独立接入示例（find_package(cord)）
├── packaging/                    # systemd / tmpfiles.d / udev / CPack 打包支持
├── base/                         # 底座与契约层（contracts / libcord / rdt）
├── hal/                          # 统一硬件抽象层（include / core / drivers / bus / tests）
├── services/                     # 核心守护进程（hald / periphd / linkd）
├── bridges/                      # 可选外围生态桥接（simd / ros2d，物理隔离）
├── ports/                        # 跨平台导出适配（rtos/，含 zephyr/module.yml）
└── tools/                        # 运维与验证（cordctl / cord-record / benchmarks）
```

## 2. 构建与四档验证环境

```text
容器          Ubuntu 26.04 开发容器（workspace: /workspace/cord）
构建目录      build/cord/{x86_64,x86_64_asan,x86_64_tsan,arm64}
默认配置      configs/x86_dev_defconfig（x86_64） / configs/frdm_imx95_defconfig（ARM64）
交叉工具链    cmake/toolchains/aarch64-linux-gnu.cmake（需传 -DCORD_RDTC_HOST_BIN=...）
实板验证      frdm-imx95（/opt/cord；仅部署 install 树产物，严禁触碰板端其它 /opt/* 目录）
```

### 常用命令（容器内）

```bash
# 规范与开源卫生巡检（零 Python）
sh scripts/check_style.sh

# 1. x86_64 RelWithDebInfo + 全量单测 + 链接纯净
cmake -S . -B build/cord/x86_64 -G Ninja \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DCMAKE_INSTALL_PREFIX=$PWD/build/cord/x86_64/install \
  -DCORD_CONFIG_FILE=$PWD/configs/x86_dev_defconfig
cmake --build build/cord/x86_64 -j16
CORD_ALLOW_NON_TMPFS=1 ctest --test-dir build/cord/x86_64 --output-on-failure
cmake --install build/cord/x86_64
sh scripts/check_link_purity.sh build/cord/x86_64/install

# 2. x86_64 ASan + UBSan
cmake -S . -B build/cord/x86_64_asan -G Ninja \
  -DCMAKE_BUILD_TYPE=Debug -DCORD_ENABLE_ASAN=ON \
  -DCORD_CONFIG_FILE=$PWD/configs/x86_dev_defconfig
cmake --build build/cord/x86_64_asan -j16
CORD_ALLOW_NON_TMPFS=1 ctest --test-dir build/cord/x86_64_asan --output-on-failure

# 3. x86_64 TSan
cmake -S . -B build/cord/x86_64_tsan -G Ninja \
  -DCMAKE_BUILD_TYPE=Debug -DCORD_ENABLE_TSAN=ON \
  -DCORD_CONFIG_FILE=$PWD/configs/x86_dev_defconfig
cmake --build build/cord/x86_64_tsan -j16
CORD_ALLOW_NON_TMPFS=1 ctest --test-dir build/cord/x86_64_tsan -E "sigkill|fault" --output-on-failure

# 4. ARM64 交叉编译 + 链接纯净与零 RMW 审计
cmake -S . -B build/cord/arm64 -G Ninja \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DCMAKE_TOOLCHAIN_FILE=$PWD/cmake/toolchains/aarch64-linux-gnu.cmake \
  -DCMAKE_INSTALL_PREFIX=$PWD/build/cord/arm64/install \
  -DCORD_CONFIG_FILE=$PWD/configs/frdm_imx95_defconfig \
  -DCORD_RDTC_HOST_BIN=$PWD/build/cord/x86_64/base/rdt/cord-rdtc
cmake --build build/cord/arm64 -j16
cmake --install build/cord/arm64
sh scripts/check_link_purity.sh build/cord/arm64/install

# 5. 通用 RTOS 纯核心静态编译验证（零 POSIX）
cmake -S ports/rtos -B /tmp/cord-rtos-verify -G Ninja -DCONFIG_CORD_IC_SHM=y
cmake --build /tmp/cord-rtos-verify -j16

# 6. 生成发布包（.tar.gz + .deb，输出位于 build/cord/{x86_64,arm64}/packages/）
make package-x86
make package-arm64
```

## 3. 工程红线

- **零 Python**：`base/`、`hal/`、`services/`、`bridges/`、`ports/`、`tools/`、`cmake/`、`scripts/` 严禁出现 `.py` 脚本或调用 `python`。
- **单向 HAL 头文件依赖**：`hal/include/cord/hal/bus.h` → `driver.h` → `device.h` / `transform.h`；进程后端接缝 `backend.h` 归属 `services/hald/include/cord/hald/backend.h`，不得回流 `hal/`。
- **纯核心零 POSIX**：`hal/core/`、`hal/drivers/`、`hal/include/` 禁止包含 `<pthread.h>`、`<sys/*>`、`<unistd.h>`、`<dlfcn.h>`、`<fcntl.h>`、`<linux/*>`。
- **ABI 冻结与纯净**：`base/libcord/src/libcord.map` 仅允许导出冻结符号，安装产物必须使用 `$ORIGIN` `DT_RUNPATH`（禁止构建期路径残留）。
- **开源卫生**：源码与文档中严禁写入私有内网 IP、本机用户路径或公司/内部项目标识。
