# 参与贡献（Contributing to CordOS）

感谢关注和参与 CordOS！本项目采用 **Apache-2.0** 协议开源。提交 Issue 或 Pull Request 前，请花两分钟了解以下核心约定。

## 1. 开发环境与构建

推荐使用 Linux（x86_64，Ubuntu 24.04/26.04 或同类发行版）搭配 GCC/Clang、CMake ≥ 3.22 与 Ninja。跨平台构建命令见 [docs/guide/install-deploy.md](docs/guide/install-deploy.md) 与 [AGENTS.md](AGENTS.md)。

## 2. 提交前必过的 5 项底线

详细规范见 [docs/contributing/coding-and-gates.md](docs/contributing/coding-and-gates.md)：

1. **全栈零 Python**：不要在 `base/`、`hal/`、`services/`、`bridges/`、`ports/`、`tools/`、`cmake/`、`scripts/` 添加 `.py` 文件或调用 `python`。
2. **保持分层与零 POSIX 纯核心**：`hal/include/`、`hal/core/`、`hal/drivers/` 禁止包含 POSIX/Linux 专有头文件；`backend.h` 只归属 `services/hald/`。
3. **热路径零堆分配与零阻塞**：`base/libcord/src/` 与 `cord-hald` 1kHz 主循环内禁止堆分配、文件 I/O、互斥锁或无界自旋。
4. **ABI 兼容与自动断言**：修改公开头文件必须同步更新 `base/contracts/abi_slots.json`（及 `libcord.map` 如新增符号），并通过 `ctest` 中的 C11/C++20 `-Wpadded -Werror` 断言。
5. **开源卫生**：不要在代码、配置示例或文档中写入私有内网 IP（请使用 RFC 5737 `198.51.100.x` 等文档网段）、本机绝对用户路径或敏感凭据。

## 3. 提交前自检命令

```sh
sh scripts/check_style.sh
make x86_dev_defconfig && make check
CORD_ALLOW_NON_TMPFS=1 make test-asan
CORD_ALLOW_NON_TMPFS=1 make test-tsan
# 若安装了 aarch64-linux-gnu 交叉工具链：
make frdm_imx95_defconfig && make install-arm64
```

## 4. Commit 与 PR 约定

- 提交信息采用 [Conventional Commits](https://www.conventionalcommits.org/)（如 `feat(linkd): ...`、`fix(libcord): ...`、`docs(guide): ...`）。
- PR 描述中请如实分开说明验证结果：编译通过、单测通过、ASan/TSan 通过、仿真通过、实板通过（未运行的项直接写“未运行”）。
- 如需新增机器人配置或驱动插件，可先阅读 [docs/contributing/extending.md](docs/contributing/extending.md)。
