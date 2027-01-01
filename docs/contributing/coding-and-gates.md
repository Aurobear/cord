# 编码规范、实时红线与验证门禁

> 本文合并了原分散在多份规范文档中的核心约束，作为所有提交与代码评审的唯一检查清单。工具链与构建命令另见 [AGENTS.md](../../AGENTS.md)。

## 1. 六条不可绕过的工程红线

1. **全栈零 Python**：`base/`、`hal/`、`services/`、`bridges/`、`ports/`、`tools/`、`cmake/`、`scripts/` 严禁新增 `.py` 文件或在构建/测试/门禁中调用 `python`。
2. **热路径零堆分配与零阻塞**：`base/libcord/src/` 与 `cord-hald` 1kHz `MasterLoop` 禁止 `malloc`/`calloc`/`realloc`/`free`/`new`/`delete`、隐式动态容器扩容、文件 I/O、格式化日志、互斥锁等待和无界自旋（`seqlock` 读自旋必须 ≤10 µs 上界）。
3. **纯核心零 POSIX**：`hal/include/`、`hal/core/`、`hal/drivers/` 禁止 `#include <pthread.h>`、`<sys/*>`、`<unistd.h>`、`<dlfcn.h>`、`<fcntl.h>`、`<linux/*>`，确保 Linux 与 RTOS 同源编译。
4. **单向头文件与后端隔离**：`hal/include/cord/hal/` 严格按 `bus.h` → `driver.h` → `device.h` / `transform.h` 单向依赖；`backend.h` 仅存在于 `services/hald/include/cord/hald/backend.h`。
5. **ABI 纯净与零 RMW 跨核安全**：
   - 公开头文件 `<cord/*.h>` 与 `<cord/hal/*.h>` 必须同时通过 `gcc -std=c11 -Wpadded -Werror` 与 `g++ -std=c++20 -Wpadded -Werror` 双编，严禁在 SHM POD 中使用裸 `_Atomic`、`bool`、`enum`、`size_t` 或 `long`；
   - `base/libcord/src/libcord.map` 仅导出冻结符号；安装产物 `DT_RUNPATH` 只能使用 `$ORIGIN`，禁止残留构建目录路径；
   - ARM64 编译 `ic_shm.c` 必须带 `-mno-outline-atomics`，反汇编不得出现 LL/SC 或 LSE RMW 指令。
6. **开源许可与卫生红线**：核心静态编入代码仅允许 MIT / BSD / Apache-2.0 / Public Domain；`libcord-bus-igh.so` 是唯一动态链接 `libethercat.so`（LGPLv2.1）的模块，主进程经 `dlopen` 加载；源码与文档严禁写入私有内网 IP（请用 RFC 5737 `198.51.100.x` 或文档示例网段）、本机用户路径或无关内部标识。

## 2. 命名与代码风格（Linux 简洁风格）

- **跨模块有前缀，文件内去冗余**：
  - 公开 C ABI 统一 `cord_<subsys>_<verb>_<obj>()`（如 `cord_chan_read_next`、`cord_blob_acquire_latest`、`cord_svc_poll_req`）；
  - 文件内 `static` 辅助函数不再重复文件名模块前缀（例如 `blob_pool.c` 内部直接用 `claim_reader_row()`、`pin_slot()`，不写 `blob_claim_reader_row()`）；
  - 避免生造难读缩写（禁 `vstr`/`mk_str`/`inv01` 这类需二次解码的符号），仅保留通用工程缩写（`dev`/`fd`/`irq`/`ctx`/`cfg`/`req`/`resp`）。
- **C++20 纯核心规范**：`hal/core/` 禁用异常与 RTTI（`-fno-exceptions -fno-rtti`），大对象（>16B）一律传 `const T&`/`std::span<const T>`；跨线程可变字段声明处必须注释**写者 / 读者 / 同步原语**三要素。
- **防 `NaN` 绕过**：所有来自 SHM/总线/RPC 的浮点数必须先检 `isfinite(x)`；限位判断写成 `if (!(x >= min_val && x <= max_val))`，禁止 `if (x > max_val)`。
- **缓存行隔离与锁页**：跨核/跨线程共享热点结构按 `alignas(64)` 隔离；RT 主拍启动前调用 `mlockall(MCL_CURRENT | MCL_FUTURE)` 并预触碰栈页，权限不足时上报 `WARNING` 不静默吞掉。
- **格式与静态检查**：遵循根目录 [.clang-format](../../.clang-format) 与 [.clang-tidy](../../.clang-tidy)。

## 3. 编译器硬化档位（`cmake/CordHardening.cmake`）

| 档位 | 目标模块 | 关键选项 |
| :--- | :--- | :--- |
| `c11_abi` | `base/libcord/src/*.c` | `-std=c11 -fvisibility=hidden -Wall -Wextra -Wshadow -Wconversion -Wsign-conversion -Wundef -Wformat=2 -Wstrict-prototypes -Werror` |
| `c11_abi_headers` | 自动生成的 C11/C++20 ABI 校验单测 | 在上述基础上追加 `-Wpadded -Werror` |
| `rt_pure_core` | `hal/core/`、`hal/drivers/` | `-std=c++20 -fno-exceptions -fno-rtti -Wdouble-promotion -Werror` |
| `rt_os_shell` / `non_rt_*` | `hal/bus/`、`services/`、`bridges/`、`tools/` | `-Wall -Wextra -Wshadow -Wconversion -Wundef -Wformat=2 -Werror` |

## 4. 提交前必跑验证门禁

所有修改在提 PR 前须至少通过以下本地门禁（在容器或对应目标环境下执行）：

```sh
# 1. 静态规范与开源卫生检查
sh scripts/check_style.sh

# 2. x86_64 RelWithDebInfo 构建 + 安装 + 全量单测 + 链接纯净度
make x86_dev_defconfig
make install
CORD_ALLOW_NON_TMPFS=1 make test
sh scripts/check_link_purity.sh build/cord/x86_64/install

# 3. ASan + UBSan 与 TSan 并发/内存检测
CORD_ALLOW_NON_TMPFS=1 make test-asan
CORD_ALLOW_NON_TMPFS=1 make test-tsan

# 4. ARM64 交叉编译 + 安装 + 链接纯净与零 RMW 审计
make frdm_imx95_defconfig
make install-arm64

# 5. RTOS 纯核心静态编译（确认未破坏零 POSIX 边界）
cmake -S ports/rtos -B /tmp/cord-rtos-verify -G Ninja -DCONFIG_CORD_IC_SHM=y
cmake --build /tmp/cord-rtos-verify -j
```

> **验收口径**：编过、单测过、Sanitizer 过、仿真过、实板过必须在 PR 描述中分开写明，未执行的项如实标注“未运行”。
