# C11 编码规范（`base/libcord/` · `services/linkd/` · 公共 C ABI 头）

> 唯一职责：约束纯 C11 模块与所有对外 C ABI 公共头（`<cord/*.h>`、`<cord/hal/*.h>`、`cord_wire_hdr_t`）的写法、资源清理、控制流、宏与可移植性红线。
> 通用接口/命名/注释规则见 [interface-and-style.md](interface-and-style.md)；热路径性能与并发底线见 [realtime-and-safety.md](realtime-and-safety.md)。

---

## 1. 控制流与可读性（借鉴 Linux 内核风格）

### c11-shallow-nesting 浅嵌套与卫语句优先 [MUST]

函数体核心逻辑缩进原则上**不超过 3 层**；前置参数校验、状态门禁一律在函数开头用卫语句提前返回或跳转，避免多层 `if { if { if { ... } } }` 嵌套。单函数职责单一，超过 ~80 行或含多个独立子步骤时拆分为 `static` 内部辅助函数。

判据：出现 ≥4 层深度嵌套且未拆函数，或把多步状态机逻辑塞入单一长函数 = 违反。

### c11-goto-cleanup 多资源获取统一 `goto` 单出口逆序清理 [MUST]

凡涉及 2 个及以上需释放资源（文件描述符、`mmap` 映射、`F_OFD_SETLK` 锁、临时文件、互斥锁）的 C11 函数，失败路径**必须使用标签逆序单出口清理**（如 `goto err_unmap;` → `err_unlock:` → `err_close:`），严禁在多处中间 `return` 重复拷贝清理代码。

判据：多资源函数存在多处分散的错误清理代码，或任一失败分支泄漏 fd/映射/锁 = 违反。

正例 ✅
```c
int32_t cord_chan_open(cord_chan_t* h, const char* name, const cord_chan_opts_t* opts) {
    int fd = -1;
    void* base = MAP_FAILED;
    int32_t rc = CORD_ERR_INVAL;

    if (h == NULL || name == NULL) {
        return CORD_ERR_INVAL;
    }
    fd = open_shm_file(name, &rc);
    if (fd < 0) {
        goto err_out;
    }
    base = map_shm_region(fd, &rc);
    if (base == MAP_FAILED) {
        goto err_close;
    }
    /* ... */
    return CORD_OK;

err_close:
    close(fd);
err_out:
    return rc;
}
```

### c11-no-recursion-vla 禁递归、禁 VLA、禁 `alloca` [MUST]

全部 C11 代码**严禁函数递归（含间接互递归）、严禁 C99 变长数组（VLA：`uint8_t buf[n]`）与 `alloca()`**，以保证栈深可静态估算并兼容实时核小栈环境。所有循环必须具有编译期或配置期静态上界（见 [realtime-and-safety.md](realtime-and-safety.md)）。

判据：出现递归调用、VLA 或 `alloca()` = 违反。

---

## 2. 公共 C ABI 头与结构体布局红线

### c11-abi-header-purity 公共头双语兼容与类型纯净 [MUST]

`<cord/*.h>`、`<cord/hal/*.h>` 及线协议头必须同时通过 `gcc -std=c11 -Wall -Wextra -Wpadded -Werror` 与 `g++ -std=c++20 -Wall -Wextra -Wpadded -Werror` 零告警编译：
- 外层包裹 `#ifdef __cplusplus extern "C" { #endif`；
- 对齐、静态断言与返回码检查统一使用 `<cord/version.h>` 声明的跨标准兼容宏——**`CORD_ALIGNAS(n)`**（C11 展开为 `_Alignas(n)`，C++ 展开为 `alignas(n)`）、**`CORD_ALIGNOF(t)`**（`_Alignof(t)` / `alignof(t)`）、**`CORD_STATIC_ASSERT(cond, msg)`**（`_Static_assert(cond, msg)` / `static_assert(cond, msg)`）与 **`CORD_NODISCARD`**，严禁在双编公共头中直接混写 C11/C++20 专属关键字；
- 公开结构体中**严禁出现裸 `_Atomic`、`bool`、`enum`、`size_t`、`long`、位域（bit-field）或裸指针**，统一使用 `<stdint.h>` 定宽整数、`float`/`double` 与定长数组；
- 所有 64 位字段必须满足 **`offset % 8 == 0`**（防 Cortex-M7 `VLDR`/`LDRD` 非对齐异常），无隐式填充字节（显式命名 `_pad*` / `reserved[]` 补齐至对齐边界）；
- 所有输入/输出控制结构体首字段为 `uint32_t struct_size`，选项结构统一配 `CORD_*_OPTS_INIT`，其余输出/控制结构配 `CORD_*_INIT`。

判据：公共头违反任一项类型/对齐/双语编译要求 = 违反。

### c11-static-assert-lock 布局与栈句柄编译期闭锁 [MUST]

1. 全部 ABI 结构体、POD 与线协议头的 `sizeof`、`offsetof`、`CORD_ALIGNOF` 必须由 `base/contracts/abi_slots.json` 经 `cord-rdtc --emit-abi-check` 生成 `CORD_STATIC_ASSERT` 单测闭锁（确保 C11 与 C++20 双编通过）；
2. 每个不透明栈句柄对应的 `.c` 实现文件必须包含 `CORD_STATIC_ASSERT(sizeof(impl_t) <= sizeof(public_t), ...)` 与对齐断言。

判据：新增或修改跨边界结构体却无对应编译期尺寸/偏移断言 = 违反。

### c11-no-struct-memcmp 禁止 `memcmp` 比较结构体 [MUST]

严禁使用 `memcmp(&a, &b, sizeof(a))` 判断结构体相等（未初始化或隐式 padding 位内容未定义）；跨边界写出的结构体在发布前必须先全零清初始化（`memset(dst, 0, sizeof(*dst))` 或显式赋值全部 `reserved[] = 0`）。

判据：对结构体使用 `memcmp` 判等，或写出未清零 `reserved[]` 的 POD = 违反。

---

## 3. 错误码、内存屏障与宏纪律

### c11-nodiscard-err 强制检查返回码 [MUST]

所有返回 `cord_err_t`（`int32_t`）的公开和内部函数必须标注 `CORD_NODISCARD`（展开为 `__attribute__((warn_unused_result))` / `[[nodiscard]]`）。调用方必须显式处理错误；极少数确实有意忽略返回值的情况须写成 `(void)fn();` 并附一行 WHY 注释。

判据：返回 `cord_err_t` 的函数缺少 `CORD_NODISCARD`，或调用方静默丢弃错误返回 = 违反。

### c11-barrier-wrapper 禁止裸 `volatile` 同步 [MUST]

严禁直接把共享字段声明为 `volatile` 当作跨线程/跨核同步手段，也严禁在业务代码里手写零散内联汇编屏障。所有共享内存读写必须统一经 `<cord/barrier.h>` 提供的封装函数（`cord_load_u32` / `cord_store_u32` + 显式 `cord_barrier_local_*` 或 `cord_barrier_ic_*`），并根据目标介质区分本机与跨核屏障。

判据：绕过 `<cord/barrier.h>` 直接用 `volatile` 或未配对屏障做无锁通信 = 违反。

### c11-safe-macros 宏定义安全纪律 [MUST]

- 优先使用 `static inline` 函数或 `enum` 常量，仅在确需编译期常量/通用包装时写宏；
- 类函数宏的每个参数与整体表达式必须加括号，多语句宏必须包裹在 **`do { ... } while (0)`** 中；
- 宏严禁对其参数多次求值（防 `MAX(i++, j++)` 副作用漏洞）。

判据：未加 `do { ... } while (0)` 的多语句宏或带参数二次求值的宏 = 违反。

### c11-visibility-and-no-singleton 符号可见性与零全局单例 [MUST]

- 内部辅助函数与文件级只读表一律标 `static`，不污染全局符号表；共享库仅通过 `libcord.map` 导出白名单符号，编译默认开 `-fvisibility=hidden`；
- `base/libcord/` 严禁任何进程级可变 `static` 全局状态（无全局设备表、无全局上下文单例）。

判据：非导出内部函数漏标 `static` 或引入可变全局状态 = 违反。

---

## 4. Linux 风格命名分层与去冗余约束

> 命名按“可见性分层”递减前缀长度：越公开越完整（`cord_<subsystem>_<action/object>`），越局部越精简（文件内 `static` 省略模块前缀），杜绝把公开前缀滥用到内部符号与自造缩写。

### c11-naming-abi-layer 公开 C ABI 统一 `cord_<subsystem>_<action/object>` [MUST]

所有导出符号（`libcord.map` 白名单内）一律命名为 `cord_<subsystem>_<action/object>`：

- `<subsystem>` 取模块/子系统名（如 `chan`、`blob`、`svc`、`shm`、`safety`、`pdi`）；
- `<action/object>` 在**同一子系统内固定词序**（如统一 `_open` / `_close` / `_read` / `_write` / `_create` / `_validate`），不得同一子系统混用 `_get_x` 与 `_x_get`；
- 公开 ABI 符号一经冻结（进入 `libcord.map` 与 ABI 契约）**不得改名**，只能新增。

判据：导出符号缺少 `cord_<subsystem>_` 前缀、同子系统词序不一致，或擅自重命名已冻结 ABI 符号 = 违反。

### c11-naming-internal-helper 跨文件内部 helper 用短组件前缀 [MUST]

`internal.h` 中跨翻译单元共享的内部 helper **使用短组件前缀**，严禁把 `cord_` 公开前缀滥用到内部符号：

- 允许的短组件前缀：`shm_*`、`path_*`、`lock_*`、`futex_*`、`opts_*`、`name_*`；
- 通用小工具直接以语义动词命名，如 `spin_expired`、`copy_words32`；
- 内部符号不进入 `libcord.map`，编译默认 `-fvisibility=hidden`。

反例 ❌ `cord_local_shm_create_atomic`、`cord_validate_opts`（内部 helper 却套用公开前缀）
正例 ✅ `shm_create_atomic`、`opts_validate`、`lock_ofd_try_range`、`futex_wait_u32`、`path_build_shm`

判据：内部共享 helper 以 `cord_` 为前缀，或使用未登记的长前缀/自造前缀 = 违反。

### c11-naming-static-local 文件内 `static` 省略模块前缀 [MUST]

文件内 `static` 局部函数**省略已在文件名/类型名中表达的模块前缀**，直接以语义动作命名；同类检查函数全仓统一命名（如统一 `handle_valid()`，不混写 `blob_handle_valid()` / `check_blob_handle()`）：

- 在 `blob_pool.c` 中直接写 `compute_layout()`、`claim_reader_row()`、`pin_slot()`，不再重复写 `blob_*`；
- 在 `shm_path.c` 中直接写 `mkdir_p()`、`build_runtime_path()`；
- 若文件名无法表达所属模块（如通用工具文件），才保留必要的短限定词。

反例 ❌ `blob_pool.c` 内出现 `static int32_t blob_pool_compute_layout(...)`、`static bool blob_handle_valid(...)`
正例 ✅ `blob_pool.c` 内 `static int32_t compute_layout(...)`、`static bool handle_valid(...)`

判据：`static` 局部函数重复携带文件名/类型名已表达的模块前缀，或同类检查函数命名不统一 = 违反。

### c11-naming-no-adhoc-abbrev 禁用自造缩写 [MUST]

只允许**术语表已登记**与**业内通用**缩写：`chan`、`svc`、`drv`、`ft`、`din`、`fd`、`id`、`ctx`、`cfg`、`req`、`resp`、`len`、`cap`；**禁用** `im`、`sz`、`mk`、`v` 等临时缩写。

反例 ❌ `im_t`、`buf_sz`、`mk_path`、`v`
正例 ✅ `img_t`（若术语表登记）、`buf_len`、`make_path`、`val`

判据：出现未登记的自造缩写（含单字母变量名 `v`、`i` 以外的无意义缩写）= 违反。
