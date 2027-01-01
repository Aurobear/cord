# C++20 编码规范（`hal/core/` · `hal/bus/` · `services/` · `base/rdt/` · `tools/`）

> 唯一职责：约束 CordOS 内全部 C++20 模块的语言子集边界、头文件依赖、类设计与声明排序、异常/错误处理、生命周期与厂商 SDK 密封规范。
> 通用接口/命名/注释规则见 [interface-and-style.md](interface-and-style.md)；热路径性能与安全红线见 [realtime-and-safety.md](realtime-and-safety.md)。

---

## 1. 两档 C++20 语言子集（纯核心 vs 非 RT / OS 壳）

| 档位 | 适用目录 | 允许特性 | 强制禁止 |
| :--- | :--- | :--- | :--- |
| **`rt_pure_core`** | `hal/{core/{safety,transforms},drivers}` | `constexpr`、`std::span`、`std::array`、`enum class`、强类型值语义、无状态模板、`<stdint.h>`/`<cmath>`/`<cord/*.h>` | **`-fno-exceptions -fno-rtti`**；禁 POSIX/Linux 头文件；禁堆分配/STL 动态容器（`std::vector`/`std::string`/`std::map`/`std::function`）；禁递归、VLA、全局可变单例 |
| **`rt_os_shell` / `non_rt_*`** | `hal/bus/`、`services/{hald,periphd,simd,ros2d}/`、`base/rdt/`、`tools/` | 启动/冷路径允许 `std::unique_ptr`、`std::optional`、`std::string_view`、预分配 `std::vector`（启动期 `reserve`） | 运行期业务路径不主动 `throw`；第三方异常必须在最外层边界 `try-catch` 转错误码；RT 线程体同样严守零分配/零锁红线 |

---

## 2. 头文件与模块分层依赖

### cpp-include-path 全路径包含，禁相对上跳 [MUST]

`#include` 一律基于模块 include 根写全路径，严禁出现 `../` 相对上跳。

反例 ❌ `#include "../../../safety/system_fsm.h"`
正例 ✅ `#include "hal/safety/system_fsm.h"`

### cpp-include-quote-angle 引号与尖括号分属 [MUST]

- 仓库内部实现头用双引号 `"..."`；
- 公开安装 ABI 头 `<cord/*.h>`、`<cord/hal/*.h>`、标准库与第三方库用尖括号 `<...>`。

判据：本模块内部头使用 `<...>` 或标准库使用 `"..."` = 违反。

### cpp-include-order 分组排序 [MUST]

与根目录 [.clang-format](../../.clang-format) 的 `IncludeCategories` 保持 100% 一致，按依赖由近及远分 4 组，组间空行（由 `clang-format` 自动维护）：
1. 本 `.cpp` 对应的同名 `.h`（验证头文件自足）；
2. 本仓库内部头（`"..."`）；
3. CordOS 公开 ABI 头（`<cord/...>`）；
4. 第三方库与 C/C++ 标准库（`<...>`，如 `<yyjson.h>`、`<cstdint>`、`<array>`）。

### cpp-include-self-contained 头文件自足与前向声明 [MUST]

任意头文件单独编译必须通过，不依赖调用方提前 include 其他头；头文件内仅用指针/引用时优先前向声明，减少公共头重编半径。

### cpp-include-no-cross-layer 严禁反向越层依赖 [MUST]

`#include` 方向严格遵循架构单向依赖：
- `hal/core/`（`safety/`、`transforms/`、`drivers/`）整树绝不 include `hal/bus/`、`services/` 或任何 POSIX/OS 头；
- `hal/bus/` 只见 `hal/include/cord/hal/*.h` 纯 C 接口，不 include 具体驱动或 `SafetyCage`；
- `services/{periphd,linkd,simd,ros2d}/` 与 `tools/` 只向下依赖 `<cord/*.h>` 及显式导出的 `hal/core/` 静态目标（如 `cord-periphd` 复用 `hal/drivers/periph/` + `hal/bus/serial/`，`cord-simd` 复用 `libcord_transforms`），绝不 include `services/hald/` 内部实现头。

判据：出现架构反向或跨进程内部头 include = 违反。

---

## 3. 类设计与声明排序

### cpp-class-override-dtor 虚函数与多态基类纪律 [MUST]

- 重写虚函数一律标 `override`；
- 凡含虚函数的多态基类，析构函数必须为 `virtual`；
- 不打算被继承的具体类建议标 `final`。

判据：重写缺 `override` 或多态基类缺 `virtual` 析构 = 违反。

### cpp-class-copy-control 资源句柄显式控拷贝 [MUST]

凡持有线程、文件描述符、`mmap` 映射、原子状态、总线句柄或 `libcord` 句柄的类，必须显式删除拷贝构造与拷贝赋值（`= delete`），按需显式声明移动语义或一并禁止移动。

判据：资源管理类依赖编译器隐式生成的拷贝函数 = 违反。

### cpp-class-declaration-order 类内声明台阶顺序 [MUST]

`public` 区严格按“稳定抽象在前、周期主路径居中、易变扩展与测试钩子在后”排列，`.cpp` 方法定义顺序跟随 `.h`：
1. **生命周期**：构造 / 析构 / `Init` / `Shutdown`
2. **核心数据流**：每拍主路径接口 → 写入口与管控谓词（谓词紧贴入口前） → 只读查询
3. **业务能力接口**：按主次分节（悬停 / 清错 / 标零 / 限幅）
4. **协作与扩展面**：易变辅助接口
5. **测试钩子**（最末，生产路径不消费）

`private` 区成员变量按语义分组，且**必须标注线程/核所有权**（谁写、谁读、同步方式）。

判据：核心周期接口垫底、测试钩子夹在主流程中间、或 `.cpp` 顺序与 `.h` 严重错位 = 违反。

---

## 4. 异常、错误传递与生命周期

### cpp-error-no-throw 运行期禁异常与边界拦截 [MUST]

- `rt_pure_core` 在编译期通过 `-fno-exceptions -fno-rtti` 彻底禁用异常与 RTTI；
- 其余 C++20 模块运行期业务逻辑不主动 `throw`，统一用 `cord_err_t`、`bool`、`std::optional` 或故障记录表达失败；所有返回错误码/状态的函数强制标 `[[nodiscard]]`；
- 调用可能抛异常的第三方库（如外部解析库或厂商 SDK）时，必须在最贴近调用点的边界 `try-catch` 转为 `cord_err_t` 或 `CORD_DEV_ERR_*`，严禁异常穿透跨模块或跨 C ABI。

判据：运行期代码主动 `throw`，或第三方可抛异常调用无边界 `try-catch` = 违反。

### cpp-lifetime-owning-raii 单一所有权与 RAII [MUST]

- 优先值语义与 `std::unique_ptr`；裸指针仅表示非拥有观察者，且须注释其生命周期保证；非 RT 路径也应克制使用 `std::shared_ptr`（避免析构发生在不确定线程）；
- 所有资源释放（fd、锁、线程 `join`、映射）封装在 RAII 析构中，保证正常退出、初始化中途失败与重复停止均幂等安全；
- 成员函数不改状态必标 `const`，大对象（>16B）只读传参必用 `const T&` 或 `std::span<const T>`。

判据：资源依赖手写分散清理、隐式大对象值拷贝或只读函数漏标 `const` = 违反。

### cpp-enum-underlying 枚举必带底层类型 [MUST]

所有 `enum class` 必须显式指定定宽底层类型（如 `enum class FsmState : uint32_t`），且对外持久化或跨进程传输前须校验值域。

判据：`enum class` 省略底层类型 = 违反。

---

## 5. 目录归属与厂商 SDK 密封

### cpp-dirfile-map 目录即架构归属 [MUST]

新增文件必须落入 `01-overview/architecture.md` 规定的对应子目录，一类一文件（类名对应文件名，纯函数/常量集合例外）。

### cpp-sdk-sealed 厂商 SDK 密封不改 [MUST]

引入第三方硬件厂商源码 SDK 时，统一放入对应驱动或感知进程下的独立 `sdk/` 子目录，**严禁修改 SDK 原味源码**，并附 `SDK_VERSION.txt` 记录来源版本与许可证；所有适配与规避缺陷的逻辑一律写在外部包装层。

判据：修改 `sdk/` 内厂商源码或缺少版本/许可溯源 = 违反。

---

## 6. C++ 命名空间、语义命名与单文件模块化约束

### cpp-namespace-cord-module 命名空间统一 `cord::<module>` [MUST]

- 所有 C++20 代码一律采用 **`namespace cord::<module>`**（如 `cord::rdt`、`cord::hal`）；
- 模块内部实现细节放入嵌套的 `cord::<module>::detail` 或匿名命名空间，不污染模块公开面；
- **禁止下划线顶层命名空间**（如 `cord_rdt`、`cord_hal`），也禁止无归属的全局命名空间符号。

反例 ❌ `namespace cord_rdt { ... }`、`namespace cord_hal { ... }`
正例 ✅ `namespace cord::rdt { ... }`、`namespace cord::hal { ... }`、`namespace cord::rdt::detail { ... }`

判据：出现下划线顶层命名空间或跨模块符号未归入 `cord::<module>` = 违反。

### cpp-naming-semantic-no-cryptic 禁止原型式缩写与编号冒充函数名 [MUST]

严禁 `vstr` / `vint` / `vdbl` / `mk_*` / `stage1` / `inv01` 这类**需要脑内解码**的符号；必须使用直白语义名表达动作与对象：

- 取值/构造：`get_string`、`make_map`、`expand_profiles`；
- 校验：`check_safety_limits`、`validate_layout_hash`；
- 规则编号只留在注释与诊断码中（如 `INV-06`、`RDT_E306`），**不得充当函数名或变量名**。

反例 ❌ `vstr()`、`mk_ctx()`、`stage1_check()`、`inv01()`
正例 ✅ `get_string()`、`make_map()`、`expand_profiles()`、`check_safety_limits()`

判据：函数/类型/变量名需要脑内解码，或用规则编号/阶段编号冒充语义名 = 违反。

### cpp-single-file-split 单文件按变化原因拆分 [MUST]

单一职责实现文件原则上**不超过 ~1,000–1,200 行**；**禁止**将模型定义、解析、规则校验、布局哈希、序列化堆进同一个 3,000+ 行巨型文件。

- 按“变化原因”拆分：数据模型、解析/加载、规则校验、布局/哈希、序列化各自独立文件；
- 拆分后每个文件有唯一职责，头文件依赖与编译半径同步收敛；
- 超限文件必须先评估拆分，确需保留时在文件头注释说明理由并登记在评审记录中。

判据：单一实现文件堆叠多个无关变化原因且超过 ~1,200 行 = 违反。
