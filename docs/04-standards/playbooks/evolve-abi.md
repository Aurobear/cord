# 开发范式 · 演进 `libcord` 公开 ABI 与 POD 布局

> 适用场景：向 `<cord/*.h>`、`<cord/hal/*.h>` 或 `cord_wire_hdr_t` 新增字段、新增控制选项、新增 API 符号或扩展 POD 类型。
> 唯一权威契约：[libcord ABI 契约](../../02-contracts/libcord-abi.md) · [C11 编码规范](../coding-c11.md) · [工程门禁](../engineering-gates.md)。

## 决策路径

```mermaid
flowchart TD
    A["1 判断变更性质：兼容扩展 vs 破坏性变更"] --> B{"当前处于 CORD_1.0 冻结期？"}
    B -->|已冻结且破坏兼容| C["拒绝破坏旧 ABI：改为新增独立符号/新 POD/incompat_flags"]
    B -->|兼容扩展 或 CORD_0.1 演进期| D["2 先更新 02-contracts 文档 + base/contracts/abi_slots.json"]
    C --> D
    D --> E["3 修改纯 C11 公共头 + libcord.map 符号白名单"]
    E --> F["4 跑 cord-rdtc --emit-abi-check + C11/C++20 -Wpadded 双编"]
    F --> G["5 跑 ASan/UBSan/TSan + abidiff + check_link_purity.sh"]
    G --> H["6 独立只读评审通过后合入"]
```

---

## 执行步骤与硬检查清单

1. **先守住 6 条类 Linux ABI 铁律（绝不破坏既有用户态二进制）**：
   - **POD 新增字段**：只能占用尾部 `reserved[]` 字节，严禁重排、缩小或改写已有字段语义，且新字段取 `0` 必须等价旧行为；写端发布前必须全零清未用 `reserved[]`；
   - **选项/信息结构扩展**：在 `cord_*_opts_t` / `cord_*_info_t` 尾部追加字段，保持 `struct_size` 在首字段；库内严检 `< min_size`（`INVAL`）、未知 `flags`（`INVAL`）、扩展尾部非零（`UNSUPPORTED`）；
   - **不兼容特性**：必须占用 `incompat_flags` 新位，确保老读者主动拒开而非静默误读；
   - **新增公开函数**：挂入 `base/libcord/src/libcord.map` 新版本节（如 `CORD_1.1`），绝不改动既有版本节中的旧符号签名与语义；
   - **错误码与位图**：只追加新编号，永不重编号已有错误码或位图位。
2. **文档与真相源先行**：
   - 先更新 [libcord-abi.md](../../02-contracts/libcord-abi.md)（或 [plugin-abi.md](../../03-modules/hal/plugin-abi.md)）与 `base/contracts/abi_slots.json`；
   - 核对 `schema_hash` 口径：占用定长 POD 尾部 `reserved[]` 新增 0 值兼容字段时，**不得改变既有稳定 `schema_hash`**（`SHA-256(struct_name, total_bytes, abi_major)`）。
3. **布局与可移植性自检**：
   - 所有 64 位字段 `offset % 8 == 0`，结构体总尺寸为 64B 整数倍（线协议头为 8B 整数倍且精确 96B）；
   - 公开结构体零裸 `_Atomic`、`bool`、`enum`、`size_t`、`long`、位域或裸指针；
   - 若修改了栈句柄内部实现，核对 `_Static_assert(sizeof(impl_t) <= sizeof(public_t))` 仍有足够演进余量。
4. **全套机器门禁（缺一不可）**：
   - `cord-rdtc --emit-abi-check` 生成断言单测并在 C11 与 C++20 下 `-Wpadded -Werror` 编译全绿；
   - `nm -D --defined-only` 核验 `libcord.so.[01]` 导出符号 100% 匹配 `libcord.map`；
   - `abidiff` 对比基线 ABI XML（`CORD_1.0` 冻结后要求 0 破坏性告警）；
   - ARM64 交叉编译通过并复核 `ic_shm` 无 RMW 指令与下游 `find_package(cord)` 示例编译通过。
