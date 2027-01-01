# `base/rdt/` · RDT 配置编译器模块约束与实现细则（`cord-rdtc`）

> 唯一职责：锁定原生 C/C++20 配置编译器 `cord-rdtc` 的模块约束卡、内部工程实现红线、跨架构哈希确定性要求与 ARM64 交叉引导契约。
> 完整 YAML 语法、标定分层策略、`resolved_rdt.json` IR 与 18 条硬不变量见唯一权威契约 [RDT 配置规范](../02-contracts/rdt-spec.md)。

## 代码入口（M1 落地锚点）

- 全仓布局真相源与编辑器提示（中立目录）：`base/contracts/{abi_slots.json,robot.schema.json,deploy.schema.json}`
- 原生编译器：`base/rdt/compiler/`（零外部依赖自包含 C++20 YAML/JSON/SHA-256 实现）
- 去标识化匿名模板：`base/rdt/examples/{mixed_bus_biped,wheeled_biped,canfd_biped,dual_ec_biped,minimal_quadruped}/`（5 套）

## 模块约束卡

| 维度 | 强制约束 |
| :--- | :--- |
| **实现语言与编译档位** | C++20（SHA-256 核心可纯 C11）；编译档位 **`non_rt_tool`**（`-Wall -Wextra -Wconversion -Werror`） |
| **允许依赖** | 仅基础系统库 + 自包含 C++20 YAML/JSON/SHA-256 实现（零外部 vendored 依赖；`third_party/` 当前为 M1 占位） |
| **严禁项** | **100% 禁止 Python**（不依赖 `pyyaml`/`jsonschema`）；严禁链接 `libcrypto`/`libzenohc`/`libethercat`/`libfastdds`/`librclcpp`/`libmujoco`；严禁对浮点文本做字符串哈希；严禁在编译器代码里硬编码单一机型的关节名或传感器槽位词表；严禁在 `Stage 3` 遇第一条错误就提前退出 |
| **线程与核归属** | 纯单线程短生命周期 CLI 工具（构建期或板端离线/部署期原地执行），零常驻状态 |
| **必过门禁** | 双架构编译通过（x86_64 原生 + ARM64 交叉，交叉构建代码生成走 `-DCORD_RDTC_HOST_BIN`）、双构型样板编过、18 条不变量负向单测（每条至少 1 个违规 YAML 必被拦截）、x86_64 与 ARM64 产出的 `layout_hash` / `calibration_hash` 逐字节完全一致 |

---

## 1. 工程实现四条硬约束

1. **一次收集全部错误（Diagnostic Completeness）**：
   - Stage 3 执行 `INV-01` ~ `INV-18` 时必须遍历完所有可检规则，收集全部错误（带 `RDT_E*` 错误码、YAML 路径与人类可读修复提示）后再统一输出并以非零退出码终止，避免开发者改一条编一次。
2. **跨架构二进制确定性哈希（Bit-Exact Cross-Arch Determinism）**：
   - 严禁依赖 `printf("%g")`、`std::to_string(double)` 或无序 `std::unordered_map` 遍历顺序计算 `layout_hash` / `ic_layout_hash` / `calibration_hash`；
   - 所有参与哈希的集合先按字典序排序，再按固定域序编码为规范化小端二进制流（`-0.0` 归零为 `+0.0`，遇 `NaN`/`Inf` 直接报错退出）后送入内置 SHA-256；
   - 同一组 YAML 在 x86_64 容器与 ARM64 开发板上原地运行 `cord-rdtc` 产出的三枚哈希必须逐位相同。
3. **YAML/JSON 解析零信任防御**：
   - 严模式解析 YAML：检测并拒绝同层重复键、未知字段（防止拼错字段名被静默忽略）、超过上限的文件大小（如 >4MB）与嵌套深度（如 >32 层）；
   - 输出 `resolved_rdt.json` 与可选 `cord_rdt_layout.h` 一律走“同目录 `.tmp` → `fsync` → `rename` → `fsync(dir)`”原子落盘。
4. **`--emit-abi-check` 单源生成与交叉引导**：
   - `cord-rdtc --emit-abi-check` 是 `base/contracts/abi_slots.json` 到 C11/C++20 `CORD_STATIC_ASSERT` 单测源码的唯一生成器（禁止手工维护第二套偏移断言）；
   - ARM64 交叉构建时，CMake 强制经 `-DCORD_RDTC_HOST_BIN=<host_path>` 调用宿主机原生 `cord-rdtc`，严禁尝试在 x86 容器内直接执行 ARM64 ELF。
