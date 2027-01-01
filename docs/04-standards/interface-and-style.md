# 接口语义、命名、注释与常量规范（全仓通用）

> 唯一职责：约束全仓 C11 与 C++20 共享的接口数据语义、命名词法、物理量单位、三层注释法、魔数与硬编码边界。
> 语言专属写法见 [C11 编码规范](coding-c11.md) 与 [C++20 编码规范](coding-cpp20.md)；唯一术语定义见 [术语表](../01-overview/glossary.md)。

## 规则滚动与引用机制

- 每条规则由**稳定 `slug`（kebab-case）+ 等级（`MUST` / `SHOULD`）+ 判据**组成；评审报告统一用 `slug` 引用（`grep '^### '` 即得全量规则清单）。
- `MUST` 无豁免，违反必须改；`SHOULD` 默认遵循，确有理由偏离须在评审中说明。

---

## 1. 接口与数据结构语义设计

### design-public-contract-review 对外契约先审后放 [MUST]

新增或修改跨模块/跨进程接口（通道 POD、RPC `op`、插件函数表、CLI 退出码或 YAML 顶层键）前，先更新对应契约文档（`02-contracts/` 或 `03-modules/`）并经独立评审确认语义、单位、失败行为与兼容方案，再开放给外部调用方。

判据：未更新契约文档或未核对兼容影响即变更对外接口 = 违反。

### design-data-not-verdict 区分测量事实与使用判断 [MUST]

数据通道传递物理测量量、设备自报状态和单调时间戳/序号，**不得把某一个消费方的超时阈值做成所有人共用的“是否有效”裁决**；同时明确中间层是否会重发旧样本（消费方必须结合 `update_seq` / `stamp_mono_ns` 判鲜活，不能把“收到新包”等同于“传感器刚更新”）。

判据：底层状态结构替上层做固定超时裁决，或重发旧样本却刷新采样时间戳 = 违反。

### design-single-expression 同一事实只表达一次 [MUST]

能由已有字段无歧义推导的状态不存第二份副本；物理连接、收到报文、使能确认和故障锁存若可独立变化，须逐项给出明确位图定义。

判据：同一结构中存在相互推导、可能矛盾的双份状态字段 = 违反。

### design-default-semantics 零值、缺省值与无效值分离 [MUST]

接口必须明确“字段未提供”“显式填 0”“输入非法”三种语义。`0.0 Nm` / `0.0 rad/s` 是合法控制目标，严禁在未显式约定时把 `0` 解释成“沿用上一帧”或“忽略该字段”（须用显式位图如 `CORD_JCMD_F_VALID`、`rail_known_mask` 表达有效性）。

判据：用物理量 `0` 兼职表达“未设置/无效” = 违反。

### design-abstract-limit 容量超限拒绝而非静默截断 [MUST]

对外数组、通道槽数、报文长度与请求载荷超过实现上限时，必须明确返回错误码（如 `CORD_ERR_RANGE`），绝不静默截断并继续执行控制。

判据：超长载荷被截断后仍返回成功或下发执行器 = 违反。

### design-unknown-tolerant 未知枚举与标志防御 [MUST]

读取跨进程、跨板、配置或总线传入的枚举值与标志位时，必须显式校验合法集合；未识别值禁止落入 `default` 被当作正常默认行为处理（按协议走 `incompat_flags` 拒绝或返回 `CORD_ERR_INVAL`）。

判据：`switch` 外部枚举无非法值拦截、直接走默认控制分支 = 违反。

### design-si-units 物理量 SI 与换算单点归属 [MUST]

所有跨模块与设备接口默认采用 SI 单位：旋转轴 `rad` / `rad/s` / `N·m`，直线轴 `m` / `m/s` / `N`，温度 `°C`，电压 `V`，电流 `A`，时间明确标注 `ns` / `us` / `ms` / `s`。协议原值 ↔ 机械原域 SI 换算归驱动（`drivers/`），极性与软件零偏换算归所属 `MasterLoop`，**严禁两层重复取反或重复定标**。

判据：物理量缺少明确单位，或在驱动层与安全层重复叠加方向/零偏 = 违反。

---

## 2. 命名与物理量单位

### naming-lexical 双语拼写规则 [MUST]

- **公开 C ABI 与 C11 模块（`base/libcord/`、`services/linkd/`、`<cord/*.h>`、`<cord/hal/*.h>`）**：
  - 公开函数与类型统一 `cord_` / `cord_hal_` 前缀 + `snake_case`，结构体以 `_t` 结尾（底层 tag 用 `_s`）；
  - 公开宏与常量统一 `CORD_` / `CORD_HAL_` + `UPPER_SNAKE_CASE`；
  - 文件名一律 `snake_case.c` / `snake_case.h`。
- **C++20 内部模块（`hal/core/`、`hal/bus/`、`services/{hald,periphd,simd,ros2d}/`、`base/rdt/`、`tools/`）**：
  - 文件 / 函数 / 局部变量：`snake_case`；
  - 类 / 结构体：`PascalCase`（包在 `namespace cord` 及子命名空间内）；
  - 类成员变量：`snake_case_`（尾下划线）；
  - 常量与 `enum class` 枚举值：`kPascalCase`（如 `kMaxDomains`、`kDisabled`）。

判据：同一模块内拼写风格混杂或违反上列前缀/大小写规则 = 违反。

### naming-glossary 术语对齐 [MUST]

所有模块、类、通道、配置键与文档用词必须遵守 [术语表](../01-overview/glossary.md)；新概念先登记术语表再用，不得与既有词义相反（如把物理从站地址称为 `slot`，或把内部通道称为 `topic`）。

判据：使用与术语表冲突的命名 = 违反。

### naming-unit-suffix 物理量与时间单位后缀 [MUST]

变量、字段、配置键与函数参数若承载带量纲的物理量、时间或字节长度，命名必须携带明确单位后缀（如 `timeout_ms`、`cycle_us`、`stamp_mono_ns`、`torque_limit_nm`、`vel_rad_s`、`screw_lead_m`、字节量统一 `_bytes` 如 `payload_bytes` / `slot_stride_bytes` / `req_cap_bytes`），除非结构体或接口签名已全字段统一声明 SI 机械量（如 `cord_joint_state_t` 中的 `q`/`dq`/`tau`）或属 `joint_type` 动态量纲白名单（`effort_limit` / `peak_effort`）。

判据：时间、字节或物理阈值命名不含单位导致 `ms`/`us`/`ns`、`bytes`/`count` 或 `deg`/`rad` 可混淆 = 违反。

正例 ✅ `enable_confirm_timeout_ms`、`sync0_shift_ns`、`payload_bytes`
反例 ❌ `timeout`、`period`、`payload_len`

### naming-concise 函数名精简、去冗余与同族一致 [SHOULD]

名字只保留「所属类型/表名 + 动作 + 必要限定」；删词后语义不变才可删：
- **去重**：所属类型/表名/参数已表达的对象不再重复（✅ `cord_hal_actuator_ops_t.rx_decode`、`cord_blob_view(h, &lease, ...)`；❌ `rx_decode_actuator`、`cord_blob_lease_view`）；
- **同族词序**：同一动作族统一词序（C 函数统一动词+宾语如 `submit_req`/`poll_req`；控制面 `op` 统一名词+动词如 `state_get`/`effort_limit_set`/`mech_mode_set`）；
- **保留必要限定**：改变安全、作用范围或时钟域的限定词不可为精简删除（✅ `tx_safe_disable`、`quiesce_tx`、`write_domain`）；
- **生命周期动词分层**：SHM 句柄 `create/open/close`，插件 `create/destroy`，租约 `acquire/release`，写事务 `begin_write/commit_write/abort_write`；
- **C 枚举与位图族前缀**：公开 C 枚举值统一带 `CORD_` / `CORD_HAL_` 前缀，位图常量统一 `<OWNER>_F_<BIT>`（如 `CORD_SAFETY_F_PROXY_STALE`、`CORD_RX_F_COMMIT`）；
- **缩写登记与改名窗口**：缩写仅允许使用 [术语表 §5](../01-overview/glossary.md#5-官方缩写与专有组件登记表新缩写须先登记后用) 已登记形式；公开 ABI 改名仅允许在 `CORD_0.1`（M1–M2b）执行，`CORD_1.0` 冻结后只能追加新符号。

判据：插件表或公开 API 重复表名/参数对象、同层词序混用、出现无前缀裸 C 枚举或使用未登记缩写 = 违反。

---

## 3. 注释三层法与防回退纪律

> **唯一验收标准**：一个零项目历史背景、有通用工程基础的新成员，读完注释不产生新的疑惑。

### comment-three-layer 职责、接口与实现分工 [MUST]

- **段注释（文件头 / 类头）**：交代该文件或类在系统中的定位与**职责边界（做什么 / 不做什么）**，头文件放在 `#pragma once` / include guard 之后、`#include` 之前；实现文件放在文件顶部。
- **接口注释（`.h` 声明处）**：说明数据方向、调用前提（线程/状态/范围）、返回值与副作用；**不在 `.h` 写内部算法步骤，不在 `.cpp` 重复抄写 `.h` 接口注释**。
- **行内注释（`.cpp` / `.c` 实现处）**：只写 **WHY**、并发约束或陷阱，不复述代码。

判据：段注释缺职责边界、`.h` 与 `.cpp` 角色写反、或把调用前提藏进行内注释 = 违反。

### comment-no-what 不复述代码 [MUST]

不写从下一行代码一眼就能读出来的 WHAT 注释。

反例 ❌ `// 遍历所有关节` / `i++; // i 自增`
正例 ✅ `// 必须先更新物理反馈再跑 FK，并联机构解算依赖本拍最新电机状态`

### comment-no-history 不写历史流水账，教训提炼为约束 [MUST]

注释只回答“现在的代码为什么长这样”，禁止写日期、版本号、“此前/原实现/已删/拍板/评审 V3 修复”或无负责人的裸 `TODO`；外部文件不得写死源码行号。
踩坑经验必须改写为 **`⚠ 不要做 X — 因为 Y`** 的现状约束句式保留，防止后人误改回退。

反例 ❌ `// 2026-09-14 修复：原来持续发 0x80 导致清错失败`
正例 ✅ `// ⚠ 不要持续置位 0x80 — CiA402 仅认上升沿，持续置位只会触发一次清错`

### comment-no-internal-lingo 对外自足，无内部代号 [MUST]

面向外部交付的公共头、示例配置（`robot.yaml` / `deploy.yaml`）与通用代码注释中，严禁出现团队外无法理解的内部机型号代号、专题名、人名缩写或内部工单号（上下文专门说明该代号时除外）。

判据：通用代码或配置注释中出现无解释的内部代号/工具闲聊 = 违反。

### comment-no-doxygen 内部实现禁堆砌 Doxygen 标签 [SHOULD]

内部实现代码用简洁直白的自然中文短句，不强制也不堆砌 `@param`/`@return` 样板；仅公开安装头 `<cord/*.h>`、`examples/` 等面向外部消费者的入口在需要生成文档时允许结构化注释。

---

## 4. 魔数、硬编码与格式

### magic-number 魔数判定三步法 [MUST]

裸数字字面量按以下三步裁决：
1. **会随调参/容量/硬件变化**（阈值、周期、超时、缓冲区大小、换算系数）→ **必须具名常量或进 RDT 配置**；
2. **不会变，但在 ≥2 处出现且语义相同** → **必须抽成单一具名常量**（防改一处漏一处）；
3. **单处使用且由外部协议/标准恒定定义**（如 CiA402 状态字位组合 `0x0027`、对象字典 `0x6040`、位运算移位、`_Static_assert` 布局尺寸）→ 裸数 + 权威出处注释合法，但同一文件内同类值须保持全具名或全裸数一致，禁止混半套。

判据：可变业务阈值或跨处复用常量写成裸数字 = 违反。

### hardcode-value 部署可变值禁硬编码 [MUST]

凡随机型、板卡或部署环境变化的值（网卡名、串口路径、IP/端口、CPU 核号、关节数量、物理/软限位、从站地址），严禁写死在源码中，必须来自 `resolved_rdt.json`、`deploy.yaml` 或环境变量覆盖（如 `CORD_RUNTIME_DIR`）。

判据：将硬件/部署可变参数硬编码进代码 = 违反。

### format-clang-format 机器格式化统一 [MUST]

所有 C11 / C++20 源码统一受仓库根目录 [.clang-format](../../.clang-format) 约束，提交前执行格式化检查；人工评审不争论空格与大括号风格。
