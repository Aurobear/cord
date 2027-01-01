# 实时性、内存性能、数值安全与持久化规范

> 唯一职责：把“高频链路禁 `malloc`、减少拷贝”细化为可机械核对与可评审判定的硬规则，覆盖热/冷路径分级、隐式分配与拷贝预算、CPU 缓存行与页故障、数值 `NaN`/回绕/对齐安全、信号安全、崩溃安全落盘及外部输入零信任。
> 线程拓扑与核隔离契约见 [thread-and-timing.md](../01-overview/thread-and-timing.md)；历史踩坑防线见 [risks.md](../05-tracking/risks.md)。

---

## 1. 热路径与冷路径分级边界

| 路径级别 | 覆盖范围 | 延迟与确定性目标 |
| :--- | :--- | :--- |
| **L0 · 硬实时热路径** | `base/libcord/` RT 原语（`SNAPSHOT_RING` / `cord_safety_read` / `write_*`）；`cord-hald` 1kHz `MasterLoop`（Step 1–9）；同步 EC 周期收发；异步 CAN/Serial RT RX/TX 线程周期体 | **零堆分配、零阻塞锁、零阻塞 syscall、零递归、零格式化、确定性上界** |
| **L1 · 低延迟准实时路径** | `base/libcord/` 非 RT `BLOB_POOL`（句柄私有 `pthread_mutex_t`，绝不用于 L0 RT 核）；`cord-linkd` `CTRL`/`BULK` 数据面转发、`cord-record` Reader 线程、上层 10–200Hz 感知发布 | 稳态零整帧大拷贝、零动态大缓冲重分配、受控有界局部锁（仅限进程内私有小临界区） |
| **L2 · 冷路径（启动/控制面/退出）** | `cord-rdtc`、进程装配与配置解析、`ControlServiceHost` RPC、标定落盘、`cordctl` | 允许有界初始化分配与阻塞文件 I/O，但强制满足崩溃安全落盘、逆序回滚与输入零信任 |

---

## 2. 零堆分配、隐式分配清查与拷贝预算

### rt-no-alloc L0 热路径零堆分配（含隐式分配） [MUST]

L0 硬实时热路径内严禁任何可能触发堆分配或 glibc arena 锁的调用：
- 显式分配：`malloc`、`calloc`、`realloc`、`free`、`new`、`delete`；
- **隐式分配高危清单**：`std::string` 构造/拼接、`std::vector::push_back`（未证明固定容量）、`std::map`/`std::unordered_map` 插入、`std::function`（超过小对象优化即堆分配）、`std::ostringstream`、`fmt::format` / `snprintf` 变参复杂格式化、异常 `throw`。

判据：L0 热路径调用链中出现上述任一操作 = 违反（可用 `scripts/check_style.sh` 巡检 + 启动后单测 `malloc` hook 拦截验证）。

### rt-copy-budget 分层拷贝预算 [MUST]

按传输原语严格控制数据拷贝次数，消灭无意义的中间缓冲与二次序列化：
- **`BLOB_POOL`（图像/深度/点云）**：同机 `local_shm` 端到端**严格 0 整帧拷贝**——生产端 `cord_blob_begin_write()` 原地填充，消费端 `cord_blob_acquire_*` + `cord_blob_view()` 直接消费只读指针，网桥通过 `z_bytes_from_buf(..., on_drop)` 借用零拷贝发送（仅限本机租约借用；跨板为复制转发而非零拷贝，1GbE 下 30Hz×4MB≈120MB/s 逼近线速，须压缩/降采样/背压）；
- **`SNAPSHOT_RING`（1kHz 关节/IMU/FT）**：允许且**仅允许 1 次确定性 L1 `cord_pdi_copy_words32()`**（写 1 次 + 读 1 次，单次 <0.5µs 为设计目标、待目标机实测，换取零撕裂与跨核 32 位对齐安全），严禁额外中转结构体拷贝或 JSON/Protobuf 序列化；
- **函数传参**：大于 `16B` 的结构体或数组一律按 `const T*` / `const T&` / `std::span<const T>` 传递，严禁在热循环按值拷贝大对象。

判据：大包感知路径出现整帧 `memcpy`，或 1kHz 控制路径出现冗余结构体值拷贝/序列化 = 违反。

### rt-bounded-loops 禁无界循环与无界等待 [MUST]

- L0 热路径所有循环必须有编译期或配置期静态上界（如 `slot_count <= kMaxSlots`、`domain_id < 12`）；
- 无锁读自旋（`seqlock`）必须配确定性时间上界（`10 µs`），超时返回 `CORD_ERR_BUSY`，严禁 `while (seq & 1)` 死等（防写者被 `SIGKILL` 后锁死实时核）；
- `SCHED_FIFO` 线程严禁使用用户态自旋锁等待低优先级线程（会触发优先级反转饿死至 RT throttle，见 R5）。

判据：热路径出现无静态上界的循环或无超时自旋 = 违反。

---

## 3. CPU 缓存行、页故障与微架构纪律

### rt-cacheline-isolation 跨线程热点字段防伪共享 [MUST]

被不同线程或不同 CPU 核并发读写的共享字段（如 `SNAPSHOT_RING` 写者行、多域安全页 12 个 Domain 槽、`SVC_RING` 请求/应答双半区、`DevRxMailbox`/`DevTxMailbox` 槽头）必须按 **`alignas(64)`** 隔离在不同缓存行，避免跨核缓存行乒乓（False Sharing）。

判据：跨线程/跨核高频写字段与只读字段或另一线程写字段落在同一 64B 缓存行 = 违反。

### rt-mlock-prefault RT 线程启动期锁内存与栈预触碰 [MUST]

所有绑定隔离核的 `SCHED_FIFO` 进程/线程在进入周期主循环前，必须完成：
1. `mlockall(MCL_CURRENT | MCL_FUTURE)` 锁定物理页（禁止运行期换出或按需缺页）；
2. 线程栈预触碰（写入局部页数组触碰工作栈深度，提前解决首次缺页）；
3. 启动期一次性预分配全部工作缓冲与诊断环；
4. 若运行环境无 `CAP_IPC_LOCK` 导致 `mlockall` 失败，必须在 `diag --json` 与启动日志记录 `WARNING` 级 RT 降级告警（`mlockall_ok: false`），不得静默忽略。

判据：RT 主拍线程未在进循环前锁定内存或未上报锁页失败状态 = 违反。

### rt-field-ownership 并发字段归属明示 [MUST]

凡跨线程访问的成员或共享字段，必须在声明处注释三要素：**写者线程 / 读者线程 / 同步原语**（如 `// 写: CAN RX 线程; 读: MasterLoop; 同步: barrier release/acquire`）。一个可变字段禁止被两个无互斥保护的线程同时写入。

判据：跨线程共享可变字段缺少归属注释，或存在未受保护的多写者 = 违反。

---

## 4. 数值安全、对齐与未定义行为防线

### num-nan-safe-compare 浮点有限性检查与防 `NaN` 绕过 [MUST]

- 凡来自 SHM 指令、总线解码、并联机构变换或外部 RPC 的 `float`/`double`，必须在入口校验 `isfinite(x)`；遇 `NaN`/`Inf` 立即拦截拒收并记故障；
- 所有限位与保护判断**禁止写成 `if (x > limit)`**（当 `x` 为 `NaN` 时表达式为 `false` 会直接放行！），必须先判 `!isfinite(x)` 或写成正向包含取反 **`if (!(x >= min_val && x <= max_val))`**；
- 除法运算前必须显式校验除数绝对值大于安全阈值（防除零产生 `Inf`/`NaN`）。

判据：安全限幅或保护监控对外部浮点未判 `isfinite()` 或使用易被 `NaN` 绕过的反写比较 = 违反。

### num-wrap-and-narrow 整数回绕与窄化防线 [MUST]

- 序号（`frame_seq` / `source_seq`）与低 32 位毫秒时间戳差值必须使用无符号回绕算术或半空间有符号差 `(int32_t)(a - b)`，**严禁依赖有符号整数溢出**（C/C++ 属 UB，`-O2` 会直接优化掉溢出检查）；
- 开启 `-Wconversion -Wsign-conversion`，浮点转整型、宽整型转窄整型及有符号/无符号转换前必须显式范围检查并夹持。

判据：存在未检查范围的隐式窄化或有符号溢出假设 = 违反。

### num-aligned-decode 字节流对齐安全 [MUST]

严禁将未对齐的原始协议字节缓冲强转为结构体指针直接解引用（x86 可能碰巧能跑，ARM64/Cortex-M7 会触发 `SIGBUS`）。解码前先检字节长度，再用 `memcpy` 拷入对齐局部变量或使用 `cord_pdi_copy_words32()`，并显式处理小端/大端字节序。

判据：对裸 `uint8_t*` 字节流做 `reinterpret_cast<PackedStruct*>` 直接访问字段 = 违反。

---

## 5. 信号安全、崩溃安全落盘与输入零信任

### sys-async-signal-safe 信号处理函数极简安全 [MUST]

`SIGINT` / `SIGTERM` 信号 handler 内仅允许调用 POSIX Async-Signal-Safe 操作（写 `volatile sig_atomic_t` 标志或向 `eventfd`/`pipe` 写 1 字节），严禁在 handler 内调用日志函数、内存分配、互斥锁、`munmap` 或阻塞文件 I/O（见 [risks.md](../05-tracking/risks.md) R9）。

判据：信号处理函数调用非异步信号安全函数 = 违反。

### sys-crash-safe-persist 关键文件断电原子落盘 [MUST]

所有持久化配置文件、标定盘（`/var/lib/cord/calibration.json`）、`resolved_rdt.json` 与 `/run/cord/manifest.d/*.json` 写入必须遵守原子替换序列：
1. 在**同一目录**创建临时文件 `.tmp` 并写入完整内容（关键状态文件附带 CRC32C / 校验哈希；`/run/cord/manifest.d/<producer>.json` 写入前须先持独立持久锁 `/run/cord/locks/manifest.<producer>.lock`）；
2. 调用 `fflush()` + `fsync(fd)` 确保数据落盘后再 `close(fd)`；
3. 调用 `rename(tmp_path, final_path)` 原子替换；
4. 对持久化磁盘目录（`/var/lib/cord/` 等）调用 `fsync(dir_fd)` 确保目录项落盘（`/run/cord/` tmpfs 可省步骤 4）。

严禁使用 `fopen(final_path, "w")` 原地截断覆盖关键文件。

判据：关键状态/配置落盘未走同目录临时文件 + `rename` 原子流程 = 违反。

### sys-untrusted-input 跨边界输入零信任 [MUST]

凡跨进程 SHM 头、跨板网络包 `cord_wire_hdr_t`、控制面 RPC JSON、外部 YAML 文件与物理总线原始帧，一律按不可信输入处理：
1. 先校验缓冲区长度、`fstat.st_size >= total_size`、版本号与 `magic`；
2. 校验字符串 NUL 终止、数组下标越界、枚举值域与嵌套深度/体积上限（防损坏或恶意输入引发 OOM / 越界读）；
3. 校验通过前不得产生任何状态变更副作用。

判据：信任跨进程/跨板/配置输入的长度或下标而未做边界校验 = 违反。
