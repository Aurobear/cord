# `base/libcord/` · 统一通信底座模块约束与实现细则

> 唯一职责：锁定 `base/libcord/` 的模块约束卡、内部源码分层、三端内存屏障实现约束，以及 M1 必过验证入口。
> 完整公开 C11 ABI、POD 字节布局、37 个核心 API 与三大并发协议见唯一权威契约 [libcord ABI 契约](../02-contracts/libcord-abi.md)（本文不重复抄写正文）。

## 代码入口（M1 落地锚点）

- 公开头文件：`base/libcord/include/cord/{version,error,barrier,shm_layout,safety,channel,blob,service,cord}.h` 及 `pod/*.h`
- 内部实现：`base/libcord/src/{local_shm,shm_path,shm_lock,futex,safety_page,snapshot_ring,blob_pool,svc_ring,ic_shm,copy_words32}.c`
- 导出符号白名单：`base/libcord/src/libcord.map`
- 并发与崩溃单测：`base/libcord/tests/`（8 项核心单测）

## 模块约束卡

| 维度 | 强制约束 |
| :--- | :--- |
| **实现语言与编译档位** | 纯 C11；`base/libcord/src/*.c` 走 **`c11_abi` 实现档**（`-std=c11 -fvisibility=hidden -Wall -Wextra -Wshadow -Wconversion -Wsign-conversion -Wundef -Wformat=2 -Wstrict-prototypes -Werror`，**不含 `-Wpadded`**）；公共头双编与 `abi_check` 校验单元额外强制 **`-Wpadded -Werror`** 并同步通过 C++20 语法编译 |
| **允许依赖** | 仅 `libc`、`libpthread`、`librt`（`libm` 如无必要不链）；**零 `libstdc++`、零 JSON、零 YAML、零网络库** |
| **严禁项** | 全库严禁 `malloc`/`calloc`/`realloc`/`free`（调用方栈上提供定长不透明句柄）；严禁公共结构体出现裸 `_Atomic`/`bool`/`enum`/`size_t`/`long`/指针；严禁进程级可变全局单例；严禁内置异步回调线程；`ic_shm` 路径严禁任何 LL/SC 或 LSE RMW 原子指令；严禁递归与 VLA |
| **线程与核归属** | 库本身不创建任何后台线程；RT 通道（置 `RT_NO_SYSCALL` 或 `IC_SHM`）读写零 syscall、零阻塞锁、自旋严格 ≤10µs 上界；仅 `BLOB_POOL` 句柄内部使用进程私有 `pthread_mutex_t` 保护非 RT 跨线程租约表 |
| **必过门禁** | `cord-rdtc --emit-abi-check` 全字段 `_Static_assert`、`libcord.map` 符号白名单检查、`abidiff`、`objdump + nm -u` 无 RMW 审计、`ASan+UBSan` 与 `TSan` 下 8 项核心并发/SIGKILL/ABA 单测全绿 |

---

## 1. 内部源码职责拆分（零隐式耦合）

| 源文件 | 唯一职责 | 关键内部红线 |
| :--- | :--- | :--- |
| `copy_words32.c` | `cord_pdi_copy_words32()` 32 位对齐字搬运（处理任意尾字节 1..3B） | 禁止 `-O2` 下回退成普通 `memcpy` 破坏 Non-Cacheable 32 位访问保证；禁越界读/写用户缓冲 |
| `shm_path.c` | `/run/cord/{shm,locks}/` 路径与目录：`CORD_RUNTIME_DIR` 解析、`mkdir_p` 与 `shm`/`locks` 子目录创建、SHM/锁/跨核服务锁路径构造 | 路径长度受 `CORD_PATH_MAX_BYTES` 约束；目录创建失败显式返回错误码，不缓存全局状态 |
| `shm_lock.c` | `F_OFD_SETLK` 分字节锁：锁文件打开、区间加锁/解锁与占用探测 | 持久 `.lock` 文件**永不 `unlink`**；锁区间与分字节偏移映射严格一致 |
| `futex.c` | futex 等待/唤醒封装（`futex_wait_u32`、`futex_wake_all_u32`、`futex_waitv_u32`，低内核降级 500µs 轮询） | 仅用于非 RT 通道与 `SVC_RING`，RT 通道禁止调用；超时与 `EINTR` 不得退化为无限阻塞 |
| `local_shm.c` | SHM 创建/打开/头校验（原子临时文件 + `rename` 发布、`TMPFS_MAGIC` 核验、`cord_shm_hdr_t` 通用字段校验）与 3 个基础公开函数（`cord_abi_version`、`cord_err_str`、`cord_now_mono_ns`） | `open(..., NULL)` 强制 `PROT_READ` 只读映射；头校验覆盖 magic / hdr_size / abi_major / incompat / total_size |
| `safety_page.c` | `1024B` 12 域安全页纯无状态逐槽 `seqlock` 有界原读与分槽写（不含心跳观测、防抖与联锁策略） | 单非关键槽卡奇绝不阻塞其他槽读取；三入口均检 `CL1.superseded != 0` 返 `CORD_ERR_SESSION_CHANGED` |
| `snapshot_ring.c` | `SNAPSHOT_RING` 单步写、10µs 有界读与 `read_next` 套圈掉帧统计 | 写前必检 `superseded == 0`；置 `RT_NO_SYSCALL` 通道调 `wait()` 立返 `CORD_ERR_UNSUPPORTED` |
| `blob_pool.c` | 仅 `local_shm` 大包池、Dekker 写序握手、进程内私有锁 + `local_gen` 防跨线程 ABA | `close()` 时若 `active_leases > 0` 立返 `CORD_ERR_ACTIVE_LEASES` 拒绝 `munmap` |
| `svc_ring.c` | 8 槽双半区无锁 RPC、`futex_waitv`（低内核降级 500µs）、分段 `superseded` + 字节 8 活体探查 | `poll_req` 返回的每条 `token` 必须配对 `reply` 清除 `srv_busy` |
| `ic_shm.c` | 条件编译（`CONFIG_CORD_IC_SHM=y`）跨核目录解析与偏移 `+0x1000` 映射；Linux `open(..., NULL)` 遇 `ENOENT` 时自动回退 `/dev/cord_ic_shm0`（`CORD_IC_SHM_DEV` 可覆盖） | 编译强制追加 **`-mno-outline-atomics`**；前 `4096B` 严格只读隔离，绝不改写前 64B `ic_region_hdr` |

---

## 2. 跨平台屏障与防回退红线

1. **三端屏障不得混用**：代码内部必须按目标介质显式调用 `cord_barrier_local_*` 或 `cord_barrier_ic_*`（见 [libcord ABI 契约 §6](../02-contracts/libcord-abi.md#6-ic_shm-跨核共享区布局开发验证板对接与三端屏障实现)），禁止把 ARM64 跨核 `dmb sy` 降级为 `dmb ish`，也禁止用裸 `volatile` 替代屏障。
2. **不透明栈句柄尺寸与对齐闭锁**：每个 `.c` 实现文件顶部必须为对应句柄写 `CORD_STATIC_ASSERT(sizeof(cord_*_impl_t) <= sizeof(cord_*_t), ...)` 以及 `CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_*_impl_t) <= CORD_ALIGNOF(cord_*_t), ...)`（`cord_blob_t` 显式满足 `pthread_mutex_t` 对齐）。
3. **单出口资源清理**：`create` / `open` 失败路径统一用 Linux 风格 `goto err_unmap / err_unlock / err_close` 逆序清理，严禁半途失败泄漏 fd、映射或 `F_OFD_SETLK` 锁。
4. **验收单测**：必须完整覆盖 [libcord ABI 契约 §7](../02-contracts/libcord-abi.md#7-m1-必须通过的-8-项核心单测与故障注入矩阵) 列出的 8 项并发、崩溃重启、跨线程 ABA 与无 RMW 单测，不得删减或用 `sleep()` 替代确定性同步。
