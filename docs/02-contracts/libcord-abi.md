# `libcord` 纯 C11 统一通信与稳定 ABI 契约（`base/libcord/`）

> 唯一职责：锁定 `<cord/*.h>` 纯 C11 稳定 ABI（类 Linux `uapi` 演进纪律）、上下行零拷贝全景边界、核心公开 C11 API（以 `libcord.map` 白名单为准）、`192B` 通道头 + `1024B` 多域安全页与全套控制/设备 POD 精确字节布局、`snapshot_ring` / `blob_pool` / `svc_ring` 并发协议，以及 `local_shm`（`/run/cord/{shm,locks}/`）与 `ic_shm`（Linux↔RTOS 实时核跨核 Non-Cacheable 共享区，默认按 `CONFIG_CORD_IC_SHM=n` 关闭）底层契约。
> 本库严格零 JSON 依赖；控制面 JSON 业务信封与幂等规则归属 [SafetyCage 与控制面契约](../03-modules/hal/safety-cage.md) 与 [cord-linkd 模块设计](../03-modules/linkd.md)，模块编码红线见 [libcord 模块约束卡](../03-modules/libcord.md)。

---

## 1. 模块边界、类 Linux ABI 冻结纪律与多端兼容红线

- **CMake Target**：`cord::cord`（M1–M2b 导出 `libcord.so.0` + 可选 `libcord.a`，符号版本 `CORD_0.1`；待 M2b 单机实机与 M3 跨板跑通验证无缺口后，正式冻结为 `libcord.so.1` / `CORD_1.0`），**仅链接 `libc` / `libpthread` / `librt`**，零 `libstdc++`、零网络库、零 JSON 库、零堆分配。
- **公共头拆分（防修改单一巨石触发全量重编）**：
  - 核心原语头：`<cord/version.h>`、`<cord/error.h>`、`<cord/barrier.h>`、`<cord/shm_layout.h>`、`<cord/safety.h>`、`<cord/channel.h>`、`<cord/blob.h>`、`<cord/service.h>`（另提供薄聚合头 `<cord/cord.h>`）；
  - 设备 POD 头：`<cord/pod/{joint,imu,ft_sensor,hand,power,battery,io_bank,twist,action_chunk,blob}.h>`；
  - **可选纯头文件 C++20 RAII 包装（`<cord/cord.hpp>`）**：借鉴 AimRT 纯 C 底座 + 薄 C++ 包装分层，仅做 header-only 零开销封装（RAII 自动 `close`/`release`、`cord_blob_view` 封装为只读 `std::span`、编译期自动带入 `expected_schema_hash`），**严禁进入 `libcord.so` 二进制符号表，保持 `libcord.so` 100% 零 `libstdc++` 依赖**。

### 1.1 类 Linux 的 6 条 ABI 演进铁律（We Do Not Break Userspace）
从 M1 第一天起严格执行，防止后期改坏二进制兼容：
1. **ELF 符号版本锁定**：配合 `base/libcord/src/libcord.map` 只导出白名单符号 `cord_*`（M1–M2b 挂 `CORD_0.1`，冻结后挂 `CORD_1.0`，未来增量只追加 `CORD_1.1`，永不删改旧版本符号签名与语义）。
2. **选项结构自描述（同 Linux `copy_struct_from_user`）**：所有 `cord_*_opts_t` 首两字段固定 `uint32_t struct_size` + `uint32_t flags`，并提供统一零初始化宏 **`CORD_*_OPTS_INIT`**（其余带 `struct_size` 的输出/控制结构体提供 `CORD_*_INIT`）。库内严格执行三分支校验：`< min_size` 返 `CORD_ERR_INVAL`、未知 `flags` 返 `CORD_ERR_INVAL`、`> known_size` 若扩展尾部存在非零字节返 `CORD_ERR_UNSUPPORTED`。
3. **POD 只占用尾部 `reserved[]` 扩容**：严禁重排、缩小、删改已有字段或语义；写端必须清零全部未用 `reserved[]`；新字段的 0 值必须等价旧行为。
4. **`compat_flags` vs `incompat_flags`（同 Linux `ext4`）**：在 `cord_shm_hdr_t` 独立区分“老读者可安全忽略的可选标志”与“不认识必须拒开的不兼容标志”；`open()` 校验顺序固定为 `magic → hdr_size → abi_major → incompat_flags → fstat.st_size >= total_size_bytes → (按 opts 可选 expected_schema_hash / ic_layout_hash)`（其中固定 POD 的 `schema_hash` 仅绑定 `{struct_name, total_bytes, abi_major}`，确保占用尾部 `reserved[]` 新增 0 值兼容字段时不触发 `SCHEMA_MISMATCH`）。
5. **错误码永久负编号**（完整总表与故障码对照见 [error-and-diag.md](error-and-diag.md)）：`cord_err_t` 固定负整数区间永不重编号：`0` 成功；`-1..-99` 通用/参数/系统错（`-1=INVAL`, `-2=NOMEM`, `-3=NOENT`, `-4=PERM`, `-5=IO`, `-6=UNSUPPORTED`, `-7=RANGE`）；`-100..-199` 并发/租约/会话/超时错（`-101=BUSY`, `-102=AGAIN`, `-103=TIMEOUT`, `-104=SESSION_CHANGED`, `-105=POOL_EXHAUSTED`, `-106=LEASE_EVICTED`, `-107=PEER_DEAD`, `-108=ACTIVE_LEASES`）；`-200..-299` ABI/哈希/不兼容错（`-201=ABI_MISMATCH`, `-202=INCOMPAT_FLAGS`, `-203=LAYOUT_MISMATCH`, `-204=SCHEMA_MISMATCH`, `-205=CORRUPT`）。
6. **四方编译期闭锁**：中立真相源 **`base/contracts/abi_slots.json`** + C11/C++20 全字段 `CORD_STATIC_ASSERT(sizeof/offsetof/CORD_ALIGNOF)` + `c11_abi_headers` `-Wpadded -Werror` + `abidiff` 与 `libcord.map` 白名单联合卡门禁。

### 1.2 C11 / C++20 / Rust / Zephyr M7 及外部 FFI 兼容红线
1. 全部公共头包裹 `#ifdef __cplusplus extern "C" { #endif`；本仓库纯 C/C++，不内置 Python 运行时，树外语言可按本 ABI 自行绑定。`<cord/version.h>` 统一声明 C11/C++20 跨标准兼容宏 **`CORD_ALIGNAS(n)`**、**`CORD_ALIGNOF(t)`**、**`CORD_STATIC_ASSERT(cond, msg)`** 与 **`CORD_NODISCARD`**，所有公共头与自动生成的 `abi_check` 单测统一使用该宏组，禁止裸混用 `_Alignas`/`alignas` 或 `_Static_assert`/`static_assert`。
2. **严禁在公开结构体中使用裸 C11 `_Atomic`、`bool`、`enum`、`size_t`、`long` 或指针**，统一使用定宽整数与 `float`/`double`，并在公共头双编校验单元强制 `-Wpadded -Werror` 禁绝隐式填充字节；原子读写通过 `<cord/barrier.h>` 内联函数完成。
3. 全部 64 位字段严格位于 **`offset % 8 == 0`**（防止 Cortex-M7 `VLDR`/`LDRD` 非对齐异常）；所有 SHM 布局头、安全页、业务 POD 与选项/信息结构体尺寸均为 **64B 整数倍**（仅 **`32B` 轻量栈值对象** `cord_svc_token_t` 与 `cord_cursor_t` 显式豁免 64B 倍数，保持 `8B` 对齐）。
4. **充足余量的零堆分配栈句柄与显式对齐**：调用方在栈上分配定长不透明句柄（**全部声明 `CORD_ALIGNAS(8)`**，其中 `cord_blob_t` 须同时满足 `CORD_ALIGNOF(pthread_mutex_t)`，实现文件加 `CORD_STATIC_ASSERT(CORD_ALIGNOF(impl_t) <= CORD_ALIGNOF(public_t), ...)`）：`cord_safety_t` (**`256B`**，纯无状态原读/写句柄，不承载安全策略、心跳或防抖状态，>70% 演进余量)、`cord_chan_t` (**`256B`**)、`cord_blob_t` (**`1024B`**，仅限非 RT 路径，含进程私有 `pthread_mutex_t`、64 槽 `local_gen[64]` + `local_refcnt[64]` 与 ≥38% 演进余量)、`cord_svc_t` (**`256B`**)、`cord_blob_lease_t` (**`64B`**，纯整数元数据、零裸指针)、`cord_svc_token_t` (**`32B`**，含客户端 `timeout_ms`)、`cord_cursor_t` (**`32B`**)。
5. **唯一单调时钟域**：`cord_now_mono_ns()` 在 Linux 侧唯一使用 **`CLOCK_MONOTONIC`**（与 `clock_nanosleep(TIMER_ABSTIME)`、`futex` 超时域严格同源）。
6. **统一运行时目录（FHS）与一一映射文件名**：所有通道与服务名严格遵循四级规范 `cord/<category>/<instance>/<endpoint>`（总长 `<= 47B`，仅含 `[a-z0-9_]`、禁 `.` 与 `-`，见 `INV-17`）；共享内存文件统一映射为 `/run/cord/shm/<category>.<instance>.<endpoint>`（去掉前导 `cord/` 后 `/` ↔ `.` 严格一一可逆；`open + ftruncate + mmap`，启动核验 `TMPFS_MAGIC`）；持久锁文件 `/run/cord/locks/<category>.<instance>.<endpoint>.lock`（**永不 `unlink`**，`fcntl(F_OFD_SETLK)` 崩溃秒释）；根目录支持 `CORD_RUNTIME_DIR` 覆盖（默认 `/run/cord`）。
7. **通道与全局安全态所有权解耦（1kHz 热路径零 `open/mmap`）**：
   - 上行状态通道由所属 HAL Domain（或跨板算力盒上的本地影子托管者 `cord-linkd`）启动创建并常驻发布；
   - **下行指令通道（`AppCmdPDI` 等）同样由所属 HAL Domain（或算力盒上负责向远端导出该指令通道的 `cord-linkd`）启动时预创建并常驻映射**，上层写者仅 `open()` 该常驻文件、通过 `F_OFD_SETLK(byte 0)` 抢占唯一写权并在接管时递增 `writer_session_id`（**不再对 `AppCmdPDI` 做 `rename()` 换 inode**），保证 `cord-hald` 1kHz 主拍永远零 `open`/`fstat`/`mmap`/`munmap` 系统调用，同时上层写者崩溃/重启仍毫秒级无缝接管；
   - 全系统安全状态与会话纪元唯一归属独立多域安全页 **`cord/sys/safety/state`**（`1024B`，最多 12 个 Domain 独立 64B 槽，M1/M2a 单机启用 Slot 0），彻底消除多通道副本撕裂与写者/HAL 所有权冲突；**`libcord` 只提供安全页原子读写原语，绝不在库内实现心跳判活、防抖或联锁策略**（策略唯一归属 [SafetyCage 契约](../03-modules/hal/safety-cage.md)）。

---

## 2. 上下行通信数据与零拷贝全景边界

> **口径收严**：本文“零 syscall”仅限定 `libcord` 热原语与 `MasterLoop` 除周期时钟等待 `clock_nanosleep(TIMER_ABSTIME)` 外的热步骤（Linux `clock_gettime(CLOCK_MONOTONIC)` 走 vDSO 不陷内核）；“零拷贝”仅限定同机 `local_shm` 的 `BLOB_POOL`（跨板 1GbE 下 30Hz×4MB≈120MB/s 已逼近线速，须压缩/降采样/背压，跨板为复制转发而非零拷贝）；`<0.5µs` / `P99<15µs` 在目标机实测前一律为“设计目标”。

| 通信方向与数据类型 | 典型频率 / 体积 | 底层通道原语 | 固定 POD / 载荷结构 | 同机拷贝次数与原因 | 跨核 / 跨板介质 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **上行：关节/IMU/六维力状态** | 1kHz / 128B–4KB | `SNAPSHOT_RING` (`N=16..64`) | `cord_joint_state_t` / `cord_imu_t` / `cord_ft_sensor_t` (128B) | **写 1 次 + 读 1 次确定性 L1 `copy_words32`（<0.5µs 为设计目标，零序列化/零 syscall/零锁）**：彻底杜绝写端裸指针遗留脏字段、缺 `abort` 卡奇态及跨核非对齐 | `ic_shm` 同布局；`cord-linkd` `CTRL:7447` 纯字节透传 |
| **下行：1kHz 关节指令** | 1kHz / ~4KB | `SNAPSHOT_RING` (`N=16`) | `cord_joint_cmd_t` (128B) | 同上（单步 `cord_chan_write` 压缩写入奇态窗口 <0.5µs 为设计目标；`N=16` 抗 1kHz 录包写盘抖动） | 同上 |
| **双向：灵巧手状态与指令** | 100–500Hz / 256B | `SNAPSHOT_RING` (`N=8/8`) | `cord_hand_state_t` / `cord_hand_cmd_t` (256B) | 同上 | 同上 |
| **上行：电源板 / 电池 / IO 组** | 10–50Hz / 256B / 128B | `SNAPSHOT_RING` (`N=4`) | `cord_power_state_t` (256B) / `cord_battery_state_t` (128B) / `cord_io_bank_t` (128B) | 同上（由独立非 RT `cord-periphd` 维护，物理隔离运动 Domain） | 同上 |
| **只读拓扑自省** | 启动静态 / 变长 JSON | 本地 `/run/cord/manifest.d/<producer>.json` + RPC `op=manifest_get` | Canonical JSON（`schema_version: "1.0"` + `layout_hash` 与 `domains`/`actuator_groups`/`frame_id`/外参） | 各进程独占分片原子 `rename` + `F_OFD_SETLK` 活体锁，读端扫目录聚合，**不新增 `libcord` 核心 C11 符号** | `cord-linkd` 启动握手自动同步至算力盒 `/run/cord/manifest.d/<node_id>.json`（无共享聚合文件竞态） |
| **下行：高层 AI 意图** | 10–50Hz / 128B–4KB | `SNAPSHOT_RING` (`N=8`) | `cord_twist_cmd_t` (128B) / `cord_action_chunk_hdr_t` (128B)+步数组 | 同上（归上层运控/策略模块创建与消费，不侵入 `cord-hald` 主拍） | 跨板 `CTRL:7447` 纯字节透传（用 `start_offset_us` 相对起播） |
| **上行：相机图像 / 深度 / 点云** | 10–60Hz / 256KB–6MB | `BLOB_POOL` (`N>=sum(inflight)+2`, `<=64`) | `cord_blob_hdr_t` (128B) + 载荷字节流（整槽 `align4096`） | **写 0 拷贝（`blob_begin_write` 原地填）+ 读 0 拷贝（`blob_acquire_latest`/`acquire_next` + `cord_blob_view` 多槽租约直读）= 端到端真 0 拷贝**（仅限同机 `local_shm`） | 跨板 `cord-linkd` 借用租约指针直传 `zenoh-c`（`BULK:7448`，本机 0 拷贝；**跨板为复制转发而非零拷贝**，1GbE 下 30Hz×4MB≈120MB/s 逼近线速，须压缩/降采样/背压） |
| **全局安全态与会话纪元** | 事件/1kHz 心跳 / 1024B | 独立多域安全页 `cord/sys/safety/state` | `cord_safety_page_t` (1024B，12 域槽含 `seqlock`) | 每 Domain 独占各自 64B 行无 RMW 写入，全系统无状态逐槽 `seqlock` 只读快照（单非关键槽卡奇不阻断全局读） | `ic_shm` 同布局；`cord-linkd` `CTRL:7447` 镜像至对端代理安全页（断流置 `CORD_SAFETY_F_PROXY_STALE`） |
| **双向：控制面 RPC** | 低频事件 / 单向载荷 ≤64KB（单环总计 ~1.05MB） | 一进程一控制环 `SVC_RING`（8 槽双半区，槽 0 专留安全急停） | UTF-8 JSON（含 `op` 路由，`libcord` 仅作纯字节传输） | 客户端/服务端经 `copy_words32` 拷入/拷出私有缓冲，避免 `ic_shm` 非对齐解析与跨进程篡改 | `ic_shm`（单向 4KB，8 槽总计 ≈66KB，配 MU7 门铃）；跨板 `CTRL:7447` Queryable |

---

## 3. 公开 C11 API 完整清单（共 37 个核心符号，以 `libcord.map` 白名单为准）

> **参数固定与零回调设计纪律**：
> 1. 所有 `create` / `open` 统一固定为 **`(栈句柄 h, const char* name, const opts_t* opts)`**——`name` 为规范四级路径（如 `"cord/actuator/lower/state"`），库内优先查找本地 `/run/cord/shm/<category>.<instance>.<endpoint>`；若返回 `ENOENT` 且编译开启 `CONFIG_CORD_IC_SHM=y`，Linux 侧自动打开标准内核节点 **`/dev/cord_ic_shm0`**（支持环境变量 `CORD_IC_SHM_DEV` 覆盖）扫描 `+0x1000` 跨核目录完成映射；**`open()` 允许 `opts == NULL` 走严格 `PROT_READ` 只读默认**（供 `cordctl`/`cord-record` 等通用工具；业务强类型打开应在 `opts` 填 `expected_schema_hash`；下行写者需显式置 `CORD_CHAN_F_OPEN_WRITER`），普通调用者永远不接触内存地址；未来新增开关全部向 `opts` 尾部扩展（靠 `struct_size` 向下兼容），函数参数表永久不变；
> 2. **核心 C ABI 坚决不内置异步回调线程（Zero Callback Threads）**：所有读取与等待均由调用方主循环显式拉取（`read_latest` / `read_next` / `acquire_latest` / `acquire_next` + 可选 `wait`），将线程绑核、调度优先级与对象生命周期 100% 留给调用方，天然兼容 1kHz 硬实时与 RTOS 实时核。

```c
/* 1. 版本、错误与时钟（3 个） */
uint32_t    cord_abi_version(void);
const char* cord_err_str(int32_t err);
uint64_t    cord_now_mono_ns(void); /* Linux 唯一绑定 CLOCK_MONOTONIC */

/* 2. 全局多域安全状态页 cord/sys/safety/state（7 个：1024B 唯一安全真相源，纯无状态逐槽原读） */
int32_t cord_safety_create(cord_safety_t* h, const char* name, const cord_safety_opts_t* opts);
int32_t cord_safety_open(cord_safety_t* h, const char* name, const cord_safety_opts_t* opts); /* opts==NULL 严格 PROT_READ */
void    cord_safety_close(cord_safety_t* h);
int32_t cord_safety_get_info(const cord_safety_t* h, cord_safety_info_t* out_info); /* CL0 只读域掩码与 layout_hash */
int32_t cord_safety_read(const cord_safety_t* h, cord_safety_snapshot_t* out_snap); /* 纯无状态原读，整页预算 <=10us，不含防抖/联锁策略 */
int32_t cord_safety_write_global(cord_safety_t* h, const cord_global_safety_t* st); /* 仅持 byte 0 锁或 WRITER_PROXY 写 CL1（入口检 superseded） */
int32_t cord_safety_write_domain(cord_safety_t* h, uint32_t domain_id, const cord_domain_safety_t* st); /* 仅持 byte 1+d 锁或 WRITER_PROXY 写 CL[2+d]（入口检 superseded） */

/* 3. 定长高速通道 SNAPSHOT_RING（8 个：单步确定性写入 + 无锁多读者） */
int32_t cord_chan_create(cord_chan_t* h, const char* name, const cord_chan_opts_t* opts);
int32_t cord_chan_open(cord_chan_t* h, const char* name, const cord_chan_opts_t* opts); /* opts==NULL 严格 PROT_READ */
void    cord_chan_close(cord_chan_t* h);
int32_t cord_chan_get_info(const cord_chan_t* h, cord_chan_info_t* out_info);     /* CL0 只读元数据 */
int32_t cord_chan_write(cord_chan_t* h, const void* src, uint32_t bytes, const cord_frame_meta_t* meta);
int32_t cord_chan_read_latest(cord_chan_t* h, void* dst, uint32_t dst_bytes, cord_frame_meta_t* out_meta);
int32_t cord_chan_read_next(cord_chan_t* h, cord_cursor_t* cur, void* dst, uint32_t dst_bytes,
                            cord_frame_meta_t* out_meta, uint32_t* out_missed);
int32_t cord_chan_wait(cord_chan_t* h, uint32_t last_seq, uint32_t timeout_ms);   /* RT/IC 通道立返 UNSUPPORTED */

/* 4. 大包真零拷贝池 BLOB_POOL（12 个：仅 local_shm，跨线程租约安全 + 视图访问器 + 事件等待） */
int32_t cord_blob_create(cord_blob_t* h, const char* name, const cord_blob_opts_t* opts);
int32_t cord_blob_open(cord_blob_t* h, const char* name, const cord_blob_opts_t* opts); /* opts 可为 NULL */
int32_t cord_blob_close(cord_blob_t* h); /* 显式返回 int32_t（与其余三个 void close 不同）：仍有活跃租约立返 CORD_ERR_ACTIVE_LEASES */
int32_t cord_blob_get_info(const cord_blob_t* h, cord_blob_info_t* out_info);
int32_t cord_blob_begin_write(cord_blob_t* h, uint32_t min_bytes,
                              cord_blob_hdr_t** out_hdr, void** out_payload, uint32_t* out_cap_bytes);
int32_t cord_blob_abort_write(cord_blob_t* h);
int32_t cord_blob_commit_write(cord_blob_t* h, uint32_t payload_bytes, uint32_t flags); /* 强校验 <= slot_cap_bytes */
int32_t cord_blob_acquire_latest(cord_blob_t* h, cord_blob_lease_t* out_lease);
int32_t cord_blob_acquire_next(cord_blob_t* h, cord_cursor_t* cur, cord_blob_lease_t* out_lease, uint32_t* out_missed);
int32_t cord_blob_view(const cord_blob_t* h, const cord_blob_lease_t* lease,
                       const cord_blob_hdr_t** out_hdr, const void** out_payload,
                       uint32_t* out_bytes); /* 强校验 shm_instance_id + state==PUBLISHED + gen==lease->gen 后返回零拷贝只读视图 */
int32_t cord_blob_release(cord_blob_t* h, cord_blob_lease_t* lease);
int32_t cord_blob_wait(cord_blob_t* h, uint32_t last_seq, uint32_t timeout_ms);   /* 非 RT 感知事件等新帧，IC/RT 返 UNSUPPORTED */

/* 5. 控制面 8 槽 RPC SVC_RING（7 个：槽 0 专留安全急停，安全拷出缓冲 + 强制配对 reply 释放 srv_busy） */
int32_t cord_svc_create(cord_svc_t* h, const char* name, const cord_svc_opts_t* opts);
int32_t cord_svc_open(cord_svc_t* h, const char* name, const cord_svc_opts_t* opts); /* opts 可为 NULL */
void    cord_svc_close(cord_svc_t* h);
int32_t cord_svc_get_info(const cord_svc_t* h, cord_svc_info_t* out_info);
int32_t cord_svc_call(cord_svc_t* h, const void* req, uint32_t req_bytes,
                      void* resp, uint32_t resp_cap_bytes, uint32_t* out_resp_bytes, uint32_t timeout_ms);
int32_t cord_svc_poll_req(cord_svc_t* h, cord_svc_token_t* out_tok,
                          void* req_buf, uint32_t req_cap_bytes, uint32_t* out_req_bytes, uint32_t timeout_ms);
int32_t cord_svc_reply(cord_svc_t* h, const cord_svc_token_t* tok, int32_t status,
                       const void* resp, uint32_t resp_bytes);
```
> 变长帧读取说明：`cord_chan_write` 强校验 `bytes <= slot_stride * slot_count` 并将实际有效字节写入帧头 `payload_bytes`；`cord_chan_read_latest` / `cord_chan_read_next` 强校验 `dst_bytes >= payload_bytes`（不足返回 `CORD_ERR_RANGE`），并通过 `out_meta->payload_bytes` 返回实际有效长度（`out_meta` 可为 `NULL`，仅定长帧场景推荐忽略）。

---

## 4. 精确字节布局（全小端，含 `_Static_assert` 与 `-Wpadded` 校验）

### 4.1 `cord_shm_hdr_t`（`192B`，3 条 64B 缓存行，纯通道元数据 + 写者行）

| 缓存行 | Offset | Size | 类型 | 字段 | 语义与写者 |
| :--- | :--- | ---: | :--- | :--- | :--- |
| **CL0a**（只读身份与特性） | `0x00` | 4 | `uint32_t` | `magic` | `0x44524F43u`（`'C','O','R','D'`） |
| | `0x04` | 4 | `uint32_t` | `abi_version` | `(MAJOR << 16) \| MINOR`（M1=`0x00000001u`，冻结=`0x00010000u`） |
| | `0x08` | 4 | `uint32_t` | `hdr_size` | 固定 `192` |
| | `0x0C` | 4 | `uint32_t` | `kind` | `1=SNAPSHOT_RING`, `2=BLOB_POOL`, `3=SVC_RING` |
| | `0x10` | 4 | `uint32_t` | `compat_flags` | 老读者可忽略的可选特性位 |
| | `0x14` | 4 | `uint32_t` | `incompat_flags` | 不认识必须拒开的不兼容特性位（`BIT0=RT_NO_SYSCALL`, `BIT1=IC_SHM`, `BIT2=HAS_FUTEX`） |
| | `0x18` | 4 | `uint32_t` | `shm_instance_id` | 本 SHM 文件实例随机非零 ID（用于重启与旧 inode 检测；初始化最后带屏障写） |
| | `0x1C` | 4 | `uint32_t` | `max_readers` | 仅 `BLOB_POOL` 有效（默认 8，上限 32） |
| | `0x20` | 8 | `uint64_t` | `layout_hash` | `cord-rdtc` 整机布局 64 位哈希（跨核读拆 2×32 位） |
| | `0x28` | 8 | `uint64_t` | `schema_hash` | 单通道 POD 结构 64 位哈希 |
| | `0x30` | 4 | `uint32_t` | `slot_stride_bytes` | 单槽字节步长（`BLOB_POOL` 为含 128B 头的单槽总步长 `align4096(128 + payload_cap)`；`SVC_RING` 为单向载荷上限：同机默认 `65536` → 单环总计 ≈`1.05MB`，跨核默认 `4096` → 总计 ≈`66KB`） |
| | `0x34` | 4 | `uint32_t` | `slot_count` | 每帧槽数（`SVC_RING`=8，槽 0 专留安全急停） |
| | `0x38` | 4 | `uint32_t` | `ring_depth` | 环深度（`SNAPSHOT_RING` 须为 2 的幂；`BLOB_POOL` 满足 `sum(inflight)+2 <= ring_depth <= 64`） |
| | `0x3C` | 4 | `uint32_t` | `data_offset_bytes` | 数据区起始偏移（`SNAPSHOT_RING`/`SVC_RING` 64B 对齐 ≥192；`BLOB_POOL` 4096B 页对齐） |
| **CL0b**（只读总尺寸与名称） | `0x40` | 4 | `uint32_t` | `total_size_bytes` | 映射总字节（`open` 校验 `fstat.st_size >= total_size_bytes` 防 SIGBUS） |
| | `0x44` | 4 | `uint32_t` | `lease_timeout_ms` | `BLOB_POOL` 租约超时告警阈值（仅用于诊断告警，**绝不驱逐活跃租约**；死读者由写者 `F_OFD_GETLK` 抢锁 + `reader_epoch` 校验立刻回收；本机默认 50ms，跨板按配置放大） |
| | `0x48` | 8 | `uint32_t[2]` | `_reserved_cl0b` | 预留置 0 |
| | `0x50` | 48 | `char[48]` | `name` | 严格四级 ASCII 通道或服务名（最大 47B + `\0`，由 `INV-17` 强检，只写一次） |
| **CL1**（写者独占热行） | `0x80` | 4 | `uint32_t` | `write_seq` | 单调发布序号（初始 0，首帧为 1；写者句柄本地计数，普通 store 发布） |
| | `0x84` | 4 | `uint32_t` | `latest_idx` | 最新提交槽下标（初始 `0xFFFFFFFFu`） |
| | `0x88` | 4 | `uint32_t` | `wake_word` | 非 RT 通道 futex 唤醒字 |
| | `0x8C` | 4 | `uint32_t` | `superseded` | 旧 inode 墓碑字（写者重启前普通 release 写 `1`，消除 RMW） |
| | `0x90` | 4 | `uint32_t` | `writer_pid` | 诊断 PID（M7 固定 `0x4D370001u`） |
| | `0x94` | 4 | `uint32_t` | `writer_heartbeat` | 写者单调心跳（写者句柄本地计数，跨核/跨板判活源） |
| | `0x98` | 4 | `uint32_t` | `writer_session_id` | 常驻通道写者接管计数（抢得字节 0 独占锁后在持锁状态下读旧值+1 回写，无需 RMW） |
| | `0x9C` | 36 | `uint32_t[9]` | `_pad_cl1` | 补齐至 `0xC0`（`192B`） |

### 4.2 独立多域全局安全状态页 `cord_safety_page_t`（`1024B`，16 条缓存行，通道名 `cord/sys/safety/state`）

M1/M2a 单机模式仅启用 **Slot 0（`main` Domain）**，但二进制布局一步到位预留 12 个 Domain 独立 64B 槽（天然兼容百轴多主站、Linux+RTOS 对等域与跨板代理，避免日后破 `CORD_1.0` ABI）：

| 缓存行 | Offset | Size | 类型 | 字段 | 语义与写者 |
| :--- | :--- | ---: | :--- | :--- | :--- |
| **CL0**（只读身份） | `0x000..0x01F` | 32 | `8×u32` | `magic,abi_version,page_size,max_domains,active_domain_mask,global_critical_mask,estop_only_mask,incompat_flags` | `magic=0x59465343u` (`'C','S','F','Y'`)，`page_size=1024`，`max_domains=12`；`estop_only_mask` 专用于仅在显式置 `ESTOP_ASSERTED` 时联动全局急停、心跳超时不连坐运控的源（如非 RT `cord-periphd`） |
| | `0x020..0x02F` | 16 | `2×u64` | `layout_hash`, `ic_layout_hash` | 本机/跨核布局 64 位哈希（`offset % 8 == 0`） |
| | `0x030..0x03F` | 16 | `4×u32` | `shm_instance_id`, `_pad_cl0[3]` | 本安全页实例随机非零 ID，补齐至 `0x040` |
| **CL1**（全局安全与代理行） | `0x040..0x05F` | 32 | `8×u32` | **`cl1_seqlock`**, `global_session_id`, `global_estop_latch`, `estop_source_mask`, `proxy_flags`(含 `BIT0=CORD_SAFETY_F_PROXY_STALE`), `state_revision`, `superseded`, `_pad0` | **严格单一单线程写者**（持有 `/run/cord/locks/sys.safety.state.lock` **字节 0** 独占锁的全局主控单线程，或持 `WRITER_PROXY` 的算力盒 `cord-linkd`）；`cl1_seqlock` 与 `state_revision` 由该写者本地递增后写入（`state_revision` 仅由全局主控单线程递增），创建预置 `global_estop_latch=0`、对应 Domain 槽 `domain_flags = CORD_DOM_F_CMD_INHIBIT`（**不置 `ESTOP_ASSERTED`**） |
| | `0x060..0x067` | 8 | `uint64_t` | `proxy_rx_mono_ns` | 代理端最近一次收到远端安全包的本机单调时间戳（`offset % 8 == 0`） |
| | `0x068..0x07F` | 24 | `uint32_t[6]` | `_pad_cl1` | 补齐至 `0x080` |
| **CL2..CL13**（12 个 Domain 槽，每槽 `64B`） | `0x080 + d*0x40` (`d=0..11`) | 64 | `cord_domain_slot_t` | `0x00` **`seqlock`**(u32) · `0x04` `domain_id` · `0x08` `domain_session_id` · `0x0C` `active_epoch` · `0x10` `domain_fsm_state` · `0x14` **`domain_flags`**(u32：`BIT0=ONLINE`, `BIT1=CMD_INHIBIT`, `BIT2=FAULT_ACTIVE`, `BIT3=ESTOP_ASSERTED`) · `0x18` `fault_scope`(`0=LOCAL,1=GLOBAL`) · `0x1C` `fault_summary_bits` · `0x20` `heartbeat` · `0x24` `heartbeat_timeout_ms` · `0x28` `last_update_mono_ns`(u64，仅诊断，由 `cord_domain_safety_t` 显式传入) · `0x30` `domain_revision`(u32，由本域写者递增) · `0x34..0x3F` `reserved[3]` | **仅对应 `domain_id`（持有锁文件字节 `1 + d` 独占锁，或 `WRITER_PROXY`，或跨核固定绑定 RTOS 核）独占写**（严格无 RMW，每槽 `seqlock` 归属该写者句柄私有计数）；归属 Domain `d` 的执行器通道/独立域 RPC 其 `hal_session_id` 强制绑定 `Slot[d].domain_session_id`，全局通道绑定 `CL1.global_session_id` |
| **CL14..CL15**（扩展保留） | `0x380..0x3FF` | 128 | `uint32_t[32]` | `_reserved_tail` | 预留置 0，补齐至 `0x400`（`1024B`） |

- **分槽锁、代理写锁、旧 inode 检测与纯原读边界**：
  - 锁文件 `/run/cord/locks/sys.safety.state.lock` 字节分工：**字节 `0` = CL1 写锁，字节 `1..12` = Domain `0..11` 独占写锁**；`cord_safety_open(h, name, NULL)` 默认强制 `PROT_READ` 只读映射，写者须通过 `opts.flags` 显式声明 `CORD_SAFETY_F_WRITER_GLOBAL`（锁字节 0）、`CORD_SAFETY_F_WRITER_DOMAIN`（指定 `domain_id` 锁字节 `1 + d`）或 **`CORD_SAFETY_F_WRITER_PROXY`**（单句柄一次原子抢占字节 `0..12`，供算力盒代理 `cord-linkd` 写入 `CL1` 及全部 `Slot[0..11]`）抢锁成功后方可 `PROT_READ | PROT_WRITE`；
  - **重启换 inode 入口强检**：`cord_safety_write_global()`、`cord_safety_write_domain()` 与 `cord_safety_read()` 三者入口均必须检查 `CL1.superseded != 0`，非零立即返回 **`CORD_ERR_SESSION_CHANGED`**（多进程安全页非 RT 重绑协议见 [SafetyCage 契约](../03-modules/hal/safety-cage.md#2-两级多域联锁五步原子恢复重绑协议与控制面信封)）；
  - **`cord_safety_read(const cord_safety_t* h, cord_safety_snapshot_t* out_snap)` 纯机制原读**：按行独立读取 `CL1` 与各活跃槽（**整次调用总自旋预算 ≤10µs**），仅如实输出本拍快照及 `cl1_valid` / `slot_valid_mask` / `slot_busy_mask`——单 `local` 域卡奇绝不阻断读取 `CL1` 与其他关键槽；**心跳变化沿观测、3 拍 `slot_busy` 防抖、`CORD_SAFETY_F_PROXY_STALE` 判据与两级联锁公式一律归属唯一权威 [SafetyCage 契约](../03-modules/hal/safety-cage.md#2-两级多域联锁五步原子恢复重绑协议与控制面信封)**，`libcord` 不掺杂任何安全策略。

### 4.3 5 个内部控制结构精确字节布局（`SNAPSHOT_RING` / `BLOB_POOL` / `SVC_RING` / `ic_shm` 目录）

| 结构与用途 | 尺寸 | 精确偏移与字段（全小端、`offset % 8 == 0`、无隐式填充） |
| :--- | ---: | :--- |
| **`cord_snap_slot_hdr_t`**（`SNAPSHOT_RING` 每帧头，紧跟 `align64(slot_stride_bytes * slot_count)` 载荷） | **64B** | `0x00` `seqlock`(u32，偶稳/奇写，跳 0) · `0x04` `frame_seq`(u32) · `0x08` `write_mono_ns`(u64) · `0x10` `payload_bytes`(u32) · `0x14` `frame_flags`(u32) · `0x18` `writer_session_id`(u32) · `0x1C` `_pad_hdr`(u32) · `0x20..0x3F` `reserved[8]`；单帧总步长 `frame_stride_bytes = 64 + align64(slot_stride_bytes * slot_count)`；公开值类型 `cord_frame_meta_t`（**`64B`**，与槽头逻辑字段对齐而非裸 `memcpy` 镜像）为 `{uint64_t write_mono_ns; uint32_t frame_seq, payload_bytes, frame_flags, writer_session_id; uint32_t reserved[10];}` |
| **`cord_blob_slot_meta_t`**（`BLOB_POOL` 紧跟 `0xC0` 后的 `ring_depth` 个槽元数据） | **64B** | `0x00` `state`(u32：`0=FREE,1=WRITING,2=PUBLISHED,3=RECLAIMING`) · `0x04` `gen`(u32，偶=已发布稳态，奇=回收/写中；初始 0，从 `FREE`/`RECLAIMING` 进入回收或写前递增变奇，发布或回退递增变偶、跳过 0) · `0x08` `payload_bytes`(u32) · `0x0C` `frame_seq`(u32) · `0x10` `commit_mono_ns`(u64) · `0x18..0x3F` `reserved[10]` |
| **`cord_blob_reader_row_t`**（`BLOB_POOL` 紧跟 `slot_meta[]` 后的 `max_readers` 行，每读者独立 5 条缓存行） | **320B** | `0x00` `pinned_mask`(u64，64 槽位掩码) · `0x08` `reader_pid`(u32) · `0x0C` `reader_epoch`(u32) · `0x10..0x3F` `_pad_hdr[12]` · `0x40..0x13F` `lease_start_ms[64]`(u32，低 32 位单调毫秒起租时刻，无符号回绕差判超时)；载荷池 `data_offset_bytes = align4096(192 + ring_depth*64 + max_readers*320)`；每槽整槽首地址按 `align4096` 对齐，槽内 `[+0x00..+0x7F]` 为 `128B` `cord_blob_hdr_t`、`[+0x80..]` 为载荷区（`align64`，`slot_cap_bytes = slot_stride_bytes - 128`） |
| **`cord_svc_slot_hdr_t`**（`SVC_RING` 8 槽各自控制头，客户端与服务端严格分占 2 条缓存行；**槽 0 专留安全急停**） | **128B** | **行 0（客户端独占写 `0x00..0x3F`）**：`0x00` `req_seq`(u32，奇写/偶提交) · `0x04` `call_id`(u32) · `0x08` `req_bytes`(u32) · `0x0C` `client_pid`(u32) · `0x10` `timeout_ms`(u32) · `0x14..0x3F` `_pad_req[11]`（其中 `_pad_req[1..2]` 内部存 64 位提交时间戳 `req_ts_mono_ns`，不改变 ABI 布局）；**行 1（服务端独占写 `0x40..0x7F`）**：`0x40` `resp_seq`(u32) · `0x44` `resp_call_id`(u32) · `0x48` `srv_busy`(u32) · `0x4C` `status`(i32) · `0x50` `resp_bytes`(u32) · `0x54..0x7F` `_pad_resp[11]`；紧跟请求区与应答区各 `align64(slot_stride_bytes)` |
| **`cord_ic_dir_t`**（`ic_shm` `+0x1000` 跨核目录，含 64B 头 + 至多 31 条 128B 索引 + 64B 尾留） | **4096B** | 头（`0x00..0x3F`）：`magic`(`0x44434943u`, `'C','I','C','D'`) · `abi_version` · `entry_count`(≤31) · `region_total_bytes` · `ic_layout_hash`(u64 @`0x10`，仅哈希跨核区) · `safety_page_offset_bytes`(u32 @`0x18`) · `safety_page_bytes`(u32=`1024` @`0x1C`) · `reserved[8]`；条目 `cord_ic_dir_entry_t`（`128B`）：`kind`(u32) · `offset_bytes`(u32) · `size_bytes`(u32) · `flags`(u32) · `schema_hash`(u64 @`0x10`) · `name[48]`(@`0x18`) · `reserved[14]`(@`0x48`) |

### 4.4 设备与高层 POD 槽精确汇总（全部 `offset % 8 == 0`、无隐式填充）

| 结构体 | 尺寸 | 关键偏移与核心字段 |
| :--- | ---: | :--- |
| **`cord_joint_state_t`** | **128B** | `0x00` `stamp_mono_ns`(u64) · `0x08..0x3F` 7×`double`(`q,dq,ddq,tau,q_motor,dq_motor,tau_motor`) · `0x40..0x63` `update_seq,hal_session_id,control_epoch,joint_id,state_flags,mode_actual,status_word,fault_code,vendor_error` · `0x64..0x77` 4×`float`(`motor_temp_c,driver_temp_c,bus_voltage_v,phase_current_a`) + `rx_age_us` · `0x78` `reserved[2]` |
| **`cord_joint_cmd_t`** | **128B** | `0x00` `stamp_mono_ns`(u64) · `0x08..0x3F` 7×`double`(`q_des,dq_des,tau_ff,kp,kd,torque_limit,vel_limit`) · `0x40..0x5F` `update_seq,hal_session_id,control_epoch,joint_id,mode,cmd_flags,source_id,priority` · `0x60` `max_pos_step`(f32) · `0x64..0x7F` `reserved[7]` |
| **`cord_imu_t`** | **128B** | `0x00` `stamp_mono_ns`(u64) · `0x08` `quat[4]`(f64, `[w,x,y,z]`) · `0x28` `gyro[3]`(f64) · `0x40` `accel[3]`(f64) · `0x58..0x6F` `update_seq,hal_session_id,sensor_id,status_flags,fault_code,temp_c` · `0x70` `mag[3]`(f32) · `0x7C` `reserved` |
| **`cord_ft_sensor_t`** | **128B** | `0x00` `stamp_mono_ns`(u64) · `0x08` `force[3]`(f64) · `0x20` `torque[3]`(f64) · `0x38` `hw_stamp_ns`(u64) · `0x40..0x57` `update_seq,hal_session_id,sensor_id,status_flags,fault_code,temp_c` · `0x58` `raw_bridge[6]`(f32) · `0x70` `reserved[4]` |
| **`cord_hand_state_t`** | **256B** | **仅限 6–16 轴手势型/固定自由度末端**（>16 轴或关节力控灵巧手统一走 `Actuator Group` `cord_joint_*`）：`0x00..0x3F` 头（`stamp_mono_ns`(u64), `update_seq,hal_session_id,control_epoch,hand_id,dof_count(1..16),status_flags,fault_code,vendor_error`(8×u32), `bus_voltage_v,max_temp_c`(2×f32), `reserved[4]`(16B)） · `0x40` `q[16]`(f32) · `0x80` `dq[16]`(f32) · `0xC0` `force[16]`(f32) |
| **`cord_hand_cmd_t`** | **256B** | `0x00..0x3F` 头（`stamp_mono_ns`(u64), `update_seq,hal_session_id,control_epoch,hand_id,dof_count,mode,cmd_flags,gesture_id,active_mask`(9×u32), `reserved[5]`(20B)） · `0x40` `q_des[16]`(f32) · `0x80` `vel_limit[16]`(f32) · `0xC0` `force_limit[16]`(f32) |
| **`cord_power_state_t`** | **256B** | **专管电源板母线/电源轨/急停源（精确 256B 无溢出）**：`0x00` `stamp_mono_ns`(u64) · `0x08..0x13` `bus_v,bus_i,bus_w`(3×f32) · `0x14..0x37` 9×`u32`(`update_seq,hal_session_id,board_id,status_flags,fault_code,rail_enable_mask,rail_known_mask,rail_fault_mask,estop_source_mask`) · `0x38..0x3F` 4×`u16`(`rail_count,temp_count,fan_rpm_0,fan_rpm_1`) · `0x40..0x9F` `rail_v[8]/rail_i[8]/temp_c[8]`(f32) · `0xA0..0xFF` `reserved[24]` |
| **`cord_battery_state_t`** | **128B** | **单块电池包 BMS 明细**：`0x00` `stamp_mono_ns`(u64) · `0x08..0x37` 12×`float`(`pack_v,pack_i,pack_w,soc_pct,soh_pct,rem_wh,full_wh,cell_min_v,cell_max_v,temp_min_c,temp_max_c,mos_temp_c`) · `0x38..0x5F` `update_seq,hal_session_id,battery_id,presence_state,status_flags,fault_code,cycle_count,cell_count,bms_uptime_s,rx_age_us` · `0x60..0x7F` `reserved[8]` |
| **`cord_io_bank_t`** | **128B** | **通用数字/模拟 IO 组（继电器/吸盘/气泵/灯带/风扇/非力控夹爪，消除小外设 ABI 膨胀）**：`0x00` `stamp_mono_ns`(u64) · `0x08` `digital_bits`(u64，64 路 DI/DO 位图) · `0x10` `digital_valid_mask`(u64) · `0x18..0x2B` 5×`u32`(`update_seq,hal_session_id,bank_id,status_flags,fault_code`) · `0x2C..0x2F` 2×`u16`(`digital_count,analog_count`) · `0x30..0x6F` `analog[16]`(f32，16 路 AI/AO) · `0x70..0x7F` `reserved[4]` |
| **`cord_twist_cmd_t`** | **128B** | **高层底盘/行走速度意图（`double` 精度，单位 `m/s`、`rad/s`）**：`0x00` `stamp_mono_ns`(u64) · `0x08` `linear_mps[3]`(f64) · `0x20` `angular_rad_s[3]`(f64) · `0x38..0x5F` `update_seq,hal_session_id,control_epoch,source_id,priority,cmd_flags,timeout_ms,frame_id_hash_lo,frame_id_hash_hi,reserved0` · `0x60..0x7F` `reserved[8]` |
| **`cord_action_chunk_hdr_t`** | **128B + 步数组** | **高层策略轨迹块**：`0x00` `stamp_mono_ns`(u64) · `0x08` `target_start_mono_ns`(u64，同机可选) · `0x10..0x43` 13×`u32`(`update_seq,hal_session_id,control_epoch,source_id,horizon_len,max_horizon,dof_count,step_dt_us,step_format(1=q_f32,2=q_dq_f32),step_stride_bytes,cmd_flags,start_offset_us,ref_state_seq`，其中 `start_offset_us` 为跨板相对起播偏移，收端叠加本机 `rx_mono_ns` 换算) · `0x44..0x7F` `reserved[15]`(60B)；紧跟 `+0x80` 为 `horizon_len` 个按 `align8` 对齐的 `float` 步记录；通道 `slot_count=1`、`slot_stride=align64(128 + max_horizon * step_stride)`，且 `(max_horizon, dof_count, step_format, step_stride)` 计入 `schema_hash` |
| **`cord_blob_hdr_t`** | **128B** | `0x00` `stamp_mono_ns`(u64) · `0x08` `hw_stamp_ns`(u64，硬件触发/PTP 时间戳，未知填 0) · `0x10..0x43` 13×`u32`(`frame_seq,hal_session_id,payload_bytes,payload_crc32c,media_kind,format,width,height,stride_bytes,sensor_id,flags,frame_id_hash_lo,frame_id_hash_hi`) · `0x44..0x7F` `reserved[15]`(60B)；紧跟 `+0x80` 为 `align64` 载荷字节流（整槽首地址 `align4096`） |

### 4.5 核心模式枚举与状态/指令位图常量（永久编号，同步登记 `base/contracts/abi_slots.json`）

| 类别 | 常量值（`uint32_t`，不进结构体裸 `enum`） |
| :--- | :--- |
| **`CORD_ACT_MODE_*`**（`mode`/`mode_actual`） | `0=DISABLE`, `1=CSP`（位置）, `2=CSV`（速度）, `3=CST`（力矩）, `4=MIT`（阻抗/混合）, `5=HOLD`（内部悬停） |
| **`CORD_FSM_*`**（`hal_fsm_state`） | `0=INIT`, `1=DISABLED`, `2=HOLDING`, `3=RUN`, `4=FAULT`, `5=ESTOP` |
| **`CORD_SAFETY_F_*`**（`proxy_flags` / `cord_safety_opts_t.flags`） | `proxy_flags`: `BIT0=CORD_SAFETY_F_PROXY_STALE`；`opts.flags`: `BIT0=CORD_SAFETY_F_WRITER_GLOBAL`, `BIT1=CORD_SAFETY_F_WRITER_DOMAIN`, `BIT2=CORD_SAFETY_F_WRITER_PROXY`, `BIT3=CORD_SAFETY_F_IC_SHM` |
| **`CORD_DOM_F_*`**（`cord_domain_slot_t.domain_flags`） | `BIT0=ONLINE`（域已启动并开始打心跳）, `BIT1=CMD_INHIBIT`（禁止本域消费指令，不触发他域急停）, `BIT2=FAULT_ACTIVE`（可恢复故障联锁）, `BIT3=ESTOP_ASSERTED`（终态急停联锁） |
| **`CORD_JSTATE_F_*`**（`cord_joint_state_t.state_flags`） | `BIT0=ONLINE`, `BIT1=ENABLED`, `BIT2=CALIBRATED`, `BIT3=FAULT`, `BIT4=TRIPPED`, `BIT5=WKC_INVALID`, `BIT6=FK_INVALID`, `BIT7=BYPASS_MODE`, `BIT8=SPARSE_SLOT` |
| **`CORD_JCMD_F_*`**（`cord_joint_cmd_t.cmd_flags`） | `BIT0=VALID`, `BIT1=HOLD_CURRENT`, `BIT2=BYPASS_TARGET`, `BIT3=USE_VEL_FF`, `BIT4=USE_TAU_FF` |
| **`CORD_SENSOR_F_*`**（IMU/FT/Power/Battery/IO `status_flags`） | `BIT0=ONLINE`, `BIT1=VALID`, `BIT2=STALE`, `BIT3=FAULT`, `BIT4=CALIBRATED`, `BIT5=REMOVABLE_ABSENT` |

### 4.6 12 个公开控制结构体 + 值对象冻结规范（全部带 `struct_size` + 尾部 `reserved[]`，登记 `base/contracts/abi_slots.json`）

所有跨 `libcord.so` 边界传递的选项、信息与快照结构体**首字段强制 `uint32_t struct_size`**（选项结构配 `CORD_*_OPTS_INIT`，输出结构配 `CORD_*_INIT`，调用方填 `struct_size = sizeof(...)` 或库按首字段截断写入），彻底杜绝后续扩容踩爆旧二进制栈内存：

| 结构体 | 尺寸 | 核心字段摘要（全部 `offset % 8 == 0`、零隐式填充） |
| :--- | ---: | :--- |
| **`cord_safety_opts_t`** | **64B** | `struct_size`, `flags`（`CORD_SAFETY_F_WRITER_GLOBAL` / `WRITER_DOMAIN` / `WRITER_PROXY` / `IC_SHM`）, `domain_id`, `active_domain_mask`, `global_critical_mask`, `estop_only_mask`, `layout_hash`(u64), `ic_layout_hash`(u64), `ic_base_addr`(u64), `ic_region_bytes`, `reserved[3]` |
| **`cord_safety_info_t`** | **64B** | `struct_size`, `abi_version`, `max_domains`, `active_domain_mask`, `global_critical_mask`, `estop_only_mask`, `shm_instance_id`, `_pad0`, `layout_hash`(u64), `ic_layout_hash`(u64), `reserved[4]` |
| **`cord_global_safety_t`** | **64B** | `struct_size`, `flags`, `global_session_id`, `global_estop_latch`, `estop_source_mask`, `proxy_flags`, `state_revision`, `_pad0`, `proxy_rx_mono_ns`(u64), `reserved[6]` |
| **`cord_domain_safety_t`** | **64B** | `struct_size`, `flags`, `domain_session_id`, `active_epoch`, `domain_fsm_state`, `domain_flags`, `fault_scope`, `fault_summary_bits`, `heartbeat`, `heartbeat_timeout_ms`, `last_update_mono_ns`(u64，需移至 `0x28` 与域槽一致), `domain_revision`, `reserved[3]`（注：共 `10×u32=40B` 后接 `u64` 恰为 `0x28`，再 `domain_revision(4)+reserved[3](12)=16B`，精确 `64B`） |
| **`cord_safety_snapshot_t`** | **896B** | **头部 32B（`8×u32`）**：`struct_size`, `cl1_valid`, `slot_valid_mask`, `slot_busy_mask`, `_pad0`, `_reserved_hdr[3]` + `cord_global_safety_t global`(64B) + `cord_domain_safety_t domains[12]`(768B) + `reserved_tail[8]`(32B) = 精确 `896B` |
| **`cord_chan_opts_t`** | **64B** | `struct_size`, `flags`（`CORD_CHAN_F_CREATE_READER_OWNED` / `OPEN_WRITER` / `RT_NO_SYSCALL` / `HAS_FUTEX` / `IC_SHM`）, `slot_stride_bytes`, `slot_count`, `ring_depth`, `_pad0`, `expected_schema_hash`(u64，0=不校验), `layout_hash`(u64), `ic_layout_hash`(u64), `ic_base_addr`(u64), `ic_region_bytes`, `reserved[1]` |
| **`cord_chan_info_t`** | **128B** | `struct_size`, `abi_version`, `kind`, `compat_flags`, `incompat_flags`, `shm_instance_id`, `slot_stride_bytes`, `slot_count`, `ring_depth`, `total_size_bytes`, `layout_hash`(u64), `schema_hash`(u64), `name[48]`, `reserved[6]` |
| **`cord_blob_opts_t`** | **64B** | `struct_size`, `flags`（`CORD_BLOB_F_HAS_FUTEX`）, `slot_bytes`（含 128B 头，自动按 `align4096` 向上对齐）, `ring_depth`, `max_readers`, `lease_timeout_ms`, `expected_schema_hash`(u64), `layout_hash`(u64), `reserved[6]` |
| **`cord_blob_info_t`** | **128B** | `struct_size`, `abi_version`, `shm_instance_id`, `slot_bytes`, `ring_depth`, `max_readers`, `lease_timeout_ms`, `total_size_bytes`, `layout_hash`(u64), `schema_hash`(u64), `name[48]`, `reserved[8]` |
| **`cord_svc_opts_t`** | **64B** | `struct_size`, `flags`（`CORD_SVC_F_IC_SHM` / `CORD_SVC_F_EMERGENCY_SLOT`）, `max_payload_bytes`, `_pad0`, `expected_schema_hash`(u64), `layout_hash`(u64), `ic_layout_hash`(u64), `ic_base_addr`(u64), `ic_region_bytes`, `reserved[3]` |
| **`cord_svc_info_t`** | **128B** | `struct_size`, `abi_version`, `shm_instance_id`, `max_payload_bytes`, `slot_count`, `total_size_bytes`, `layout_hash`(u64), `schema_hash`(u64), `name[48]`, `reserved[10]` |
| **`cord_svc_token_t`** | **32B** | `struct_size`, `slot_idx`, `call_id`, `req_seq`, `client_pid`, **`timeout_ms`**（供 `cord-linkd` 无损透传跨板超时）, `reserved[2]`（豁免 64B 倍数） |
| **`cord_blob_lease_t`** | **64B** | `struct_size`, `shm_instance_id`, `slot_idx`, `gen`, `payload_offset_bytes`, `payload_bytes`, `reserved[10]`（纯整数元数据，零裸指针） |
| **`cord_cursor_t`** | **32B** | `last_seq`, `initialized`, `reserved[6]`（豁免 64B 倍数；`reserved[0]` 内部承载所属 `shm_instance_id`，零 ABI 变更） |

---

## 5. 三大并发协议（`SNAPSHOT_RING` / `BLOB_POOL` / `SVC_RING`）

### 5.1 `CORD_CH_SNAPSHOT_RING`（单步确定性写入 + 无锁多读者，严格无 RMW）
- **原子重启与常驻下行双模式（显式角色标志防锁死与孤儿写者）**：
  - 上行通道（`StatePDI` 等）重启时：新写者拿 `F_OFD_SETLK` 字节 0 独占锁后，先写 `old->superseded = 1`（安全页重启先写 `old->global_estop_latch = 1` + `old->superseded = 1`），再创建临时文件全零初始化 + 写非零 `shm_instance_id` → `rename()` 原子发布；
  - 下行常驻通道（`AppCmdPDI` 等）：HAL Domain 使用 **`CORD_CHAN_F_CREATE_READER_OWNED`** 预创建（初始化完释放字节 0 锁并转为只读映射；仅在 HAL 重启重建前先写 `old->superseded = 1` 再 `rename`）；上层写者用 **`CORD_CHAN_F_OPEN_WRITER`** 打开以抢占字节 0 独占写锁并递增 `writer_session_id`；`cord_chan_open(..., NULL)` 默认严格 `PROT_READ` 只读（不抢写锁）。**每次 `cord_chan_write()` / `read_*()` 入口先查 `hdr->superseded != 0`，非零立返 `CORD_ERR_SESSION_CHANGED`** 触发调用方重开新 inode，根除重启后孤儿空写。
- **发布序（仅允许经 `cord_chan_write` 单步完成）**：检 `superseded == 0` → `slot_hdr.seqlock` 置奇 → `barrier_store` → 写 `slot_hdr` 元数据与 **`cord_pdi_copy_words32()`** 拷负载（前 `len & ~3u` 字节按 32 位字搬运，末尾 `1..3` 字节在本地 `uint32_t` 寄存器中拼装/拆包，既保证对 `ic_shm` 恒 32 位对齐访问又对用户缓冲严格 0 字节越界）→ `barrier_store` → `slot_hdr.seqlock` 置偶（跳过 0）→ `barrier_store` → 写 `latest_idx` → `barrier_store` → 写 `write_seq` 与 `writer_heartbeat`；仅当未设 `RT_NO_SYSCALL` 且启 `HAS_FUTEX` 时写 `wake_word` 并 `futex_wake_all`。
- **读取（`read_latest` & `read_next`）**：
  - 无竞争首拍零时钟读取开销；遇奇态或 `s1 != s2` 时退避 `cord_cpu_relax()`，严格 **`10 µs` 有界时间上限**（超限返回 `CORD_ERR_BUSY`，绝不无限自旋锁死实时核）；
  - `read_next(&cursor, &missed)` 保留 `safe_window = N - 2` 写者余量，精确累加套圈掉帧 `*missed`；`cursor->reserved[0]` 携带 `shm_instance_id`，若与当前句柄实例不一致（非 0 且不等）则自动重置游标并从最新帧重新同步，避免 SHM 重建后旧游标静默跳过前 N 帧；
  - 对置了 `RT_NO_SYSCALL` 或 `IC_SHM` 的通道调用 `cord_chan_wait()` 立即返回 `CORD_ERR_UNSUPPORTED`。

### 5.2 `CORD_CH_BLOB_POOL`（仅 `local_shm` 大包双向真零拷贝，跨线程句柄安全）
- **使用范围、布局与重启协议**：`BLOB_POOL` 仅用于同机 `local_shm`（不进 `ic_shm`）；池槽数满足 **`sum(max_inflight_per_reader) + 2 <= ring_depth <= 64`**；每槽步长 `slot_stride_bytes = align4096(slot_bytes)`（整槽首地址页对齐，`slot_cap_bytes = slot_stride_bytes - 128`，槽内 `[+0x00..+0x7F]` 存 `128B` `cord_blob_hdr_t`、`[+0x80..]` 存载荷）。写者重启重建时按与 `SNAPSHOT_RING` 相同的 `old->superseded = 1 → tmp 初始化 → rename()` 发布；全部读者 API（`acquire_*` / `view` / `wait`）入口检 `superseded != 0` 返 `CORD_ERR_SESSION_CHANGED`。
- **锁文件与读者槽分配**：字节 `0` 为写者独占锁；字节 `1..max_readers` 为各读者行 `r` 的 `F_OFD_SETLK` 锁——`cord_blob_open()` 顺序探测字节 `1..max_readers` 取首个可非阻塞锁定的行号 `r`，清空 `row[r].pinned_mask = 0` 并递增 `reader_epoch` 后绑定句柄（读者 `SIGKILL` 后内核毫秒级解锁，池满无空槽返 `CORD_ERR_BUSY`）。
- **写端事务、完整 `gen` 奇偶状态机与驱逐规则**：
  - **选槽与回收（zero-tear 铁律：活跃租约绝不强行回收）**：跳过 `latest_idx`，优先选 `FREE` 或未被健康读者 `pinned_mask` 命中的槽；若选已发布槽，先写 `slot_meta.gen` 递增变奇（跳过 0）→ `slot_meta.state = RECLAIMING` → **`barrier_local_full()`** → 复扫全部 `row[0..R-1]`：**死读者进程由写者通过 `F_OFD_GETLK` 抢锁 + `reader_epoch` 校验立刻回收槽位**（写者尝试对读者行锁字节 `1+r` 抢锁成功即判定该读者已死，递增 `reader_epoch` 并清零其残留 `pinned_mask`）；`lease_timeout_ms` 仅用于超时告警诊断，**绝不作为驱逐活跃租约的依据**；若撞上任何存活读者（无论租约时长），则无损回退 `slot_meta.gen` 递增变偶 → `state = PUBLISHED` 后换下一槽；**若所有非最新槽均被活读者钉住，写者 `cord_blob_begin_write()` 直接返回 `CORD_ERR_POOL_EXHAUSTED`（丢当前新帧，绝不覆写正在读取的槽位）**。
  - **写入与提交**：`cord_blob_begin_write()` 置 `state = WRITING`（保持 `gen` 为奇）返回原地写指针与 `out_cap_bytes = slot_cap_bytes`；采集出错必调 `cord_blob_abort_write()` 还原为 `FREE` 防池耗尽；`cord_blob_commit_write(h, payload_bytes, flags)` 强校验 `payload_bytes <= slot_cap_bytes`，写定 `payload_bytes`/`frame_seq`/`flags` 后严格按序执行：**`slot_meta.gen` 递增变偶（跳 0）→ `slot_meta.state = PUBLISHED` → `barrier_local_store()` → 更新 `CL1.latest_idx` → `barrier_local_store()` → 更新 `CL1.write_seq` / `writer_heartbeat` → 若启 `HAS_FUTEX` 写 `CL1.wake_word = write_seq` 并 `futex_wake_all()`**。
- **跨线程句柄安全 + `cord_blob_view()` 复检防撕裂**：
  - **进程内私有锁**：`cord_blob_t`（`1024B`，非 RT 专用）内部维护进程私有 `pthread_mutex_t`（仅保护本句柄的 `local_refcnt[64]`、`local_gen[64]`、`active_leases` 与对 `row[r]` 的发布，绝不跨进程共享）；
  - **读者 `acquire_latest()` / `acquire_next()` 与零拷贝视图 `cord_blob_view()`**：
    - **`acquire_latest()`** 持句柄私有锁读取 `latest_idx`；
    - **`acquire_next()` 必须采用非取模扫描算法**（因写者跳过被钉住的槽，`frame_seq` 与槽下标无取模关系）：入口先清零 `*out_missed`，并校验 `cursor->reserved[0]` 中 `shm_instance_id`（非 0 且不匹配当前实例时重置 `initialized/last_seq` 重新同步最新帧）；持句柄私有锁后，① 若 `cur->initialized == 0`，选当前 `latest_idx`（`*out_missed = 0`；空池立返 `CORD_ERR_AGAIN`）；② 若 `cur->initialized != 0`，线性扫描 `slot_meta[0..ring_depth-1]`（`<= 64`），筛选 `state == PUBLISHED`、`gen` 为偶且 `(int32_t)(frame_seq - cur->last_seq) > 0` 的槽中 **`frame_seq` 最小**者，无则立返 **`CORD_ERR_AGAIN`**；③ 对目标槽执行 Dekker 钉住与复查，成功后若 `initialized != 0` 累加 `*out_missed += (uint32_t)(target_seq - cur->last_seq - 1)`，更新 `cur->last_seq` 与 `cur->initialized = 1`；
    - 拿到不透明 `cord_blob_lease_t`（`64B`，纯整数元数据）后，业务调用 **`cord_blob_view(h, &lease, &hdr, &payload, &bytes)`**——函数内强校验 **`lease->shm_instance_id == h->shm_instance_id` 且 `slot_meta[s].state == PUBLISHED && slot_meta[s].gen == lease->gen`**（若已被驱逐立即返 **`CORD_ERR_LEASE_EVICTED`**，拒绝返回被覆盖的新帧指针），再基于 `h->map_base` 返回只读指针；消费方在读完载荷后调 `cord_blob_release()` 再次核验 `gen` 确认整帧零撕裂；
    - 若 `local_refcnt[s] > 0 && local_gen[s] == g`：直接 `local_refcnt[s]++`、`active_leases++` 复用已钉住槽；否则按序 **`row[r].lease_start_ms[s] = now_ms32` → `barrier_local_store()` → `row[r].pinned_mask |= (1ULL << s)` → `barrier_local_full()` → 复查 `state == PUBLISHED && gen == g`**，失败回滚重试；
  - **读者 `release()`（防跨线程 ABA + 防提前 `munmap`）**：先 `barrier_local_load()` 确保业务读完 → 持句柄私有锁 → 首检 `lease->gen != h->local_gen[s]`（不等则仅减 `active_leases` 并返 `CORD_ERR_LEASE_EVICTED`，不动 `local_refcnt[s]` 与 `pinned_mask`）；相等则递减 `active_leases` 与 `local_refcnt[s]`，归 `0` 后清 `row[r].pinned_mask &= ~(1ULL << s)`（若 `slot_meta[s].gen != lease->gen` 仍返 `CORD_ERR_LEASE_EVICTED`）；`cord_blob_close()` 若 `active_leases > 0` 立返 **`CORD_ERR_ACTIVE_LEASES`**。

### 5.3 `CORD_CH_SVC_RING`（单环多路复用 8 槽无锁控制面 RPC，槽 0 专留安全急停，严格无 RMW）
- **一进程一控制环与急停专用槽**：主 `cord-hald` 独占 **`cord/sys/control/rpc`**，独立 `cord-periphd` 独占 **`cord/sys/periph/rpc`**，独立进程域独占 **`cord/sys/hal_<domain>/rpc`**，各路径登记在 `/run/cord/manifest.d/<producer>.json`；**8 槽中固定保留槽 `0` 为安全降级专用槽**（仅 `CORD_SVC_F_EMERGENCY_SLOT` 急停/失能调用抢占），常规控制/标定/SDO RPC 仅竞争槽 `1..7`（7 槽全满立返 `CORD_ERR_BUSY`），确保 7 个慢请求在途时本机/跨板急停永远瞬间拿到槽位。
- **抢槽与活体检测**：锁文件字节 `0` 为急停专用槽锁，字节 `1..7` 为常规客户端槽锁，字节 `8` 为唯一服务端活体锁；`ic_shm` 侧由 Linux 本机锁 `/run/cord/locks/ic_svc.<category>.<instance>.<endpoint>.lock` 字节 `0..7` 仲裁。
- **完整双半区状态机（置位、超时取消与死亡清槽）**：
  - **单句柄并发契约**：同一个 `cord_svc_t` 句柄同一时刻仅允许一个在途 `cord_svc_call()`；内部以 `in_flight` 标志检测单线程重入/同句柄并发调用，重入的第二个调用立即返回 `CORD_ERR_BUSY`（不触碰共享槽状态）。
  - **客户端提交**：抢到槽锁 `s` 后须满足 `srv_busy == 0 && (req_seq 为奇 || req_seq == resp_seq)` 才可复用；写 `req_seq` 变奇 → `barrier_store` → 写 `call_id`/`req_bytes`/`client_pid`/`timeout_ms` + 提交时间戳 `req_ts_mono_ns` + `cord_pdi_copy_words32()` 拷请求 → `barrier_store` → 写 `req_seq` 变偶提交（`commit_seq`）→ `futex_wake`；
  - **服务端接单与清槽**：`cord_svc_poll_req()` **始终优先轮询槽 `0`**（安全急停直通插队），再扫描普通槽 `1..7`（Linux 5.16+ `futex_waitv`，旧内核降级 500µs）；对普通槽在全部待处理槽（`req_seq` 为偶且 `req_seq != resp_seq` 且 `srv_busy == 0`）中选择 **`req_ts_mono_ns` 最小（最早提交）** 的槽接单，实现普通槽先进先出。接单时**先写 `srv_busy = 1` + `barrier_full`（ARM64 store-load 全屏障）**，再复核 `req_seq` 未变、然后 `cord_pdi_copy_words32()` 拷出请求到私有缓冲并返回 `cord_svc_token_t`；**硬契约**：每条成功取出的 `token` 必须配对调用 `cord_svc_reply()`（按 `写响应 → barrier_store → 写 resp_call_id/resp_seq=commit_seq → barrier_store → 清 srv_busy=0` 释放槽位）；
  - **客户端超时与服务端死亡恢复**：客户端等待期间每 50ms 复查 `hdr->superseded != 0`（命中立返 `CORD_ERR_SESSION_CHANGED`）与字节 8 服务端活体锁（服务端已死立返 `CORD_ERR_PEER_DEAD`；服务端重启创建新 inode 自动清空全部 8 槽及残留 `srv_busy`）；客户端单次 `timeout_ms` 超时退出时仍在持槽锁期间，经 `barrier_load` 检查 `srv_busy`：**若 `srv_busy == 0`（服务端尚未接单），主动把该槽 `req_seq` 写为奇数（取消位）再 `barrier_store` 后释放槽锁**，阻断旧超时请求（如延迟的 `enable`）被服务端后续误执行；若 `srv_busy != 0`（服务端已接单）则保持原语义不改 `req_seq`，由服务端写完配对 `reply` 清 `srv_busy=0` 后恢复槽位，后续客户端靠唯一 `call_id` 免疫旧响应串包。

---

## 6. `ic_shm` 跨核共享区布局、开发验证板对接与三端屏障实现

```text
<IC_SHM_BASE> + 0x0000..0x003F   64B    前置共享区头（如 cord-firmware struct ic_region_hdr: 'ICBG', host_generation）
<IC_SHM_BASE> + 0x0040..0x0FFF   4032B  页对齐隔离保留区
<IC_SHM_BASE> + 0x1000..0x1FFF   4096B  cord_ic_dir_t 跨核通道目录 (+4096B MMU 页对齐)
<IC_SHM_BASE> + 0x2000..0x23FF   1024B  cord/sys/safety/state (多域全局安全页 cord_safety_page_t)
<IC_SHM_BASE> + 0x2400..         StatePDI (N=16) + AppCmdPDI (N=16) + IMU/Hand/Power + 单环 SvcRing (8槽×双4KB)
```

- **物理载体与芯片无关性**：
  - `ic_shm` 泛指面向**车规级异构域控（大核 Linux + RTOS 实时核，如 R52/M7）**的跨核 Non-Cacheable 共享内存区（默认 `CONFIG_CORD_IC_SHM=n`，全 Linux 机器不编译也不映射）。
  - **本地低成本验证板举例（`frdm-imx95`，仅作机制验证，非量产选型）**：`frdm-imx95` 实板已验证的跨核共享窗为 `cord-bsp` / `cord-firmware` 预留的 **DDR 29 MiB `region @ 0x8830_0000`**（`FW_SHM_ADDR=0x88300000, SIZE=0x1D00000`）；其他车规 SoC 可直接注入片上 SRAM/OCRAM 或预留 DDR 基址。
  - **数据面、紧急旁路与掉线重连互补分工**（借鉴 Zephyr `ipc_service`）：高频 1kHz `StatePDI`/`AppCmdPDI` 与 `cord/sys/safety/state` 走 `ic_shm` 零拷贝共享区（突破 OpenAMP 480B 单帧上限）；预留独立的 **`send_critical` 硬件门铃紧急急停旁路**（绕过常规队列满与流控，确保跨核 `ESTOP` 在 1 拍内送达）；对端实时核复位或掉线触发 **`unbound` 语义**时，本端立即置对应 Domain 槽离线联锁并作废旧 `domain_session_id`，待对端重新握手 `bound` 后切入新纪元。
- **典型 32 轴人形跨核 `ic_shm` 静态预算参考**：保留+目录 `8KB` + 多域安全页 **`1KB`** + `StatePDI`（`N=16`, 32 轴×128B+64B 头 ≈ `65KB`）+ `AppCmdPDI`（`N=16` ≈ `65KB`）+ `IMU/Hand/Power/Battery/IO`（≈ `18KB`）+ 单环 `cord/sys/control/rpc`（8×(128B+8KB) ≈ `66KB`）= **总计 ≈ `223KB`**（在小 SRAM 实时核下可缩 `N=8` 至 `~158KB`，在大 DDR 共享窗下充裕百倍）。
- **基址不进冻结 ABI 与 Linux 自动寻址契约**：Linux 侧开启 `CONFIG_CORD_IC_SHM=y` 时，统一约定标准内核字符设备节点 **`/dev/cord_ic_shm0`**（支持环境变量 `CORD_IC_SHM_DEV` 覆盖），由 BSP 驱动直接从 Linux Device Tree 读取预留物理基址与窗口长度并提供 `pgprot_writecombine` `mmap`——使 `open(h, name, NULL)` 在 `/run/cord/shm/` 遇 `ENOENT` 时可零 JSON 依赖自动回退打开 `/dev/cord_ic_shm0` 扫 `+0x1000` 跨核目录完成映射；`opts_t.ic_base_addr` / `ic_region_bytes` 限定用于裸机/RTOS 侧或非标准测试映射覆盖；唯一不变的硬契约是 **前 4096B 严格保留隔离 64B `ic_region_hdr`**。
- **三端屏障显式区分 `local` 与 `ic`**：
  - **x86_64**：`local_{load,store}` 用编译器屏障、`local_full` 用 `mfence`；`ic_*` 用 `lfence/sfence/mfence`；
  - **ARM64 Linux**：`local_{load,store,full}` 用 `dmb ishld` / `dmb ishst` / `dmb ish`；**`ic_load` 用 `dmb sy`，`ic_store` 用 `dsb st`（`ic_store`），`ic_full` 用 `dsb sy`（`ic_full`）**（`pgprot_writecombine` 发布屏障必须用 `dsb st`/`dsb sy` 刷出写合并缓冲并跨 NoC 可见，`dmb sy` 不足以保证 WC 缓冲落盘）；ARM64 交叉编译必须配合 **`-mno-outline-atomics`**，并用 `objdump` 全量审计产物零 LL/SC 与 LSE（含 `casal`/`ldaddal`/`stadd*`/`ldaxrb`）RMW 指令及 `__aarch64_*` 辅助符号；
  - **Cortex-M7 Zephyr**：统一 `__DMB()`（`dmb sy`）；负载拷贝统一走 `cord_pdi_copy_words32()`（禁止 `-O2` 普通 `memcpy` UB，M7 特化允许 4–8 字 `LDMIA/STMIA` 突发搬运）。
- **M4 跨核硬前提**：Linux 侧对 `<IC_SHM_BASE> + 0x1000` 起使用 `pgprot_writecombine()`（Normal Non-Cacheable）；M7 侧若未来开启 `CONFIG_DCACHE=y`，必须经 MPU 将 `<IC_SHM_BASE>` 窗口配为 Non-Cacheable；同时在 `cord-firmware` 收紧或关闭 `ic_region_selftest()`（防 M7 启动写 `0xA5A50000` 踩毁 `+4096B` 数据区）并关闭扩窗后 AP 复位重连 P5 阻塞项。

---

## 7. M1 必须通过的 8 项核心单测与故障注入矩阵

| # | 测试名 | 验收判据 |
| :---: | :--- | :--- |
| 1 | `abi_layout_static_assert` | 全结构体（含 `cord_shm_hdr_t`、`cord_safety_page_t`、5 个内部控制头、12 个公开控制结构体、2 个值对象、全部设备 POD、7 类栈句柄）的 `sizeof`/`offsetof`/`CORD_ALIGNOF` 在 C11/C++20 + `-Wpadded -Werror` 下 100% 通过，与 `base/contracts/abi_slots.json` 一致 |
| 2 | `snapshot_multi_reader_tear` | 1kHz 写 + 1kHz 读 + 200Hz 慢读者人为 `sleep 5ms`，连续 10 万帧 0 静默撕裂，掉帧计数 `*missed` 精确 |
| 3 | `snapshot_sigkill_and_restart` | `SIGKILL` 写者停在写入奇态，读端 ≤10µs 返回 `BUSY` 无死锁；上行/常驻 `AppCmdPDI` HAL 重启写 `superseded=1` 后旧写者立返 `SESSION_CHANGED`；`SIGKILL` `local` 域停在 `Slot[1].seqlock` 奇态时 `global` 域 `cord_safety_read()` 仍无阻断读出 `CL1` 且置位 `slot_busy_mask` |
| 4 | `single_writer_ofd_lock` | 双进程同写 `StatePDI`/`AppCmdPDI` 或安全页同一槽，第二进程立返 `CORD_ERR_BUSY`；`open(..., NULL)` 严格 `PROT_READ`；第一进程崩溃后 0ms 可接管 |
| 5 | `blob_pool_dekker_multi_lease` | 30Hz 4MB 多读者多槽在途 + **跨线程 `acquire_latest`/`acquire_next`/`cord_blob_view`/`release`/`wait`** + **槽位换代后 `cord_blob_view()` 与 `release()` 均报 `LEASE_EVICTED` 不误清新租约（ABA 回归）** 并发 0 撕裂（TSan 通过）；**zero-tear：所有非最新槽被活读者钉住时 `begin_write()` 返 `POOL_EXHAUSTED` 且不覆写读取中槽位；死读者由写者 `F_OFD_GETLK` 抢锁 + `reader_epoch` 校验回收；`lease_timeout_ms` 超时仅告警不驱逐**；`abort_write` 0 槽泄漏；活跃租约未放时 `close()` 返 `ACTIVE_LEASES` |
| 6 | `svc_ring_concurrent_and_kill` | 16 客户端抢槽 `1..7` 并发 10000 次非 4B 对齐 JSON RPC 全通过（ASan 零越界）；**7 慢请求占满常规槽时第 8 个 `CORD_SVC_F_EMERGENCY_SLOT` 急停 RPC 走槽 `0` 立即送达**；客户端超时 + 慢服务端晚到 0 串包；强杀服务端 ≤100ms 返 `PEER_DEAD`；服务端 10ms 快速重启旧客户端立返 `SESSION_CHANGED` |
| 7 | `copy32_arm64_barrier_audit` | `-O2` 并发压测 0 撕裂，ARM64 交叉产物 `objdump` 确认 `dmb ish*`、`dmb sy`（`ic_load`）、`dsb st`（`ic_store`）、`dsb sy`（`ic_full`）落位；`RT_NO_SYSCALL` 调 `wait` 立返 `UNSUPPORTED` |
| 8 | `ic_shm_offset_and_no_rmw` | 条件门禁（`CONFIG_CORD_IC_SHM=y` 时必跑）：模拟实时核共享区偏移 `+4096B` 保护前 64B `ic_region_hdr` 零改写，`+0x2000` `1024B` 多域安全页双核无 RMW 读写正确；加 `-mno-outline-atomics` 后 `objdump` + `nm -u` 核查零 LL/SC、LSE 指令（含 `casal`/`ldaddal`/`stadd*`/`ldaxrb`）及 `__aarch64_*` 辅助符号 |
