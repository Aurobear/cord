# `services/linkd/` · 跨板纯字节透传网桥（`cord-linkd`）

> 唯一职责：锁定 C11 + `zenoh-c` 跨板透传网桥 `cord-linkd` 的模块约束卡、96B 固定线协议头 `cord_wire_hdr_t`、12 域代理安全页断流保护、`manifest.d` 跨板同步、双车道防队头阻塞（HoL）、懒开联动与 Tokio 核隔离红线。
> 跨模块底座协议见 [libcord ABI 契约](../02-contracts/libcord-abi.md)；控制面信封与跨板急停规则见 [SafetyCage 与控制面契约](hal/safety-cage.md)。

## 代码入口（M3 落地锚点）

- 线协议头：`services/linkd/include/cord/wire.h`（纳入 `abi_slots.json` 与 `abidiff` 审计）
- 网桥核心：`services/linkd/src/`（双车道会话管理、`BLOB_POOL` 跨线程租约桥接、代理安全页同步）
- 压测验收：`tools/benchmarks/`（`S3_XBOARD_HOL`、`S4_XBOARD_RPC`）

## 模块约束卡

| 维度 | 强制约束 |
| :--- | :--- |
| **实现语言与编译档位** | 纯 C11 + `zenoh-c`；编译档位 **`non_rt_net`**（`-std=c11 -Wall -Wextra -Wconversion -Werror`），`cord_wire_hdr_t` 额外 `-Wpadded -Werror` |
| **允许依赖** | 仅 `libcord.so.[01]`、`libzenohc.so`、基础系统库（`libc`/`libpthread`/`librt`） |
| **严禁项** | 严禁链接 `libethercat`/`libfastdds`/`librclcpp`/`libmujoco`/`libpython`；严禁篡改导入指令内的 `hal_session_id`/`control_epoch`；跨板控制包严禁携带 `target_hal_session_id == 0` 通配符；Tokio 回调严禁执行 SHM 大拷贝或持长锁；退出时严禁先空等 `active_leases == 0` 再 `z_close()` |
| **线程与核归属** | 全部线程（含 `zenoh-c` 内部 Tokio worker）**严格锁死非隔离核 `housekeeping_cpus`**、`SCHED_OTHER`；`z_open()` 后扫描 `/proc/self/task/*/status`，任一线程落入 `isolated_cpus` 立即报错退出 |
| **必过门禁** | `check_link_purity.sh`（验证 `libzenohc.so` 物理隔离在此进程内且无构建机 RPATH）、ARM64 glibc 符号上限核验、`S3_XBOARD_HOL`（叠加 30Hz 256KB 后 `CTRL` P99 劣化 < 15%）、`S4_XBOARD_RPC` |

---

## 1. 跨板链路总览

```text
                       [非隔离核 · 外围工具与生态层（全栈纯 C/C++）]
  +---------------+    +----------------+    +---------------+    +---------------+
  |   cordctl     |    |  cord-record   |    |   C++20 App   |    |  cord-ros2d   |
  | (CLI/编排)    |    |  (1kHz MCAP)   |    | (AI/感知/规控) |    |  (旁路 ROS2)  |
  +-------+-------+    +-------+--------+    +-------+-------+    +-------+-------+
          |                    |                     |                    |
          +--------------------+----------+----------+--------------------+
                                          |  唯一稳定 C ABI: libcord.so.0 (纯 C11)
                                          v
  +-------------------------------------------------------------------+
  |  local_shm (/run/cord/{shm,locks}/: SnapshotRing/BlobPool/Svc)    |
  +----------+------------------------------------------+-------------+
             | (RT 隔离核，零网络库)                      | (非隔离核)
             v                                          v
  +------------------------+                 +------------------------+
  |       cord-hald        |                 |       cord-linkd       |
  | SafetyCage + Backend   |                 | C11 + zenoh-c 纯字节桥  |
  +-----------+------------+                 | (CTRL / BULK 双车道)   |
              | 私有 SimPlantPDI SHM         +-----------+------------+
              v                                          | GbE / TSN
  +------------------------+                             v
  |        cord-simd       |                    [对端板卡 cord-linkd]
  | 串联MJCF: FK->step->IK |                    (Orin / Thor / 开发机)
  +------------------------+
```

---

## 2. 96B 固定线协议头 `cord_wire_hdr_t`（置入 Zenoh `attachment`）

```c
#define CORD_WIRE_MAGIC   0x44525743u /* "CWRD" little-endian (43 57 52 44) */
#define CORD_WIRE_VERSION 1u

typedef struct cord_wire_hdr_s {
    uint32_t magic;              /* [0x00..0x03] 0x44525743 ('C','W','R','D') */
    uint8_t  version;            /* [0x04]       = 1 */
    uint8_t  hop_count;          /* [0x05]       源端=0，每转发一跳+1 */
    uint16_t flags;              /* [0x06..0x07] CORD_WIRE_F_{POD,BLOB,CTRL_QOS,SVC_REQ,SVC_RESP,HAS_SAFETY} */
    uint32_t origin_node_id;     /* [0x08..0x0B] 源节点唯一非零 ID（防回声风暴） */
    uint32_t sender_session_id;  /* [0x0C..0x0F] 发端 cord-linkd 每次启动随机非零 ID（重启重置序号窗口） */
    uint32_t source_seq;         /* [0x10..0x13] 源端帧号（半空间有符号回绕差判乱序，绝不裸写收端 SHM） */
    uint32_t domain_id;          /* [0x14..0x17] 归属域 0..11（全局/非域通道填 0xFFFFFFFFu） */
    uint64_t schema_hash;        /* [0x18..0x1F] 64 位结构指纹 */
    uint64_t source_stamp_ns;    /* [0x20..0x27] 源端单调时间戳（元数据透传，禁止跨机相减判活） */
    uint32_t payload_bytes;      /* [0x28..0x2B] 紧随载荷字节数 */
    uint32_t payload_crc32c;     /* [0x2C..0x2F] 大包跨板强制启用 CRC32C（小包可选，0=关闭） */
    uint32_t hal_session_id;     /* [0x30..0x33] 透传对应域 domain_session_id 或全局 global_session_id */
    uint32_t active_epoch;       /* [0x34..0x37] 透传对应域当前控制纪元 */
    uint32_t rpc_timeout_ms;     /* [0x38..0x3B] SVC_REQ 透传客户端 timeout_ms（来自 cord_svc_token_t） */
    int32_t  rpc_status;         /* [0x3C..0x3F] SVC_RESP 透传服务端 cord_svc_reply status */
    uint32_t domain_fsm_state;   /* [0x40..0x43] 透传对应域 6 态 FSM 镜像 */
    uint32_t domain_flags;       /* [0x44..0x47] 透传 CORD_DOM_F_*（ONLINE/CMD_INHIBIT/FAULT_ACTIVE/ESTOP_ASSERTED） */
    uint32_t fault_summary_bits; /* [0x48..0x4B] 透传聚合故障位图 */
    uint32_t reserved[5];        /* [0x4C..0x5F] 20B 预留置 0 */
} cord_wire_hdr_t;               /* sizeof == 96, alignof == 8 */
```

- **跨板本地影子 SHM 托管协议（确保“单机切双板零改码”）**：
  - 在没有本地 `cord-hald` 的算力盒节点上，上层 App 依然以**完全相同的四级路径**调用 `cord_chan_open()` / `cord_blob_open()` / `cord_svc_open()`（`libcord` 不感知网络）；
  - **`cord-linkd` 启动时按 `deploy.yaml:linkd.routes` 与 `service_routes` 预创建并托管本地影子 SHM**（受 `INV-13` 显式授权）：
    - 对 `direction: import` 的远端上行状态/大包流（如 `cord/actuator/lower/state`、`cord/sensor/cam_head/color`）：`cord-linkd` 调用 `cord_chan_create()` / `cord_blob_create()` 持字节 `0` 写锁，收到远端包后写入本地 SHM（保留载荷内原始 `hal_session_id` 与 `control_epoch`）；
    - 对 `direction: export` 且本板无 HAL 消费的远端下行指令流（如算力盒 App 写的 `cord/actuator/lower/cmd`）：`cord-linkd` 以 **`CORD_CHAN_F_CREATE_READER_OWNED`** 预创建常驻本地影子 SHM（随后释放字节 `0` 写锁并只读监听），供算力盒 App 用标准 `CORD_CHAN_F_OPEN_WRITER` 抢锁写入（递增 `writer_session_id`）后再由 `cord-linkd` 透传至控制板；
    - 对 `service_routes` 中的远端控制服务：`cord-linkd` 在算力盒侧调用 `cord_svc_create()` 持字节 `8` 服务端锁做本地代理，收请求后按 `z_get` 转发至控制板；
  - `cord-linkd` 退出或重启重建影子 SHM 时，统一先置 `old->superseded = 1` 再 `rename()`，触发算力盒 App 自动重开；M3 必过验收项新增**“同一 App 二进制、同一四级通道名跨板读写 `cord/actuator/lower/{state,cmd}` 零改码闭环”**。
- **端到端纪元防重放与 12 域代理安全页断流保护铁律**：12 域完整安全快照直接经 `v1/<robot_id>/cord/sys/safety/state` 的主载荷定时/事件镜像传输（不把 12 域硬塞进 96B 线头）；普通数据包带 `CORD_WIRE_F_HAS_SAFETY` 时按 `domain_id` 仅作对应域摘要快报。接收端（算力盒）`cord-linkd` 使用单一句柄以 **`CORD_SAFETY_F_WRITER_PROXY`**（原子抢占锁文件字节 `0..12`）创建或打开本地代理 `1024B` 安全页 **`cord/sys/safety/state`**，并统一经 **`cord_safety_write_global()` / `cord_safety_write_domain()`** 写入 `CL1` 与全部 `Slot[0..11]`（更新 `CL1.proxy_rx_mono_ns` 并清 `CORD_SAFETY_F_PROXY_STALE`；遇 `CORD_ERR_SESSION_CHANGED` 重开新 inode）；**代理写安全页遵循只叠加不清空 `global_estop_latch` 原则**：仅允许 `|=` 叠加置位锁存，严禁清零或覆盖本机已有锁存；一旦检测到远端控制板安全心跳超时，收端 `cord-linkd` 只置位 `CL1.proxy_flags |= CORD_SAFETY_F_PROXY_STALE`（绝不手写覆盖 `CL1.global_estop_latch` 以防重连后自锁），算力盒安全联锁检查 `CORD_SAFETY_F_PROXY_STALE` 立即阻断发控；重连后先刷新远端最新 `global_session_id` / `domain_session_id` 与 `active_epoch` 再清除 `CORD_SAFETY_F_PROXY_STALE`。在导入上层控制指令（`AppCmdPDI` / `ActionChunk`）时，**绝对禁止篡改载荷内的 `hal_session_id` 与 `control_epoch` 字段**；在转发全部跨板控制环时，**严禁携带 `target_hal_session_id == 0` 通配符**（即便 `op=state_set(estop)` 也必须匹配对应会话 ID，防网络迟到/重传的上一轮旧包拍死重启后的新进程；控制面细粒度 `op` 白名单统一由服务端 `ControlServiceHost` 校验，`cord-linkd` 保持纯字节透传，仅执行服务级路由白名单）。
- **零拼接承载、scatter-gather 多段视图与防断网退出死锁**：96B `cord_wire_hdr_t` 放 Zenoh `attachment`，主 `payload` 为纯净原始字节切片（内部采用类 AimRT `buffer_array_view` 的只读 scatter-gather 多段视图拼装线头与载荷，严禁为拼头二次拷贝数 MB 图像）；大包通过 `libcord` 句柄内置跨线程保护的 **`BLOB_POOL` 多槽租约**（发送线程调用 **`cord_blob_wait()` + `cord_blob_acquire_next()` + `cord_blob_view(h, &lease, ...)`** 按序零拷贝借给 `z_bytes_from_buf(..., on_drop)` 避免重发同帧，Tokio 回调线程安全调 `cord_blob_release`，限制单路 `on_drop` 在途租约上限与超时防止拖死 `BLOB_POOL`；**该零拷贝仅限本机 `local_shm`，跨板为复制转发而非零拷贝**）。跨板大包须按 `ring_depth >= sum(max_inflight_per_reader) + 2`（上限 `64`）配置池深度并配置匹配网络尾延迟的 `lease_timeout_ms`，发前算好 `payload_crc32c`；**1GbE 带宽边界**：30Hz×4MB≈120MB/s 已逼近线速，须采用压缩/降采样/背压，不得假设跨板可无限制零拷贝传输；**退出停机防半开死锁顺序**：停收新帧 → **先调 `z_close()` 强行断开会话中断在途队列（迫使所有 `z_bytes` 立即回调 `on_drop` 释放租约）** → 限时等 `active_leases == 0` → 再调 `cord_blob_close()`，严禁先空等 `active_leases == 0` 再 `z_close()` 或提前 `munmap`。
- **Zenoh Key Expression（统一前缀 `v1/<robot_id>/<channel>`，零重复、零分叉）**：
  - 所有 Channel 与 Service 直接复用自身四级规范路径：`v1/<robot_id>/<channel>`（不把 `schema_hash` 放进 key，失配包到达收端可输出明确错误诊断）：
    - 数据通道示例：`v1/biped_01/cord/actuator/lower/state`、`v1/biped_01/cord/sensor/cam_head/color`、`v1/biped_01/cord/motion/policy/action_chunk`；
    - 安全页代理镜像：`v1/biped_01/cord/sys/safety/state`（载荷携带规范化 12 域安全快照，事件变化立刻补发）；
    - 控制面服务：`v1/biped_01/cord/sys/control/rpc`（及独立 `cord-periphd` 的 `v1/biped_01/cord/sys/periph/rpc`、独立进程域的 `v1/biped_01/cord/sys/hal_<domain>/rpc`；各服务独立注册 Queryable + `z_get`，经 `rpc_timeout_ms`/`rpc_status` 无损透传超时与状态码，紧急急停自动映射至控制板槽 `0` 专用通道）；
  - Manifest 握手与跨板拓扑自省：`v1/<robot_id>/cord/sys/manifest/<node_id>`（启动期核对 `channel + schema_hash + slot_size`，同时**先锁独立持久锁 `/run/cord/locks/manifest.<node_id>.lock` 再原子写入独占分片 `/run/cord/manifest.d/<node_id>.json`**，使算力盒上层 App、`cordctl` 与 `cord-record` 扫目录聚合即可零本地 YAML 文件依赖按名绑定槽位，多板与本机进程互不覆盖）。

---

## 3. 防回声风暴、双车道防 HoL、懒开、核隔离与依赖治理

1. **三层防环 + 重启/回绕安全判序 + 本地单调重建**：`cord-rdtc` 禁止同板双向与跨板成环 → 收包校验 `origin_node_id != self && hop_count < max_hops` → 按 `(channel, origin_node_id)` 跟踪 `sender_session_id`（变化即重置序列基线，解决发送端重启后序号归 1 被永久丢弃问题），并用**无符号半空间有符号差 `(int32_t)(source_seq - last_source_seq) <= 0`** 丢弃乱序包（解决 1kHz 连续运行 49.7 天 `uint32_t` 回绕断流问题）→ 写入本机 `local_shm` 时由本机生成严格单调的新 `frame_seq` 与本机 `rx_mono_ns`；远端断流仅停写，由下游本地看门狗接管。
2. **双车道（双 Zenoh Session + 双端口）彻底消除 TCP 队头阻塞（HoL）**：
   - **`CTRL` 车道（`:7447`）**：`TCP_NODELAY` + `Z_PRIORITY_REAL_TIME` + `express=true` + 独立 `z_ring_channel`(cap=4)，承载关节/IMU/`ActionChunk`/`Service`；RT 导出线程在非隔离核按 `rate_hz` 轮询（不侵入 RT 核 syscall）；
   - **`BULK` 车道（`:7448`）**：`Z_PRIORITY_DATA_LOW` + `Z_CONGESTION_CONTROL_DROP` + 独立 `z_ring_channel`(cap=2)，承载图像/点云（**1GbE 下 30Hz×4MB≈120MB/s 已逼近线速，须源端压缩/降采样/背压**）；Tokio 回调绝不做 SHM 拷贝或加锁。
3. **跨板大包懒开联动（M3）**：对 `BULK` 感知导出路由，`cord-linkd` 监听 Zenoh matching 状态——仅在远端存在匹配订阅者时才 `cord_blob_open()` 占本地读者槽，远端全断开时关闭本地读者句柄，配合感知采集进程实现真正的跨板“无订阅跳过重编解码”。
4. **Tokio 核隔离锁死**：调用任意 `z_*` API 前先 `sched_setaffinity` 到 `housekeeping_cpus`、`SCHED_OTHER` 并限制 Tokio worker 数；`z_open()` 后扫描 `/proc/self/task/*/status`，任一线程落入 `isolated_cpus` 立即报错退出。
5. **`zenoh-c` 依赖治理**：在 `third_party/deps.lock.json` 锁定精确 1.x release tag 与 sha256，核验 ARM64 `libzenohc.so` 的 glibc 符号 `<= frdm-imx95` 板端版本（超限则在容器内交叉编译），安装落位 `<prefix>/lib/cord/`。
