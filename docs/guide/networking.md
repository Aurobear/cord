# 双板与跨机通信指南（`cord-linkd`）

`cord-linkd` 是物理隔离在非实时 housekeeping 核上的独立透明网桥：把本机 SHM（或跨核 `/dev/cord_ic_shm0`）里的指定通道、大帧池、RPC 服务与全局安全页，通过**纯 C11 双端口 TCP 车道**（CTRL + BULK）镜像到另一台机器的本地影子 SHM，实现**单机切双板零改业务代码**。

## 1. 核心机制

- **CTRL / BULK 物理双车道**：高频状态/指令/RPC/安全页走 CTRL 端口（启用 `TCP_NODELAY`、`TCP_QUICKACK`、DSCP EF `0xB8`），图像/点云大帧走 BULK 端口（512 KiB 缓冲 + 非阻塞尾续写状态机，背压时丢弃新 BULK 帧而不拆链、不阻塞 CTRL）；
- **亚毫秒级自适应 `ppoll`**：活跃突发期零休眠连拍、20 ms 内活跃期采用 150 µs `ppoll`（入包 5 µs 内由内核硬件唤醒）、长空闲自动退避至 1 ms，彻底消除传统毫秒轮询延迟地板；
- **安全护栏**：
  - 跨机控制面 RPC 必须在 JSON 中显式携带合法正整数 `"target_hal_session_id"`，缺失时在入口白名单直接返回 `CORD_ERR_PERM`，错误会话 ID 由对端 `cord-hald` 拒回 `session_mismatch`；
  - 对端 `--safety-proxy` 在断流超过 `--safety-timeout-ms` 后自动置位 `CORD_SAFETY_F_PROXY_STALE`。

## 2. 双板实操示例（直连 1 Gbps 有线）

假设板 A（运控板）IP 为 `198.51.100.2`，板 B（算力机 / 上位机）IP 为 `198.51.100.1`。

### 板 A（导出端，运行 `cord-hald` + `cord-linkd`）

```sh
CORD_RUNTIME_DIR=/run/cord cord-linkd \
  --node-id 1 --robot-id robot_01 --runtime-dir /run/cord \
  --bind-addr 198.51.100.2 --ctrl-port 7447 --bulk-port 7448 \
  --peer-addr 198.51.100.1 --peer-ctrl-port 7447 --peer-bulk-port 7448 \
  --route export:chan:cord/actuator/main/state:128:12:16 \
  --route import:chan:cord/actuator/main/cmd:128:12:16 \
  --route export:blob:cord/sensor/cam_head/color:262272:8:8:200 \
  --service export:cord/sys/control/rpc:65536 \
  --safety-export
```

### 板 B（导入端，运行 `cord-linkd` + 上层算法 / `cordctl`）

```sh
CORD_RUNTIME_DIR=/run/cord cord-linkd \
  --node-id 2 --robot-id robot_01 --runtime-dir /run/cord \
  --bind-addr 198.51.100.1 --ctrl-port 7447 --bulk-port 7448 \
  --peer-addr 198.51.100.2 --peer-ctrl-port 7447 --peer-bulk-port 7448 \
  --route import:chan:cord/actuator/main/state:128:12:16 \
  --route export:chan:cord/actuator/main/cmd:128:12:16 \
  --route import:blob:cord/sensor/cam_head/color:262272:8:8:200 \
  --service import:cord/sys/control/rpc:65536 \
  --safety-proxy --safety-timeout-ms 300
```

启动后在板 B 直接运行 `cordctl watch cord/actuator/main/state --decode` 或 `examples/hello_joint_reader`，体验与单机完全一致。

> **几何参数提示**：`--route` 格式为 `<export|import>:<chan|blob>:<name>[:stride:count:ring_depth]`；对 `blob` 通道，`stride` 须包含 128B `cord_blob_hdr_t`（例如 256 KiB 载荷对应 `262144 + 128 = 262272`）。

## 3. 1 Gbps 有线实测表现（Ubuntu 26 x86_64 ↔ FRDM-i.MX95 ARM64）

| 指标 | 实测结果 |
| :--- | :--- |
| 1,000 次跨机 RPC RTT（`state_get`） | `min 334 µs / P50 672.8 µs / P99 924.2 µs / Max 1,264 µs`（单向 P50 **336 µs**） |
| 并发 256 KB × 30 Hz BULK | **30.05 Hz / 7.51 MB/s**（0 missed、0 corrupt、0 crc_err） |
| 并发 1 kHz CTRL（对抗 256 KB BULK） | 3000/3000 帧（0 missed、`P50 1.001 ms / P99 2.11 ms / Max 3.41 ms`） |
| 三端有线（M7 1024 Hz → A55 → 1Gbps → x86_64） | 连续 3,000 帧 **`1024.0 Hz`**、**0 missed**、`p50 0.969 ms / p99 1.19 ms` |

## 4. 生产部署核查清单

- 双板间控制/视觉互联优先使用**直连有线千兆以太网**（WiFi 2.4 GHz 与网卡省电会引入数十至数百毫秒尾部毛刺，仅适合调试运维）；
- 防火墙放行双方 CTRL/BULK TCP 端口（默认 `7447`/`7448`）；
- 用 `--housekeeping-cpus` 与 `--isolated-cpus` 强制校验 `cord-linkd` 所有线程远离实时隔离核。
