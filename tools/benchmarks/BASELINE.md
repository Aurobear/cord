# CordOS 基准压测基线记录（`tools/benchmarks/BASELINE.md`）

> 本文件仅记录真实可复现的压测数据，严格区分**开发容器基线**与**目标实板基线**（未在目标实板运行的档位如实标注“待实板补充”，绝不以容器数据替代实板验收）。

## 1. 测试环境（开发容器基线）

| 项目 | 实测值 |
| :--- | :--- |
| 运行环境 | Docker Linux 开发容器（非 `PREEMPT_RT` 内核，无 CPU 隔离） |
| 架构 / 处理器 | `x86_64` · AMD Ryzen 7 8745HS（16 逻辑核） |
| 宿主机内核 | `Linux 7.3.11-1-omarchy`（`governor=performance`） |
| 编译器与构建档位 | `GCC 15.2.0` · `RelWithDebInfo`（`CORD_RUNTIME_DIR=/dev/shm/...` `tmpfs`） |
| 目标实板状态 | **已完成单板 ARM64 `PREEMPT_RT`、A55↔M7 跨核 `ic_shm` 与 1 Gbps 有线直连 `cord-linkd` 实测**（见 §3） |

## 2. 开发容器实测结果

| 场景 | 工况参数 | 吞吐 / 完整性 | 延迟分位（P50 / P99 / P99.9 / Max） | 资源 / 隔离指标 | 结论口径 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **S1_LOCAL_CTRL** | 32 关节（4KB）1kHz，3s（预热 300ms），`wbc_1khz` + `rec_1khz` + `watch_20hz` 并发读 | `wbc` 3000/3000、`rec` 3000/3000、`watch` 60/60，0 missed，0 tears | `wbc`: 5.55 / 60.78 / 104.51 / 107.63 us<br>`rec`: 5.58 / 15.77 / 46.64 / 107.69 us | 零撕裂、零拷贝失败 | 容器基线通过（非 RT 核调度尾部抖动受容器宿主影响） |
| **S1_100DOF** | 100 自由度三域并发（下肢 36 轴 1kHz + 上肢 32 轴 500Hz + 灵巧手 32 轴 200Hz），3s，域 2 注入局部 `FAULT` | 3000 + 1500 + 600 帧全部命中，0 missed，0 tears，0 overflow；`lower`/`upper` 实测观测到 `saw_d2_fault=1` 且 `stay_run=1`、`global_estop=0` | `lower_1khz`: 5.83 / 41.18 / 106.93 / 116.27 us<br>`upper_500hz`: 12.23 / 100.81 / 124.55 / 140.42 us<br>`hands_200hz`: 8.61 / 99.50 / 140.80 / 140.80 us | 三域并行无串扰，局部故障零连坐 | 容器基线通过 |
| **S2_LOCAL_BLOB (256KB)** | 256KB × 30Hz，3s，1 生产 + 2 零拷贝消费 | 双消费者各 90/90 帧，0 missed，0 evicted，0 corrupt | `c0 acq`: 0.65 / 1.48 / — / 1.66 us<br>`c1 acq`: 0.72 / 1.68 / — / 1.85 us | `rss_delta=112 KiB`（零堆增长） | 容器基线通过 |
| **S2_LOCAL_BLOB (6MB)** | 6MB × 30Hz，3s，1 生产 + 2 零拷贝消费 | 双消费者各 90/90 帧，0 missed，0 evicted，0 corrupt | `c0 acq`: 0.70 / 1.83 / — / 1.97 us<br>`c1 acq`: 0.72 / 1.85 / — / 1.97 us | `rss_delta=176 KiB`（零堆增长） | 容器基线通过 |
| **S3_XBOARD_HOL (loopback)** | 本机回环 1kHz（4096B）CTRL 对抗同机 30Hz×256KB BULK 实发流（`bulk_sent=100`），3s | baseline 3000/3000、with_bulk 3000/3000，0 tears，0 gaps，0 overflow | `baseline RTT/2`: 4.66 / 28.39 / 50.79 us<br>`with_bulk RTT/2`: 5.87 / 18.70 / 51.72 us | 独立通道无队头阻塞（实发 100 帧 256KB BULK） | 容器回环通过；跨板真实物理网卡待双板补测 |
| **S4_XBOARD_RPC (local_shm)** | 256B JSON `SVC_RING` 1000 次串行 + 7 线程满槽并发 + `SIGKILL` 强杀槽回收与满 7 槽同时在途验活 | 串行 1000/1000；7 线程并发 280/280（0 BUSY）；`full_7slot=1` | 串行 RTT: 6.63 / 10.13 / 18.19 / 527.37 us（非 RT 调度单次毛刺） | `SIGKILL` 槽回收 96 us，满 7 槽探活 0 泄漏 | 容器本机通过；跨板 `cord-linkd` RPC 待双板补测 |

## 3. 目标实板实测结果（ARM64 `PREEMPT_RT` · 隔离核）

### 3.1 测试环境

| 项目 | 实测值 |
| :--- | :--- |
| 目标平台 | NXP FRDM-i.MX95（6× ARM Cortex-A55，`aarch64`） |
| 板端内核 | `Linux 7.2.8-rt5+ #24 SMP PREEMPT_RT` |
| CPU 隔离与调度 | 启动参数 `isolcpus=5 nohz_full=5 rcu_nocbs=5 irqaffinity=0-4 cpuidle.off=1`；调频 `schedutil`；`taskset -c 5 chrt -f 80`（`S4` 多线程并发为 `0-5` `chrt -f 80`） |
| 共享内存介质 | 真实 `/dev/shm` `tmpfs`（未设置 `CORD_ALLOW_NON_TMPFS`） |

### 3.2 实板分位数表

| 场景 | 工况参数 | 吞吐 / 完整性 | 延迟分位（P50 / P99 / P99.9 / Max） | 资源 / 隔离指标 | 结论口径 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **S1_LOCAL_CTRL (3s)** | 32 关节（4KB）1kHz，CPU 5 `FF 80`，3s（预热 300ms） | `wbc` 3000/3000、`rec` 3000/3000、`watch` 60/60，0 missed，0 tears，0 overflow | `wbc`: 56.30 / 62.05 / 64.38 / 87.05 us<br>`rec`: 94.46 / 102.09 / 104.72 / 125.72 us | 零撕裂、零溢出 | ARM64 `PREEMPT_RT` 实板通过 |
| **S1_LOCAL_CTRL (30s 稳态)** | 32 关节（4KB）1kHz，CPU 5 `FF 80`，30s（预热 500ms） | `wbc` 30000/30000、`rec` 30000/30000、`watch` 600/600，0 missed，0 tears，0 overflow | `wbc`: 28.67 / 61.67 / 76.00 / 106.55 us<br>`rec`: 44.71 / 101.84 / 121.17 / 144.88 us | 30s 稳态零丢帧零撕裂 | ARM64 `PREEMPT_RT` 实板通过 |
| **S1_100DOF (3s)** | 100 自由度三域并发（36 轴 1kHz + 32 轴 500Hz + 32 轴 200Hz），CPU 5 `FF 80`，域 2 注入局部 `FAULT` | 3000 + 1500 + 600 帧全部命中，0 missed，0 tears，0 overflow；`lower`/`upper` 观测到 `saw_d2_fault=1` 且 `stay_run=1`、`global_estop=0` | `lower_1khz`: 59.67 / 152.84 / 170.47 / 188.68 us<br>`upper_500hz`: 102.92 / 166.88 / 170.93 / 173.72 us<br>`hands_200hz`: 99.09 / 200.63 / 201.76 / 201.76 us | 三域并行零连坐 | ARM64 `PREEMPT_RT` 实板通过 |
| **S2_LOCAL_BLOB (256KB)** | 256KB × 30Hz，CPU 5 `FF 80`，3s，1 生产 + 2 零拷贝消费 | 双消费者各 90/90 帧，0 missed，0 evicted，0 corrupt | `c0 acq`: 1.38 / 3.79 / — / 3.79 us<br>`c1 acq`: 0.88 / 3.08 / — / 3.08 us | `rss_delta=176 KiB`（零堆增长） | ARM64 `PREEMPT_RT` 实板通过 |
| **S2_LOCAL_BLOB (6MB)** | 6MB × 30Hz，CPU 5 `FF 80`，3s，1 生产 + 2 零拷贝消费 | 双消费者各 90/90 帧，0 missed，0 evicted，0 corrupt | `c0 acq`: 3.21 / 3.83 / — / 3.83 us<br>`c1 acq`: 2.54 / 3.08 / — / 3.08 us | `rss_delta=176 KiB`（零堆增长） | ARM64 `PREEMPT_RT` 实板通过 |
| **S3_XBOARD_HOL (loopback)** | 本机回环 1kHz（4KB）CTRL 对抗 30Hz×256KB BULK（`bulk_sent=99`），CPU 5 `FF 80`，3s | baseline 3000/3000、with_bulk 3000/3000，0 tears，0 gaps，0 overflow | `baseline RTT/2`: 21.73 / 63.94 / 65.36 us<br>`with_bulk RTT/2`: 34.81 / 70.84 / 187.86 us（`p99_delta=+10.8%`） | 独立通道无队头阻塞 | ARM64 本机回环通过 |
| **S4_XBOARD_RPC (local_shm)** | 256B JSON `SVC_RING` 1000 次串行 + 7/8 线程并发 + `SIGKILL` 槽回收，CPU `0-5` `FF 80` | C=7: 串行 1000/1000、并发 280/280（0 BUSY）；C=8: 串行 1000/1000、并发 320/320（0 BUSY）；`full_7slot=1` | C=7 串行 RTT: 32.04 / 44.54 / 57.54 / 65.79 us<br>C=8 串行 RTT: 32.04 / 48.92 / 76.00 / 83.80 us | `SIGKILL` 槽回收 447–511 us，满 7 槽 0 泄漏 | ARM64 本机通过 |
| **异构 WiFi `cord-linkd`（CTRL+256KB BULK）** | x86_64 ↔ ARM64 经 WiFi 实网并发 1kHz CTRL（12 关节）+ 256KB BULK + 安全页代理 + 跨机 RPC | CTRL 1500/1500（0 missed, 0 decode_err）；BULK 23 帧 256KB 逐字节校验通过（0 corrupt, 0 crc_err）；跨机 RPC 合法通过（RTT 13.05ms）、无/错 session 急停均拒 | CTRL 并发帧间隔: `p50=0.767ms / p99=29.62ms / max=90.26ms`（WiFi 共享无线介质口径） | BULK 512KiB 缓冲 + 非阻塞尾续写 + CTRL DSCP EF | WiFi 实网通过 |
| **异构 1 Gbps 有线 `cord-linkd`（RPC + CTRL + 256KB BULK）** | Ubuntu 26 Docker（`enp1s0`）↔ FRDM-i.MX95（`end0`）直连千兆网线（裸网 ping `avg=150us / min=61us`），150us 自适应 `ppoll` + `TCP_QUICKACK` | 跨机 RPC 1000/1000；并发 CTRL 3000/3000（0 missed, 0 decode_err）；256KB BULK 满帧 **30.05 Hz（7.51 MB/s，0 missed, 0 corrupt, 0 crc_err）** | 跨机 RPC RTT: **`min=334us / p50=672.8us / p99=924.2us / max=1263.9us`**（单向 **P50 336 us**）；并发 CTRL 帧间隔 `p50=1.001ms / p99=2.11ms / max=3.41ms` | 相比 2ms 轮询基线（RPC P50 4.57ms）降低 **6.8×** | 1 Gbps 有线实板通过 |
| **三端 1 Gbps 有线（M7 → A55 → Docker 26）** | M7 Zephyr（`k_timer` 1024 Hz）→ 共享 DDR `0x88300000` → A55 `cord-linkd` → 1 Gbps 网线 → Ubuntu 26 Docker `cordctl` | 连续 3,000 帧 **`hz=1023.90–1024.08`**，**0 missed · 0 crc_err · 0 order_drop**（`a55 tx=3844 / u26 rx=3843`） | 帧间隔: `p50=0.967–0.971ms / p99=1.193–1.198ms / max=1.225–1.545ms` | 相比 WiFi 三端（`p99=8.6ms / max=15.0ms / missed=9..34`）p99 降 **7.2×** 且零丢帧 | 三端有线闭环通过 |
| **A55 ↔ M7 跨核 `ic_shm`** | FRDM-i.MX95 Cortex-M7 Zephyr（`k_timer` 1024 Hz）→ 共享 DDR `0x88300000` → A55 `/dev/cord_ic_shm0`（`pgprot_writecombine`） | 连续 5,000 帧（5×1000 窗）`hz=1023.95`，0 missed，0 tears；4 关节原生解码与安全页心跳停核冻结通过；原 `/dev/rpmsg0..2` 与 `+0x0` `ic_region_hdr` 完好 | 帧间隔: `min=0.959–0.966ms / p50=0.977ms / p99=0.980ms / max=0.987–0.994ms`（跨核 p99 抖动 **3 us**） | 零 RMW 指令，M7 占用 FLASH 16.13% / RAM 11.14% | A55↔M7 实板闭环通过 |

## 4. 复现命令（开发容器）

```sh
cmake -S tools/benchmarks -B /tmp/cord-bench-build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build /tmp/cord-bench-build -j16
ctest --test-dir /tmp/cord-bench-build --output-on-failure

# 3 秒完整基线采集
/tmp/cord-bench-build/bench_s1_local_ctrl --duration-ms 3000 --warmup-ms 300
/tmp/cord-bench-build/bench_s1_100dof --duration-ms 3000 --warmup-ms 300
/tmp/cord-bench-build/bench_s2_local_blob --duration-ms 3000 --warmup-ms 300 --slot-bytes 262144
/tmp/cord-bench-build/bench_s2_local_blob --duration-ms 3000 --warmup-ms 300 --slot-bytes 6291456
/tmp/cord-bench-build/bench_s3_xboard_hol --duration-ms 3000 --warmup-ms 300
/tmp/cord-bench-build/bench_s4_xboard_rpc --iters 1000 --concurrency 7
/tmp/cord-bench-build/bench_s4_xboard_rpc --iters 1000 --concurrency 8
```

## 5. 待实板补齐项（未运行）

- ARM64 `PREEMPT_RT` 隔离核 `S1_LOCAL_CTRL` / `S1_100DOF` 10 分钟以上长稳压测（开启 `performance` 调频并叠加真实总线 IRQ/DMA 负载）；
- M7 ↔ A55 `ic_shm` 跨核对时/回环单向读写延迟打点。
