# 工程状态、验证矩阵与已知风险

> 本文如实记录 CordOS 当前已验证能力、未覆盖边界与关键风险项，便于外部用户评估生产就绪度，也方便贡献者认领后续工作。实测基准数据见 [tools/benchmarks/BASELINE.md](../../tools/benchmarks/BASELINE.md)。

## 1. 能力与验证矩阵（诚实口径）

| 模块 / 场景 | 代码状态 | 离线门禁（x86_64 / ASan / TSan / ARM64） | 目标实板验证（FRDM-i.MX95 `PREEMPT_RT`） |
| :--- | :---: | :---: | :---: |
| **`base/libcord`**（`local_shm` / `blob_pool` / `svc_ring` / `safety_page` / `ic_shm`） | 已完成 | 全通过（含零 RMW 审计） | 已实测（`/dev/shm` tmpfs 全量单测 + S1–S4 压测） |
| **`base/rdt`**（`cord-rdtc` 编译器 + 18 不变量 + 跨板判环） | 已完成 | 全通过 | 已实测（编译、ABI 校验与实板启动） |
| **`hal/` 纯核心**（`device_core` / `SafetyCage` / `transforms` / `drivers`） | 已完成 | 全通过（含 `ports/rtos` 零 POSIX 静态编译） | 已实测（单测与实板直跑） |
| **`services/hald`**（`MasterLoop` + `Mock` / `Real` / `SimBridge`） | 已完成 | 全通过 | `MockBackend` 已在 CPU 5 `FF 80` 实跑 1kHz 闭环；**带真电机通电的 `RealBackend` 尚未开展** |
| **`services/periphd`**（非 RT 外设守护进程） | 已完成 | 全通过 | 容器单测通过；**真外设板卡实测待补** |
| **`services/linkd`**（双车道跨板网桥） | 已完成 | 全通过 | 已实测 x86_64 ↔ ARM64（WiFi 与 1 Gbps 有线直连：RPC P50 672.8 µs、CTRL 1kHz + 256KB×30Hz BULK 零丢帧） |
| **Linux A55 ↔ Zephyr M7 `ic_shm`**（配合 `cord-bsp` + `cord-firmware`） | 已完成 | 交叉编译通过 | 已实测 5,000 帧 1023.95 Hz（跨核 p99 抖动 3 µs）及 M7→A55→x86_64 三端 1 Gbps 有线闭环零丢帧 |
| **`tools/`**（`cordctl` / `cord-record` / `benchmarks`） | 已完成 | 全通过 | 已在 ARM64 实板完成 `cord-record` 录包与 `cordctl` 解码观测 |
| **`bridges/simd` 与 `bridges/ros2d`** | 已完成基础实现 | 离线编译与单测通过 | **实板 / 完整物理引擎联调待补** |
| **`packaging/` 与 `examples/`**（`.tar.gz` / `.deb` / `find_package`） | 已完成 | 见每次构建验证记录 | 实机 `.deb` 部署与 `systemd` 长稳待社区反馈补充 |

## 2. 关键工程风险与缓解措施

| 编号 | 风险描述 | 当前缓解措施 | 后续跟进 |
| :---: | :--- | :--- | :--- |
| **R1** | **实时核被非隔离中断或软中断抢占** | 文档与 `deploy.yaml` 约束 `isolcpus`/`nohz_full`/`rcu_nocbs`/`irqaffinity`，`WatchdogHub` 提供 Deadline 75% 告警与超期保护 | 补齐 10 分钟以上带真实总线 IRQ/DMA 负载的 `PREEMPT_RT` 长稳压测 |
| **R2** | **无线或拥塞网络下大包（BULK）拖慢控制流（CTRL）** | `cord-linkd` 物理分离 CTRL（UDP + DSCP EF）与 BULK（TCP + 512 KiB 缓冲 + 非阻塞尾续写），1 Gbps 有线已实测无队头阻塞 | 对接 4–6 MB 相机流时仍需上游压缩或降采样，并继续评估 TSN/VLAN 优先级 |
| **R3** | **多进程崩溃后遗留陈旧 SHM 或写锁** | `local_shm` 采用 OFD 文件锁（进程退出由内核立即释放）+ `superseded` 标记，重启自动原子替换 inode 并触发读端重绑 | 持续扩展异常断电与反复热重启压测 |
| **R4** | **带电执行器场景下的首次硬件接入风险** | `SafetyCage` 强制 `ESTOP` 终态无出边、故障禁止自愈、软限位三态防自锁、失能确认后再清错/标零 | 真机首次带电前须单独完成单轴离线台架验证与急停拍下实测 |
| **R5** | **异构跨核物理内存地址与 BSP 强耦合** | `cord` 本仓严格保持硬件无关，将物理基址与内核驱动边界收敛到 `cord-bsp` 与 `cord-firmware`，遵循 [BSP 边界契约](../reference/bsp-boundary.md) | 扩展第二块异构开发板以验证多板移植流程 |

## 3. 近期路线图

1. **真实物理总线台架验证**：在 EtherCAT（IgH）与 SocketCAN 真实从站台架上完成 `RealBackend` 闭环验证与长稳压测；
2. **多物理引擎仿真完善**：扩充 `bridges/simd/` 的 MuJoCo 后端示例与模型资产说明，打通 Sim2Real 一键切换体验；
3. **跨核回环对时与双向控制**：在 `cord-firmware` + `cord-bsp` 上补齐 A55 ↔ M7 双向控制链路与单向延迟精确打点；
4. **CI 自动化与发行版构建**：建立 GitHub Actions 矩阵（x86_64、ASan/TSan、ARM64 交叉、`.deb`/`.tar.gz` 发布产物与文档断链检查）。
