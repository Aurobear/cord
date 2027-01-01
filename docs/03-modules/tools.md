# `tools/` · 统一 CLI 与防爆盘录包工具（`cordctl` & `cord-record`）

> 唯一职责：锁定 `cordctl` 统一命令行、开发期进程编排、确定性退出码规范，以及 `cord-record` 纯 C11 CDR1 编码与防爆盘 MCAP 录包契约。
> 通道与零拷贝租约 API 见 [libcord ABI 契约](../02-contracts/libcord-abi.md)；控制面信封与跨板急停规则见 [SafetyCage 与控制面契约](hal/safety-cage.md)。

## 代码入口（M2a 落地锚点）

- `cordctl` 源码：`tools/cordctl/`
- `cord-record` 源码：`tools/cord-record/`（含纯 C11 CDR1 编码器 + vendored `third_party/mcap/`）

## 模块约束卡

| 维度 | 强制约束 |
| :--- | :--- |
| **实现语言与编译档位** | C11 / C++20；编译档位 **`non_rt_tool`**（`-Wall -Wextra -Wconversion -Werror`） |
| **允许依赖** | `cordctl`：仅 `libcord.so.[01]` + 基础系统库 + 静态 `yyjson`；`cord-record`：加 `liblz4` / `libzstd` + header-only `mcap` |
| **严禁项** | 严禁链接 `libzenohc`/`libethercat`/`libfastdds`/`librclcpp`/`libmujoco`/`libpython`；严禁使用断电易残留的裸 `.in_use` 文件标记活跃录包；`--json` 模式下严禁向 stdout 混入非 JSON 文本；严禁在 1kHz `cord-record` Reader 线程中执行同步写盘或动态扩容 |
| **线程与核归属** | 全部运行在非隔离核 `housekeeping_cpus`；`cord-record` 拆为预分配 64MB 内存 SPSC 环解耦的 Reader 线程 + 后台压缩落盘线程 |
| **必过门禁** | `check_link_purity.sh`、板端 10s Mock 录包 `shm_missed == 0 && disk_dropped == 0` 且 Foxglove 免插件直开、磁盘空间/inode 下限触发停录单测 |

---

## 1. `cordctl` 统一命令、控制面信封与确定性退出码

- 纯 C11/C++20 实现，仅链 `libcord.so.[01]`；全局支持 `--json`（stdout 纯 JSON/NDJSON，诊断日志一律走 stderr）、`--timeout-ms`、`--config`、`--yes`。
- **核心子命令**：`rdt {compile|validate|show}`（委托原生 `cord-rdtc`）、`up / down / status [-c deploy.yaml]`（本地开发期按依赖顺序拉起/监控/优雅停止守护进程，替代脚本式 launch；板端生产直接交 Linux 原生 `systemd` unit）、`manifest show`（扫描本地 `/run/cord/manifest.d/*.json` 并按独立锁 `/run/cord/locks/manifest.<producer>.lock` 跳过未持锁的死进程残留分片，或跨板 `op=manifest_get` 展示全部 Domain/Group 槽位与限位）、`chan {list [--all]|info <channel>|hz <channel> [--window N] [--count M]}`（只读实时通信观测，不依赖 DDS/Zenoh，直接融合 `manifest.d`、`libcord` `*_get_info` 与 `F_OFD_GETLK` 写者锁主 PID，覆盖本机与 `cord-linkd` 镜像的跨板影子通道）、`state {get|set} [--domain <name|all>]`、`watch <channel> [--decode [auto|<pod>|raw]] [--rate-hz N] [--slot K] [--count N]`（按路径 + `manifest` + `slot_stride_bytes` 自动解码全部 10 类 `<cord/pod/*.h>` 冻结结构，`BLOB_POOL` 仅打印 `cord_blob_hdr_t` 元数据不刷像素，支持限频刷屏与 `--json` NDJSON 输出）、`calibrate {zero|verify|restore-factory|backup-list} [--domain <name>]`、`fault {list|clear|snapshot} [--domain <name|all>]`、`mech {get|set <name> <solved|bypass>}`、`limit set <joint> <torque_nm>`、`sdo {read|write}`、`power {status|rail}`、`diag [--full|--linkd] [--domain <name|all>]`、`record`（`execvp("cord-record")`）。
- **自动控制环路由与安全信封**：所有状态变更型控制面调用通过扫描 `/run/cord/manifest.d/*.json`（配独立锁校验活体）自动路由至对应进程独占的控制环（主运动域走 `cord/sys/control/rpc`，独立 `cord-periphd` 电源轨命令走 `cord/sys/periph/rpc`，独立进程域走 `cord/sys/hal_<domain>/rpc`），自动附带 `op`、`request_id`、`target_hal_session_id`（从本机或代理 `cord/sys/safety/state` 读取；仅本机直连执行 `ESTOP`/`DISABLED` 时允许用 `0` 通配并走槽 `0` 专用通道立即拍停，跨板一律携带非零会话 ID，见 [SafetyCage 契约](hal/safety-cage.md#23-五步原子恢复三段式静默排空与控制面-json-幂等信封)）。
- **确定性退出码（脚本与自动化依赖，永久冻结）**：
  - `0` = 成功
  - `1` = 内部 / I/O 错
  - `2` = 参数或配置校验失败
  - `3` = 底座 / 服务不可达
  - `4` = 超时
  - `5` = 安全门禁 / 状态机拒绝
  - `6` = Schema / Layout 哈希失配
  - `7` = 硬件 / SDO / 标定 CRC 故障
  - `8` = 锁或权限冲突
  - `130` = `SIGINT` 优雅退出

---

## 2. `cord-record`：纯 C11 CDR1 + 防爆盘 MCAP（Foxglove 免插件直开）

- **双录制模式**：
  - **`--mode foxglove`（默认）**：内置 ~200 行**零 ROS 2 依赖的纯 C11 CDR1 编码器** + 官方 Apache-2.0 header-only `mcap` writer（默认 LZ4 块压缩），将 `cord/actuator/<group>/state` 映为 `sensor_msgs/msg/JointState` + 同戳 `joints_diag`、`cord/sensor/imu_torso/state` 映为 `sensor_msgs/msg/Imu`、图像流 `cord/sensor/<cam>/color` 映为 `foxglove_msgs/msg/RawImage`（或 `CompressedImage`）、点云流 `cord/sensor/<lidar>/points` 映为 `PointCloud2`，**Foxglove Studio 零插件直接画曲线、看 3D URDF 和图像**；
  - **`--mode raw`**：原样落盘 POD 二进制（`application/x-cord-pod`）用于位级精确回放——可直接喂给 **`cord-hald --backend mock --replay <raw.mcap>`** 在开发机上 100% 离线复现真机 `SafetyCage` 跳闸现场，并提供 `cord-record convert <raw.mcap> -o <foxglove.mcap>` 离线转换。
- **双层防爆盘与崩溃自愈**：
  - 单次录制按大小/时长分片轮转（默认 `500MB × N` 片），每次写盘前同时检查 **`min_space` 字节余量与 inode 余量**，触发下限立即停录并闭合当前片；
  - 跨运行清理仅限专用录包目录下 `*.mcap`/`*.mcap.part` 白名单：活跃写入分片直接由内核 **`F_OFD_SETLK`** 文件锁保护（**严禁使用断电残留的裸 `.in_use` 文件**），人工/黑匣子锁存使用 `.keep` 标记并设 `.keep` 总量上限告警；
  - **每片自包含（兼容算力盒零本地 YAML）**：**每一个轮转分片开片时都独立扫描写入 `/run/cord/manifest.d/*.json`（经 `/run/cord/locks/manifest.<producer>.lock` 确认活体，含同步来的拓扑与标定摘要）Attachments**；若本机存在完整 `resolved_rdt.json` 与 `calibration.json` 则一并附带，避免算力盒零 YAML 时报错或跨运行删首片丢失追溯元数据。
- **1kHz 无锁录制与双掉帧统计**：Reader 线程对定长通道直调 `cord_chan_read_next(&cursor, &missed)`、对大包感知通道直调 **`cord_blob_wait()` + `cord_blob_acquire_next(&cursor, &lease, &missed)` + `cord_blob_view(h, &lease, ...)`**（配合只读 scatter-gather 视图零二次拷贝拼装 MCAP 帧头与大包载荷）写入 64MB 预分配内存 SPSC 环，后台编码落盘线程异步写盘；退出时分别报告 `shm_missed` 与 `disk_dropped` 并安全闭合 MCAP Summary 索引。
