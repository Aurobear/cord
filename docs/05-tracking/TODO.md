# 全局技术债与待办台账（TODO）

> 唯一职责：登记跨阶段尚未落地但有明确触发条件的全局工程债。
> 登记纪律（三问范式，缺一不记）：每条必须写清 **① 不做会怎样（触发条件与后果）**、**② 根因在哪**、**③ 代价与清理里程碑**，合入后补注溯源 commit SHA，不记人名。
> 开发期个人临时债不直接改本文件，可放分支临时记录，合入主开发分支前要么消化、要么按三问升格入本表。

---

## 待办总表

| 编号 | 级别 | 主题 | 不做会怎样（触发条件 → 后果） | 根因 | 计划清理里程碑 |
| :---: | :---: | :--- | :--- | :--- | :---: |
| **T-01** | `Important` | 落地 `cmake/CordHardening.cmake` 与 `scripts/check_style.sh` | M1 开始写 `os/` 代码时，纯核心禁 POSIX include、热路径禁 `malloc`/锁、测试禁裸 `assert()` 将缺少自动拦截，容易在早期就引入违规代码 | **M1 已落地**：`cmake/CordHardening.cmake` 与 `scripts/check_style.sh` 已通过容器全套门禁（含开源卫生检查） | **M1 已完成** |
| **T-02** | `Important` | 固化 `base/contracts/abi_slots.json` 与 `cord-rdtc --emit-abi-check` | 11+ 个 ABI 结构体、12 个控制结构体与 `<cord/hal/*.h>` 插件表若靠手工维护偏移，增改字段极易出现跨语言偏移漂移 | **M1 已落地**：`base/contracts/abi_slots.json`（含全量位图/枚举常量）与 `--emit-abi-check` 已通过 x86_64/ARM64 C11/C++20 `-Wpadded -Werror` 及 `abidiff 2.9.0` 校验 | **M1 已完成** |
| **T-03** | `Important` | 归档历史压测对照组并补齐 `tools/benchmarks/BASELINE.md` 实板基线 | 评估 `S1–S4` 性能收益时缺少可复核的同平台基线数据 | **已落地**：`tools/benchmarks/` 纯 C++20 压测套件与 x86_64 容器 / `frdm-imx95` ARM64 `PREEMPT_RT` 实板基线均已归档至 `tools/benchmarks/BASELINE.md` | **已完成** |
| **T-04** | `Minor` | 开发容器镜像核验/安装 `abigail-tools`（`abidiff`）与 `clang-tidy` | M1 跑 `make check` 时若容器缺 `abidiff` 或 `clang-tidy`，ABI 与静态分析门禁无法本地闭环 | **M1 已落地**：容器内已安装 `abigail-tools 2.9.0`（`abidw`/`abidiff`）并完成 x86_64 与 ARM64 `libcord.so.0.1.0` 校验；`clang-tidy` 已确认在位 | **M1 已完成** |
| **T-05** | `Important` | M2b 驱动数量超过 10 个时接入纯 C `Kconfig`/`mconf`（`make menuconfig`） | 驱动与插件选项增多后，仅靠手改 `defconfig` 容易出现依赖开关漏选或组合非法 | M1 先用轻量零 Python `CordKconfig.cmake` 起步，避免过度提前引入工具链 | **M2b** |
| **T-06** | `Important` | 开启 `ic_shm` 前核验 `cord-firmware` 避让 `+0x1000` 并保留前 64B `ic_region_hdr` | M7 启动若踩写 `+4096B` 共享区，会破坏 `cord_ic_dir_t` 与安全页 | **已落地**：`cord-firmware/apps/node/src/cord_shm.c` 与 `cord-bsp/modules/cord-ic-shm` 已完成布局对齐并保留前 4096B 隔离带 | **已完成** |
| **T-07** | `Important` | 落地 `cordctl` 实时通信观测三件套（`chan {list\|info\|hz}` + `watch --decode/--rate-hz/--slot`） | 现场排障仅能看帧头哈希，无法秒查活跃写者 PID、实时 Hz/P99 抖动与关节/IMU 解码字段 | **已落地**：`tools/cordctl/{pod_decode,chan_inspect}.cpp` 已实现并通过单测与实板验证 | **已完成** |
