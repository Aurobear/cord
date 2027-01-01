# 扩展开发指南

> 本文提供 4 类高频扩展任务的操作路径：新增机器人配置、新增总线/驱动插件、演进 `libcord` ABI，以及定位实时热路径性能问题。

## 1. 新增一台机器人（RDT 配置）

1. **参考范本**：先看 [base/rdt/examples/minimal_quadruped/](../../base/rdt/examples/minimal_quadruped/)（12 轴 CAN-FD 四足）、[base/rdt/examples/dual_ec_biped/](../../base/rdt/examples/dual_ec_biped/)（双 EtherCAT 双足）或 [base/rdt/examples/mixed_bus_biped/](../../base/rdt/examples/mixed_bus_biped/)（混合总线双足）。
2. **编写 `robot.yaml`**：
   - 按故障隔离需求划分 `domains` 与 `actuator_groups`（承重运动设 `fault_scope: global`，手/头等非承重机构设 `fault_scope: local`）；
   - 将同型号电机公共参数抽入 `profiles`，单轴只覆盖 `bus`、`address`、`sign`、`zero_offset` 与软限位；
   - `revolute` / `prismatic` / `continuous` 三类关节类型按真实物理自由度标注。
3. **编写 `deploy.yaml`**：
   - 声明 `node_id`、各域 `isolated_cpus`、`rt_priority`、安全页槽位与跨板 `routes`（单机可留空）。
4. **编译校验与仿真冒烟**：
   ```sh
   ./build/cord/x86_64/install/bin/cord-rdtc compile \
     --robot path/to/robot.yaml --deploy path/to/deploy.yaml \
     --abi-slots base/contracts/abi_slots.json \
     --out /tmp/resolved_rdt.json
   # 多板部署时追加 --cluster 校验跨板路由无环与唯一所有权
   ```
   确认 `cord-rdtc` 返回 0 后，先用 `cord-hald --rdt /tmp/resolved_rdt.json --backend mock` 与 `cordctl status` 验证所有通道与安全页槽位符合预期。

## 2. 新增硬件驱动或总线插件

1. **先判断分层归属**：
   - **纯协议编解码驱动**（电机协议、IMU、力传感器、灵巧手、电源板）：放入 `hal/drivers/<category>/`，只依赖 `<cord/hal/driver.h>` 与 `<stdint.h>`，严禁引入 POSIX 头文件；
   - **OS 物理总线实现**（新网卡/新字符设备/现场总线）：放入 `hal/bus/<bus>/`，实现 `<cord/hal/bus.h>` 接缝与异步收发邮箱。
2. **按 `compatible` 注册**：
   - 遵循 `rx_ctx` / `tx_ctx` / `ro_shared` 读写分离约定，禁止在驱动内保存全局可变静态表；
   - 通过 `cord_hal_drv_desc_t` 声明 `compatible` 字符串与能力位，交由 `hal/core/device/device_core.c` 自动撮合。
3. **补充确定性单测与门禁**：
   - 在 `hal/tests/` 增加编码/解码、越界/NaN 拦截、断链超时单测；
   - 运行 `sh scripts/check_style.sh` 与 `cmake -S ports/rtos ...` 确认零 POSIX 与零堆分配未回归。

## 3. 安全演进 `libcord` C ABI

`libcord` 遵循 **“We do not break userspace”** 演进原则（完整条款见 [libcord ABI 规范](../reference/libcord-abi.md)）：
1. **只追加、不修改旧字段语义**：新选项字段追加到结构尾部，由调用方传入 `struct_size` 与 `flags`，未知位必须显式返回错误。
2. **先改真相源，再改头文件与实现**：
   - 修改 `base/contracts/abi_slots.json`（或 `hal_abi_slots.json`）；
   - 更新 `base/libcord/include/cord/*.h` 与实现；
   - 新导出符号按版本块登记进 `base/libcord/src/libcord.map`；
   - 重新构建并运行 `ctest`，验证 `cord-rdtc --emit-abi-check` 生成的 C11/C++20 偏移断言全部通过。
3. **检查跨核兼容**：凡触及 `SNAPSHOT_RING` / `safety_page` / `ic_shm` 的改动，必须执行 `make install-arm64` 确认零 RMW 指令审计通过。

## 4. 热路径性能剖析与延迟排查

1. **先跑内置压测定位层级**：
   - 本地共享内存路径问题：跑 `tools/benchmarks/bench_s1_local_ctrl`、`bench_s2_local_blob`、`bench_s4_xboard_rpc`，对照 [BASELINE.md](../../tools/benchmarks/BASELINE.md)；
   - 跨板网络路径问题：先测裸网 `ping -i 0.005` 基线，再对比 `cordctl chan hz` 与 `cord-linkd` 统计计数（`tx`/`rx`/`crc_err`/`order_drop`）。
2. **现场零扰动观测**：
   - 用 `cordctl status`、`cordctl chan hz <channel>`、`cordctl diag --json` 直接读共享内存与诊断环；
   - 严禁为临时排查在 1kHz `MasterLoop` 中插入同步 `printf`/文件写或无界锁。
3. **实时核抖动排查清单**：
   - 核对内核启动参数（`isolcpus` / `nohz_full` / `rcu_nocbs` / `irqaffinity` / `cpuidle.off=1`）；
   - 核对 `cord-hald` 进程的 `mlockall_ok`、`SCHED_FIFO` 优先级与网卡/CAN IRQ 绑核情况，排除 ksoftirqd 抢占隔离核。
