# `hal/include/cord/hal/` · 纯 C11 单向硬件插件 ABI 与通用设备模型（`<cord/hal/*.h>`）

> 唯一职责：锁定严格单向依赖的 `<cord/hal/{bus,device,driver,transform}.h>`（`bus.h -> driver.h -> device.h -> transform.h`）纯 C11 硬件抽象 ABI 与通用运行时设备对象 `cord_hal_device_t`，以及 `services/hald/` 自有的 `<cord/hald/backend.h>` 后端接缝与 `cord_clock_t` 锁步契约。
> 总览与主拍归属见 [HAL 模块总览](README.md)；接入新驱动/插件的操作步骤见 [接入新驱动与插件范式](../../04-standards/playbooks/add-driver-or-plugin.md)。

## 代码入口

- L1 公共插件 ABI 头（零 POSIX、严格单向）：`hal/include/cord/hal/{bus,device,driver,transform}.h`
- `cord-hald` 进程壳后端接缝头：`services/hald/include/cord/hald/backend.h`
- 偏移真相源：`base/contracts/abi_slots.json` 与 `base/contracts/hal_abi_slots.json`（由 `cord-rdtc --emit-abi-check` 生成断言单测，并纳入 `abidiff`）
- 动态插件：`hal/bus/ethercat/igh/`（默认唯一 `libcord-bus-igh.so`）

## 公共红线

1. 所有插件表首两字段强制为 `uint32_t abi_version` 与 `uint32_t struct_size`，严禁跨 `.so` 传递 STL、异常、`bool`、裸 `_Atomic` 或 YAML AST；
2. 动态插件统一遵守三条 ABI 纪律：① 入口/销毁符号使用 **`CORD_PLUGIN_EXPORT`** 可见性宏；② **同源分配与释放**（变长缓冲由调用方预分配或由分配者自带 `release` 回调释放，绝不跨 `.so` 移交 `malloc`/`new` 所有权）；③ **可选函数指针置 `NULL` 一律等价于返回 `CORD_ERR_UNSUPPORTED`**（借鉴 Zephyr `can.h`）；
3. 全部公共插件头必须通过 `gcc -std=c11 -Wall -Wextra -Wpadded -Werror` 与 `g++ -std=c++20 -Wall -Wextra -Wpadded -Werror` 双编，遵守 [C11 编码规范](../../04-standards/coding-c11.md) 与 [libcord ABI 演进纪律](../../02-contracts/libcord-abi.md#11-类-linux-的-6-条-abi-演进铁律we-do-not-break-userspace)。

---

## 1. `<cord/hal/driver.h>`（有状态设备协议驱动：公共基表 + 按设备类分派子表）

- **防 ABI 膨胀分层设计**：拆为公共基表 **`cord_hal_drv_base_ops_t`** 与按设备类分派的独立子函数表（**`cord_hal_actuator_ops_t` / `cord_hal_imu_ops_t` / `cord_hal_ft_ops_t` / `cord_hal_hand_ops_t` / `cord_hal_periph_ops_t`**），由 `device_class` 标识类型，并导出版本化插件描述符（`abi_magic` / `hal_abi_major/minor` / `ops_struct_size`）供 `dlopen()` 校验——未来新增传感器、直线推杆、双轴/复合从站或外设协议驱动时，旧执行器驱动二进制 ABI 零变更。
- **核心能力位（`cord_hal_drv_caps_t`）**：`CORD_HAL_DRV_CAP_POLL_ON_DISABLE`（将失能态需发全零帧维持反馈的 CAN MIT 驱动器 R1 固化为硬契约）、`ENABLE_CONFIRM`、`MODE_READBACK`、`DRIVER_TORQUE_LIMIT`、`ASYNC_FAULT_CLEAR`、`FAULT_CLEAR_ON_ENABLE`（声明使能帧自带 `FaultReset`）、`SW_MIT_FALLBACK`、`INIT_SEQUENCE`、`NATIVE_ACCEL`、`HAS_PARAMS`、`SAFETY_DIN`（支持上报硬件急停/STO 离散输入）；附带 `native_modes_mask`、`supported_modes_mask`、`supported_ff_mask[]`、`default_offline_timeout_ms`(50ms)、`default_enable_grace_ms`(200ms)。
- **公共基表（`cord_hal_drv_base_ops_t`，彻底单向依赖、零 Bus→Driver 反向回调）**：
  - 生命周期、PDO 注入与诊断：`create_pair(cfg, &rx_ctx, &tx_ctx, &ro_shared)` / **`bind_pdo(rx_ctx, tx_ctx, const cord_hal_pdo_map_t* map)`**（由装配器在 `bus->configure()` 产出 `pdo_map` 后同步注入，不经总线反向回调，保持严格 DAG）/ `destroy_pair(...)` / `get_caps(ro_shared, &caps)` / `lookup_vendor_error(ro_shared, raw_code, &info)`（RT 线程只记原码，非 RT 线程查静态表格式化）；
  - 非 RT 异步参数编解码（与 `HAS_PARAMS` 配对，纯核心严禁直操 fd，经装配器注入的抽象事务出口提交）：`tx_encode_param_req(tx_ctx, req, out_frame)` / `rx_decode_param_resp(rx_ctx, in_frame, out_resp)`。
- **统一总线帧载体与按类精简子函数表**（表名已表达设备类，去冗余命名）：
  - **统一 `cord_hal_frame_t`**（兼容 8B 经典 CAN、64B CAN-FD/BRS/EFF、串口与 EtherCAT PDO 切片；多帧设备 RX 返回位图 **`CORD_RX_F_INCOMPLETE | CORD_RX_F_COMMIT`** 控制何时原子发布 `DevRxMailbox`）；
  - **`cord_hal_actuator_ops_t`**（覆盖 `rotary_actuator` / `linear_actuator` / `continuous` 轮轴）：RX 独占 **`rx_decode(rx_ctx, in_frame, &mech_si)`**、**`rx_actual_mode(rx_ctx, &mode)`**；TX 独占 **`tx_encode(tx_ctx, mech_cmd, out_frames, &actual_sent_mode)`**、`tx_init_step(tx_ctx, rx_hint, now_ns, out_frames, &should_send)`、**`tx_safe_disable(tx_ctx, rx_hint, reason, out_frames, &should_send, &actual_sent_mode)`**、`tx_fault_clear_step(tx_ctx, rx_hint, req_seq, now_ns, out_frames, &should_send)`（均显式传入值拷贝只读 `const cord_hal_rx_hint_t* rx_hint` 含当前实测位置/状态字/故障码，不破坏 `rx_ctx`/`tx_ctx` 隔离）；**不再在驱动表暴露 `sw_mit_eval`**（软件 MIT 唯一归属 `SafetyCage` Step 8，消灭绕过限幅的双路径）；
  - **`cord_hal_imu_ops_t`**：`rx_decode(rx_ctx, in_frame, &out_imu)`；
  - **`cord_hal_ft_ops_t`**：`rx_decode(rx_ctx, in_frame, &out_ft)`；
  - **`cord_hal_hand_ops_t`**：`rx_decode(rx_ctx, in_frame, &out_hand)`、`tx_encode(tx_ctx, cmd, out_frames)`、`tx_safe_disable(tx_ctx, rx_hint, out_frames, &should_send)`；
  - **`cord_hal_periph_ops_t`**：`rx_decode(rx_ctx, in_frame, &out_periph)`、`tx_encode(tx_ctx, cmd, out_frames)`、`read_safety_din(rx_ctx, &out_din)`（可选，置 `NULL` 返 `CORD_ERR_UNSUPPORTED`）。
- **CiA402 驱动层硬防雷（归位 `hal/drivers/actuator/cia402` 与 `hal/drivers/common/`）**：
  - `tx_safe_disable` 依据 `rx_hint->mech_pos` 保持有效控制模式与当前位置，严禁将 `mode_of_operation` 写 `0` 或将 `target_position` 清 `0`（避免驱动器报模式错或关断抽动）；
  - 仅在 `0x603F` 真实厂商错误码非零时查厂商错误表，`statusword` 故障位默认错误码不走厂商查表，防止误报；无故障码时 `tx_fault_clear_step` 依据 `rx_hint->fault_code == 0` 一帧不发立返成功。

---

## 2. `<cord/hal/bus.h>`（物理总线与统一非阻塞事务池）

- **统一模型**：`SYNC_MASTER`（如 `libcord-bus-igh.so`，唯一动态 `.so`，导出 `cord_hal_bus_plugin_entry`，动态链接 `libethercat.so` 满足 LGPLv2.1 隔离）、`ASYNC_DUAL_THREAD`（`socketcan` / 全双工 `serial`）、`ASYNC_HALF_DUPLEX`（半双工 RS-485）。
- **半双工 `peripheral` 共享串口边界（M2b 落地）**：一板多外设（电源板/BMS/风扇/LED/慢 IO/吸盘）通过单一 `ASYNC_HALF_DUPLEX` 串口的**单 `io_thread`** 做停等分时轮询，无回读电源轨/IO 的影子状态（`rail_known_mask` / `desired`）仅归该单 IO 线程私有维护并单向发布至 `DevRxMailbox`（零锁）；严守 `INV-11`，禁止将 `rt` 灵巧手混挂进 `peripheral` 共享串口，也禁止在全双工双线程总线上跨 `rx_ctx`/`tx_ctx` 共享影子状态。
- **核心函数表（`cord_hal_bus_ops_t`，精简动词命名、零对驱动反向依赖）**：
  - 装配与启停：`create` / `destroy` / **`attach(bus, bind)`**（仅绑定设备帧通道、邮箱与回执 `uint32_t*` 指针）/ `configure(bus, &out_pdo_map)`（IgH 编程装配 PDO/启动 SDO/DC 并输出 `out_pdo_map` 交由装配器调 `driver->bind_pdo`，同时预建非阻塞事务池）/ `start` / **`quiesce_tx(bus)`**（单总线独立完成失能静默后停发周期帧/去激活主站以触发从站硬件看门狗，保留只读诊断句柄）/ `stop`；
  - 同步收发（`SYNC_MASTER`）：`cycle_rx(..., &rx_meta)`（返回 WKC、从站数、AL 态、DC 偏差）、`cycle_tx(..., &pll_delta_ns)`；
  - 运行期非阻塞事务：**`submit_req`** / **`poll_req`**（与 `cord_svc_poll_req` 同词序；统一承载 EtherCAT SDO 读写与 CAN/串口驱动 `param_read`/`param_write`，严禁 `ControlServiceHost` 直接阻塞争抢内核 `master_sem` 或私开 fd）；
  - 诊断与活体：`get_diag`（采用带前缀标准化总线健康 5 态 **`CORD_HAL_BUS_STATE_{ERROR_ACTIVE,WARNING,PASSIVE,BUS_OFF,STOPPED}`** + TX/RX 错误与丢帧计数，并含每条异步总线线程自增的 `bus_heartbeat` 供慢总线停摆监控）、`collect_startup_diag`（幂等，任一总线启动失败对全部总线取证防吞现场）；
  - **硬件看门狗能力位与启动校验**：总线能力位 `cord_hal_bus_caps_t` 声明 **`CORD_HAL_BUS_CAP_HW_WATCHDOG`**（表示总线/从站具备可验证的硬件看门狗，停发周期帧后能独立进入安全态）；`quiesce_tx` **严禁依赖未验证的硬件看门狗**——启动期必须经 `get_caps`/`collect_startup_diag` 核验该能力位并完成停发实测（或由配置显式声明降级），未置位时 `quiesce_tx` 仅执行软件静默停发并在诊断中标记降级，不得宣称硬件看门狗已接管。

---

## 3. `<cord/hal/transform.h>`（同步并联与肌腱耦合机构变换）

- 纯 C 定长浮点切片零堆分配接口，显式返回 **`cord_hal_transform_status_t`**（带前缀枚举 **`CORD_HAL_TRANSFORM_{OK,DIM_MISMATCH,NON_FINITE,OUT_OF_SPACE,SINGULARITY,NO_CONVERGE,INVALID_MODE}`**）并输出 **`sigma_min`（最小奇异值）** 与 `cond_number` 诊断（天然兼容 $M \ne N$ 过驱动肌腱灵巧手与方阵并联踝/腰）；
- 核心函数表 **`cord_hal_transform_ops_t`**：`create` / `destroy` / `fk(ctx, act_in, jnt_out, &diag)`、`ik(ctx, jnt_cmd, jnt_fb, act_fb, bypass, act_out, &diag)`（含关节空间力矩映射 $\tau_a = J^T \tau_j + N(J)\tau_0$ 能力，支持各向异性关节空间 `MIT` 阻抗）、**`ik_zero_pose(ctx, jnt_zero, act_zero_out)`**（专供并联机构整组原子标零事务）；该数学库（`libcord_transforms`）由 `cord-hald` 与 `cord-simd` 静态共享同源。

---

## 4. `<cord/hald/backend.h>`（`services/hald/` 自有完整 RT 硬件后端接缝、回执与 `cord_clock_t` 锁步）

- **`cord_clock_t`**：`now_mono_ns(ctx)`（真机绑定 `CLOCK_MONOTONIC`；`lockstep` CI 仿真模式下全部看门狗与 `hal/core/safety/` 心跳联锁统一消费此注入时钟，避免慢容器墙钟误报 `ESTOP`）+ `wait_next_tick(ctx, target_ns, pll_delta_ns, &actual_ns)`——真机走 `clock_nanosleep(TIMER_ABSTIME)` + DC PLL 微调，仿真/CI 锁步走 `SimPlantPDI` 步进握手（带超时防仿真崩溃挂死）。
- **完整后端接缝函数表 `cord_hal_backend_ops_t`（`MasterLoop` 唯一硬件依赖，绝不直接穿透 `RealBackend` 私有 `DevRxMailbox`）**：
  - `create` / `destroy` / `start` / `stop`；
  - `read_all(ctx, &out_si_frame, &out_bus_meta)`：统一吐出执行器（`actuators`）、实时传感器（`imus`、`ft_sensors`）、定轴手（`hands`）机械原域 SI 切片及聚合总线元数据（WKC/AL/DC/`bus_heartbeat`）；
  - `write_all(ctx, &in_si_cmd, &out_pll_delta_ns)`：统一下发机械原域 SI 指令并回传同步总线 DC PLL 偏移；
  - `get_tx_receipts(ctx, out_receipts, count)`：返回每轴实发回执（`actual_sent_mode`、`tx_disable_seq`、`rx_seq`、`local_rx_mono_ns`），`MockBackend`/`SimBridgeBackend` 走确定性内存步进实现，确保 `MasterLoop` 与 `SafetyCage` 100% 等价复测；
  - `read_safety_din(ctx, &out_din)`：聚合硬件急停/STO 离散输入（`hw_estop_asserted`、`sto_active`、`din_valid_mask`、`stamp_mono_ns`）；
  - `get_bus_diag(ctx, out_diags, count)` 与 **`quiesce_tx(ctx, bus_idx)`**：提供按总线独立静默停发与健康查询，避免 `MasterLoop` 直接持 `bus.h` 私有指针。
- **仿真接缝闭合与确定性离线故障重演**：`SimBridgeBackend` 位于 `services/hald/backends/` 内部，通过私有 `SimPlantPDI`（`/run/cord/shm/sim_plant_<id>`，内部私有 SHM，**显式豁免 `INV-17` 公开四级命名**）连接独立进程 `cord-simd`，绝不抢占上沿 `StatePDI`/`AppCmdPDI`；`MockBackend` 支持 **`--replay <raw.mcap>` 确定性离线回放**（会话/纪元锚定重写规则见 [SafetyCage 契约](safety-cage.md#2-两级多域联锁五步原子恢复重绑协议与控制面信封)），在开发机上 100% 位级重演现场跳闸。

---

## 5. `<cord/hal/device.h>`（类 Linux LDM 通用运行时设备模型、统一匹配与静态拓扑核心）

- **定位**：全系统唯一的 L1 纯 C11 通用设备实例、驱动撮合与依赖排序核心（`hal/core/device/device_core.c`，零 POSIX、零堆分配、零全局可变单例），由 `services/hald/`、`services/periphd/` 与 `ports/rtos/` 共同复用，彻底消除各进程重复维护设备槽与生命周期代码。
- **单向头边界**：`bus.h`（定义 `CORD_HAL_BUS_KIND_*`、`cord_hal_frame_t`、`cord_hal_pdo_map_t`、`cord_hal_bus_ops_t`）→ `driver.h`（定义 5 类设备驱动操作子表、`cord_hal_match_id_t`、`cord_hal_driver_desc_t`）→ `device.h`（定义 `cord_hal_device_t`、统一生命周期与静态拓扑）；`transform.h` 独立无上游 HAL 依赖。
- **通用运行时设备对象（`cord_hal_device_t`）与统一生命周期**：
  - 统一承载 `abi_version`/`struct_size`、`device_id`/`device_class`/`bus_kind`/`state`（`UNBOUND / BOUND / READY / RUNNING / FAULT / STOPPED`）、命中的 `driver` 描述符、`ro_shared` / `rx_ctx` / `tx_ctx` 双上下文指针、`caps`、总线句柄与地址绑定及错误/超时统计；
  - 提供统一生命周期原语：`cord_hal_device_init()`、`cord_hal_device_bind_driver()`、`cord_hal_device_probe()`（封装 `base_ops->create_pair` + `get_caps` + 失败自动回滚）、`cord_hal_device_start()`、`cord_hal_device_stop()`、`cord_hal_device_destroy()`。
- **静态匹配与拓扑账本**：
  - `cord_hal_match_id_t`（对标 Linux `of_device_id`）：`{ compatible, driver_data }` 哨兵表，支持同一协议驱动按型号携带只读默认参数底盘；
  - `cord_hal_driver_desc_t`（对标 `device_driver`）：除 `name`、`device_class` 与五类子表指针外，显式声明 `supported_bus_kinds_mask`（`CORD_HAL_BUS_KIND_BIT_*`）与 `match_table`；
  - `cord_hal_bus_type_desc_t`（对标 `bus_type`）：按物理总线族登记 `bus_kind`、`name` 与 `cord_hal_bus_ops_t`；
  - `cord_hal_dev_spec_t`（对标待匹配 `device`）：由 RDT 填充 `name`、`compatible`、可选 `driver_override`、`bus_kind` 与 `device_class`。
- **四道闸统一撮合（`cord_hal_device_match`）**：① 若设 `driver_override` 仅按驱动名直配；② 强检 `device_class`；③ 强检 `supported_bus_kinds_mask`（硬拦截跨总线错配，返回 `CORD_ERR_INVAL`）；④ 扫描 `match_table` 返回命中的 `driver` 与该型号的 `driver_data`。
- **静态拓扑序（`cord_hal_topo_sort`）**：采用确定性 Kahn 排序校验 `supplier → consumer`（总线 → 设备 → 变换）有向图并拒绝环路；启动按正序、停机与失败回滚按逆序，替代内核异步 `-EPROBE_DEFER`。
