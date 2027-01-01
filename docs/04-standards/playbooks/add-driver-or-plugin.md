# 开发范式 · 接入新驱动、总线或变换插件

> 适用场景：为 CordOS 新增电机/传感器/外设协议驱动（`hal/drivers/<class>/`）、新物理总线（`hal/bus/`）或新并联/肌腱变换（`hal/core/transforms/`），包括树外私有驱动（`CORD_EXTRA_MODULES`）。
> 唯一权威契约：[HAL 模块总览](../../03-modules/hal/README.md) · [4 套纯 C 插件 ABI](../../03-modules/hal/plugin-abi.md) · [C++20 编码规范](../coding-cpp20.md)。

## 决策路径

```mermaid
flowchart TD
    A["1 明确器件类型、总线协议、实时域归属与原生能力"] --> B{"属于哪一档扩展？"}
    B -->|电机/传感器/变换| C["2A 编译期静态插件（纯核心 rt_pure_core）"]
    B -->|LGPL 或闭源商业总线 SDK| D["2B 运行期动态 .so 插件（仅 Linux，纯 C ABI）"]
    B -->|相机/雷达/重型外围| E["2C 独立非 RT 进程（走 libcord BLOB_POOL）"]
    C --> F["3 按 <cord/hal/*.h> 实现双上下文 rx_ctx/tx_ctx 与能力位"]
    D --> F
    F --> G["4 接入单元测试 + 故障注入回归 + check_style/link_purity"]
    E --> G
```

---

## 执行步骤与门禁

1. **先判实时域与归属目录（绝不放错层）**：
   - 1kHz 关节/主 IMU/六维力/定轴手协议编解码 → `hal/drivers/{actuator,imu,ft,hand}/`（公共子协议 helper 如 CiA402/Modbus RTU/MIT-CAN 放 `hal/drivers/common/`；**L1 纯核心**，禁 POSIX/异常/堆分配）；
   - 电源板/BMS/通用 IO 编解码 → 放入 `hal/drivers/periph/`（同源 L1 纯核心），运行期由独立非 RT 进程 `services/periphd/`（`cord-periphd`）托管，**禁止混挂 RT 进程**；
   - 相机/雷达 → 独立感知进程走 `BLOB_POOL`，**严禁塞进 `hal/core/` 或 `services/hald/`**；
   - 厂商原味 SDK 源码必须密封放独立 `sdk/` 子目录并附 `SDK_VERSION.txt`（`cpp-sdk-sealed`）。
2. **协议编解码与双上下文隔离（`driver.h`）**：
   - 必须通过 `create_pair` 分离只读 `ro_shared`、RX 独占 `rx_ctx` 与 TX 独占 `tx_ctx`，严禁在驱动内加互斥锁或跨线程共享可变成员；
   - `rx_decode` **只输出机械原域 SI**（单位严格按 `design-si-units`），不叠加软零偏与关节槽方向（由 `MasterLoop` 统一处理）；
   - 如实声明 `cord_hal_drv_caps_t`（例如失能态需持续发全零帧维持反馈的驱动必须声明 `CORD_HAL_DRV_CAP_POLL_ON_DISABLE`；使能帧带 `FaultReset` 的声明 `FAULT_CLEAR_ON_ENABLE`）；
   - `tx_safe_disable` 必须参考 `rx_hint->mech_pos` 输出安全失能帧，严禁把 CiA402 模式写 `0` 或位置清 `0` 导致关断抽动。
3. **非阻塞参数通道与错误映射**：
   - 在线参数/SDO 读写统一走 `bus.h` 的 `submit_req` / `poll_req`，纯核心严禁私开 fd 或阻塞等待；
   - 驱动器原始错误码原样存入 `vendor_error`，仅在非 RT 路径经 `lookup_vendor_error()` 查静态表，未命中固定回退 **`CORD_FAULT_DRV_VENDOR_UNMAPPED`**。
4. **插件 ABI 与配置接入**：
   - 静态插件在对应 `Kconfig`/`defconfig` 登记 `CONFIG_CORD_<SUBSYS>_<NAME>`；树外私有驱动通过 `CORD_EXTRA_MODULES` 挂接，不改开源主仓；
   - 若新增动态 `.so` 插件，须同步更新 `scripts/check_link_purity.sh` 白名单并核验 `DT_RUNPATH = $ORIGIN:$ORIGIN/..:$ORIGIN/../..`。
5. **验收五步（先通信后协议，先离线后真机；任一步失败立即停步回滚至上一步排查）**：
   - **步 1 · 编译与门禁过**：`rt_pure_core` 档位零告警 + `check_style.sh` 确认无 POSIX include 与热路径堆分配 + `check_link_purity.sh` 通过；
   - **步 2 · 协议编解码单测过**：覆盖正常帧、边界帧、畸形/截断帧、`NaN`、端序与失能/清错/使能确认流程；
   - **步 3 · 故障注入回归过**：`MockBackend` 复测断链、使能超时、单轴过流/慢漂与恢复；
   - **步 4 · 仿真或离线回放过**：`SimBridgeBackend` 或 `MockBackend --replay <raw.mcap>` 闭环验证变换与安全笼联动；
   - **步 5 · 实机台架分阶段过**：总线连通 → 延迟抖动 → 失能反馈验证 → 低限幅单轴使能。
