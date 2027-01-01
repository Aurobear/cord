# CordOS 全栈统一术语表

> 唯一职责：定义 CordOS 全部核心技术词的唯一词义、代码词根与边界；任何文档、配置键与代码命名不得使用与本表相反或未定义的同义变体。
> 命名词法与物理量单位规范见 [接口、命名与注释规范](../04-standards/interface-and-style.md)。

---

## 1. 架构与抽象层术语

| 术语 | 唯一代码词根 / 路径 | 精确定义 | 常见误用（禁止） |
| :--- | :--- | :--- | :--- |
| **CordOS** | `cord` / `os/` | 本仓库的通用分布式机器人底层平台（“两层一底座”），对外唯一公开底座为 `libcord` | 不再泛称 `robot_os` 或混用旧仓 `robot_` 前缀 |
| **Hardware Domain（硬件域）** | `domain` / `HalDomain` | 最小“独立主时钟 + 独立局部 `SafetyCage` + 独立 64B 安全页槽位”执行与安全单元（上限 12 域，小机默认 1 域 `main`） | 不可与“进程”划等号：多个 Domain 可同进程绑不同核，也可拆独立进程或下沉 RTOS 核 |
| **Actuator Group（执行器组）** | `actuator_group` / `cord/actuator/<group>/*` | 按部位与自然频率组织的定长关节/执行器通道（复用 128B `cord_joint_*_t`）；每组严格归属唯一 1 个 Domain，可独立配置 `fault_scope` 与 `cmd_timeout_action` | 禁止跨 Domain/跨核混写同一组 `AppCmdPDI` |
| **Slot（槽位）** | `slot` | 一帧 `SNAPSHOT_RING` 载荷数组内的定长元素索引（从 `0` 连续编号），或 `cord_safety_page_t` 中的单个 64B Domain 行，或 `SVC_RING` 中的单个 RPC 通道槽 | 不得把物理从站地址（EtherCAT `position` / CAN `can_id`）称为 `slot` |
| **Channel（通道）** | `cord_chan_*` / `cord_blob_*` | 单写者、多读者的连续状态/指令/大包数据流，底层为 `SNAPSHOT_RING` 或 `BLOB_POOL`，命名强制四级 `cord/<category>/<instance>/<endpoint>` | 不称 `topic`（仅 ROS 2 旁路桥外侧才称 topic） |
| **Service（服务）** | `cord_svc_*` | 一进程独占一个 8 槽双半区 `SVC_RING` 的低频控制面 RPC 端点（如 `cord/sys/control/rpc`），承载 UTF-8 JSON 信封 | 禁止多进程共享同一 `SVC_RING` 服务端锁 |
| **Safety Page（安全页）** | `cord/sys/safety/state` | 全系统唯一只读镜像的 `1024B` 多域安全真相源（`CL0` 元数据 + `CL1` 全局行 + `CL2..CL13` 12 域独立 `seqlock` 槽） | 禁止在多个业务通道各自维护独立安全标志副本 |
| **Manifest（只读拓扑自省）** | `/run/cord/manifest.d/<producer>.json` | 类 Linux `sysfs` 的运行时分片自省目录（配独立持久锁 `/run/cord/locks/manifest.<producer>.lock`，读端扫目录聚合），记录各进程发布的 Domain/Group/Channel/Service 与标定摘要 | 不可替代 `resolved_rdt.json` 作为 `cord-hald` 启动输入 |
| **RDT（Robot Device Tree）** | `base/rdt/` / `cord-rdtc` | 描述逻辑硬件拓扑的 `robot.yaml` + 描述宿主物理接口与核绑定的 `deploy.yaml`，经原生 `cord-rdtc` 编译为确定性只读 IR `resolved_rdt.json` | 禁止把硬件拓扑写进编译期 `Kconfig` |

---

## 2. 会话、纪元与状态版本术语（事件 × 字段唯一轮换矩阵）

> 唯一权威：本表锁定所有会话、纪元与修订号的精确作用域与轮换时机（消除旧文档中混用的 `hal_session_id` 歧义与未定义 `writer_epoch`；业务 POD 中的 `hal_session_id` 字段对单域通道填 `domain_session_id`，对全局通道填 `global_session_id`）。

| 术语 | 精确字段名 | 作用域 | 触发事件与变化规则 |
| :--- | :--- | :--- | :--- |
| **SHM Instance ID** | `shm_instance_id` | 单个 SHM 文件 inode | **换代**：每次新建或重启 `rename()` 替换 SHM 文件时生成非零随机值 |
| **Global / Domain Session ID** | `global_session_id` / `domain_session_id` | 全局主控 / 单个 Domain | **换代**：进程或域启动时生成唯一非零 32 位 ID（跨板 `target_hal_session_id` 按单域/全域对应锚定） |
| **Writer Session ID** | `writer_session_id` | 常驻下行通道写者 | **换代**：下行常驻通道（`AppCmdPDI`）新写者抢占字节 0 锁时在持锁态读旧值 `+1` 回写（不换 inode） |
| **Control Epoch（控制纪元）** | `active_epoch` / `control_epoch` | 单个 Domain | **换代**：故障跳闸、退准入、三段排空停准入或五步恢复重使能时单调递增（`0` 为未激活） |
| **State / Domain Revision** | `state_revision` / `domain_revision` | 全机 / 单个 Domain | **同代**：仅运行期修改限幅（`effort_limit_set`）、切机构形态（`mech_mode_set`）、`DISABLED_CONFIRMED` 标零时递增；控制面 `expected_revision` 单域比 `domain_revision`、`domain="all"` 比 `state_revision` |

| 事件 \ 轮换字段 | `shm_instance_id` | `global/domain_session_id` | `writer_session_id` | `active_epoch` | `state/domain_revision` |
| :--- | :---: | :---: | :---: | :---: | :---: |
| 同代改限幅 / 切形态 / 标零 | 不变 | 不变 | 不变 | 不变 | **递增** |
| 上层运控进程重启接管下行通道 | 不变 | 不变 | **递增** | 不变 | 不变 |
| 故障跳闸 / 重使能恢复 | 不变 | 不变 | 不变 | **递增** | 不变 |
| `cord-hald` / 域进程重启 | **换新** | **换新** | 重置 | 重置为 0 | 重置 |
| 修改 `robot.yaml` 拓扑重编 | **换新**（伴随 `layout_hash` 变更） | **换新** | 重置 | 重置为 0 | 重置 |

---

## 3. 硬件抽象与传输介质术语

| 术语 | 唯一归属 | 精确定义 | 边界说明 |
| :--- | :--- | :--- | :--- |
| **Pure Core（纯核心）** | `hal/{core/{safety,transforms},drivers}` | 零 POSIX/Linux 依赖、零异常/RTTI、零堆分配的纯逻辑层 | 同一份源码既编进 Linux `services/*` 也支持导出至 RTOS 固件 |
| **OS Shell（宿主壳）** | `hal/bus/` + `services/hald/` | 承载线程、绑核、信号、文件原子落盘与 OS 总线收发的平台适配层 | 严禁把安全裁决或协议编解码上移至 OS 壳 |
| **Backend（硬件后端）** | `<cord/hal/backend.h>` | 位于 `SafetyCage` + `Transform` 之下、物理总线之上的 SI 域接缝（`Real` / `Mock` / `SimBridge`） | 仿真与真机共用同一套安全笼与机构变换 |
| **Driver（设备协议驱动）** | `<cord/hal/driver.h>` | 有状态协议编解码器，强制拆分为只读 `ro_shared` + RX 独占 `rx_ctx` + TX 独占 `tx_ctx`，只吐机械原域 SI | 不持有软件零偏与整机状态机；不直操文件描述符 |
| **Bus（物理总线）** | `<cord/hal/bus.h>` | 负责帧收发、定时/异步线程调度与非阻塞事务池（`SYNC_MASTER` / `ASYNC_DUAL_THREAD` / `ASYNC_HALF_DUPLEX`） | 不理解关节、机构或安全笼业务语义 |
| **Transform（机构变换）** | `<cord/hal/transform.h>` | 同步并联或肌腱耦合机构的纯数学正/逆运动学与力矩映射库（`libcord_transforms`） | `cord-hald` 与 `cord-simd` 静态共享同源实现 |
| **`local_shm` / `ic_shm`** | `base/libcord/` | `local_shm` 为同机 `/run/cord/shm/` tmpfs 共享内存；`ic_shm` 为异构域控 Linux↔RTOS 的 Non-Cacheable 跨核共享区（默认 `CONFIG_CORD_IC_SHM=n`） | 两者共享相同 POD 布局，但屏障与无 RMW 约束更严于 `ic_shm` |
| **Dual-Lane（双车道）** | `services/linkd/` | `cord-linkd` 独立建两条 Zenoh 会话与端口：`CTRL`（`:7447`，高频低延迟控制/状态/RPC）与 `BULK`（`:7448`，大包图像/点云可丢帧） | 消除 TCP 队头阻塞（HoL） |

---

## 4. 外设与故障分级术语

| 术语 | 定义 | 运行位置与故障影响 |
| :--- | :--- | :--- |
| **`rt_sensor`** | 主 IMU、足端/腕端六维力等进入 1kHz 闭环的实时传感器 | 归所属 RT `HalDomain` 走 `SNAPSHOT_RING`；主 IMU 离线触发 `ESTOP` |
| **`peripheral`** | 电源板、BMS 电池、继电器/风扇/灯带/气泵等慢速本体外设 | 物理隔离在独立非 RT 进程 `cord-periphd`；仅经 `estop_only_mask` 主动报急停，自身崩溃不连坐运控 |
| **`perception`** | 相机、激光雷达、触觉阵列等大带宽传感器 | 独立非 RT 进程走 `BLOB_POOL` + `BULK` 懒开；绝不进入 RT 核 |
| **`fault_scope: global \| local`** | 故障传播域属性（可声明于 Domain 级或单主站 Actuator Group 级） | `global` 故障联锁触发整机降级或急停；`local` 故障仅卸力本域/本组，绝不连坐 `global` 承重下肢 |

---

## 5. 官方缩写与专有组件登记表（新缩写须先登记后用）

| 缩写 / 专名 | 完整展开与唯一含义 | 对应规范路径 / 符号 |
| :--- | :--- | :--- |
| `chan` / `svc` | Channel（连续数据流通道）/ Service（8 槽控制面 RPC 服务） | `cord_chan_*` / `cord_svc_*` |
| `drv` / `ft` / `din` | Driver（设备协议驱动）/ Force-Torque（六维力传感器）/ Discrete Input（安全离散输入） | `cord_hal_drv_*` / `cord_ft_sensor_t` / `cord_hal_safety_din_t` |
| `PDI` / `StatePDI` / `AppCmdPDI` | Process Data Image；文档中分别泛指本域上行执行器状态通道（`cord/actuator/<group>/state`）与下行常驻指令通道（`cord/actuator/<group>/cmd`） | `SNAPSHOT_RING` |
| `HalCtrlQueue` | 每 Domain 1 条的 16 槽无锁 SPSC 内部队列，供非 RT `ControlServiceHost` 向 1kHz `MasterLoop` 投递控制指令 | `services/hald/src/` |
| `Quiescent Teardown` | 三段式静默排空（停准入 → 结算在途失能帧与租约 → DAG 逆序释放） | [safety-cage.md](../03-modules/hal/safety-cage.md) |
