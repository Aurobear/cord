# RDT 配置规范与原生 C/C++ 编译器契约（`base/rdt/`）

> 唯一职责：锁定 `robot.yaml`、`deploy.yaml`、`calibration.json`（含出厂备份分层）、`base/contracts/abi_slots.json`、`resolved_rdt.json` 的精确契约，以及原生 C/C++ 编译器 `cord-rdtc` 的 5 阶段流水线与 18 条启动前硬不变量（含四级命名与 `periphd` 槽位强校验）。
> 模块职责概览见 [守护进程与工具设计](../architecture/daemons-tools.md)；BSP 职责边界与启动核验契约见 [bsp-boundary.md](bsp-boundary.md)。

---

## 1. 设计目标与编译链路

`cord-rdtc` 是采用 **原生 C/C++20 实现的单二进制工具**（零外部依赖自包含 C++20 YAML/JSON/SHA-256 实现，天然支持 **x86_64 原生构建与 ARM64 交叉编译**，随安装树落盘 `<prefix>/bin/cord-rdtc`，由 `cordctl rdt compile|validate` 调用）。板端彻底零 Python 依赖，现场修改 YAML 后可随时原地重编；配置语法与类型校验以 `cord-rdtc` 的 C++20 强类型解析器为唯一真相源（`base/contracts/*.schema.json` 仅供编辑器提示与文档对照，不引入第三方 JSON Schema 运行时引擎）。

```text
  robot.yaml (逻辑硬件拓扑/profiles模板/物理与软限位/机构) ─┐
  deploy.yaml (后端/宿主物理接口/绑核/透传路由)            ─┼─▶ [ cord-rdtc (原生 C/C++ 单二进制) ]
  base/contracts/abi_slots.json (全仓 ABI 偏移真相源)        ─┘       (x86_64 原生 + ARM64 交叉)
                                                                      │
                    ┌─────────────────────────────────────────────────┴──────────────────────┐
                    ▼                                                                        ▼
        resolved_rdt.json (确定性只读 IR)                                      cord_rdt_layout.h (可选)
        ├─ channels[] / services[] / shm_regions[]                              (M7 RTOS 静态宏常量)
        ├─ buses[] / devices[] (零模板残余) / transforms[] / linkd.routes[]
        └─ layout_hash / calibration_hash / source_sha256
```

---

## 2. `robot.yaml` 规范（纯逻辑硬件拓扑）

### 2.1 硬约束与单层 `profiles:` 模板语义
1. **宿主无关**：严禁出现网卡名 `ifname`、串口路径 `/dev/tty*`、CPU 核号、IRQ、`backend` 或跨板 IP；总线只写逻辑名（如 `ec_main`、`can_upper`）。
2. **单层具名模板表 `profiles:`**（防 31 轴复制粘贴，又避免复杂多级继承）：
   - `profiles` 内严禁嵌套引用（出现 `profile:` / `extends:` 直接报错）；
   - **对象字段**：受控深合并（实例只覆盖写明的子键，保留模板其余子键）；
   - **数组字段**：默认整表替换；单轴追加启动 SDO 须使用 **`startup_sdos_append:`**（与 `startup_sdos` 互斥，且禁止与模板已有 `(index, subindex)` 冲突）。
3. **IgH EtherCAT 免 ENI 结构化声明**：模板中直接写清 `vendor_id`、`product_code`、`dc`、`sync_managers`、`pdos.{rx,tx}`（每条 entry 含 `index/subindex/bit_len/type/role`）与 `startup_sdos`（含 `type/value/complete_access`）；旧 Beckhoff ENI 仅作为可选离线转换输入，不进入运行时依赖。
4. **物理限位与软保护限位分离**：每台执行器区分 `mechanical_limits`（物理硬限位）与 `limits.pos_limit`（运行软限位），由 `INV-06` 编译期保证软限位严格落在物理限位内。
5. **多域与多执行器组原生支持（小机零样板）**：支持显式声明 `domains:`（每域定义 `fault_scope: global|local`、`cycle_us`、`heartbeat_timeout_ms`、`cascade_from`）与 `actuator_groups:`（每组严格绑定唯一 Domain，配 `cmd_timeout_ms` 与 `cmd_timeout_action: fault|hold`）。小机可省略 `domains:` 与 `actuator_groups:`，直接沿用 `channel_bindings.joints` 简写，由 `cord-rdtc` 统一展开为规范化 IR 中的隐式 `domains[0] = main` 与 `actuator_groups[0] = main`（生成标准通道 `cord/actuator/main/state` 与 `cord/actuator/main/cmd`）。

### 2.2 核心结构示范

```yaml
schema_version: "1.0"
robot: { model: "tpl_mixed_bus_biped", revision: "v1" }

# 可选：多域划分（百轴多主站 / A55+M7 对等域；小机省略时由 cord-rdtc 自动生成隐式 main 域）
domains:
  - { name: lower, fault_scope: global, cycle_us: 1000, heartbeat_timeout_ms: 20 }
  - { name: upper, fault_scope: local,  cycle_us: 2000, heartbeat_timeout_ms: 40, cascade_from: [lower] }

buses:
  - { name: ec_main,      domain: lower,      type: ethercat, cycle_us: 1000, dc_enabled: true, wkc_fault_cycles: 3 }
  - { name: can_upper,    domain: upper,      type: can,      bitrate: 1000000, can_fd: false, cycle_us: 1000, min_frame_gap_us: 20 }
  - { name: serial_power, domain: peripheral, type: serial,   electrical: rs485, duplex: half, baudrate: 115200, cycle_us: 20000 }
  - { name: serial_imu,   domain: lower,      type: serial,   electrical: ttl,   duplex: full, baudrate: 921600, cycle_us: 2000 }

profiles:
  cia402_servo_large:
    class: rotary_actuator       # rotary_actuator | linear_actuator | hand | imu | ft_sensor | power_board | battery | io_bank | camera | lidar
    joint_type: revolute         # revolute (rad/Nm，默认) | prismatic (m/N，直线推杆须填 screw_lead_m) | continuous (轮式连续旋转，允许省略 pos_limit)
    exec_class: rt               # rt | peripheral | perception（执行类别，与命名域 domains[] 严格区分）
    compatible: "generic,cia402-servo"
    safety_critical: true
    required_for_start: true
    offline_action: estop        # estop | fault（默认 estop；严禁自动恢复）
    enable_confirm_timeout_ms: 200
    motor_specs: { gear_ratio: 18.0, encoder_bits: 17, screw_lead_m: 0.0, rated_effort: 60.0, peak_effort: 150.0, max_velocity: 14.0 }  # 动态量纲例外（随 joint_type 取 Nm|N 与 rad/s|m/s，禁混写别名）
    mechanical_limits: [-1.35, 1.35]
    limits: { effort_limit: 120.0, velocity_limit: 12.0, pos_gain: [180.0, 6.0] }
    ethercat:
      vendor_id: 0x00001001
      product_code: 0x00002001
      dc: { assign_activate: 0x0300, sync0_cycle_ns: 1000000, sync0_shift_ns: 250000, sync1_cycle_ns: 0, sync1_shift_ns: 0 }
      sync_managers:
        - { index: 0, direction: output, watchdog: disable }
        - { index: 1, direction: input,  watchdog: disable }
        - { index: 2, direction: output, watchdog: enable  }
        - { index: 3, direction: input,  watchdog: disable }
      pdos:
        rx:
          - pdo_index: 0x1600
            sm: 2
            entries:
              - { index: 0x6040, subindex: 0x00, bit_len: 16, type: u16, role: controlword }
              - { index: 0x6060, subindex: 0x00, bit_len: 8,  type: i8,  role: mode_of_operation }
              - { index: 0x607A, subindex: 0x00, bit_len: 32, type: i32, role: target_position }
              - { index: 0x60FF, subindex: 0x00, bit_len: 32, type: i32, role: target_velocity }
              - { index: 0x6071, subindex: 0x00, bit_len: 16, type: i16, role: target_torque }
        tx:
          - pdo_index: 0x1A00
            sm: 3
            entries:
              - { index: 0x6041, subindex: 0x00, bit_len: 16, type: u16, role: statusword }
              - { index: 0x6061, subindex: 0x00, bit_len: 8,  type: i8,  role: mode_of_operation_display }
              - { index: 0x6064, subindex: 0x00, bit_len: 32, type: i32, role: actual_position }
              - { index: 0x606C, subindex: 0x00, bit_len: 32, type: i32, role: actual_velocity }
              - { index: 0x6077, subindex: 0x00, bit_len: 16, type: i16, role: actual_torque }
              - { index: 0x603F, subindex: 0x00, bit_len: 16, type: u16, role: error_code }
      startup_sdos:
        - { index: 0x60C2, subindex: 0x01, type: u8, value: 1, complete_access: false }

  mit_can_medium:
    class: rotary_actuator
    exec_class: rt
    compatible: "generic,mit-can-actuator"
    safety_critical: true
    required_for_start: true
    enable_confirm_timeout_ms: 200
    motor_specs: { gear_ratio: 18.0, encoder_bits: 14, rated_effort: 20.0, peak_effort: 48.0, max_velocity: 18.0 }
    mechanical_limits: [-1.75, 1.75]
    limits: { effort_limit: 36.0, velocity_limit: 15.0, pos_gain: [60.0, 2.5] }
    can:
      frame_format: standard
      rx_id_offset: 0x100
      mit_bounds: { pos_rad: [-12.5, 12.5], vel_rad_s: [-30.0, 30.0], torque_nm: [-48.0, 48.0], kp: [0.0, 500.0], kd: [0.0, 5.0] }

  can_hand_6dof:
    class: hand
    exec_class: rt
    compatible: "generic,can-hand-6dof"
    safety_critical: false
    required_for_start: false
    slot_size_bytes: 256
    dof: 6
    can: { frame_format: standard, master_id: 0, band_stride: 128 }

  serial_power_v2:
    class: power_board
    exec_class: peripheral
    compatible: "cord,power-board-v2"
    safety_critical: false
    required_for_start: true
    serial_protocol: { status_channel: 0x01, query_period_ms: 100, rail_ctrl_channel: 0x05, led_channel: 0x02, fan_channel: 0x06, rail_initial: {} }

  rgbd_cam_usb:
    class: camera
    exec_class: perception       # 不挂实时 fieldbus，独立进程走 Blob 池
    compatible: "generic,rgbd-usb"
    transport: usb
    streams:
      - { stream_name: color, slot_type: image_blob, width: 1280, height: 720, pixel_format: rgb8, fps: 30, ring_depth: 12, blob_slot_bytes: 2764928 } # 含 128B cord_blob_hdr_t，编译期向上 align4096

devices:
  - name: leg_l_ankle_m0
    profile: cia402_servo_large
    bus: ec_main
    direction: 1
    ethercat:
      alias: 0
      position: 4
      startup_sdos_append:
        - { index: 0x6072, subindex: 0x00, type: u16, value: 800, complete_access: false }
    limits: { pos_limit: [-1.2, 1.2], effort_limit: 90.0, position_confirm_effort: 45.0 }
  - { name: leg_l_ankle_m1, profile: cia402_servo_large, bus: ec_main, direction: -1, ethercat: { alias: 0, position: 5 }, limits: { pos_limit: [-1.2, 1.2], effort_limit: 90.0 } }
  - { name: waist_yaw_m,    profile: mit_can_medium, bus: can_upper, direction: 1, can: { can_id: 0x01 }, limits: { pos_limit: [-1.57, 1.57], effort_limit: 32.0 } }
  - { name: hand_right,     channel_instance: hand_r, profile: can_hand_6dof, bus: can_upper, can: { slave_id: 1, can_id_band: [0x080, 0x0FF] } }
  - name: power_main
    profile: serial_power_v2
    bus: serial_power
    serial_protocol: { rail_initial: { speaker: 0, arm_48v: 1 } }
    batteries:
      - { name: battery_left,  channel_instance: battery_l, channel: 0x03, presence: required,  query_period_ms: 200, required_for_start: true }
      - { name: battery_right, channel_instance: battery_r, channel: 0x04, presence: removable, query_period_ms: 200, required_for_start: false }
  - name: aux_io_0
    channel_instance: io_aux
    class: io_bank               # 通用数字/模拟 IO 组（继电器/气泵/灯带/风扇/非力控夹爪，走 cord_io_bank_t）
    exec_class: peripheral
    compatible: "cord,io-bank-serial"
    bus: serial_power
    safety_critical: false
    required_for_start: false
  - name: imu_torso
    class: imu
    exec_class: rt
    compatible: "generic,serial-imu"
    bus: serial_imu
    frame_id: "imu_torso_link"
    safety_critical: true
    required_for_start: true
  - name: camera_head
    channel_instance: cam_head   # 显式映射至四级通道 L3 <instance>（省略时默认取设备 name，受 INV-17 强检）
    profile: rgbd_cam_usb
    slot: "head_camera"          # 通用具名槽位，由 INV-16 查同构型内唯一性，不在编译器里硬编码固定机型词表
    frame_id: "head_camera_optical_link"

transforms:
  - name: left_ankle
    kind: parallel_ankle_2dof
    params: { variant: "standard", side: left }
    default_mode: solved
    allow_cross_bus: false
    inputs:
      - { axis: 0, device: leg_l_ankle_m0, direction: 1,  fixed_offset: 0.0 }
      - { axis: 1, device: leg_l_ankle_m1, direction: -1, fixed_offset: 0.02 }
    output_types: [revolute, revolute]
    solved_output_limits: [{ min: -0.85, max: 0.65 }, { min: -0.35, max: 0.35 }]
    solved_output_direction: [1, 1]

# 多执行器组声明（每组严格归属唯一 Domain；单组小机可省略本段，沿用 channel_bindings.joints 简写）
actuator_groups:
  - name: lower
    domain: lower
    fault_scope: global          # 可选（默认继承所属 Domain；单主站人形可在同一 Domain 下将下肢设为 global、上肢设为 local）
    state_ring_depth: 16
    cmd_ring_depth: 16
    cmd_timeout_ms: 30
    cmd_timeout_action: fault    # 承重下肢断流立即保护停机
    slots:
      - { slot: 0, joint_name: leg_l5_joint,    source: transform, ref: left_ankle, output_index: 0, direction: 1, ignore: false }
      - { slot: 1, joint_name: leg_l6_joint,    source: transform, ref: left_ankle, output_index: 1, direction: 1, ignore: false }
    groups:
      - { name: leg_l_ankle, start_slot: 0, count: 2 }
  - name: upper
    domain: upper
    fault_scope: local           # 局部组故障仅对该组下发 DISABLE 并置组锁存，不连坐同域或跨域 global 承重下肢
    state_ring_depth: 16
    cmd_ring_depth: 16
    cmd_timeout_ms: 100
    cmd_timeout_action: hold     # 上肢/力控灵巧手空闲或进程退出自动内部悬停，不触发整机故障
    slots:
      - { slot: 0, joint_name: waist_yaw_joint, source: direct,    ref: waist_yaw_m, direction: 1, ignore: false }
      - { slot: 1, source: sparse }

channel_bindings:
  imu:     { ring_depth: 16, slots: [{ slot: 0, role: main, ref: imu_torso }] }
  hand:    { state_ring_depth: 8, cmd_ring_depth: 8, slots: [{ slot: 0, role: right, ref: hand_right }] }
  power:   { ring_depth: 4,  slots: [{ slot: 0, role: main, ref: power_main }] }
  battery: { ring_depth: 4,  slots: [{ slot: 0, role: left, ref: power_main.battery_left }, { slot: 1, role: right, ref: power_main.battery_right }] }
  io_bank: { state_ring_depth: 4, cmd_ring_depth: 4, slots: [{ slot: 0, role: aux, ref: aux_io_0 }] }
  high_level:                    # 显式可选声明高层意图通道（归上层策略/运控进程创建与消费，不进入 cord-hald 主拍）
    action_chunk: { enabled: true, max_horizon: 32, ring_depth: 8 }
    twist:        { enabled: true, ring_depth: 8 }
```

---

## 3. `deploy.yaml` 规范与标定分层策略

```yaml
schema_version: "1.0"
deploy:
  robot_id: "biped_01"                 # 多机同网隔离前缀
  node_id: "ctrl_node"                 # 多板部署节点唯一标识（如 x86_ctrl / orin_ai）
  robot_model: "tpl_mixed_bus_biped"    # 须与 robot.yaml 一致
  bsp_profile: "generic_arm64_rt"      # 仅声明逻辑 BSP profile 名称（不写死内核补丁或 DTS，详见 bsp-boundary.md）
  backend: real                        # real | mock | mujoco
  # safety_master: linux               # 可选（默认 linux，全 Linux 部署可省略；车规级异构域控支持 rtos）
  # mujoco: { model_xml: "/opt/cord/models/tpl_mixed_bus_biped.xml", clock_mode: wall_realtime, mjcf_mode: serial_joint }

cpu_layout:
  isolated_cpus: [1, 2, 3]             # 仅限 cord-hald 实时线程、专用 EC/CAN IRQ、1kHz 运控
  housekeeping_cpus: [0]               # OS 杂务、Service 线程、cord-linkd、cord-record、cord-ros2d

# 可选：按 Domain 绑定运行核、独立/同进程模式与主时钟（单域小机省略本段，沿用顶层 master_clock）
domain_bindings:
  lower:
    host_core: linux                   # linux | rtos（如车规级 R52 / 验证板 Zephyr M7）
    process_mode: shared               # shared（同 cord-hald 绑核线程）| standalone（独立 cord-hald --domain lower）
    master_clock: { source: ethercat_dc, bus: ec_main, period_us: 1000, dc_pll_enabled: true }
    thread: { cpu: 1, sched_policy: SCHED_FIFO, sched_priority: 95 }
  upper:
    host_core: linux
    process_mode: shared
    master_clock: { source: rt_timer, period_us: 2000 }
    thread: { cpu: 2, sched_policy: SCHED_FIFO, sched_priority: 92 }

periphd:
  enabled: true                        # 独立非 RT 外设守护进程（承载 exec_class==peripheral 的电源/BMS/IO Bank）
  cpus: [0]                            # 必须是 housekeeping_cpus 子集
  safety_slot: 11                      # 可选 0..11（省略时由 cord-rdtc 自动分配唯一保留槽位，强制挂 estop_only_mask，见 INV-18）

master_clock:                          # 单域简写入口（若配置了 domain_bindings 则以 domain_bindings 为准）
  source: ethercat_dc                  # ethercat_dc | rt_timer
  bus: ec_main
  period_us: 1000
  dc_pll_enabled: true
  thread: { cpu: 1, sched_policy: SCHED_FIFO, sched_priority: 95 }

bus_bindings:
  ec_main:
    # host_core: linux                 # 可选（默认 linux，全 Linux 部署可省略；异构域控支持 rtos + zephyr_* 驱动）
    driver: igh
    master_index: 0
    ifname: "eth1"                     # 严禁与 linkd.bind_ifname 重叠
    disable_offloads: true             # 启动核查关闭 GRO/LRO/TSO/EEE/中断合并
    cycle_thread: { cpu: 1, sched_priority: 95 }
    irq_affinity: { device_irqs: [1], ksoftirqd_prio: 92 }
  can_upper:
    driver: socketcan
    ifname: "can0"
    tx_thread: { cpu: 2, sched_priority: 90 }
    rx_thread: { cpu: 2, sched_priority: 91 }
    irq_affinity: { device_irqs: [2] }
  serial_power: { driver: posix_serial, port: "/dev/ttyUSB0", io_thread: { cpu: 0, sched_priority: 40 } }
  serial_imu:   { driver: posix_serial, port: "/dev/ttyUSB1", rx_thread: { cpu: 3, sched_priority: 88 } }

perception_bindings:
  camera_head: { serial_number: "SYNTH-CAM-0001", worker_cpus: [0] }

calibration:
  path: "/var/lib/cord/calibration.json"              # 唯一运行期最高优先级真相源
  factory_backup: "/etc/cord/factory-calib/calibration.json"  # 可选只读出厂备份
  allow_missing_or_zero: false                        # backend == real 时编译器强制锁死 false

linkd:
  enabled: true
  bind_ifname: "eth0"
  ctrl_endpoint: "tcp/198.51.100.10:7447"
  bulk_endpoint: "tcp/198.51.100.10:7448"
  cpus: [0]                            # 必须是 housekeeping_cpus 子集
  routes:
    - { channel: "cord/actuator/lower/state",       direction: export, rate_hz: 100, qos_class: ctrl }
    - { channel: "cord/sensor/imu_torso/state",     direction: export, rate_hz: 100, qos_class: ctrl }
    - { channel: "cord/motion/policy/action_chunk", direction: import, rate_hz: 50,  qos_class: ctrl }
    - { channel: "cord/sensor/cam_head/color",      direction: export, rate_hz: 30,  qos_class: bulk }
  service_routes:
    - { service: "cord/sys/control/rpc", direction: export, qos_class: ctrl } # 细粒度 op 白名单下推至 ControlServiceHost 服务端校验，linkd 仅做服务级路由白名单
    - { service: "cord/sys/periph/rpc",  direction: export, qos_class: ctrl }
```

### 标定与自省文件持久化契约（含标定优先级与 `manifest.d` 独立持久锁铁律）
1. **`/var/lib/cord/calibration.json` 永远拥有唯一最高优先级**：顶层强制含 `schema_version: "1.0"`、`robot_model`、`calibration_hash`、`updated_at_utc`、`actuators[]`（按物理执行器名升序存 `zero_offset`、`joint_type`）与尾部 **`crc32c`**（全栈统一 **CRC32C (Castagnoli)**；覆盖除 `crc32c` 键外按 UTF-8 键序紧凑序列化无多余空白的规范化 JSON 字节）；现场更换电机并标零写入此路径后，下次重启必须加载最新现场零偏。
2. **损坏严禁回退出厂备份**：一旦 `/var/lib/cord/calibration.json` 存在但 CRC32C 或 `calibration_hash` 校验失败（`CORD_FAULT_RDT_CALIB_CORRUPT`），处理终态统一为**启动阻断级永久锁死 `DISABLED` 锁存**（不得自动回退出厂备份，不得进入 `HOLDING`/`RUN`，绝不允许零偏归零），而非无出边 `ESTOP`。
3. **只读 `/etc/cord/factory-calib/` 仅作两类用途**：① 全新出厂装机且 `/var/lib/cord/calibration.json` 文件**不存在**时的首次初始化基线；② 运维人员显式执行 `cordctl calibrate restore-factory` 时的受控回滚源。
4. **电机极性唯一归 `robot.yaml`**：严禁在 `calibration.json` 中增加第二套“电机个体方向乘子”，避免与 `robot.yaml` 的 `direction` 双重取反及绕过 `calibration_hash`。
5. **多进程/多板只读自省分片目录 `/run/cord/manifest.d/<producer>.json` 与独立持久锁协议**：每个本机守护进程（如 `hal_main`、`hal_upper`、`periphd`、`cam_head`）以及 `cord-linkd` 镜像的每个远端 `<node_id>` 各自独占一个分片文件（含 `schema_version: "1.0"`、`producer`、`origin_node_id`、`layout_hash`、`ic_layout_hash`、`control_service`、`domains[]`/`actuator_groups[]`/`channels[]`/`calibration_summary`）。**防 `rename` 丢锁铁律**：活体锁**绝不加在被 `rename` 替换的 `.json` inode 上**，而是统一加在独立持久锁文件 **`/run/cord/locks/manifest.<producer>.lock`**（永不 `unlink`，写者启动先持字节 `0` `F_OFD_SETLK` 独占写锁，再对 `.json` 执行 `tmp + rename` 原子更新，进程存续期持续持锁）；**不落盘共享聚合文件**，由 `cordctl`、`cord-record` 与上层 App 启动时扫描 `/run/cord/manifest.d/*.json`，对每片用 `F_OFD_GETLK` 探查对应 `manifest.<producer>.lock` 字节 `0`——未持锁的死进程残留分片直接跳过，若发现同 `producer` 重复或同通道 `schema_hash` 冲突则显式报 `CORD_ERR_SCHEMA_MISMATCH` 诊断。

---

## 4. 类型化通道布局、`resolved_rdt.json` 与三枚哈希口径

### 4.1 类型化通道映射表（严格四级 `cord/<category>/<instance>/<endpoint>`，真相源 `base/contracts/abi_slots.json`）

| 域 / 类别 | 标准四级通道或服务示例 | 存储模型 (`kind`) | C 结构体 | `stride` (B) | 默认 `ring_depth` |
| :--- | :--- | :--- | :--- | ---: | ---: |
| `sys`（安全页） | `cord/sys/safety/state` | `safety_page` | `cord_safety_page_t` | `1024` | 固定单页（12 Domain 槽） |
| `sys`（自省） | `/run/cord/manifest.d/<producer>.json`（配独立锁 `/run/cord/locks/manifest.<producer>.lock`） | 只读静态自省 | Canonical JSON（`schema_version: "1.0"` + `layout_hash`） | 变长 | 独占分片原子替换（兼 `op=manifest_get`） |
| `sys`（控制面） | `cord/sys/control/rpc`（主 `cord-hald` 独占；独立 `cord-periphd` 独占 `cord/sys/periph/rpc`；独立进程域独占 `cord/sys/hal_<domain>/rpc`） | `svc_ring` | 8 槽双半区（槽 0 专留急停；`local_shm` 单向载荷 64KB → 单环总计 ≈1.05MB；`ic_shm` 4KB → ≈66KB） | 可配 | `8` |
| `sys`（仿真复位） | `cord/sys/sim/rpc` | `svc_ring` | 8 槽双半区（仅 `cord-simd` 启用） | 可配 | `8` |
| `actuator`（关节组） | `cord/actuator/<group>/state` 与 `cord/actuator/<group>/cmd`（单组默认 `main`） | `snapshot_ring` | `cord_joint_state_t` / `cord_joint_cmd_t` | `128` | `16`–`64` / `16` |
| `actuator`（定轴手） | `cord/actuator/hand_r/state` 与 `cord/actuator/hand_r/cmd` | `snapshot_ring` | `cord_hand_state_t` / `cord_hand_cmd_t` | `256` | `8` / `8` |
| `sensor`（实时 IMU） | `cord/sensor/imu_torso/state` | `snapshot_ring` | `cord_imu_t` | `128` | `16` |
| `sensor`（六维力） | `cord/sensor/ft_foot_l/state` | `snapshot_ring` | `cord_ft_sensor_t` | `128` | `16` |
| `sensor`（感知流） | `cord/sensor/cam_head/color`（及 `depth`/`compressed`/`info`/`rpc`、`cord/sensor/lidar_head/points`） | `blob_pool` | `cord_blob_hdr_t`(128B) + 原始页对齐池 | `128` + Blob | `sum(inflight)+2..64` |
| `periph`（电源板） | `cord/periph/power_main/state` | `snapshot_ring` | `cord_power_state_t` | `256` | `4` |
| `periph`（电池 BMS） | `cord/periph/battery_l/state` | `snapshot_ring` | `cord_battery_state_t` | `128` | `4` |
| `periph`（通用 IO） | `cord/periph/io_aux/state` 与 `cord/periph/io_aux/cmd` | `snapshot_ring` | `cord_io_bank_t` | `128` | `4` / `4` |
| `motion`（策略轨迹） | `cord/motion/policy/action_chunk`（上层策略→运控） | `snapshot_ring` | `cord_action_chunk_hdr_t`(128B)+步数组 | `align64` | `8` |
| `motion`（速度意图） | `cord/motion/locomotion/twist`（上层导航→运控） | `snapshot_ring` | `cord_twist_cmd_t` | `128` | `8` |
| `app`（树外开放） | `cord/app/<module>/<endpoint>`（用户自由扩展） | `snapshot_ring` / `blob_pool` / `svc_ring` | 业务自定义 POD / JSON | 可配 | 可配 |

> `base/contracts/abi_slots.json` 记录全部结构体（含 `cord_shm_hdr_t`、`cord_safety_page_t`、5 个内部控制头、12 个公开控制结构体、2 个值对象、业务 POD、`<cord/hal/*.h>` 插件表与 `cord_wire_hdr_t`）字段偏移、尺寸与错误码/位图常量，C 构建期由 `cord-rdtc --emit-abi-check` 生成 `CORD_STATIC_ASSERT` + `-Wpadded` 逐项验证。**`schema_hash` 演进铁律**：为保证 [libcord-abi.md](libcord-abi.md) §1.1 第 3 条“占用 POD 尾部 `reserved[]` 新增 0 值兼容字段不破坏既有二进制”真正生效，定长 POD 的 `schema_hash` 锁定为稳定类型指纹 **`SHA-256(struct_name, total_bytes, abi_major)` 的前 8 字节按小端解释为 `uint64_t`**（不再哈希 `reserved[]` 里的可选兼容新字段名；变长 `cord_action_chunk_hdr_t` 额外叠加 `max_horizon`/`dof_count`/`step_format`/`step_stride`），具体字段单调兼容交由 `CORD_STATIC_ASSERT` 与 `abidiff` 门禁守护。本地 SHM 路径固定按“去掉前导 `cord/` 后将 `/` 替换为 `.`”一一映射至 `/run/cord/shm/<category>.<instance>.<endpoint>`（例：`cord/actuator/lower/state` → `/run/cord/shm/actuator.lower.state`）。

### 4.2 `resolved_rdt.json` 顶层字段与哈希体系（规范化小端二进制流 + 内置纯 C SHA-256）

顶层必含：`ir_version`、`generator`、`hashes{layout_hash, layout_hash_u64, ic_layout_hash_u64, calibration_hash, source_sha256}`、`robot`、`deploy`、**`safety_page`**（显式给出 `active_domain_mask`、`global_critical_mask`、`estop_only_mask` 与 `periphd_safety_slot`，作为全机安全页创建的唯一配置真相源，杜绝各进程手填掩码分歧）、`domains[]`（含 `domain_id` 0..11、`fault_scope`、`cascade_from`、`host_core`、`control_service`、`bus_names`、`group_names`）、`actuator_groups[]`（每组含 `fault_scope`，每槽含 `joint_name`、`joint_type` 与限位）、`channels[]`（含 `name/domain/kind/slot_type/c_struct/schema_hash/stride/count/ring_depth/shm_path/total_bytes/slots/groups`）、`services[]`（一进程一控制环：`cord/sys/control/rpc`、可选 `cord/sys/periph/rpc`、`cord/sys/hal_<domain>/rpc` 及业务服务）、`buses[]`、`devices[]`（全部已展开，含 `channel_instance`、`frame_id` 与 `frame_id_hash`，零模板引用）、`transforms[]`、`linkd`。

> **跨架构哈希确定性与 64 位截断铁律**：`layout_hash`、`ic_layout_hash` 与 `calibration_hash` **严禁对浮点文本做字符串哈希**（防 x86_64 与 ARM64 浮点字符串格式化尾差导致板端原地重编锁死 `/var/lib/cord/calibration.json`）。`cord-rdtc` 将参与哈希的字段按固定域序编码为**规范化小端二进制流**（定长整数按小端写入、UTF-8 字符串写 `u32 len + raw bytes`、IEEE-754 `double` 统一将 `-0.0` 归零为 `+0.0` 并拒 `NaN/Inf` 后按小端 8 字节写入），喂给内置纯 C SHA-256；**所有 64 位 `*_u64` / `schema_hash` 统一取 SHA-256 摘要前 8 字节按小端编码为 `uint64_t`**。

1. **`layout_hash` 与独立 `ic_layout_hash`**（前 64 位存 SHM 头与安全页，**明确排除 `ir_version`** 防止工具链小版本升级误触发全网不兼容）：
   - `layout_hash`：哈希 `safety_page`（域掩码与槽数）+ 本机实时与控制面通道/服务布局元数据；
   - **`ic_layout_hash`**：**仅哈希 `safety_page` 与实际驻留跨核 `ic_shm` 的通道与服务布局**——Linux 侧增删 USB 相机或 `cord/app/*` 通道绝不改变 `ic_layout_hash`，避免无谓重刷实时核 RTOS 固件；单通道 `open()` 默认只核对自身 `schema_hash` 与 `(slot_stride, slot_count)`。
2. **`calibration_hash`**（绑定 `/var/lib/cord/calibration.json`）：按**物理执行器名排序**哈希影响机械零点的最小集合——`robot.model` + 各执行器 `{name, class, joint_type, compatible, direction, gear_ratio, screw_lead_m, encoder_bits}` + 各并联机构 `{name, kind, params, inputs[].{axis, device, direction, fixed_offset}, output_types, solved_output_direction}` + `actuator_groups[].slots[]` 绑定映射。**明确排除** `pos_gain`、安全限幅、`deploy.yaml`、感知设备与外设（禁止在 `startup_sdos` 写零偏寄存器如 `0x607C`，零偏统一归 `calibration.json`）。
3. **`source_sha256`**：记录 `robot.yaml`、`deploy.yaml`、`abi_slots.json` 原始字节 SHA-256；`cord-hald` 启动时若同目录存在源 YAML 且字节哈希失配，直接拒启并提示重跑 `cordctl rdt compile`。
4. **M4 可选固件头与 M1 自动 ABI 校验生成**：
   - `cord-rdtc --emit-rtos-header` 从同一内存 IR 输出 `cord_rdt_layout.h`（`CORD_*` 宏常量），与 `resolved_rdt.json` 严格同源；
   - **`cord-rdtc --emit-abi-check`** 直接消费 `abi_slots.json` 生成纯 C11/C++20 `_Static_assert` 单测源码并接入 `ctest`（零 Python），防止 11+ 个结构体的偏移与尺寸在手工同步中漂移。

---

## 5. `cord-rdtc` 5 阶段流水线与 18 条必检硬不变量

| 阶段 | 职责 | 错误码域 |
| :--- | :--- | :---: |
| **Stage 1 · Parse & Schema** | 算 `source_sha256`；严模式解析 YAML（拒重复键）；校验 `schema_version`、字段类型/未知键，强检 `deploy.robot_id` 与 `deploy.node_id` 仅匹配 `^[a-z][a-z0-9_]{0,15}$` | `RDT_E1xx` |
| **Stage 2 · Profile Expand** | 禁 `profiles` 嵌套；执行对象受控深合并 + 数组整表替换 + `startup_sdos_append` 校验追加 | `RDT_E2xx` |
| **Stage 3 · Invariants** | 执行下方 18 条跨段拓扑/协议/安全/核隔离/命名/跨板无环检查（一次收集全部报错） | `RDT_E3xx` |
| **Stage 4 · Layout & Hash** | 按 `base/contracts/abi_slots.json` 算 64B/4096B 对齐布局与 `schema_hash`/`layout_hash`/`calibration_hash` | `RDT_E4xx` |
| **Stage 5 · Atomic Emit** | 临时文件写入 + `rename` 原子落盘 `resolved_rdt.json`（及可选 `cord_rdt_layout.h`） | `RDT_E5xx` |

### 18 条启动前硬不变量（违反即编译失败）

1. **INV-01 模板单层无嵌套**：`profiles.*` 禁含 `profile`/`extends`；`startup_sdos` 与 `startup_sdos_append` 互斥且 `(index, subindex)` 不冲突。
2. **INV-02 总线与宿主绑定对齐**：`backend == real` 时每条逻辑总线必有唯一 `bus_bindings`，协议类型匹配，物理口/主站号不复用。
3. **INV-03 EtherCAT PDO/DC 完备与复合从站唯一**：同总线 `(alias, position, sub_axis)` 唯一（单轴默认 `sub_axis=0`，支持双轴/复合 EtherCAT 从站）；`vendor_id`/`product_code` 非零；PDO `sm` 方向一致；驱动必选 `role` 齐全；`sync0_cycle_ns` 与 `bus.cycle_us` 整倍对齐且 `0 <= shift < cycle`。
4. **INV-04 CAN ID 区间防撞**：汇总同总线全部单 ID、推导 RX 偏移、灵巧手 `can_id_band`/`[slave_id*128, +127]` 与辅电机 ID，闭区间交集必须为空。
5. **INV-05 串口协议与双工一致**：同串口共享会话的命令通道号唯一；`duplex` 与 `compatible` 要求一致；半双工共享串口所有挂靠子设备必须同属 `exec_class == peripheral`。
6. **INV-06 安全限值、物理限位嵌套与三类关节量纲**：单位中性强检 `0 < effort_limit <= peak_effort`、`0 < velocity_limit <= max_velocity`、`position_confirm_effort <= effort_limit`；`joint_type == prismatic` 强制 `screw_lead_m > 0`；`revolute`/`prismatic` 强检 `pos_limit` 有限且满足 **`mech_min < pos_min < pos_max < mech_max`**（声明 `mechanical_limits` 时）；**`joint_type == continuous`（轮式连续旋转）允许省略 `pos_limit`/`mechanical_limits` 且在 `CSV`/`CST` 下豁免 `mit_bounds.pos_rad` 校验**；其余 CAN MIT 限值须落在 `mit_bounds` 内。
7. **INV-07 执行器机构独占**：每台执行器至多绑定 1 处（直驱槽或唯一一个并联机构输入），禁止共享。
8. **INV-08 并联机构完备与同域/同核约束**：`inputs.axis` 连续 `0..N-1`；输出数组长度等于 `output_dof`；默认同总线（跨总线需显式 `allow_cross_bus: true`），且**严禁将同一并联机构的耦合输入电机拆分到不同的 `Domain` 或不同的 `host_core`**。
9. **INV-09 物理总线与执行器组唯一域归属与槽位无重叠**：**每条物理总线须显式声明归属唯一 1 个命名 `Domain`（单域小机自动归 `main`；外设总线归 `peripheral`）**（防多 `MasterLoop` 抢主站与 `quiesce_tx` 跨域误停；单主站人形上下肢隔离通过在 `actuator_groups[]` 级声明 `fault_scope: local | global` 实现）；每个 `Actuator Group` 严格归属**唯一 1 个 `Domain`**（严禁跨核/跨 Domain 混写同一张 `AppCmdPDI`）；每组 `slot` 连续从 `0` 开始、全机非 `sparse` `joint_name` 全局唯一、`groups` 不越界不重叠；`domains` + `periphd` 安全槽总数 `<= 12`、`domains[].name` 匹配 `^[a-z][a-z0-9_]{0,15}$`（上限 16B，防 `hal_<domain>` 超 20B 撞 `INV-17`）且 `cascade_from` 依赖图无环。
10. **INV-10 安全关键必为启动必需**：`safety_critical == true` 强制 `required_for_start == true`。
11. **INV-11 执行类别隔离**：`exec_class == perception` 禁进实时区，`exec_class == peripheral` 与 `rt` 分区隔离（严禁将 `rt` 灵巧手混挂进 `peripheral` 共享串口）。
12. **INV-12 CPU/IRQ 隔离与网卡分离**：`isolated_cpus ∩ housekeeping_cpus == ∅`；RT 总线与 EC/CAN IRQ 落隔离核；`linkd` 与感知落非隔离核；`linkd.bind_ifname` 禁与任何 EC 网卡重叠。
13. **INV-13 `linkd` 单向路由、本地影子托管例外与跨板 DAG 无环**：同板同通道禁双向同时声明；**本板本地无 HAL 生产/消费该通道时（如算力盒节点），允许 `cord-linkd` 作为跨板本地影子 SHM 唯一托管者按 `routes` 预创建并持锁**（禁止 `import` 覆盖本板 HAL 已生产的通道）；多板 `--cluster` 校验跨板路由无环且单目的单源。
14. **INV-14 主拍时钟合法性**：`ethercat_dc` 必指已启 DC 的 EC 总线且周期相等；纯 CAN 或非 `real` 后端强制 `rt_timer`。
15. **INV-15 真机标定安全门禁**：`backend == real` 强制 `allow_missing_or_zero == false` 且 `calibration.path` 为绝对路径。
16. **INV-16 感知与传感器槽位/`frame_id` 与 `BLOB_POOL` 深度强校验**：已启用感知设备与 IMU 的 `frame_id` 必非空且仅含合法标识符（`[a-z0-9_-]`），同构型内 `slot` 唯一；`cord-rdtc` 计算确定性 FNV-1a 64 位 `frame_id_hash` 并把 `frame_id` 原串写入 `resolved_rdt.json`，**绝不在编译器中硬编码单一机型槽位词表**；所有 `blob_pool` 通道强检 `sum(max_inflight_per_reader) + 2 <= ring_depth <= 64`、`blob_slot_bytes >= 128 + raw_frame_bytes` 且禁止挂入 `ic_shm`。
17. **INV-17 通道与服务严格四级命名与长度强校验**：全部生成的通道与服务名（含 `linkd.routes` / `service_routes` 及 `channel_instance` 映射结果）必须精确匹配正则 **`^cord/(sys|actuator|sensor|periph|motion|app)/[a-z][a-z0-9_]{0,19}/[a-z][a-z0-9_]{0,15}$`**，且同时满足 4 条硬规则：① **显式校验总字节长度 `<= 47`**（严丝合缝适配 `cord_shm_hdr_t.name[48]` 含结尾 `\0`，防止四段分别取满 51B 超限）；② 各段仅允许 ASCII 小写字母、数字与下划线（严禁 `.`、`-` 与大写字母），确保本地 SHM 路径 `/run/cord/shm/<category>.<instance>.<endpoint>` 与四级逻辑名严格一一可逆映射；③ 5 个平台保留域（`sys`/`actuator`/`sensor`/`periph`/`motion`）仅允许由对应平台子系统与约定端点词使用；④ 树外业务自定义通道/服务统一归入 `cord/app/<module>/<endpoint>` 开放域，同样强制校验正则、`<= 47B` 总长上限且同机不得重名。
18. **INV-18 `periphd` 安全页保留槽位与掩码铁律**：当 `deploy.periphd.enabled == true` 时，`cord-rdtc` 必须为其分配（或校验用户显式声明的）唯一 `periphd_safety_slot ∈ [0..11]` 且不与任何 `domains[].domain_id` 冲突，将该槽位写入 `resolved_rdt.json:safety_page.active_domain_mask` 与 `estop_only_mask`，并**强检该槽位严禁落入 `global_critical_mask`**；所有进程启动时从 `resolved_rdt.json:safety_page` 读取同一组掩码（打开已存在安全页时核对 `cord_safety_info_t` 掩码一致）。**硬急停源铁律**：硬急停/STO 物理回路必须直连 RT 域（`cord-hald` 或 RTOS 安全岛），**禁止 `cord-periphd` 作为唯一硬急停源**；`periphd` 挂在 `estop_only_mask` 仅作为辅助软件/电源板上报通路；`cord-periphd` 进程失联时主控须上报 `CORD_FAULT_BUS_PERIPH_STALE` 告警并允许配置降级策略。
