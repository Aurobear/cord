# 开发范式 · 新增机型与 RDT 配置装配

> 适用场景：给 CordOS 接入新机型、调整关节/总线拓扑、拆分多 `Hardware Domain` / `Actuator Group`，或准备单机/双板 `deploy.yaml` 部署文件。
> 唯一权威契约：[RDT 配置规范](../../02-contracts/rdt-spec.md) · [rdt 模块约束卡](../../03-modules/rdt.md)。

## 决策路径

```mermaid
flowchart TD
    A["1 核对实物清单、URDF 关节表、总线与限位"] --> B{"所需驱动与并联变换已支持？"}
    B -->|有缺项| C["先走《接入新驱动或插件》补齐"]
    B -->|已支持| D["2 编写 robot.yaml（逻辑拓扑 + profiles + 物理/软限位）"]
    C --> D
    D --> E["3 编写 deploy.yaml（后端/物理口/CPU 核隔离/linkd 路由）"]
    E --> F["4 运行 cordctl rdt compile 过 18 条不变量"]
    F --> G["5 MockBackend + cord-record 离线冒烟与标定校验"]
    G --> H["6 仿真或板端无动作烟测 → 实机总线分步上电"]
```

---

## 执行步骤与门禁

1. **先分清逻辑与宿主**：
   - `robot.yaml` 只写宿主无关逻辑拓扑（`domains`、`buses`、`profiles`、`devices`、`transforms`、`actuator_groups`、`channel_bindings`）；**严禁出现网卡名、`/dev/tty*`、CPU 核号或跨板 IP**；
   - `deploy.yaml` 只写宿主绑定（`cpu_layout`、`domain_bindings`、`bus_bindings`、`calibration`、`linkd`）。
2. **严守限位与单位纪律**：
   - 每台执行器分清 `mechanical_limits`（物理硬限位）与 `limits.pos_limit`（运行软限位），确保满足 `mech_min < pos_min < pos_max < mech_max`（`INV-06`）；
   - `prismatic` 直线推杆必填 `screw_lead_m > 0`；`continuous` 轮式轴显式声明类型以旁路位置保护；
   - 严禁把零偏写入 `startup_sdos`（零偏唯一归 `/var/lib/cord/calibration.json`），严禁写第二套方向乘子。
3. **小机简洁、大机分域**：
   - 单主站小机可省略 `domains` 与 `actuator_groups`，由 `cord-rdtc` 自动展开为 `main` 域；
   - 多主站或需下肢/上肢故障隔离的机型，按 `fault_scope: global | local` 显式声明，确保单条物理总线归属唯一 Domain（`INV-09`）、同一并联机构输入电机严禁跨 Domain/跨核（`INV-08`）。
4. **通道命名与核隔离**：
   - 全部自定义或路由通道必须满足严格四级 `cord/<category>/<instance>/<endpoint>` 且总长 `<= 47B`（`INV-17`）；
   - 核对 `isolated_cpus ∩ housekeeping_cpus == ∅`，且 `linkd.bind_ifname` 不与任何 EtherCAT 网卡重叠（`INV-12`）。
5. **配置注释卫生**：
   - 对外交付的 YAML 只留字段含义、单位、范围与安全警示，遵守 [doc-writing-guide.md](../doc-writing-guide.md) `doc-external-config-hygiene`。
6. **逐档验证（不跳步）**：
   - `cordctl rdt validate` / `cordctl rdt compile` 0 报错，且 x86_64 与 ARM64 生成的 `layout_hash`/`calibration_hash` 一致；
   - `cord-hald --backend mock` + `cordctl diag --json` 验证线程核亲和性与所有槽位在线；
   - 实机上电前在 `DISABLED` 态确认反馈方向、物理限位与标定文件 CRC32，再按“单域/悬停 → 实机低速”推进。
