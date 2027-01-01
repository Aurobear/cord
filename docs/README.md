# CordOS 文档总导览

> 按读者角色组织的唯一文档入口：先上手跑起来，再看架构边界，需要精确字段/字节偏移时查规范参考。

## 1. 按角色快速进入

### 我要安装、部署或接入上层应用（`docs/guide/`）
- **[5 分钟快速上手](guide/quickstart.md)**：编译 `cord`、跑 `Mock` 1kHz 闭环、`cordctl` 观测与 `cord-record` 录包
- **[安装、打包与部署](guide/install-deploy.md)**：源码安装、`.tar.gz` / `.deb` 打包、ARM64 交叉部署、`systemd`/`tmpfiles.d`/`udev`
- **[上层应用接入](guide/app-integration.md)**：`find_package(cord)` 与 `pkg-config` 接入 C11/C++20 应用、控制与感知示例
- **[多机跨板通信](guide/networking.md)**：`cord-linkd` 双车道组网（CTRL UDP + BULK/SVC TCP）、路由配置与千兆有线调优
- **[异构跨核与 RTOS](guide/intercore-rtos.md)**：`ic_shm` 跨核共享内存与 `ports/rtos/` 纯核心导出（协同 `cord-bsp` + `cord-firmware`）

### 我要理解系统架构与安全机制（`docs/architecture/`）
- **[总体架构、线程模型与术语](architecture/overview.md)**：“两层一底座”、六大根域、线程分级与时间域模型（含架构与数据流 SVG）
- **[硬件抽象层与安全笼](architecture/hal-and-safety.md)**：三层解耦、`cord_hal_device_t`、1kHz 9 步闭环、`SafetyCage` 状态机与两级联锁
- **[通信底座、守护进程与工具](architecture/daemons-tools.md)**：`libcord`、`cord-rdtc`、`hald`/`periphd`/`linkd`、`simd`/`ros2d`、`cordctl`/`cord-record`

### 我要查精确契约、字节布局或错误码（`docs/reference/`）
- **[libcord C11 ABI 规范](reference/libcord-abi.md)**：37 个公开 C API、POD 尺寸、安全页布局、`BLOB_POOL`/`SVC_RING`/`ic_shm` 协议与 ABI 演进铁律
- **[RDT 配置规范](reference/rdt-config.md)**：`robot.yaml` / `deploy.yaml` 语法、18 条硬不变量与确定性哈希口径
- **[HAL 插件与后端 ABI 规范](reference/hal-plugin-abi.md)**：`<cord/hal/{bus,driver,device,transform}.h>` 与 `<cord/hald/backend.h>`
- **[全栈错误码与诊断索引](reference/error-codes.md)**：`cord_err_t` 负返回码区间与 `SafetyCage` 故障码查表
- **[BSP 职责边界契约](reference/bsp-boundary.md)**：CordOS 与底层内核/设备树/RTOS 固件的清晰隔离边界

### 我要贡献代码、扩展驱动或评估就绪度（`docs/contributing/`）
- **[编码规范与验证门禁](contributing/coding-and-gates.md)**：六大工程红线、Linux 简洁命名风格、编译器硬化与四档必跑门禁
- **[扩展开发指南](contributing/extending.md)**：新增机器人 RDT、新增总线/驱动插件、安全演进 `libcord` ABI 与性能剖析
- **[工程状态与已知风险](contributing/status-and-risks.md)**：离线门禁与实板验证矩阵、关键风险项（R1–R5）及近期路线图

## 2. 配套目录

- 下游独立构建示例：[examples/README.md](../examples/README.md)
- Linux 系统集成与打包模板：[packaging/README.md](../packaging/README.md)
- 压测套件与实板基线数据：[tools/benchmarks/BASELINE.md](../tools/benchmarks/BASELINE.md)
- 贡献指南：[CONTRIBUTING.md](../CONTRIBUTING.md)
