# CordOS 系统集成与部署模板

本目录提供面向 Ubuntu / Debian / Arch 等 systemd Linux 发行版的生产部署模板（安装树会自动复制到 `<prefix>/share/cord/packaging/`）：

| 文件 | 作用 | 目标路径 |
| :--- | :--- | :--- |
| `tmpfiles.d/cord.conf` | 开机自动创建 `/run/cord/{shm,locks,manifest.d}`（tmpfs，`cord` 组可写） | `/etc/tmpfiles.d/cord.conf` |
| `udev/99-cord-ic-shm.rules` | 自动为 `/dev/cord_ic_shm0` 设置 `0660 root:cord` 权限 | `/etc/udev/rules.d/99-cord-ic-shm.rules` |
| `systemd/cord-hald@.service` | 1 kHz 硬件安全域服务（含 `CPUAffinity`、`SCHED_FIFO`、`LimitMEMLOCK=infinity`） | `/etc/systemd/system/cord-hald@.service` |
| `systemd/cord-linkd.service` | 跨板透明网桥服务（绑定非隔离 housekeeping 核，参数来自 `/etc/cord/linkd.env`） | `/etc/systemd/system/cord-linkd.service` |
| `systemd/cord-periphd.service` | 非实时本体外设守护进程（电源/BMS/IO Bank） | `/etc/systemd/system/cord-periphd.service` |

完整安装、打包（`.tar.gz` / `.deb`）与启用步骤见 [安装与部署指南](../docs/guide/install-deploy.md)。
