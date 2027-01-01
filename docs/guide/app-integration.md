# 下游应用接入指南（C11 / C++20）

CordOS 对所有上层控制、AI 策略、感知和诊断程序只暴露唯一入口——**`libcord`**（`<cord/cord.h>`）。同一份业务二进制无需修改代码，即可透明运行在真机、Mock、仿真、跨板影子通道或跨核 `ic_shm` 上。

## 1. 构建系统发现 `libcord`

### CMake（推荐）

```cmake
cmake_minimum_required(VERSION 3.22)
project(my_controller LANGUAGES CXX)

find_package(cord CONFIG REQUIRED)

add_executable(my_controller main.cpp)
target_compile_features(my_controller PRIVATE cxx_std_20)
target_link_libraries(my_controller PRIVATE cord::cord)
```

构建时传入安装前缀即可：

```sh
cmake -S . -B build -G Ninja -DCMAKE_PREFIX_PATH=/opt/cord
cmake --build build
```

### `pkg-config`（Makefile / Meson / 裸命令行）

```sh
PKG_CONFIG_PATH=/opt/cord/lib/pkgconfig \
  cc -std=c11 -O2 main.c $(PKG_CONFIG_PATH=/opt/cord/lib/pkgconfig pkg-config --cflags --libs libcord) -o main
```

完整可编译示例见仓库 [examples/hello_joint_reader](../../examples/hello_joint_reader/main.c) 与 [examples/minimal_pd_ctrl](../../examples/minimal_pd_ctrl/main.cpp)。

## 2. 四类核心原语怎么选

| 业务场景 | 选用原语 | 核心 API | 特点 |
| :--- | :--- | :--- | :--- |
| 关节状态 / 控制指令 / IMU / 六维力（定长高频） | `SNAPSHOT_RING` | `cord_chan_open` / `cord_chan_read_next` / `cord_chan_write` | 无锁 seqlock、10 µs 有界自旋、返回 `missed` 套圈数 |
| 相机图像 / 深度 / 点云（256 KB – 6 MB） | `BLOB_POOL` | `cord_blob_begin_write` / `commit_write` / `acquire_next` / `view` / `release` | 同机端到端真零拷贝，只读视图带租约保护 |
| 切态 / 标零 / 清错 / 参数读写 | `SVC_RING` | `cord_svc_open` / `cord_svc_call` | 8 槽独立 RPC（槽 0 专留安全降级与急停） |
| 急停联锁 / 多域状态与心跳监控 | `SAFETY_PAGE` | `cord_safety_open` / `cord_safety_read` | 1024B 独立多域安全页，单域卡死不阻断其它域读取 |

## 3. 写控制环的 4 条黄金纪律

1. **先看安全页再下指令**：每拍调用 `cord_safety_read()` 确认 `snap.cl1_valid == 1` 且 `snap.global.global_estop_latch == 0`，遇到急停锁存或异常立刻停发指令。
2. **指令必须原样回填会话与纪元**：从最新 `cord_joint_state_t` 读取 `hal_session_id` 与 `control_epoch`，填入 `cord_joint_cmd_t` 再写入 `cord/actuator/<group>/cmd`；HAL 重启后旧会话指令会被 `SafetyCage` 自动拒绝，防止旧策略误动作。
3. **以写者打开指令通道**：指令通道由 `cord-hald` 预创建（`READER_OWNED`），下游控制器用 `CORD_CHAN_F_OPEN_WRITER` 标志调 `cord_chan_open()` 即可获得独占写锁。
4. **遇 `CORD_ERR_SESSION_CHANGED` 重绑句柄**：说明 `cord-hald` 已重启并原子换了新 inode，关闭旧句柄并重新 `cord_chan_open()` / `cord_safety_open()` 即可无痛恢复。

## 4. 常用公共头速查

- `<cord/cord.h>`：一站式聚合头（包含以下全部头文件）
- `<cord/channel.h>` / `<cord/blob.h>` / `<cord/service.h>` / `<cord/safety.h>`：四大原语 API
- `<cord/pod/joint.h>` / `<cord/pod/imu.h>` / `<cord/pod/ft_sensor.h>` / `<cord/pod/hand.h>` / `<cord/pod/power.h>` / `<cord/pod/battery.h>` / `<cord/pod/io_bank.h>` / `<cord/pod/twist.h>` / `<cord/pod/action_chunk.h>` / `<cord/pod/blob.h>`：全套零填充冻结 POD
- `<cord/cord.hpp>`：可选薄 C++20 RAII 头文件封装（不引入额外符号依赖）

详细二进制布局与 37 个冻结 C11 API 定义见 [libcord C11 ABI 参考](../reference/libcord-abi.md)。
