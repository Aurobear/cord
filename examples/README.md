# CordOS 下游应用接入示例

本目录包含独立于 CordOS 源码树的最小下游工程，均通过标准的 `find_package(cord CONFIG REQUIRED)` 链接已安装的 `cord::cord`：

| 示例 | 语言 | 演示内容 |
| :--- | :--- | :--- |
| [hello_joint_reader](hello_joint_reader/) | 纯 C11 | 无锁读取任意关节状态通道（本机 Mock / 真机 / 跨板 `cord-linkd` / 跨核 `ic_shm` 同一份二进制免改码运行） |
| [minimal_pd_ctrl](minimal_pd_ctrl/) | C++20 | 标准控制环：读全局安全页 → 读关节状态 → 继承 `hal_session_id`/`control_epoch` 写控制指令 |

## 编译方式

先安装 CordOS（例如 `make install` 安装到 `build/cord/x86_64/install` 或 `/opt/cord`），再独立构建任一示例：

```sh
cmake -S examples/hello_joint_reader -B /tmp/cord-ex-reader -G Ninja \
  -DCMAKE_PREFIX_PATH=$PWD/build/cord/x86_64/install
cmake --build /tmp/cord-ex-reader
```

完整运行示例（对接 `cord-hald --backend mock`）见 [5 分钟快速上手](../docs/guide/quickstart.md) 与 [下游应用接入指南](../docs/guide/app-integration.md)。
