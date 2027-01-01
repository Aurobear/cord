# 全局已知风险台账（RISKS）

> 唯一职责：记录容易在重构或优化中被误删的防御性设计、底层硬件/并发隐式契约与跨平台踩坑结论。改动涉及以下模块前必读对应条目，避免重蹈覆辙。
> 编号规则：`R1..Rn` 永久递增不复用；新增条目须说明**触发条件 → 实际后果 → 强制防线**。

---

## 硬件与安全笼防回退风险（继承自真机踩坑 + CordOS 新架构）

| 编号 | 影响模块 | 什么场景触发 | 实际会出什么事 | 强制防线（严禁删除或绕过） |
| :---: | :--- | :--- | :--- | :--- |
| **R1** | `hal/drivers/actuator`（失能态需发全零帧维持反馈的 CAN MIT 驱动器） | 失能态停止发帧或发非零帧 | 驱动器在无周期帧时停止回传位置/故障反馈，导致标零与断链判断误报 | `<cord/hal/driver.h>` 固化能力位 `CORD_HAL_DRV_CAP_POLL_ON_DISABLE` + 回归单测 |
| **R2** | `hal/core/safety`（`CalibrationTx`） | 下发 `DISABLE` 指令当拍立即允许标零 | 关节仍有惯性滑行或失能帧尚未落总线，标零写入错误零偏 | `SystemFsm` 设 `DISABLING_PENDING → DISABLED_CONFIRMED`（等各活跃总线 `tx_disable_seq` 推进 ≥2 拍），且 `CAL_PREPARE` 强检 `|vel| < v_still` |
| **R3** | `hal/core/safety`（`CalibrationTx`） | 总线断链冻结旧帧时执行标零 | 标零读取冻结的陈旧反馈位置，重新上线后关节大幅跳变 | `CAL_PREPARE` 强检 `hasRx && fresh(<=50ms) && error==0` |
| **R4** | `base/rdt/`（`cord-rdtc`） | 配置缺失 `torque_limit` 时静默回退默认值 0 | 上机使能后电机无力矩跌落或保护失效 | `INV-06` 启动前硬检 `0 < torque_limit <= peak_effort` 且软限位严格嵌套于物理限位内 |
| **R5** | `services/hald/src`（`MasterLoop`） | 1kHz RT 主拍线程与非 RT RPC 线程共用互斥锁读写命令槽 | 非 RT 线程持锁被抢占，导致 1kHz `SCHED_FIFO` 主拍优先级反转超周期甚至触发 RT throttle | `SafetyCage` 由 `MasterLoop` 单线程独占（零内部互斥锁）；非 RT 侧统一经 16 槽无锁 SPSC `HalCtrlQueue` 投递 |
| **R6** | `base/libcord/`（`ic_shm`） | ARM64 交叉编译未关 outline atomics 或对 Non-Cacheable 共享区使用 LL/SC / LSE RMW 指令，或把 `pgprot_writecombine` 发布屏障 `dsb st`/`dsb sy` 错写成 `dmb sy`/`dmb ish` | ARM64 对 Non-Cacheable 跨核区执行独占原子指令会触发硬件同步异常；`dmb sy` 不足以保证写合并缓冲落盘，导致 RTOS 核不可见 | 开启 `CONFIG_CORD_IC_SHM=y` 强制加 `-mno-outline-atomics`；`ic_load` 用 `dmb sy`、`ic_store` 用 `dsb st`、`ic_full` 用 `dsb sy`；CI 用 `objdump` + `nm -u` 全量审计零 LL/SC 与 LSE（含 `casal`/`ldaddal`/`stadd*`/`ldaxrb`）指令及 `__aarch64_*` 辅助符号 |
| **R7** | `services/linkd/` & `services/hald/src` | 跨板网络重传或迟到的上一轮 `ESTOP` RPC 包携 `target_hal_session_id == 0` 抵达刚重启的 `cord-hald` | 新启动的正常 `cord-hald` 被上一轮迟到包直接拍入无出边 `ESTOP` 终态 | 跨板转发严禁 `target_hal_session_id == 0` 通配符（仅本机直连 `local_shm` 豁免），跨板一律匹配当前会话 ID |
| **R8** | `services/linkd/` & `base/libcord/`（`BLOB_POOL`） | ① 发送线程与 Tokio `on_drop` 线程跨线程释放已被换代回收的旧租约；② 停机时先空等 `active_leases == 0` 再 `z_close()`；③ 写者强拆活跃租约/按 `lease_timeout_ms` 保底驱逐导致覆写正在读取的槽位 | ① 旧租约误清同槽新租约的 `pinned_mask` 引发数据撕裂/UAF；② 对端断网半开队列挂死导致退出永久死锁；③ 读端读到被覆写帧导致数据撕裂 | ① `cord_blob_release()` 首检 `lease->gen != h->local_gen[s]` 立返 `LEASE_EVICTED` 不动位图；② `cord-linkd` 退出严格先 `z_close()` 触发 `on_drop`，再限时等 `active_leases == 0`，最后 `cord_blob_close()`；③ **zero-tear 铁律：活跃租约绝不强行回收**，`lease_timeout_ms` 仅告警；死读者由写者 `F_OFD_GETLK` 抢锁 + `reader_epoch` 校验回收；所有非最新槽均被活读者钉住时 `cord_blob_begin_write()` 返 `CORD_ERR_POOL_EXHAUSTED` 丢新帧，绝不覆写正在读取的槽位 |
| **R9** | `services/hald/src` & `base/libcord/` | 信号处理函数（`SIGINT`/`SIGTERM`）内打日志、拿锁或做文件 I/O，或 RT 线程未做 `mlockall` / 栈预触碰 | 触发重入死锁或毫秒级缺页/磁盘阻塞，导致 1kHz 周期超时与硬件看门狗急停（旧仓真机 3.5s 教训） | 信号 handler 仅允许写 `sig_atomic_t` 或 `eventfd`；RT 线程进主循环前必完成 `mlockall` 与栈预触碰 |
| **R10** | `hal/core/safety` & `hal/core/transforms` | 对外部浮点做 `if (x > limit)` 比较而未先校验 `isfinite(x)` | `NaN` 比较恒返回 `false`，直接绕过软限位与力矩保护下发给驱动器 | 全部外部浮点入口强检 `isfinite()`，范围裁决统一写成正向包含 `if (!(x >= min && x <= max))` |
