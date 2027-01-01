# 开发范式 · 高频链路性能排障与优化

> 适用场景：排查 1kHz `MasterLoop` 周期超时、`libcord` 单向延迟劣化、跨板 `CTRL` 车道抖动、`BLOB_POOL` 驱逐或掉帧问题，或对热路径做性能优化。
> 唯一权威契约：[实时与安全编码规范](../realtime-and-safety.md) · [线程与时间域契约](../../01-overview/thread-and-timing.md) · [工程门禁 S1–S4 基线](../engineering-gates.md#6-s1s4-统一压测基线口径osbenchmarks)。

## 决策路径

```mermaid
flowchart TD
    A["1 固定环境与工况，采集改动前基线（P50/P99/P99.9/Max）"] --> B["2 分段定位瓶颈：唤醒 / 缺页 / 总线 / 变换 / SHM 拷贝 / 网络"]
    B --> C{"是否触及核心安全或 ABI 边界？"}
    C -->|是| D["先评审等价性与安全影响，不牺牲保护换微秒"]
    C -->|否| E["3 实施最小改动，严守零分配/零锁/无伪共享红线"]
    D --> E
    E --> F["4 同环境复测对照 + 跑全量安全/并发回归与 S1-S4"]
```

---

## 执行步骤与硬检查清单

1. **先留可复测基线（无基线不优化）**：
   - 改动前完整记录：内核版本（是否 `PREEMPT_RT`）、CPU governor（`performance`）、`isolated_cpus` 与 IRQ 亲和性、网卡 offload 状态、负载档位（关节数 / 频率 / 是否叠加 `BULK` 干扰），以及 `P50 / P99 / P99.9 / Max` 与掉帧/驱逐计数；
   - 剔除前 1s 预热，统一用 `CLOCK_MONOTONIC`（跨板用单时钟 `RTT / 2`）。
2. **先查环境与微架构地雷，再动业务逻辑**：
   - **核隔离与中断**：`cordctl diag --json` 核对 `threads[].cpu_affinity`、`mlockall_ok`、`overrun_count`，检查 EC/CAN 网卡 IRQ 与 `ksoftirqd` 是否落错核、是否误开 GRO/LRO/TSO/EEE；
   - **缺页与隐式分配**：用 `getrusage`（`ru_minflt` / `ru_majflt`）与热路径 `malloc` 拦截确认稳态 0 缺页、0 堆分配；
   - **缓存行伪共享**：用 `perf c2c` / `perf stat` 查跨核写共享变量是否落入同一 64B 缓存行，确认跨线程热点字段已 `alignas(64)` 分离；
   - **拷贝与序列化**：排查是否存在意外大对象值拷贝、未零拷贝的 `BLOB_POOL` 路径，或非 RT 日志/Tokio 回调误入隔离核。
3. **优化红线（绝不为跑分破坏安全与可移植性）**：
   - 严禁把 `ic_shm` 的 ARM64 `dmb sy` 降级为 `dmb ish` 或去掉 `-mno-outline-atomics`；
   - 严禁删除 `SafetyCage` 校验、有限性检查 `isfinite()` 或跨线程 `BLOB_POOL` `local_gen` ABA 防护；
   - 严禁在热路径为了“方便诊断”新增主动总线查询、同步日志或文件 I/O。
4. **同条件复测与回归闭环**：
   - 在与基线完全一致的机器与工况下复跑压测，给出前后 Markdown 对照表（`P50 / P99 / P99.9 / Max / 掉帧 / CPU%`）；
   - 重跑 `ASan+UBSan`、`TSan` 与 `MockBackend` 故障注入全量回归，确认性能提升未引入竞态或功能回退。
