#pragma once

// CordOS L2 物理总线层 Linux RT 线程配置与时间节拍辅助。
// 职责：为总线 RX/TX/IO 线程提供启动期核亲和性、SCHED_FIFO、mlockall、栈预触碰与
// CLOCK_MONOTONIC 绝对睡眠辅助；无特权降级通过显式结果结构体上报，绝不静默吞错。

#include "cord/bus/bus_types.hpp"

#include <cstdint>

namespace cord::bus {

struct RtSetupReport {
    bool affinity_ok = true;
    bool sched_fifo_ok = true;
    bool mlockall_ok = true;
    int32_t last_errno = 0;
};

/* 在目标线程入口处调用（进入主循环前完成）：设置线程名、绑核、优先级、锁页与栈预触碰。 */
[[nodiscard]] RtSetupReport apply_current_thread_rt(const ThreadConfig& cfg,
                                                    const char* thread_name) noexcept;

/* 使用 CLOCK_MONOTONIC + TIMER_ABSTIME 精确睡至 target_mono_ns（自动跳过已过期时刻）。 */
void sleep_until_mono_ns(uint64_t target_mono_ns) noexcept;

}  // namespace cord::bus
