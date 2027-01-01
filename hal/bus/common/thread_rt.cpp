// CordOS L2 物理总线层 Linux RT 线程与绝对时间节拍辅助实现。

#include "thread_rt.hpp"

#include "cord/bus/bus_types.hpp"

#include <cerrno>
#include <cstddef>
#include <cstring>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <time.h>

namespace cord::bus {

namespace {

constexpr uint64_t kNsPerSec = 1000000000ull;
constexpr std::size_t kMaxPrefaultBytes = 256u * 1024u;
constexpr std::size_t kPageStrideBytes = 4096u;
constexpr std::size_t kMaxPthreadNameLen = 15u;

/* 通过局部固定栈缓冲区按页步进触碰，避免进入 1kHz 循环后发生首次栈缺页。 */
void prefault_thread_stack(uint32_t requested_bytes) noexcept {
    if (requested_bytes == 0u) {
        return;
    }
    const std::size_t clamped =
        requested_bytes > kMaxPrefaultBytes ? kMaxPrefaultBytes : static_cast<std::size_t>(requested_bytes);
    /* x86_64/ARM64 栈向下增长，从高地址端向低地址步进触碰调用方紧邻的工作栈页。 */
    volatile uint8_t stack_buf[kMaxPrefaultBytes];
    for (std::size_t offset = 0u; offset < clamped; offset += kPageStrideBytes) {
        stack_buf[kMaxPrefaultBytes - 1u - offset] = 0u;
    }
    stack_buf[kMaxPrefaultBytes - clamped] = 0u;
    const uint8_t sink = stack_buf[kMaxPrefaultBytes - 1u];
    (void)sink;
}

}  // namespace

RtSetupReport apply_current_thread_rt(const ThreadConfig& cfg, const char* thread_name) noexcept {
    RtSetupReport report{};

    if (thread_name != nullptr && thread_name[0] != '\0') {
        char truncated[kMaxPthreadNameLen + 1u]{};
        std::size_t idx = 0u;
        while (idx < kMaxPthreadNameLen && thread_name[idx] != '\0') {
            truncated[idx] = thread_name[idx];
            ++idx;
        }
        truncated[idx] = '\0';
        (void)pthread_setname_np(pthread_self(), truncated);
    }

    if (cfg.cpu_core >= 0 && cfg.cpu_core < CPU_SETSIZE) {
        cpu_set_t cpuset;
        CPU_ZERO(&cpuset);
        CPU_SET(static_cast<std::size_t>(cfg.cpu_core), &cpuset);
        const int rc = pthread_setaffinity_np(pthread_self(), sizeof(cpuset), &cpuset);
        if (rc != 0) {
            report.affinity_ok = false;
            report.last_errno = rc;
        }
    }

    if (cfg.rt_priority > 0) {
        sched_param param{};
        param.sched_priority = cfg.rt_priority;
        const int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
        if (rc != 0) {
            report.sched_fifo_ok = false;
            report.last_errno = rc;
        }
    }

    if (cfg.enable_mlockall != 0u) {
        if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
            report.mlockall_ok = false;
            report.last_errno = errno;
        }
    }

    prefault_thread_stack(cfg.stack_prefault_bytes);
    return report;
}

void sleep_until_mono_ns(uint64_t target_mono_ns) noexcept {
    timespec ts{};
    ts.tv_sec = static_cast<time_t>(target_mono_ns / kNsPerSec);
    ts.tv_nsec = static_cast<long>(target_mono_ns % kNsPerSec);
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR) {
        /* 仅忽略信号中断，外层周期循环负责检查退出标志 */
    }
}

}  // namespace cord::bus
