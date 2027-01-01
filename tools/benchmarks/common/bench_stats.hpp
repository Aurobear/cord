/**
 * @file bench_stats.hpp
 * @brief CordOS 压测公共统计、零热路径分配采样容器与宿主机环境元数据采集辅助。
 *
 * 唯一职责：为 S1–S4 及 S1_100DOF 压测提供预分配延迟样本收集、分位数计算（P50/P99/P99.9/Max）、
 * 精确单调睡眠与临时 CORD_RUNTIME_DIR 隔离清理（全栈零 Python）。
 */

#pragma once

#include <cord/error.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <sched.h>
#include <string>
#include <sys/utsname.h>
#include <unistd.h>
#include <vector>

namespace cord::bench {

struct LatencySummary {
    uint64_t count = 0u;
    double p50_us = 0.0;
    double p99_us = 0.0;
    double p999_us = 0.0;
    double max_us = 0.0;
    double mean_us = 0.0;
};

class SampleBuffer final {
public:
    explicit SampleBuffer(std::size_t capacity) : samples_(capacity, 0u), capacity_(capacity) {}

    /* 热路径零堆分配写入（超过预设容量时停止追加并记录溢出数） */
    inline void record_ns(uint64_t ns) noexcept {
        if (count_ < capacity_) {
            samples_[count_] = ns;
            count_ += 1u;
        } else {
            overflow_ += 1u;
        }
    }

    [[nodiscard]] LatencySummary compute() {
        LatencySummary s{};
        s.count = count_;
        if (count_ == 0u) {
            return s;
        }
        std::sort(samples_.begin(), samples_.begin() + static_cast<std::ptrdiff_t>(count_));

        double sum = 0.0;
        for (std::size_t i = 0u; i < count_; ++i) {
            sum += static_cast<double>(samples_[i]);
        }
        const auto pick = [this](double q) -> double {
            const double rank_f = std::ceil(q * static_cast<double>(count_));
            const std::size_t rank = (rank_f <= 1.0) ? 1u : static_cast<std::size_t>(rank_f);
            const std::size_t idx = std::min(count_ - 1u, rank - 1u);
            return static_cast<double>(samples_[idx]) * 1e-3;
        };
        s.p50_us = pick(0.50);
        s.p99_us = pick(0.99);
        s.p999_us = pick(0.999);
        s.max_us = static_cast<double>(samples_[count_ - 1u]) * 1e-3;
        s.mean_us = (sum / static_cast<double>(count_)) * 1e-3;
        return s;
    }

    [[nodiscard]] uint64_t overflow_count() const noexcept { return overflow_; }

private:
    std::vector<uint64_t> samples_;
    std::size_t capacity_ = 0u;
    std::size_t count_ = 0u;
    uint64_t overflow_ = 0u;
};

struct HostEnvInfo {
    std::string kernel_release = "unknown";
    std::string machine = "unknown";
    std::string cpu_governor = "unknown";
    std::string affinity_mask = "unknown";
};

inline HostEnvInfo collect_host_env() {
    HostEnvInfo info{};
    struct utsname uts{};
    if (::uname(&uts) == 0) {
        info.kernel_release = uts.release;
        info.machine = uts.machine;
    }
    std::ifstream gov("/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor");
    if (gov.is_open()) {
        std::getline(gov, info.cpu_governor);
    }
    cpu_set_t set;
    CPU_ZERO(&set);
    if (::sched_getaffinity(0, sizeof(set), &set) == 0) {
        std::string mask;
        for (int cpu = 0; cpu < CPU_SETSIZE; ++cpu) {
            if (CPU_ISSET(static_cast<std::size_t>(cpu), &set)) {
                if (!mask.empty()) {
                    mask.push_back(',');
                }
                mask += std::to_string(cpu);
            }
        }
        if (!mask.empty()) {
            info.affinity_mask = std::move(mask);
        }
    }
    return info;
}

inline uint64_t read_rss_kib() noexcept {
    std::ifstream ifs("/proc/self/status");
    if (!ifs.is_open()) {
        return 0u;
    }
    std::string line;
    while (std::getline(ifs, line)) {
        if (line.rfind("VmRSS:", 0u) == 0u) {
            const char* p = line.c_str() + 6;
            while (*p == ' ' || *p == '\t') {
                ++p;
            }
            return static_cast<uint64_t>(std::strtoull(p, nullptr, 10));
        }
    }
    return 0u;
}

inline void sleep_until_mono_ns(uint64_t target_ns) noexcept {
    struct timespec ts{};
    ts.tv_sec = static_cast<time_t>(target_ns / 1000000000ull);
    ts.tv_nsec = static_cast<long>(target_ns % 1000000000ull);
    while (::clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR) {
    }
}

inline bool parse_u32_arg(const char* s, uint32_t min_v, uint32_t max_v, uint32_t& out) noexcept {
    if (s == nullptr || s[0] == '\0' || s[0] == '-' || s[0] == '+') {
        return false;
    }
    errno = 0;
    char* endp = nullptr;
    const unsigned long v = std::strtoul(s, &endp, 10);
    if (errno != 0 || endp != s + std::strlen(s) || v < min_v || v > max_v) {
        return false;
    }
    out = static_cast<uint32_t>(v);
    return true;
}

/* 独占 tmpfs 临时子目录（即使外部已设 CORD_RUNTIME_DIR 也派生独立子目录并在析构清理，避免并行抢锁与残留） */
class ScopedRuntimeDir final {
public:
    explicit ScopedRuntimeDir(const char* tag) {
        const char* existing = ::getenv("CORD_RUNTIME_DIR");
        std::string base = "/dev/shm";
        if (existing != nullptr && existing[0] != '\0') {
            prev_env_ = existing;
            had_prev_env_ = true;
            base = existing;
        }
        dir_ = base + "/cord-bench-" + tag + "-" + std::to_string(static_cast<long>(::getpid()));
        std::error_code ec;
        (void)std::filesystem::remove_all(dir_, ec);
        (void)std::filesystem::create_directories(dir_, ec);
        (void)::setenv("CORD_RUNTIME_DIR", dir_.c_str(), 1);
    }

    ~ScopedRuntimeDir() {
        if (!dir_.empty()) {
            std::error_code ec;
            (void)std::filesystem::remove_all(dir_, ec);
        }
        if (had_prev_env_) {
            (void)::setenv("CORD_RUNTIME_DIR", prev_env_.c_str(), 1);
        } else {
            (void)::unsetenv("CORD_RUNTIME_DIR");
        }
    }

    ScopedRuntimeDir(const ScopedRuntimeDir&) = delete;
    ScopedRuntimeDir& operator=(const ScopedRuntimeDir&) = delete;

    [[nodiscard]] const std::string& path() const noexcept { return dir_; }

private:
    std::string dir_;
    std::string prev_env_;
    bool had_prev_env_ = false;
};

}  // namespace cord::bench
