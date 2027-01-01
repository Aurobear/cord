/**
 * @file sim_runner.hpp
 * @brief cord-simd 通用仿真守护核心：可插拔物理引擎后端、SimPlantPDI 发布、
 *        同源并联变换桥接、lockstep/wall_realtime 双模式与 cord/sys/sim/rpc 复位互锁。
 */

#pragma once

#include <cord/error.h>
#include <cord/hal/driver.h>
#include <cord/service.h>
#include <cord/sim_backend.h>
#include <cord/sim_plant_pdi.h>

#include <atomic>
#include <csignal>
#include <cstdint>
#include <memory>
#include <string>

namespace cord::simd {

enum class TransformMode : uint32_t {
    kNativeMotor = 0u,
    kSerialCoupled = 1u,
};

enum class ClockMode : uint32_t {
    kWallRealtime = 0u,
    kLockstep = 1u,
};

bool parse_transform_mode(const std::string& text, TransformMode& out) noexcept;
bool parse_clock_mode(const std::string& text, ClockMode& out) noexcept;

struct SimDaemonConfig {
    std::string plant_id = "default";
    std::string backend = "kinematic";
    std::string backend_plugin_path;
    std::string model_path;
    std::string extra_args;
    TransformMode transform_mode = TransformMode::kNativeMotor;
    ClockMode clock_mode = ClockMode::kLockstep;
    uint32_t actuator_count = 1u;
    uint32_t imu_count = 1u;
    uint64_t step_dt_ns = 1000000ULL;
    bool allow_standalone_reset = false;
    bool enable_rpc = true;
    std::string service_name = "cord/sys/sim/rpc";
    std::string safety_page_name = "cord/sys/safety/state";
};

class SimRunner {
public:
    SimRunner();
    ~SimRunner();
    SimRunner(const SimRunner&) = delete;
    SimRunner& operator=(const SimRunner&) = delete;

    int32_t init(const SimDaemonConfig& config, std::string* error);
    void shutdown() noexcept;

    int32_t run(const std::atomic<bool>* stop_flag = nullptr,
                const volatile sig_atomic_t* signal_flag = nullptr);
    int32_t step_once();

    /* 控制面单请求处理（独立可测，不依赖 SVC_RING 轮询） */
    std::string handle_rpc_request(const std::string& request, int32_t& out_status);
    [[nodiscard]] bool reset_allowed(std::string* out_reason) const;

    [[nodiscard]] uint64_t sim_time_ns() const noexcept;
    [[nodiscard]] uint64_t tick_count() const noexcept;
    [[nodiscard]] uint32_t reset_seq() const noexcept;
    [[nodiscard]] bool initialized() const noexcept;
    void request_stop() noexcept;

private:
    struct Impl;
    Impl* impl_;
};

}  // namespace cord::simd
