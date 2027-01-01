/**
 * @file control_service_host.hpp
 * @brief 非 RT 控制面托管宿主：独占 `cord/sys/control/rpc`、JSON 幂等信封与 P0 急停专道。
 *
 * 唯一职责：轮询 8 槽 SVC_RING（普通请求走槽 1..7），槽 0 急停独立非阻塞快捷处理，
 * 经 16 槽 HalCtrlQueue 向 MasterLoop 投递控制请求并在 worker 线程执行标定 5 步原子写。
 * 不承载任何实时控制与 SafetyCage 裁决；慢操作绝不阻塞槽 0 急停。
 */

#pragma once

#include "master_loop.hpp"
#include "rdt_loader.hpp"

#include <cord/error.h>
#include <cord/service.h>

#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

namespace cord::hald {

class ControlServiceHost {
public:
    struct Config {
        std::string service_name = "cord/sys/control/rpc";
        std::string domain_name = "main";
        std::string producer = "hal_main";
        std::string process_name = "cord-hald";
        uint32_t global_session_id = 0u;
        uint32_t domain_session_id = 0u;
        LoadedRdt rdt;
        LoadedCalibration calibration;
        MasterLoop* master = nullptr;
    };

    ControlServiceHost();
    ~ControlServiceHost();
    ControlServiceHost(const ControlServiceHost&) = delete;
    ControlServiceHost& operator=(const ControlServiceHost&) = delete;

    int32_t init(const Config& config, std::string* error);
    int32_t start();
    void stop();

    /* 测试钩子：模拟慢控制请求占用 worker 写盘（毫秒） */
    void set_test_slow_op_delay_ms(uint32_t delay_ms);
    [[nodiscard]] bool test_slow_worker_active() const;

private:
    struct Impl;
    Impl* impl_;
};

}  // namespace cord::hald
