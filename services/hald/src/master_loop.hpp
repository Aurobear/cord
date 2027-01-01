/**
 * @file master_loop.hpp
 * @brief 单 HalDomain 1kHz 主拍闭环（显式作用域，零全局单例）。
 *
 * 唯一职责：单线程独占本域 SafetyCage 全部状态，按 README §2 的 9 步串行调用
 * backend.h 接缝、同步变换、保护、StatePDI/AppCmdPDI 与三段式静默排空；
 * 所有跨线程可见状态通过 seqlock 快照发布，非 RT 侧只经 HalCtrlQueue 交互。
 */

#pragma once

#include "hal_ctrl_queue.hpp"
#include "rdt_loader.hpp"

#include <cord/core/safety.hpp>
#include <cord/error.h>
#include <cord/hald/backend.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <string>

namespace cord::hald {

inline constexpr uint32_t kStatusRecentFaults = 16u;

struct DomainStatus {
    uint32_t fsm_state = 0u;
    uint32_t sub_state = 0u;
    uint32_t active_epoch = 0u;
    uint32_t domain_revision = 1u;
    uint32_t fault_code = 0u;
    uint32_t fault_summary_bits = 0u;
    uint32_t domain_flags = 0u;
    uint32_t heartbeat = 0u;
    uint64_t last_tick_ns = 0u;
    uint32_t cmd_inhibit = 1u;
    uint32_t calib_locked = 0u;
    uint32_t session_changed = 0u;
    uint32_t group_fault_mask = 0u;
    uint32_t tick_count = 0u;
    uint32_t overrun_count = 0u;
    uint32_t fault_dropped = 0u;
    uint32_t fault_pending = 0u;
    uint32_t fault_blackbox_frozen = 0u;
    uint32_t fault_first_valid = 0u;
    cord::core::FaultRecord first_fault{};
    cord::core::FaultRecord estop_trigger{};
    uint32_t recent_fault_count = 0u;
    std::array<cord::core::FaultRecord, kStatusRecentFaults> recent_faults{};
    uint32_t bus_online_mask = 0u;
    uint64_t cycle_max_ns = 0u;
};

struct MasterLoopConfig {
    const LoadedRdt* rdt = nullptr;
    const LoadedCalibration* calibration = nullptr;
    std::string domain_name;
    uint32_t global_session_id = 0u;
    uint32_t domain_session_id = 0u;
    const cord_clock_t* clock = nullptr;
    const cord_hal_backend_ops_t* backend_ops = nullptr;
    const void* backend_cfg = nullptr;
    void* backend_ctx = nullptr;
    bool owns_backend_ctx = false;
    ReplayAnchor* replay_anchor = nullptr;
};

class MasterLoop {
public:
    MasterLoop();
    ~MasterLoop();
    MasterLoop(const MasterLoop&) = delete;
    MasterLoop& operator=(const MasterLoop&) = delete;

    /* 生命周期：装配域轴/组/通道/后端/安全页；失败按逆序回滚 */
    int32_t init(const MasterLoopConfig& config, std::string* error);
    void shutdown() noexcept;

    /* 核心主路径：单拍确定性驱动（单测假时钟）与线程循环 */
    int32_t step_once();
    int32_t run(const std::atomic<bool>* stop_flag, uint32_t max_ticks);
    /* 三段式静默排空：停准入 → 结算失能帧 → DAG 逆序释放；幂等 */
    int32_t quiescent_teardown();

    /* P0 急停无锁快捷通道：任意线程可调用，下一拍立即进 ESTOP 并强失效能 */
    void request_fast_estop() noexcept;
    void request_stop_admission() noexcept;

    /* 控制队列交互（单生产者/单消费者由调用约定保证） */
    bool submit_ctrl(const CtrlRequest& request) noexcept;
    bool pop_ctrl_reply(CtrlReply& reply) noexcept;

    /* 线程安全状态与诊断查询 */
    [[nodiscard]] DomainStatus snapshot_status() const;
    [[nodiscard]] uint32_t fsm_state() const;
    [[nodiscard]] bool admitting() const noexcept;
    [[nodiscard]] bool torn_down() const noexcept;

    /* 测试钩子与只读配置查询 */
    [[nodiscard]] const LoadedRdt& rdt() const;
    [[nodiscard]] const LoadedCalibration& calibration() const;
    [[nodiscard]] uint32_t domain_id() const noexcept;
    [[nodiscard]] uint32_t domain_session_id() const noexcept;
    [[nodiscard]] uint32_t global_session_id() const noexcept;
    [[nodiscard]] uint32_t axis_count() const noexcept;
    [[nodiscard]] uint32_t group_count() const noexcept;
    [[nodiscard]] uint32_t transform_count() const noexcept;
    [[nodiscard]] int32_t find_axis_index(const std::string& device_name) const;
    [[nodiscard]] int32_t find_transform_index(const std::string& transform_name) const;
    [[nodiscard]] double axis_zero_offset(uint32_t axis) const;
    [[nodiscard]] double axis_position_joint(uint32_t axis) const;
    [[nodiscard]] double calibration_zero(const std::string& device_name) const;
    [[nodiscard]] uint32_t calibration_entry_count() const;
    [[nodiscard]] double calibration_entry_zero(uint32_t index) const;
    [[nodiscard]] uint32_t replay_injected_commands() const;
    [[nodiscard]] uint32_t replay_applied_states() const;

private:
    struct Impl;
    Impl* impl_;
};

}  // namespace cord::hald
