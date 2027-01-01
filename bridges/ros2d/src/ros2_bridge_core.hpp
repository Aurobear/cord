/**
 * @file ros2_bridge_core.hpp
 * @brief cord-ros2d 无 ROS 2 依赖的桥接核心、进程隔离、安全只读观测与 /cmd_vel 看门狗。
 *
 * 唯一职责：
 * - 在调用 rclcpp::init() 之前将进程锁入非隔离核 housekeeping_cpus + SCHED_OTHER + nice(+5)；
 * - 只读读取 libcord 关节状态、IMU 与全局安全页（绝不申请安全页写权、绝不解除 ESTOP）；
 * - 将可选受控 /cmd_vel 意图映射为 cord_twist_cmd_t，严格执行 <=300ms 超时停更且绝不重放旧速度。
 */

#ifndef CORD_ROS2D_BRIDGE_CORE_HPP
#define CORD_ROS2D_BRIDGE_CORE_HPP

#include "cord/channel.h"
#include "cord/pod/imu.h"
#include "cord/pod/joint.h"
#include "cord/pod/twist.h"
#include "cord/safety.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace cord::ros2d {

inline constexpr std::size_t kMaxJoints = 128u;
inline constexpr uint32_t kMinCmdVelTimeoutMs = 50u;
inline constexpr uint32_t kMaxCmdVelTimeoutMs = 300u;
inline constexpr double kMinJointRateHz = 50.0;
inline constexpr double kMaxJointRateHz = 200.0;
inline constexpr double kMinImuRateHz = 100.0;
inline constexpr double kMaxImuRateHz = 200.0;
inline constexpr int kMinNiceValue = 5;
inline constexpr uint32_t kDefaultSourceId = 0x524F5332u; /* 'ROS2' */

struct StaticTfSpec {
    std::string parent_frame;
    std::string child_frame;
    double tx = 0.0;
    double ty = 0.0;
    double tz = 0.0;
    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    double qw = 1.0;
};

struct Ros2BridgeConfig {
    std::string joint_state_channel = "cord/actuator/main/state";
    std::string imu_channel = "cord/sensor/imu_torso/state";
    std::string safety_channel = "cord/sys/safety/state";
    std::string cmd_vel_channel = "cord/motion/locomotion/twist";
    std::vector<std::string> joint_names;
    bool enable_cmd_vel = false;
    uint32_t cmd_vel_timeout_ms = kMaxCmdVelTimeoutMs;
    double max_linear_mps = 2.0;
    double max_angular_rad_s = 3.0;
    double joint_rate_hz = 100.0;
    double imu_rate_hz = 100.0;
    std::vector<int> housekeeping_cpus;
    int nice_value = kMinNiceValue;
    std::string odom_frame = "odom";
    std::string base_frame = "base_link";
    std::vector<StaticTfSpec> static_tfs;
    uint32_t source_id = kDefaultSourceId;
    uint32_t priority = 10u;
    uint32_t control_epoch = 0u;
};

/** @brief 规范化配置参数（钳制频率、超时上限与最低 nice=+5）。 */
Ros2BridgeConfig sanitize_config(const Ros2BridgeConfig& raw);

/** @brief 解析 Linux sysfs 格式 CPU 列表（如 "0,2-5,7"），失败返回 false。 */
bool parse_cpu_list(const std::string& text, std::vector<int>& out_cpus);

/** @brief 计算 online \ isolated 非隔离核集合。 */
std::vector<int> compute_housekeeping_cpus(const std::vector<int>& online_cpus,
                                           const std::vector<int>& isolated_cpus);

/** @brief 解析 "parent,child,tx,ty,tz,qx,qy,qz,qw" 静态外参字符串。 */
bool parse_static_tf_spec(const std::string& text, StaticTfSpec& out_spec);

struct IsolationReport {
    bool affinity_applied = false;
    bool sched_other_applied = false;
    bool nice_applied = false;
    int effective_nice = 0;
    std::vector<int> applied_cpus;
    std::string warning;
};

/**
 * @brief 在调用 rclcpp::init() 前执行进程核隔离与低优先级约束。
 *
 * 强制锁入非隔离核（未指定时自动扣除 /sys/devices/system/cpu/isolated）、
 * SCHED_OTHER 与 nice >= +5，确保 rclcpp/DDS 后台线程绝不落入 isolated_cpus。
 */
IsolationReport apply_ros2d_isolation(const Ros2BridgeConfig& cfg);

/** @brief 获取单调时钟纳秒（CLOCK_MONOTONIC）。 */
uint64_t monotonic_now_ns();

struct SafetyVerdict {
    bool page_ready = false;
    bool allow_cmd_vel = false;
    bool estop_active = false;
    bool fault_active = false;
    uint32_t global_session_id = 0u;
    uint32_t active_domain_mask = 0u;
};

/**
 * @brief 全局安全页只读观测器（fail-closed，绝不写安全页、绝不解除 ESTOP）。
 */
class SafetyObserver {
public:
    explicit SafetyObserver(std::string safety_channel);
    ~SafetyObserver();

    SafetyObserver(const SafetyObserver&) = delete;
    SafetyObserver& operator=(const SafetyObserver&) = delete;

    SafetyVerdict evaluate();
    bool is_open() const { return open_; }
    uint64_t reopen_count() const { return reopen_count_; }

private:
    bool try_open();
    void close_handle();

    std::string channel_name_;
    cord_safety_t handle_{};
    cord_safety_info_t info_{};
    bool open_ = false;
    uint64_t reopen_count_ = 0u;
};

struct JointStateSample {
    uint64_t stamp_mono_ns = 0u;
    uint32_t frame_seq = 0u;
    std::vector<std::string> names;
    std::vector<double> positions;
    std::vector<double> velocities;
    std::vector<double> efforts;
};

/**
 * @brief 只读关节状态快照桥（cord_joint_state_t[] -> JointStateSample）。
 */
class JointStateBridge {
public:
    JointStateBridge(std::string channel_name, std::vector<std::string> configured_names);
    ~JointStateBridge();

    JointStateBridge(const JointStateBridge&) = delete;
    JointStateBridge& operator=(const JointStateBridge&) = delete;

    /** @brief 拉取新帧；无新帧或通道未就绪时返回 false。 */
    bool poll(JointStateSample& out_sample);

    bool is_open() const { return open_; }
    uint64_t dropped_nonfinite() const { return dropped_nonfinite_; }
    uint64_t reopen_count() const { return reopen_count_; }

private:
    bool try_open();
    void close_handle();

    std::string channel_name_;
    std::vector<std::string> configured_names_;
    cord_chan_t handle_{};
    cord_chan_info_t info_{};
    std::vector<cord_joint_state_t> scratch_;
    bool open_ = false;
    bool has_last_seq_ = false;
    uint32_t last_seq_ = 0u;
    uint64_t dropped_nonfinite_ = 0u;
    uint64_t reopen_count_ = 0u;
};

struct ImuSample {
    uint64_t stamp_mono_ns = 0u;
    uint32_t frame_seq = 0u;
    double quat[4] = {1.0, 0.0, 0.0, 0.0}; /* [w, x, y, z] */
    double gyro[3] = {0.0, 0.0, 0.0};
    double accel[3] = {0.0, 0.0, 0.0};
    bool orientation_valid = false;
};

/**
 * @brief 只读 IMU 快照桥（cord_imu_t -> ImuSample）。
 */
class ImuBridge {
public:
    explicit ImuBridge(std::string channel_name);
    ~ImuBridge();

    ImuBridge(const ImuBridge&) = delete;
    ImuBridge& operator=(const ImuBridge&) = delete;

    bool poll(ImuSample& out_sample);

    bool is_open() const { return open_; }
    uint64_t dropped_nonfinite() const { return dropped_nonfinite_; }
    uint64_t reopen_count() const { return reopen_count_; }

private:
    bool try_open();
    void close_handle();

    std::string channel_name_;
    cord_chan_t handle_{};
    cord_chan_info_t info_{};
    bool open_ = false;
    bool has_last_seq_ = false;
    uint32_t last_seq_ = 0u;
    uint64_t dropped_nonfinite_ = 0u;
    uint64_t reopen_count_ = 0u;
};

struct OdomTransform {
    uint64_t stamp_mono_ns = 0u;
    std::string parent_frame = "odom";
    std::string child_frame = "base_link";
    double tx = 0.0;
    double ty = 0.0;
    double tz = 0.0;
    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    double qw = 1.0;
};

/** @brief 基于最近 IMU 姿态构造最小 odom -> base_link 变换（连杆树留给 robot_state_publisher）。 */
OdomTransform build_odom_transform(const std::string& odom_frame, const std::string& base_frame,
                                   const ImuSample* imu_opt, uint64_t fallback_stamp_ns);

enum class CmdVelStatus : uint8_t {
    kWritten = 0u,
    kDisabled = 1u,
    kRejectedNonFinite = 2u,
    kBlockedBySafety = 3u,
    kWriteError = 4u,
};

/**
 * @brief 受控 /cmd_vel -> cord_twist_cmd_t 桥接看门狗。
 *
 * 铁律：
 * - 默认关闭（enable_cmd_vel=false 时绝不打开/写入控制通道）；
 * - 仅在收到新 /cmd_vel 且安全页处于允许态时单次写入，绝不周期性重放旧速度；
 * - 超过 timeout_ms（<=300ms）无新指令或安全页切入 FAULT/ESTOP 时立即停更。
 */
class CmdVelGuard {
public:
    CmdVelGuard(const Ros2BridgeConfig& cfg, SafetyObserver& safety);
    ~CmdVelGuard();

    CmdVelGuard(const CmdVelGuard&) = delete;
    CmdVelGuard& operator=(const CmdVelGuard&) = delete;

    CmdVelStatus on_cmd_vel(double vx, double vy, double vz, double wx, double wy, double wz,
                            uint64_t now_mono_ns);

    /** @brief 检查 300ms 超时与安全态；停更后绝不写入旧速度。返回是否仍处于活跃流状态。 */
    bool poll_timeout(uint64_t now_mono_ns);

    bool is_enabled() const { return enabled_; }
    bool is_open() const { return open_; }
    bool stream_active() const { return stream_active_; }
    bool timed_out() const { return timed_out_; }
    uint32_t timeout_ms() const { return timeout_ms_; }
    uint64_t write_count() const { return write_count_; }
    uint64_t blocked_by_safety() const { return blocked_by_safety_; }
    uint64_t rejected_nonfinite() const { return rejected_nonfinite_; }
    uint64_t timeout_stops() const { return timeout_stops_; }
    uint64_t safety_stops() const { return safety_stops_; }

private:
    bool ensure_channel_open();
    void close_handle();

    bool enabled_ = false;
    std::string channel_name_;
    uint32_t timeout_ms_ = kMaxCmdVelTimeoutMs;
    double max_linear_mps_ = 2.0;
    double max_angular_rad_s_ = 3.0;
    uint32_t source_id_ = kDefaultSourceId;
    uint32_t priority_ = 10u;
    uint32_t control_epoch_ = 0u;
    SafetyObserver& safety_;

    cord_chan_t handle_{};
    bool open_ = false;
    bool stream_active_ = false;
    bool timed_out_ = false;
    uint64_t last_rx_mono_ns_ = 0u;
    uint32_t update_seq_ = 0u;

    uint64_t write_count_ = 0u;
    uint64_t blocked_by_safety_ = 0u;
    uint64_t rejected_nonfinite_ = 0u;
    uint64_t timeout_stops_ = 0u;
    uint64_t safety_stops_ = 0u;
};

} /* namespace cord::ros2d */

#endif /* CORD_ROS2D_BRIDGE_CORE_HPP */
