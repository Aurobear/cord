/**
 * @file ros2_node_main.cpp
 * @brief cord-ros2d 可选旁路 ROS 2 桥接进程入口（non_rt_bridge）。
 *
 * 严格遵循：
 * - 调用 rclcpp::init() 前先锁死 housekeeping_cpus + SCHED_OTHER + nice(+5)；
 * - 边界 try-catch 捕获全部 ROS 2/RMW 异常；
 * - 仅发布 /joint_states(50-200Hz SensorDataQoS)、/imu(100-200Hz SensorDataQoS)、
 *   /tf(odom->base_link) 与 /tf_static(静态外参)，连杆交给 robot_state_publisher；
 * - /cmd_vel 仅在显式 --enable-cmd-vel 时订阅，300ms 超时停更且绝不重放旧速度。
 */

#include "ros2_bridge_core.hpp"

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <limits>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sstream>
#include <string>
#include <tf2_msgs/msg/tf_message.hpp>
#include <vector>

namespace {

void print_usage(const char* prog) {
    std::fprintf(stderr,
                 "Usage: %s [options]\n"
                 "  --joint-state-chan <name>   (default: cord/actuator/main/state)\n"
                 "  --joint-names <a,b,...>     (comma-separated joint names)\n"
                 "  --imu-chan <name>           (default: cord/sensor/imu_torso/state)\n"
                 "  --safety-chan <name>        (default: cord/sys/safety/state)\n"
                 "  --cmd-vel-chan <name>       (default: cord/motion/locomotion/twist)\n"
                 "  --enable-cmd-vel            (opt-in controlled /cmd_vel bridge)\n"
                 "  --cmd-vel-timeout-ms <ms>   (50..300, default: 300)\n"
                 "  --joint-rate-hz <hz>        (50..200, default: 100)\n"
                 "  --imu-rate-hz <hz>          (100..200, default: 100)\n"
                 "  --cpus <cpu-list>           (housekeeping CPUs, e.g. 0,1)\n"
                 "  --nice <n>                  (>=5, default: 5)\n"
                 "  --odom-frame <name>         (default: odom)\n"
                 "  --base-frame <name>         (default: base_link)\n"
                 "  --static-tf <p,c,x,y,z,qx,qy,qz,qw> (repeatable)\n"
                 "  --help\n",
                 prog);
}

std::vector<std::string> split_csv(const std::string& s) {
    std::vector<std::string> out;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, ',')) {
        out.push_back(item);
    }
    return out;
}

bool parse_u32_strict(const char* s, uint32_t& out) {
    if (s == nullptr || s[0] == '\0' || s[0] == '-' || s[0] == '+') {
        return false;
    }
    errno = 0;
    char* end = nullptr;
    const unsigned long val = std::strtoul(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0' || val > std::numeric_limits<uint32_t>::max()) {
        return false;
    }
    out = static_cast<uint32_t>(val);
    return true;
}

bool parse_i32_strict(const char* s, int& out) {
    if (s == nullptr || s[0] == '\0') {
        return false;
    }
    errno = 0;
    char* end = nullptr;
    const long val = std::strtol(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0' || val < std::numeric_limits<int>::min() ||
        val > std::numeric_limits<int>::max()) {
        return false;
    }
    out = static_cast<int>(val);
    return true;
}

bool parse_double_strict(const char* s, double& out) {
    if (s == nullptr || s[0] == '\0') {
        return false;
    }
    errno = 0;
    char* end = nullptr;
    const double val = std::strtod(s, &end);
    if (errno != 0 || end == s || *end != '\0' || !std::isfinite(val)) {
        return false;
    }
    out = val;
    return true;
}

bool parse_args(int argc, char** argv, cord::ros2d::Ros2BridgeConfig& cfg, bool& show_help) {
    show_help = false;
    for (int i = 1; i < argc; ++i) {
        const char* arg = argv[i];
        if (std::strcmp(arg, "--help") == 0 || std::strcmp(arg, "-h") == 0) {
            show_help = true;
            return true;
        }
        if (std::strcmp(arg, "--enable-cmd-vel") == 0) {
            cfg.enable_cmd_vel = true;
            continue;
        }
        if (std::strcmp(arg, "--ros-args") == 0) {
            break; /* 后续交由 rclcpp::init 解析 */
        }
        auto need_val = [&](const char*& val) -> bool {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "cord-ros2d: missing value for %s\n", arg);
                return false;
            }
            val = argv[++i];
            return true;
        };
        const char* val = nullptr;
        if (std::strcmp(arg, "--joint-state-chan") == 0) {
            if (!need_val(val)) {
                return false;
            }
            cfg.joint_state_channel = val;
        } else if (std::strcmp(arg, "--joint-names") == 0) {
            if (!need_val(val)) {
                return false;
            }
            cfg.joint_names = split_csv(val);
        } else if (std::strcmp(arg, "--imu-chan") == 0) {
            if (!need_val(val)) {
                return false;
            }
            cfg.imu_channel = val;
        } else if (std::strcmp(arg, "--safety-chan") == 0) {
            if (!need_val(val)) {
                return false;
            }
            cfg.safety_channel = val;
        } else if (std::strcmp(arg, "--cmd-vel-chan") == 0) {
            if (!need_val(val)) {
                return false;
            }
            cfg.cmd_vel_channel = val;
        } else if (std::strcmp(arg, "--cmd-vel-timeout-ms") == 0) {
            if (!need_val(val) || !parse_u32_strict(val, cfg.cmd_vel_timeout_ms)) {
                std::fprintf(stderr, "cord-ros2d: invalid --cmd-vel-timeout-ms: %s\n", val ? val : "");
                return false;
            }
        } else if (std::strcmp(arg, "--joint-rate-hz") == 0) {
            if (!need_val(val) || !parse_double_strict(val, cfg.joint_rate_hz) || cfg.joint_rate_hz <= 0.0) {
                std::fprintf(stderr, "cord-ros2d: invalid --joint-rate-hz: %s\n", val ? val : "");
                return false;
            }
        } else if (std::strcmp(arg, "--imu-rate-hz") == 0) {
            if (!need_val(val) || !parse_double_strict(val, cfg.imu_rate_hz) || cfg.imu_rate_hz <= 0.0) {
                std::fprintf(stderr, "cord-ros2d: invalid --imu-rate-hz: %s\n", val ? val : "");
                return false;
            }
        } else if (std::strcmp(arg, "--cpus") == 0) {
            if (!need_val(val)) {
                return false;
            }
            if (!cord::ros2d::parse_cpu_list(val, cfg.housekeeping_cpus) || cfg.housekeeping_cpus.empty()) {
                std::fprintf(stderr, "cord-ros2d: invalid --cpus value: %s\n", val);
                return false;
            }
        } else if (std::strcmp(arg, "--nice") == 0) {
            if (!need_val(val) || !parse_i32_strict(val, cfg.nice_value)) {
                std::fprintf(stderr, "cord-ros2d: invalid --nice: %s\n", val ? val : "");
                return false;
            }
        } else if (std::strcmp(arg, "--odom-frame") == 0) {
            if (!need_val(val)) {
                return false;
            }
            cfg.odom_frame = val;
        } else if (std::strcmp(arg, "--base-frame") == 0) {
            if (!need_val(val)) {
                return false;
            }
            cfg.base_frame = val;
        } else if (std::strcmp(arg, "--static-tf") == 0) {
            if (!need_val(val)) {
                return false;
            }
            cord::ros2d::StaticTfSpec spec;
            if (!cord::ros2d::parse_static_tf_spec(val, spec)) {
                std::fprintf(stderr, "cord-ros2d: invalid --static-tf: %s\n", val);
                return false;
            }
            cfg.static_tfs.push_back(std::move(spec));
        } else {
            std::fprintf(stderr, "cord-ros2d: unknown option: %s\n", arg);
            return false;
        }
    }
    return true;
}

class CordRos2BridgeNode : public rclcpp::Node {
public:
    explicit CordRos2BridgeNode(const cord::ros2d::Ros2BridgeConfig& cfg)
        : Node("cord_ros2d"),
          cfg_(cord::ros2d::sanitize_config(cfg)),
          safety_(cfg_.safety_channel),
          joint_bridge_(cfg_.joint_state_channel, cfg_.joint_names),
          imu_bridge_(cfg_.imu_channel),
          cmd_vel_guard_(cfg_, safety_) {
        const auto sensor_qos = rclcpp::SensorDataQoS();
        joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", sensor_qos);
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu", sensor_qos);
        tf_pub_ = this->create_publisher<tf2_msgs::msg::TFMessage>("/tf", rclcpp::QoS(10));

        rclcpp::QoS static_qos(1);
        static_qos.transient_local();
        static_qos.reliable();
        tf_static_pub_ = this->create_publisher<tf2_msgs::msg::TFMessage>("/tf_static", static_qos);

        publish_static_tfs();

        const auto joint_period =
            std::chrono::microseconds(static_cast<int64_t>(1000000.0 / cfg_.joint_rate_hz));
        joint_timer_ = this->create_wall_timer(joint_period, [this]() { on_joint_timer(); });

        const auto imu_period = std::chrono::microseconds(static_cast<int64_t>(1000000.0 / cfg_.imu_rate_hz));
        imu_timer_ = this->create_wall_timer(imu_period, [this]() { on_imu_timer(); });

        if (cfg_.enable_cmd_vel) {
            cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
                "/cmd_vel", rclcpp::QoS(4),
                [this](const geometry_msgs::msg::Twist::SharedPtr msg) { on_cmd_vel_msg(*msg); });
            cmd_vel_watchdog_timer_ = this->create_wall_timer(std::chrono::milliseconds(20), [this]() {
                (void)cmd_vel_guard_.poll_timeout(cord::ros2d::monotonic_now_ns());
            });
        }
    }

private:
    void publish_static_tfs() {
        if (cfg_.static_tfs.empty()) {
            return;
        }
        tf2_msgs::msg::TFMessage msg;
        const auto stamp = this->get_clock()->now();
        for (const auto& s : cfg_.static_tfs) {
            geometry_msgs::msg::TransformStamped t;
            t.header.stamp = stamp;
            t.header.frame_id = s.parent_frame;
            t.child_frame_id = s.child_frame;
            t.transform.translation.x = s.tx;
            t.transform.translation.y = s.ty;
            t.transform.translation.z = s.tz;
            t.transform.rotation.x = s.qx;
            t.transform.rotation.y = s.qy;
            t.transform.rotation.z = s.qz;
            t.transform.rotation.w = s.qw;
            msg.transforms.push_back(std::move(t));
        }
        tf_static_pub_->publish(msg);
    }

    void on_joint_timer() {
        cord::ros2d::JointStateSample sample;
        if (!joint_bridge_.poll(sample)) {
            return;
        }
        sensor_msgs::msg::JointState msg;
        msg.header.stamp = this->get_clock()->now();
        msg.name = std::move(sample.names);
        msg.position = std::move(sample.positions);
        msg.velocity = std::move(sample.velocities);
        msg.effort = std::move(sample.efforts);
        joint_pub_->publish(msg);
    }

    void on_imu_timer() {
        cord::ros2d::ImuSample sample;
        if (!imu_bridge_.poll(sample)) {
            return;
        }
        const auto stamp = this->get_clock()->now();

        sensor_msgs::msg::Imu imu_msg;
        imu_msg.header.stamp = stamp;
        imu_msg.header.frame_id = cfg_.base_frame;
        if (sample.orientation_valid) {
            imu_msg.orientation.w = sample.quat[0];
            imu_msg.orientation.x = sample.quat[1];
            imu_msg.orientation.y = sample.quat[2];
            imu_msg.orientation.z = sample.quat[3];
        } else {
            imu_msg.orientation_covariance[0] = -1.0;
        }
        imu_msg.angular_velocity.x = sample.gyro[0];
        imu_msg.angular_velocity.y = sample.gyro[1];
        imu_msg.angular_velocity.z = sample.gyro[2];
        imu_msg.linear_acceleration.x = sample.accel[0];
        imu_msg.linear_acceleration.y = sample.accel[1];
        imu_msg.linear_acceleration.z = sample.accel[2];
        imu_pub_->publish(imu_msg);

        const cord::ros2d::OdomTransform odom = cord::ros2d::build_odom_transform(
            cfg_.odom_frame, cfg_.base_frame, &sample, cord::ros2d::monotonic_now_ns());
        tf2_msgs::msg::TFMessage tf_msg;
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = stamp;
        t.header.frame_id = odom.parent_frame;
        t.child_frame_id = odom.child_frame;
        t.transform.translation.x = odom.tx;
        t.transform.translation.y = odom.ty;
        t.transform.translation.z = odom.tz;
        t.transform.rotation.x = odom.qx;
        t.transform.rotation.y = odom.qy;
        t.transform.rotation.z = odom.qz;
        t.transform.rotation.w = odom.qw;
        tf_msg.transforms.push_back(std::move(t));
        tf_pub_->publish(tf_msg);
    }

    void on_cmd_vel_msg(const geometry_msgs::msg::Twist& msg) {
        (void)cmd_vel_guard_.on_cmd_vel(msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.x,
                                        msg.angular.y, msg.angular.z, cord::ros2d::monotonic_now_ns());
    }

    cord::ros2d::Ros2BridgeConfig cfg_;
    cord::ros2d::SafetyObserver safety_;
    cord::ros2d::JointStateBridge joint_bridge_;
    cord::ros2d::ImuBridge imu_bridge_;
    cord::ros2d::CmdVelGuard cmd_vel_guard_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_pub_;
    rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::TimerBase::SharedPtr joint_timer_;
    rclcpp::TimerBase::SharedPtr imu_timer_;
    rclcpp::TimerBase::SharedPtr cmd_vel_watchdog_timer_;
};

} /* namespace */

int main(int argc, char** argv) {
    cord::ros2d::Ros2BridgeConfig cfg;
    bool show_help = false;
    if (!parse_args(argc, argv, cfg, show_help)) {
        print_usage(argv[0]);
        return 2;
    }
    if (show_help) {
        print_usage(argv[0]);
        return 0;
    }
    cfg = cord::ros2d::sanitize_config(cfg);

    /* 铁律：必须在调用 rclcpp::init() 之前锁死非隔离核与 nice(+5)，隔离失败严禁继续启动 */
    const cord::ros2d::IsolationReport iso = cord::ros2d::apply_ros2d_isolation(cfg);
    if (!iso.warning.empty()) {
        std::fprintf(stderr, "cord-ros2d: isolation notice: %s\n", iso.warning.c_str());
    }
    if (!iso.sched_other_applied || !iso.affinity_applied ||
        iso.effective_nice < cord::ros2d::kMinNiceValue) {
        std::fprintf(stderr,
                     "cord-ros2d: FATAL isolation failed (sched_other=%d, affinity=%d, nice=%d); refusing to "
                     "start rclcpp\n",
                     iso.sched_other_applied ? 1 : 0, iso.affinity_applied ? 1 : 0, iso.effective_nice);
        return 1;
    }

    try {
        rclcpp::init(argc, argv);
        auto node = std::make_shared<CordRos2BridgeNode>(cfg);
        rclcpp::spin(node);
        node.reset();
        rclcpp::shutdown();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "cord-ros2d: exception caught at boundary: %s\n", e.what());
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
        return 1;
    } catch (...) {
        std::fprintf(stderr, "cord-ros2d: unknown exception caught at boundary\n");
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
        return 1;
    }
    return 0;
}
