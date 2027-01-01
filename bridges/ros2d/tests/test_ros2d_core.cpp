/**
 * @file test_ros2d_core.cpp
 * @brief cord-ros2d 无 ROS 2 核心单测（隔离、JointState/IMU 映射、/cmd_vel 300ms 停更零重放、ESTOP 阻断）。
 */

#include "cord/channel.h"
#include "cord/safety.h"
#include "ros2_bridge_core.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <sched.h>
#include <string>
#include <sys/resource.h>
#include <unistd.h>
#include <vector>

namespace {

int g_failures = 0;

void check_impl(bool cond, const char* expr, int line) {
    if (!cond) {
        std::fprintf(stderr, "[FAIL] line %d: %s\n", line, expr);
        ++g_failures;
    }
}

#define CHECK(expr) check_impl((expr), #expr, __LINE__)

class ScopedRuntimeDir {
public:
    ScopedRuntimeDir() {
        dir_ = "/dev/shm/cord-ros2d-test-" + std::to_string(static_cast<long>(::getpid()));
        std::error_code ec;
        std::filesystem::remove_all(dir_, ec);
        std::filesystem::create_directories(dir_, ec);
        ::setenv("CORD_RUNTIME_DIR", dir_.c_str(), 1);
    }

    ~ScopedRuntimeDir() {
        std::error_code ec;
        std::filesystem::remove_all(dir_, ec);
    }

private:
    std::string dir_;
};

void write_safety_state(cord_safety_t& global_writer, cord_safety_t& domain0_writer, uint32_t session_id,
                        uint32_t estop_latch, uint32_t domain0_fsm, uint32_t domain_flags = CORD_DOM_F_ONLINE,
                        uint32_t proxy_flags = 0u, uint64_t update_mono_ns = 0u) {
    cord_global_safety_t g = CORD_GLOBAL_SAFETY_INIT;
    g.global_session_id = session_id;
    g.global_estop_latch = estop_latch;
    g.proxy_flags = proxy_flags;
    g.state_revision = session_id;
    CHECK(cord_safety_write_global(&global_writer, &g) == CORD_OK);

    cord_domain_safety_t d = CORD_DOMAIN_SAFETY_INIT;
    d.domain_session_id = session_id;
    d.domain_fsm_state = domain0_fsm;
    d.domain_flags = domain_flags;
    d.heartbeat = 1u;
    d.heartbeat_timeout_ms = 200u;
    d.last_update_mono_ns = (update_mono_ns != 0u) ? update_mono_ns : cord::ros2d::monotonic_now_ns();
    d.domain_revision = session_id;
    CHECK(cord_safety_write_domain(&domain0_writer, 0u, &d) == CORD_OK);
}

void test_cpu_list_and_housekeeping() {
    std::vector<int> cpus;
    CHECK(cord::ros2d::parse_cpu_list("0,2-5,7,2", cpus));
    CHECK(cpus == (std::vector<int>{0, 2, 3, 4, 5, 7}));

    std::vector<int> empty_cpus;
    CHECK(cord::ros2d::parse_cpu_list("   ", empty_cpus));
    CHECK(empty_cpus.empty());

    std::vector<int> bad_cpus;
    CHECK(!cord::ros2d::parse_cpu_list("5-2", bad_cpus));
    CHECK(!cord::ros2d::parse_cpu_list("abc", bad_cpus));

    const auto hk = cord::ros2d::compute_housekeeping_cpus({0, 1, 2, 3, 4, 5, 6, 7}, {2, 3, 4, 5});
    CHECK(hk == (std::vector<int>{0, 1, 6, 7}));

    const auto none_hk = cord::ros2d::compute_housekeeping_cpus({0, 1}, {0, 1});
    CHECK(none_hk.empty());
}

void test_config_sanitize_and_static_tf() {
    cord::ros2d::Ros2BridgeConfig raw;
    raw.cmd_vel_timeout_ms = 9999u; /* 必须钳制回 300ms 上限 */
    raw.joint_rate_hz = 1000.0;
    raw.imu_rate_hz = 10.0;
    raw.nice_value = -10; /* 绝不允许低于 +5 */
    const auto cfg = cord::ros2d::sanitize_config(raw);
    CHECK(cfg.cmd_vel_timeout_ms == 300u);
    CHECK(std::fabs(cfg.joint_rate_hz - 200.0) < 1e-9);
    CHECK(std::fabs(cfg.imu_rate_hz - 100.0) < 1e-9);
    CHECK(cfg.nice_value == 5);

    cord::ros2d::StaticTfSpec spec;
    CHECK(cord::ros2d::parse_static_tf_spec("base_link,imu_link,0.1,0.0,0.2,0,0,0,2", spec));
    CHECK(spec.parent_frame == "base_link");
    CHECK(spec.child_frame == "imu_link");
    CHECK(std::fabs(spec.tx - 0.1) < 1e-9);
    CHECK(std::fabs(spec.qw - 1.0) < 1e-9); /* 已归一化 */

    CHECK(!cord::ros2d::parse_static_tf_spec("base_link,base_link,0,0,0,0,0,0,1", spec));
    CHECK(!cord::ros2d::parse_static_tf_spec("base_link,imu,nan,0,0,0,0,0,1", spec));
    CHECK(!cord::ros2d::parse_static_tf_spec("base_link,imu,0,0,0,0,0,0,0", spec));
    CHECK(!cord::ros2d::parse_static_tf_spec("base_link,imu,0,0,0,0,0,0,1,", spec));
}

void test_apply_isolation() {
    cpu_set_t mask;
    CPU_ZERO(&mask);
    CHECK(::sched_getaffinity(0, sizeof(mask), &mask) == 0);
    int first_cpu = -1;
    for (int c = 0; c < CPU_SETSIZE; ++c) {
        if (CPU_ISSET(c, &mask)) {
            first_cpu = c;
            break;
        }
    }
    CHECK(first_cpu >= 0);

    cord::ros2d::Ros2BridgeConfig cfg;
    cfg.housekeeping_cpus = {first_cpu};
    cfg.nice_value = 5;
    const auto rep = cord::ros2d::apply_ros2d_isolation(cfg);
    CHECK(rep.sched_other_applied);
    CHECK(rep.affinity_applied);
    CHECK(rep.applied_cpus == (std::vector<int>{first_cpu}));
    CHECK(rep.nice_applied);
    CHECK(rep.effective_nice >= 5);

    errno = 0;
    const int prio = ::getpriority(PRIO_PROCESS, 0);
    CHECK(errno == 0 && prio >= 5);
}

void test_joint_state_and_imu_mapping() {
    const char* jchan_name = "cord/actuator/test_ros2d/state";
    const char* ichan_name = "cord/sensor/test_ros2d/imu";

    cord_chan_t jwriter{};
    cord_chan_opts_t jopts = CORD_CHAN_OPTS_INIT;
    jopts.slot_stride_bytes = static_cast<uint32_t>(sizeof(cord_joint_state_t));
    jopts.slot_count = 3u;
    jopts.ring_depth = 8u;
    CHECK(cord_chan_create(&jwriter, jchan_name, &jopts) == CORD_OK);

    cord_chan_t iwriter{};
    cord_chan_opts_t iopts = CORD_CHAN_OPTS_INIT;
    iopts.slot_stride_bytes = static_cast<uint32_t>(sizeof(cord_imu_t));
    iopts.slot_count = 1u;
    iopts.ring_depth = 8u;
    CHECK(cord_chan_create(&iwriter, ichan_name, &iopts) == CORD_OK);

    cord::ros2d::JointStateBridge jbridge(jchan_name, {"hip_l", "knee_l", "ankle_l"});
    cord::ros2d::ImuBridge ibridge(ichan_name);

    /* 写入 3 关节有效帧（槽 2 标 SPARSE 验证过滤） */
    cord_joint_state_t js[3]{};
    js[0].stamp_mono_ns = 123456u;
    js[0].joint_id = 0u;
    js[0].q = 0.25;
    js[0].dq = -0.5;
    js[0].tau = 12.0;
    js[1].stamp_mono_ns = 123457u;
    js[1].joint_id = 1u;
    js[1].q = -0.75;
    js[1].dq = 0.1;
    js[1].tau = 8.5;
    js[2].state_flags = CORD_JSTATE_F_SPARSE_SLOT;
    js[2].q = std::nan(""); /* 稀疏空槽不阻塞有效关节 */

    cord_frame_meta_t jmeta = CORD_FRAME_META_INIT;
    jmeta.frame_seq = 1u;
    jmeta.write_mono_ns = 123400u;
    jmeta.payload_bytes = static_cast<uint32_t>(sizeof(js));
    CHECK(cord_chan_write(&jwriter, js, static_cast<uint32_t>(sizeof(js)), &jmeta) == CORD_OK);

    cord::ros2d::JointStateSample jsample;
    CHECK(jbridge.poll(jsample));
    CHECK(jsample.names.size() == 2u);
    if (jsample.names.size() == 2u) {
        CHECK(jsample.names[0] == "hip_l" && jsample.names[1] == "knee_l");
        CHECK(std::fabs(jsample.positions[0] - 0.25) < 1e-12);
        CHECK(std::fabs(jsample.velocities[1] - 0.1) < 1e-12);
        CHECK(std::fabs(jsample.efforts[0] - 12.0) < 1e-12);
        CHECK(jsample.stamp_mono_ns == 123457u);
    }

    /* 同序重复 poll 返回 false（不重复发旧帧） */
    CHECK(!jbridge.poll(jsample));

    /* 写入含 NaN 的非稀疏槽应被拒绝并计入 dropped_nonfinite */
    js[0].q = std::nan("");
    jmeta.frame_seq = 2u;
    CHECK(cord_chan_write(&jwriter, js, static_cast<uint32_t>(sizeof(js)), &jmeta) == CORD_OK);
    CHECK(!jbridge.poll(jsample));
    CHECK(jbridge.dropped_nonfinite() == 1u);

    /* IMU 映射与四元数归一化 + odom->base_link 变换 */
    cord_imu_t imu{};
    imu.stamp_mono_ns = 999000u;
    imu.quat[0] = 0.0;
    imu.quat[1] = 0.0;
    imu.quat[2] = 0.0;
    imu.quat[3] = 2.0; /* 未归一化 [w,x,y,z] -> 归一后 z=1 */
    imu.gyro[0] = 0.01;
    imu.accel[2] = 9.81;
    cord_frame_meta_t imeta = CORD_FRAME_META_INIT;
    imeta.frame_seq = 1u;
    imeta.payload_bytes = static_cast<uint32_t>(sizeof(imu));
    CHECK(cord_chan_write(&iwriter, &imu, static_cast<uint32_t>(sizeof(imu)), &imeta) == CORD_OK);

    cord::ros2d::ImuSample isample;
    CHECK(ibridge.poll(isample));
    CHECK(isample.orientation_valid);
    CHECK(std::fabs(isample.quat[3] - 1.0) < 1e-12);
    CHECK(std::fabs(isample.accel[2] - 9.81) < 1e-12);
    CHECK(!ibridge.poll(isample));

    const auto tf = cord::ros2d::build_odom_transform("odom", "base_link", &isample, 1u);
    CHECK(tf.parent_frame == "odom" && tf.child_frame == "base_link");
    CHECK(std::fabs(tf.qz - 1.0) < 1e-12 && std::fabs(tf.qw) < 1e-12);

    /* IMU 极大四元数导致 norm 溢出 +Inf 时 orientation_valid 必须为 false（不输出全零合法姿态） */
    imu.quat[0] = 1e200;
    imu.quat[1] = 0.0;
    imu.quat[2] = 0.0;
    imu.quat[3] = 0.0;
    imeta.frame_seq = 2u;
    CHECK(cord_chan_write(&iwriter, &imu, static_cast<uint32_t>(sizeof(imu)), &imeta) == CORD_OK);
    CHECK(ibridge.poll(isample));
    CHECK(!isample.orientation_valid);
    CHECK(std::fabs(isample.quat[0] - 1.0) < 1e-12);

    /* 写入短帧（payload_bytes 不等于槽总字节）必须被拒绝 */
    imeta.frame_seq = 3u;
    imeta.payload_bytes = 16u;
    CHECK(cord_chan_write(&iwriter, &imu, 16u, &imeta) == CORD_OK);
    CHECK(!ibridge.poll(isample));

    /* 模拟写端重启 (SESSION_CHANGED) 后自动重连 */
    cord_chan_close(&jwriter);
    CHECK(cord_chan_create(&jwriter, jchan_name, &jopts) == CORD_OK);
    js[0].q = 0.5;
    jmeta.frame_seq = 1u;
    CHECK(cord_chan_write(&jwriter, js, static_cast<uint32_t>(sizeof(js)), &jmeta) == CORD_OK);
    CHECK(jbridge.poll(jsample));
    CHECK(jbridge.reopen_count() >= 1u);
    CHECK(std::fabs(jsample.positions[0] - 0.5) < 1e-12);

    cord_chan_close(&jwriter);
    cord_chan_close(&iwriter);
}

void test_cmd_vel_timeout_and_safety_estop() {
    const char* safety_name = "cord/sys/safety/test_ros2d";
    const char* twist_name = "cord/motion/test_ros2d/twist";

    cord::ros2d::Ros2BridgeConfig cfg;
    cfg.safety_channel = safety_name;
    cfg.cmd_vel_channel = twist_name;
    cfg.enable_cmd_vel = true;
    cfg.cmd_vel_timeout_ms = 500u; /* 应被钳制为 300ms */
    cfg.max_linear_mps = 1.5;
    cfg.max_angular_rad_s = 2.0;

    cord::ros2d::SafetyObserver observer(safety_name);
    cord::ros2d::CmdVelGuard guard(cfg, observer);
    CHECK(guard.timeout_ms() == 300u);

    /* 1. 安全页不存在时必须 fail-closed 阻断 /cmd_vel */
    CHECK(guard.on_cmd_vel(0.5, 0.0, 0.0, 0.0, 0.0, 0.1, 1000000000ULL) ==
          cord::ros2d::CmdVelStatus::kBlockedBySafety);
    CHECK(guard.write_count() == 0u);

    /* 2. 创建安全页并切入 RUN 态 */
    cord_safety_t safety_writer{};
    cord_safety_opts_t sopts = CORD_SAFETY_OPTS_INIT;
    sopts.flags = CORD_SAFETY_F_WRITER_GLOBAL;
    sopts.active_domain_mask = 1u;
    sopts.global_critical_mask = 1u;
    CHECK(cord_safety_create(&safety_writer, safety_name, &sopts) == CORD_OK);

    cord_safety_t domain0_writer{};
    cord_safety_opts_t dopts = CORD_SAFETY_OPTS_INIT;
    dopts.flags = CORD_SAFETY_F_WRITER_DOMAIN;
    dopts.domain_id = 0u;
    CHECK(cord_safety_open(&domain0_writer, safety_name, &dopts) == CORD_OK);
    write_safety_state(safety_writer, domain0_writer, 10u, 0u, CORD_FSM_RUN);

    /* 拒绝 NaN/Inf */
    CHECK(guard.on_cmd_vel(std::nan(""), 0.0, 0.0, 0.0, 0.0, 0.0, 1000000000ULL) ==
          cord::ros2d::CmdVelStatus::kRejectedNonFinite);
    CHECK(guard.rejected_nonfinite() == 1u);
    CHECK(guard.write_count() == 0u);

    /* 正常写入 1 帧（超限速度被钳制至 max_linear_mps=1.5） */
    const uint64_t t0 = 2000000000ULL;
    CHECK(guard.on_cmd_vel(3.0, 0.0, 0.0, 0.0, 0.0, -5.0, t0) == cord::ros2d::CmdVelStatus::kWritten);
    CHECK(guard.write_count() == 1u);
    CHECK(guard.stream_active());
    CHECK(!guard.timed_out());

    /* 打开只读端核对 SHM 帧内容 */
    cord_chan_t reader{};
    cord_chan_opts_t ropts = CORD_CHAN_OPTS_INIT;
    CHECK(cord_chan_open(&reader, twist_name, &ropts) == CORD_OK);
    cord_twist_cmd_t twist{};
    cord_frame_meta_t meta = CORD_FRAME_META_INIT;
    CHECK(cord_chan_read_latest(&reader, &twist, static_cast<uint32_t>(sizeof(twist)), &meta) == CORD_OK);
    CHECK(std::fabs(twist.linear_mps[0] - 1.5) < 1e-12);
    CHECK(std::fabs(twist.angular_rad_s[2] - (-2.0)) < 1e-12);
    CHECK(twist.timeout_ms == 300u);
    CHECK(twist.hal_session_id == 10u);
    CHECK(meta.frame_seq == 1u);

    /* 3. 150ms 内活跃，但不重放旧速度（write_count 仍为 1） */
    CHECK(guard.poll_timeout(t0 + 150000000ULL));
    CHECK(guard.write_count() == 1u);

    /* 4. 超过 300ms（301ms）立即停更，反复 poll 绝不重放旧速度 */
    CHECK(!guard.poll_timeout(t0 + 301000000ULL));
    CHECK(!guard.stream_active());
    CHECK(guard.timed_out());
    CHECK(guard.timeout_stops() == 1u);
    for (int i = 0; i < 20; ++i) {
        CHECK(!guard.poll_timeout(t0 + 350000000ULL + static_cast<uint64_t>(i) * 10000000ULL));
    }
    CHECK(guard.write_count() == 1u);
    cord_frame_meta_t meta2 = CORD_FRAME_META_INIT;
    CHECK(cord_chan_read_latest(&reader, &twist, static_cast<uint32_t>(sizeof(twist)), &meta2) == CORD_OK);
    CHECK(meta2.frame_seq == 1u); /* SHM 严禁新增重放帧 */

    /* 5. 安全页触发 ESTOP：阻断 /cmd_vel 且绝不解除 ESTOP */
    write_safety_state(safety_writer, domain0_writer, 10u, 1u, CORD_FSM_ESTOP);
    CHECK(guard.on_cmd_vel(0.2, 0.0, 0.0, 0.0, 0.0, 0.0, t0 + 600000000ULL) ==
          cord::ros2d::CmdVelStatus::kBlockedBySafety);
    CHECK(guard.write_count() == 1u);

    /* 验证安全页 ESTOP 锁存位原封不动（ros2d 绝不会清 ESTOP） */
    cord_safety_snapshot_t snap{};
    snap.struct_size = static_cast<uint32_t>(sizeof(snap));
    CHECK(cord_safety_read(&safety_writer, &snap) == CORD_OK);
    CHECK(snap.global.global_estop_latch == 1u);

    /* 6. 模拟 hald 重启安全页（SESSION_CHANGED）后自动重连恢复 RUN */
    cord_safety_close(&domain0_writer);
    cord_safety_close(&safety_writer);
    CHECK(cord_safety_create(&safety_writer, safety_name, &sopts) == CORD_OK);
    CHECK(cord_safety_open(&domain0_writer, safety_name, &dopts) == CORD_OK);
    write_safety_state(safety_writer, domain0_writer, 11u, 0u, CORD_FSM_RUN);
    CHECK(guard.on_cmd_vel(0.4, 0.0, 0.0, 0.0, 0.0, 0.0, t0 + 700000000ULL) ==
          cord::ros2d::CmdVelStatus::kWritten);
    CHECK(observer.reopen_count() >= 1u);
    CHECK(guard.write_count() == 2u);

    /* 活跃流期间安全页切入 FAULT，poll_timeout 立刻停流 */
    write_safety_state(safety_writer, domain0_writer, 11u, 0u, CORD_FSM_FAULT);
    CHECK(!guard.poll_timeout(t0 + 710000000ULL));
    CHECK(!guard.stream_active());
    CHECK(guard.safety_stops() >= 1u);

    /* 7. P1 #2 回归：CMD_INHIBIT / PROXY_STALE / 心跳超时 / active_domain_mask==0 全部 fail-closed 阻断 */
    write_safety_state(safety_writer, domain0_writer, 11u, 0u, CORD_FSM_RUN,
                       CORD_DOM_F_ONLINE | CORD_DOM_F_CMD_INHIBIT, 0u);
    CHECK(guard.on_cmd_vel(0.2, 0.0, 0.0, 0.0, 0.0, 0.0, t0 + 720000000ULL) ==
          cord::ros2d::CmdVelStatus::kBlockedBySafety);

    write_safety_state(safety_writer, domain0_writer, 11u, 0u, CORD_FSM_RUN, CORD_DOM_F_ONLINE,
                       CORD_SAFETY_F_PROXY_STALE);
    CHECK(guard.on_cmd_vel(0.2, 0.0, 0.0, 0.0, 0.0, 0.0, t0 + 730000000ULL) ==
          cord::ros2d::CmdVelStatus::kBlockedBySafety);

    /* 心跳陈旧（早于 200ms 超时阈值）必须阻断 */
    write_safety_state(safety_writer, domain0_writer, 11u, 0u, CORD_FSM_RUN, CORD_DOM_F_ONLINE, 0u, 1ULL);
    CHECK(guard.on_cmd_vel(0.2, 0.0, 0.0, 0.0, 0.0, 0.0, t0 + 740000000ULL) ==
          cord::ros2d::CmdVelStatus::kBlockedBySafety);

    /* 8. P2 #6 回归：时间戳倒流或 0 必须 fail-closed 停流 */
    write_safety_state(safety_writer, domain0_writer, 11u, 0u, CORD_FSM_RUN);
    CHECK(guard.on_cmd_vel(0.3, 0.0, 0.0, 0.0, 0.0, 0.0, t0 + 800000000ULL) ==
          cord::ros2d::CmdVelStatus::kWritten);
    CHECK(guard.stream_active());
    CHECK(!guard.poll_timeout(t0 + 799000000ULL)); /* 倒流立刻停流 */
    CHECK(!guard.stream_active());
    CHECK(guard.on_cmd_vel(0.3, 0.0, 0.0, 0.0, 0.0, 0.0, 0ULL) == cord::ros2d::CmdVelStatus::kWriteError);

    /* active_domain_mask == 0 安全页必须 fail-closed 阻断 */
    {
        const char* zero_dom_name = "cord/sys/safety/test_zero_dom";
        cord_safety_t z_writer{};
        cord_safety_opts_t zopts = CORD_SAFETY_OPTS_INIT;
        zopts.flags = CORD_SAFETY_F_WRITER_GLOBAL;
        zopts.active_domain_mask = 0u;
        CHECK(cord_safety_create(&z_writer, zero_dom_name, &zopts) == CORD_OK);
        cord_global_safety_t zg = CORD_GLOBAL_SAFETY_INIT;
        zg.global_session_id = 1u;
        zg.state_revision = 1u;
        CHECK(cord_safety_write_global(&z_writer, &zg) == CORD_OK);
        cord::ros2d::SafetyObserver zobs(zero_dom_name);
        const auto zv = zobs.evaluate();
        CHECK(zv.page_ready && !zv.allow_cmd_vel);
        cord_safety_close(&z_writer);
    }

    cord_chan_close(&reader);
    cord_safety_close(&domain0_writer);
    cord_safety_close(&safety_writer);
}

void test_cmd_vel_default_disabled() {
    cord::ros2d::Ros2BridgeConfig cfg; /* enable_cmd_vel 默认 false */
    cord::ros2d::SafetyObserver observer("cord/sys/safety/unused");
    cord::ros2d::CmdVelGuard guard(cfg, observer);
    CHECK(!guard.is_enabled());
    CHECK(guard.on_cmd_vel(0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 1000ULL) == cord::ros2d::CmdVelStatus::kDisabled);
    CHECK(!guard.is_open());
    CHECK(guard.write_count() == 0u);
}

} /* namespace */

int main() {
    ScopedRuntimeDir rt_dir;

    test_cpu_list_and_housekeeping();
    test_config_sanitize_and_static_tf();
    test_apply_isolation();
    test_joint_state_and_imu_mapping();
    test_cmd_vel_timeout_and_safety_estop();
    test_cmd_vel_default_disabled();

    if (g_failures != 0) {
        std::fprintf(stderr, "test_ros2d_core: %d failure(s)\n", g_failures);
        return 1;
    }
    std::printf("test_ros2d_core: ALL PASSED\n");
    return 0;
}
