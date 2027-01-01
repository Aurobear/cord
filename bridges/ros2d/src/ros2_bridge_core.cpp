/**
 * @file ros2_bridge_core.cpp
 * @brief cord-ros2d 无 ROS 2 依赖的核心桥接、隔离与安全看门狗实现。
 */

#include "ros2_bridge_core.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <sched.h>
#include <sstream>
#include <sys/resource.h>
#include <time.h>

namespace cord::ros2d {

namespace {

constexpr uint32_t kCmdVelRingDepth = 8u;
constexpr uint64_t kNsPerMs = 1000000ULL;

std::string trim_whitespace(const std::string& s) {
    const std::size_t first = s.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        return "";
    }
    const std::size_t last = s.find_last_not_of(" \t\r\n");
    return s.substr(first, last - first + 1u);
}

bool parse_nonneg_int(const std::string& s, int& out) {
    const std::string t = trim_whitespace(s);
    if (t.empty()) {
        return false;
    }
    int64_t val = 0;
    for (char c : t) {
        if (c < '0' || c > '9') {
            return false;
        }
        val = val * 10 + static_cast<int64_t>(c - '0');
        if (val > 4095) {
            return false;
        }
    }
    out = static_cast<int>(val);
    return true;
}

bool read_sysfs_line(const char* path, std::string& out) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        return false;
    }
    std::getline(ifs, out);
    return true;
}

double clamp_finite(double v, double limit) {
    if (v > limit) {
        return limit;
    }
    if (v < -limit) {
        return -limit;
    }
    return v;
}

bool parse_double_strict(const std::string& s, double& out) {
    const std::string t = trim_whitespace(s);
    if (t.empty()) {
        return false;
    }
    char* end = nullptr;
    errno = 0;
    const double val = std::strtod(t.c_str(), &end);
    if (errno != 0 || end == t.c_str() || *end != '\0' || !std::isfinite(val)) {
        return false;
    }
    out = val;
    return true;
}

void normalize_quat_xyzw(double& qx, double& qy, double& qz, double& qw) {
    const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    if (!std::isfinite(norm) || norm <= 1e-9) {
        qx = 0.0;
        qy = 0.0;
        qz = 0.0;
        qw = 1.0;
        return;
    }
    qx /= norm;
    qy /= norm;
    qz /= norm;
    qw /= norm;
}

} /* namespace */

Ros2BridgeConfig sanitize_config(const Ros2BridgeConfig& raw) {
    Ros2BridgeConfig cfg = raw;
    if (cfg.cmd_vel_timeout_ms < kMinCmdVelTimeoutMs) {
        cfg.cmd_vel_timeout_ms = kMinCmdVelTimeoutMs;
    } else if (cfg.cmd_vel_timeout_ms > kMaxCmdVelTimeoutMs) {
        cfg.cmd_vel_timeout_ms = kMaxCmdVelTimeoutMs;
    }
    if (!std::isfinite(cfg.max_linear_mps) || cfg.max_linear_mps <= 0.0) {
        cfg.max_linear_mps = 2.0;
    }
    if (!std::isfinite(cfg.max_angular_rad_s) || cfg.max_angular_rad_s <= 0.0) {
        cfg.max_angular_rad_s = 3.0;
    }
    if (!std::isfinite(cfg.joint_rate_hz)) {
        cfg.joint_rate_hz = 100.0;
    }
    cfg.joint_rate_hz = std::clamp(cfg.joint_rate_hz, kMinJointRateHz, kMaxJointRateHz);
    if (!std::isfinite(cfg.imu_rate_hz)) {
        cfg.imu_rate_hz = 100.0;
    }
    cfg.imu_rate_hz = std::clamp(cfg.imu_rate_hz, kMinImuRateHz, kMaxImuRateHz);
    if (cfg.nice_value < kMinNiceValue) {
        cfg.nice_value = kMinNiceValue;
    } else if (cfg.nice_value > 19) {
        cfg.nice_value = 19;
    }
    if (cfg.odom_frame.empty()) {
        cfg.odom_frame = "odom";
    }
    if (cfg.base_frame.empty()) {
        cfg.base_frame = "base_link";
    }
    return cfg;
}

bool parse_cpu_list(const std::string& text, std::vector<int>& out_cpus) {
    out_cpus.clear();
    const std::string trimmed = trim_whitespace(text);
    if (trimmed.empty()) {
        return true;
    }

    std::size_t pos = 0u;
    while (pos < trimmed.size()) {
        const std::size_t comma = trimmed.find(',', pos);
        const std::string token =
            (comma == std::string::npos) ? trimmed.substr(pos) : trimmed.substr(pos, comma - pos);
        const std::size_t dash = token.find('-');
        if (dash == std::string::npos) {
            int cpu = 0;
            if (!parse_nonneg_int(token, cpu)) {
                out_cpus.clear();
                return false;
            }
            out_cpus.push_back(cpu);
        } else {
            int lo = 0;
            int hi = 0;
            if (!parse_nonneg_int(token.substr(0u, dash), lo) ||
                !parse_nonneg_int(token.substr(dash + 1u), hi) || lo > hi) {
                out_cpus.clear();
                return false;
            }
            for (int c = lo; c <= hi; ++c) {
                out_cpus.push_back(c);
            }
        }
        if (comma == std::string::npos) {
            break;
        }
        pos = comma + 1u;
    }

    std::sort(out_cpus.begin(), out_cpus.end());
    out_cpus.erase(std::unique(out_cpus.begin(), out_cpus.end()), out_cpus.end());
    return true;
}

std::vector<int> compute_housekeeping_cpus(const std::vector<int>& online_cpus,
                                           const std::vector<int>& isolated_cpus) {
    std::vector<int> result;
    for (int cpu : online_cpus) {
        if (std::find(isolated_cpus.begin(), isolated_cpus.end(), cpu) == isolated_cpus.end()) {
            result.push_back(cpu);
        }
    }
    std::sort(result.begin(), result.end());
    result.erase(std::unique(result.begin(), result.end()), result.end());
    return result;
}

bool parse_static_tf_spec(const std::string& text, StaticTfSpec& out_spec) {
    const std::string trimmed = trim_whitespace(text);
    if (trimmed.empty() || trimmed.back() == ',') {
        return false;
    }
    std::vector<std::string> parts;
    std::stringstream ss(trimmed);
    std::string item;
    while (std::getline(ss, item, ',')) {
        parts.push_back(trim_whitespace(item));
    }
    if (parts.size() != 9u) {
        return false;
    }
    if (parts[0].empty() || parts[1].empty() || parts[0] == parts[1]) {
        return false;
    }
    StaticTfSpec spec;
    spec.parent_frame = parts[0];
    spec.child_frame = parts[1];
    if (!parse_double_strict(parts[2], spec.tx) || !parse_double_strict(parts[3], spec.ty) ||
        !parse_double_strict(parts[4], spec.tz) || !parse_double_strict(parts[5], spec.qx) ||
        !parse_double_strict(parts[6], spec.qy) || !parse_double_strict(parts[7], spec.qz) ||
        !parse_double_strict(parts[8], spec.qw)) {
        return false;
    }
    const double qnorm =
        std::sqrt(spec.qx * spec.qx + spec.qy * spec.qy + spec.qz * spec.qz + spec.qw * spec.qw);
    if (!std::isfinite(qnorm) || qnorm <= 1e-6) {
        return false;
    }
    spec.qx /= qnorm;
    spec.qy /= qnorm;
    spec.qz /= qnorm;
    spec.qw /= qnorm;
    out_spec = spec;
    return true;
}

IsolationReport apply_ros2d_isolation(const Ros2BridgeConfig& raw_cfg) {
    const Ros2BridgeConfig cfg = sanitize_config(raw_cfg);
    IsolationReport report;
    std::ostringstream warnings;

    /* 1. 强制普通分时调度 SCHED_OTHER（严禁 RT 优先级） */
    const int cur_sched = ::sched_getscheduler(0);
    if (cur_sched == SCHED_OTHER) {
        report.sched_other_applied = true;
    } else {
        struct sched_param sp{};
        sp.sched_priority = 0;
        if (::sched_setscheduler(0, SCHED_OTHER, &sp) == 0) {
            report.sched_other_applied = true;
        } else {
            warnings << "sched_setscheduler(SCHED_OTHER) failed errno=" << errno << "; ";
        }
    }

    /* 2. 强制 nice >= +5（普通用户调高 nice 值无需特权） */
    errno = 0;
    const int cur_nice = ::getpriority(PRIO_PROCESS, 0);
    const int target_nice = (errno == 0 && cur_nice > cfg.nice_value) ? cur_nice : cfg.nice_value;
    if (::setpriority(PRIO_PROCESS, 0, target_nice) == 0) {
        report.nice_applied = true;
        report.effective_nice = target_nice;
    } else {
        warnings << "setpriority(" << target_nice << ") failed errno=" << errno << "; ";
        errno = 0;
        const int actual = ::getpriority(PRIO_PROCESS, 0);
        if (errno == 0) {
            report.effective_nice = actual;
        }
    }

    /* 3. 始终读取内核 isolated_cpus 并将目标核扣除隔离核；读取或解析失败按 fail-closed 拒启 */
    std::vector<int> isolated_cpus;
    {
        std::string isolated_str;
        if (!read_sysfs_line("/sys/devices/system/cpu/isolated", isolated_str) ||
            !parse_cpu_list(isolated_str, isolated_cpus)) {
            warnings << "failed to read/parse /sys/devices/system/cpu/isolated (fail-closed); ";
            report.affinity_applied = false;
            report.warning = warnings.str();
            return report;
        }
    }

    std::vector<int> target_cpus = cfg.housekeeping_cpus;
    if (target_cpus.empty()) {
        std::string online_str;
        std::vector<int> online_cpus;
        if (read_sysfs_line("/sys/devices/system/cpu/online", online_str) &&
            parse_cpu_list(online_str, online_cpus)) {
            target_cpus = compute_housekeeping_cpus(online_cpus, isolated_cpus);
        }
    } else if (!isolated_cpus.empty()) {
        const std::size_t before = target_cpus.size();
        target_cpus = compute_housekeeping_cpus(target_cpus, isolated_cpus);
        if (target_cpus.size() < before) {
            warnings << "requested --cpus overlapped isolated_cpus and was filtered; ";
        }
    }

    /* 与进程当前允许的 cpuset（例如容器 cgroup cpuset）求交集，避免 EINVAL */
    cpu_set_t allowed_mask;
    CPU_ZERO(&allowed_mask);
    const bool have_allowed = (::sched_getaffinity(0, sizeof(allowed_mask), &allowed_mask) == 0);

    cpu_set_t desired_mask;
    CPU_ZERO(&desired_mask);
    for (int cpu : target_cpus) {
        if (cpu < 0 || cpu >= CPU_SETSIZE) {
            continue;
        }
        if (!have_allowed || CPU_ISSET(cpu, &allowed_mask)) {
            CPU_SET(cpu, &desired_mask);
            report.applied_cpus.push_back(cpu);
        }
    }

    if (!report.applied_cpus.empty()) {
        if (::sched_setaffinity(0, sizeof(desired_mask), &desired_mask) == 0) {
            report.affinity_applied = true;
        } else {
            warnings << "sched_setaffinity failed errno=" << errno << "; ";
            report.applied_cpus.clear();
        }
    } else {
        warnings << "no valid housekeeping CPU in allowed cpuset; ";
    }

    report.warning = warnings.str();
    return report;
}

uint64_t monotonic_now_ns() {
    struct timespec ts{};
    if (::clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        return 0u;
    }
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

/* ============================================================================
 * SafetyObserver（严格只读打开全局安全页，fail-closed）
 * ============================================================================ */

SafetyObserver::SafetyObserver(std::string safety_channel) : channel_name_(std::move(safety_channel)) {
}

SafetyObserver::~SafetyObserver() {
    close_handle();
}

void SafetyObserver::close_handle() {
    if (open_) {
        cord_safety_close(&handle_);
        open_ = false;
    }
}

bool SafetyObserver::try_open() {
    close_handle();
    if (channel_name_.empty()) {
        return false;
    }
    cord_safety_opts_t opts = CORD_SAFETY_OPTS_INIT;
    opts.flags = 0u; /* 严格只读，严禁申请 WRITER_* 写权 */
    if (cord_safety_open(&handle_, channel_name_.c_str(), &opts) != CORD_OK) {
        return false;
    }
    info_ = CORD_SAFETY_INFO_INIT;
    if (cord_safety_get_info(&handle_, &info_) != CORD_OK) {
        cord_safety_close(&handle_);
        return false;
    }
    open_ = true;
    return true;
}

SafetyVerdict SafetyObserver::evaluate() {
    SafetyVerdict v;
    if (!open_) {
        if (!try_open()) {
            return v; /* fail-closed: allow_cmd_vel=false */
        }
    }

    cord_safety_snapshot_t snap{};
    snap.struct_size = static_cast<uint32_t>(sizeof(snap));
    int32_t rc = cord_safety_read(&handle_, &snap);
    if (rc == CORD_ERR_SESSION_CHANGED) {
        ++reopen_count_;
        if (!try_open()) {
            return v;
        }
        std::memset(&snap, 0, sizeof(snap));
        snap.struct_size = static_cast<uint32_t>(sizeof(snap));
        rc = cord_safety_read(&handle_, &snap);
    }
    if (rc != CORD_OK || snap.cl1_valid == 0u) {
        return v;
    }

    v.page_ready = true;
    v.global_session_id = snap.global.global_session_id;
    v.active_domain_mask = info_.active_domain_mask;
    v.estop_active = (snap.global.global_estop_latch != 0u);

    /* fail-closed：急停锁存、无任何活跃域或跨板安全代理陈旧，一律阻断 /cmd_vel */
    if (v.estop_active || info_.active_domain_mask == 0u ||
        (snap.global.proxy_flags & CORD_SAFETY_F_PROXY_STALE) != 0u) {
        v.allow_cmd_vel = false;
        return v;
    }

    /* 任一活跃域槽位无效、离线、CMD_INHIBIT、FAULT/ESTOP 或心跳超时即阻断控制输入（fail-closed） */
    const uint64_t now_ns = monotonic_now_ns();
    bool any_active_unhealthy = false;
    for (uint32_t d = 0u; d < CORD_SAFETY_MAX_DOMAINS; ++d) {
        const uint32_t bit = (1u << d);
        if ((info_.active_domain_mask & bit) == 0u) {
            continue;
        }
        if ((snap.slot_valid_mask & bit) == 0u) {
            any_active_unhealthy = true;
            continue;
        }
        const cord_domain_safety_t& dom = snap.domains[d];
        const uint32_t st = dom.domain_fsm_state;
        const uint32_t df = dom.domain_flags;

        if (st == CORD_FSM_ESTOP || (df & CORD_DOM_F_ESTOP_ASSERTED) != 0u) {
            v.estop_active = true;
            any_active_unhealthy = true;
        } else if (st == CORD_FSM_FAULT || (df & CORD_DOM_F_FAULT_ACTIVE) != 0u) {
            v.fault_active = true;
            any_active_unhealthy = true;
        } else if ((df & CORD_DOM_F_CMD_INHIBIT) != 0u || (df & CORD_DOM_F_ONLINE) == 0u ||
                   (st != CORD_FSM_RUN && st != CORD_FSM_HOLDING)) {
            /* INIT / DISABLED / 离线 / 标定或退场 CMD_INHIBIT 同样不允许外部 /cmd_vel 下发 */
            any_active_unhealthy = true;
        }

        if (dom.heartbeat_timeout_ms > 0u) {
            const uint64_t max_age_ns = static_cast<uint64_t>(dom.heartbeat_timeout_ms) * kNsPerMs;
            if (now_ns == 0u || dom.last_update_mono_ns == 0u || now_ns < dom.last_update_mono_ns ||
                (now_ns - dom.last_update_mono_ns) > max_age_ns) {
                any_active_unhealthy = true;
            }
        }
    }

    v.allow_cmd_vel = !any_active_unhealthy;
    return v;
}

/* ============================================================================
 * JointStateBridge（只读）
 * ============================================================================ */

JointStateBridge::JointStateBridge(std::string channel_name, std::vector<std::string> configured_names)
    : channel_name_(std::move(channel_name)), configured_names_(std::move(configured_names)) {
}

JointStateBridge::~JointStateBridge() {
    close_handle();
}

void JointStateBridge::close_handle() {
    if (open_) {
        cord_chan_close(&handle_);
        open_ = false;
    }
    has_last_seq_ = false;
    last_seq_ = 0u;
}

bool JointStateBridge::try_open() {
    close_handle();
    if (channel_name_.empty()) {
        return false;
    }
    cord_chan_opts_t opts = CORD_CHAN_OPTS_INIT;
    opts.flags = 0u; /* 只读 */
    if (cord_chan_open(&handle_, channel_name_.c_str(), &opts) != CORD_OK) {
        return false;
    }
    info_ = CORD_CHAN_INFO_INIT;
    if (cord_chan_get_info(&handle_, &info_) != CORD_OK ||
        info_.slot_stride_bytes != sizeof(cord_joint_state_t) || info_.slot_count == 0u ||
        info_.slot_count > kMaxJoints) {
        cord_chan_close(&handle_);
        return false;
    }
    scratch_.assign(info_.slot_count, cord_joint_state_t{});
    open_ = true;
    return true;
}

bool JointStateBridge::poll(JointStateSample& out_sample) {
    if (!open_ && !try_open()) {
        return false;
    }

    uint32_t expected_bytes = static_cast<uint32_t>(scratch_.size() * sizeof(cord_joint_state_t));
    cord_frame_meta_t meta = CORD_FRAME_META_INIT;
    int32_t rc = cord_chan_read_latest(&handle_, scratch_.data(), expected_bytes, &meta);
    if (rc == CORD_ERR_SESSION_CHANGED) {
        ++reopen_count_;
        if (!try_open()) {
            return false;
        }
        expected_bytes = static_cast<uint32_t>(scratch_.size() * sizeof(cord_joint_state_t));
        meta = CORD_FRAME_META_INIT;
        rc = cord_chan_read_latest(&handle_, scratch_.data(), expected_bytes, &meta);
    }
    if (rc != CORD_OK || meta.payload_bytes != expected_bytes) {
        return false;
    }
    if (has_last_seq_ && meta.frame_seq == last_seq_) {
        return false;
    }

    const std::size_t n = scratch_.size();
    for (std::size_t i = 0u; i < n; ++i) {
        if ((scratch_[i].state_flags & CORD_JSTATE_F_SPARSE_SLOT) != 0u) {
            continue;
        }
        if (!std::isfinite(scratch_[i].q) || !std::isfinite(scratch_[i].dq) ||
            !std::isfinite(scratch_[i].tau)) {
            ++dropped_nonfinite_;
            has_last_seq_ = true;
            last_seq_ = meta.frame_seq;
            return false;
        }
    }

    out_sample.names.clear();
    out_sample.positions.clear();
    out_sample.velocities.clear();
    out_sample.efforts.clear();
    out_sample.names.reserve(n);
    out_sample.positions.reserve(n);
    out_sample.velocities.reserve(n);
    out_sample.efforts.reserve(n);

    uint64_t latest_stamp = meta.write_mono_ns;
    for (std::size_t i = 0u; i < n; ++i) {
        if ((scratch_[i].state_flags & CORD_JSTATE_F_SPARSE_SLOT) != 0u) {
            continue;
        }
        if (i < configured_names_.size() && !configured_names_[i].empty()) {
            out_sample.names.push_back(configured_names_[i]);
        } else {
            out_sample.names.push_back("joint_" + std::to_string(scratch_[i].joint_id));
        }
        out_sample.positions.push_back(scratch_[i].q);
        out_sample.velocities.push_back(scratch_[i].dq);
        out_sample.efforts.push_back(scratch_[i].tau);
        if (scratch_[i].stamp_mono_ns > latest_stamp) {
            latest_stamp = scratch_[i].stamp_mono_ns;
        }
    }

    out_sample.stamp_mono_ns = latest_stamp;
    out_sample.frame_seq = meta.frame_seq;
    has_last_seq_ = true;
    last_seq_ = meta.frame_seq;
    return !out_sample.names.empty();
}

/* ============================================================================
 * ImuBridge（只读）
 * ============================================================================ */

ImuBridge::ImuBridge(std::string channel_name) : channel_name_(std::move(channel_name)) {
}

ImuBridge::~ImuBridge() {
    close_handle();
}

void ImuBridge::close_handle() {
    if (open_) {
        cord_chan_close(&handle_);
        open_ = false;
    }
    has_last_seq_ = false;
    last_seq_ = 0u;
}

bool ImuBridge::try_open() {
    close_handle();
    if (channel_name_.empty()) {
        return false;
    }
    cord_chan_opts_t opts = CORD_CHAN_OPTS_INIT;
    opts.flags = 0u; /* 只读 */
    if (cord_chan_open(&handle_, channel_name_.c_str(), &opts) != CORD_OK) {
        return false;
    }
    info_ = CORD_CHAN_INFO_INIT;
    if (cord_chan_get_info(&handle_, &info_) != CORD_OK || info_.slot_stride_bytes != sizeof(cord_imu_t) ||
        info_.slot_count != 1u) {
        cord_chan_close(&handle_);
        return false;
    }
    open_ = true;
    return true;
}

bool ImuBridge::poll(ImuSample& out_sample) {
    if (!open_ && !try_open()) {
        return false;
    }

    cord_imu_t raw{};
    cord_frame_meta_t meta = CORD_FRAME_META_INIT;
    int32_t rc = cord_chan_read_latest(&handle_, &raw, static_cast<uint32_t>(sizeof(raw)), &meta);
    if (rc == CORD_ERR_SESSION_CHANGED) {
        ++reopen_count_;
        if (!try_open()) {
            return false;
        }
        meta = CORD_FRAME_META_INIT;
        rc = cord_chan_read_latest(&handle_, &raw, static_cast<uint32_t>(sizeof(raw)), &meta);
    }
    if (rc != CORD_OK || meta.payload_bytes != sizeof(raw)) {
        return false;
    }
    if (has_last_seq_ && meta.frame_seq == last_seq_) {
        return false;
    }

    for (double v : raw.gyro) {
        if (!std::isfinite(v)) {
            ++dropped_nonfinite_;
            has_last_seq_ = true;
            last_seq_ = meta.frame_seq;
            return false;
        }
    }
    for (double v : raw.accel) {
        if (!std::isfinite(v)) {
            ++dropped_nonfinite_;
            has_last_seq_ = true;
            last_seq_ = meta.frame_seq;
            return false;
        }
    }
    for (double v : raw.quat) {
        if (!std::isfinite(v)) {
            ++dropped_nonfinite_;
            has_last_seq_ = true;
            last_seq_ = meta.frame_seq;
            return false;
        }
    }

    const double qnorm = std::sqrt(raw.quat[0] * raw.quat[0] + raw.quat[1] * raw.quat[1] +
                                   raw.quat[2] * raw.quat[2] + raw.quat[3] * raw.quat[3]);
    out_sample.orientation_valid = std::isfinite(qnorm) && (qnorm > 1e-6);
    if (out_sample.orientation_valid) {
        for (int i = 0; i < 4; ++i) {
            out_sample.quat[i] = raw.quat[i] / qnorm;
        }
    } else {
        out_sample.quat[0] = 1.0;
        out_sample.quat[1] = 0.0;
        out_sample.quat[2] = 0.0;
        out_sample.quat[3] = 0.0;
    }
    for (int i = 0; i < 3; ++i) {
        out_sample.gyro[i] = raw.gyro[i];
        out_sample.accel[i] = raw.accel[i];
    }
    out_sample.stamp_mono_ns = (raw.stamp_mono_ns != 0u) ? raw.stamp_mono_ns : meta.write_mono_ns;
    out_sample.frame_seq = meta.frame_seq;
    has_last_seq_ = true;
    last_seq_ = meta.frame_seq;
    return true;
}

OdomTransform build_odom_transform(const std::string& odom_frame, const std::string& base_frame,
                                   const ImuSample* imu_opt, uint64_t fallback_stamp_ns) {
    OdomTransform tf;
    tf.parent_frame = odom_frame.empty() ? "odom" : odom_frame;
    tf.child_frame = base_frame.empty() ? "base_link" : base_frame;
    tf.stamp_mono_ns = fallback_stamp_ns;
    if (imu_opt != nullptr && imu_opt->orientation_valid) {
        tf.stamp_mono_ns = (imu_opt->stamp_mono_ns != 0u) ? imu_opt->stamp_mono_ns : fallback_stamp_ns;
        tf.qw = imu_opt->quat[0];
        tf.qx = imu_opt->quat[1];
        tf.qy = imu_opt->quat[2];
        tf.qz = imu_opt->quat[3];
        normalize_quat_xyzw(tf.qx, tf.qy, tf.qz, tf.qw);
    }
    return tf;
}

/* ============================================================================
 * CmdVelGuard（受控 /cmd_vel -> cord_twist_cmd_t，<=300ms 停更绝不重放）
 * ============================================================================ */

CmdVelGuard::CmdVelGuard(const Ros2BridgeConfig& raw_cfg, SafetyObserver& safety) : safety_(safety) {
    const Ros2BridgeConfig cfg = sanitize_config(raw_cfg);
    enabled_ = cfg.enable_cmd_vel;
    channel_name_ = cfg.cmd_vel_channel;
    timeout_ms_ = cfg.cmd_vel_timeout_ms;
    max_linear_mps_ = cfg.max_linear_mps;
    max_angular_rad_s_ = cfg.max_angular_rad_s;
    source_id_ = cfg.source_id;
    priority_ = cfg.priority;
    control_epoch_ = cfg.control_epoch;
}

CmdVelGuard::~CmdVelGuard() {
    close_handle();
}

void CmdVelGuard::close_handle() {
    if (open_) {
        cord_chan_close(&handle_);
        open_ = false;
    }
}

bool CmdVelGuard::ensure_channel_open() {
    if (open_) {
        return true;
    }
    if (channel_name_.empty()) {
        return false;
    }

    /* 优先以写者身份接入已由控制域创建的 reader-owned 通道 */
    cord_chan_opts_t open_opts = CORD_CHAN_OPTS_INIT;
    open_opts.flags = CORD_CHAN_F_OPEN_WRITER;
    if (cord_chan_open(&handle_, channel_name_.c_str(), &open_opts) == CORD_OK) {
        cord_chan_info_t info = CORD_CHAN_INFO_INIT;
        if (cord_chan_get_info(&handle_, &info) == CORD_OK &&
            info.slot_stride_bytes == sizeof(cord_twist_cmd_t) && info.slot_count >= 1u) {
            open_ = true;
            return true;
        }
        cord_chan_close(&handle_);
        return false;
    }

    /* 若下游尚未预建，则由本旁路桥创建 writer-owned 通道 */
    cord_chan_opts_t create_opts = CORD_CHAN_OPTS_INIT;
    create_opts.slot_stride_bytes = static_cast<uint32_t>(sizeof(cord_twist_cmd_t));
    create_opts.slot_count = 1u;
    create_opts.ring_depth = kCmdVelRingDepth;
    if (cord_chan_create(&handle_, channel_name_.c_str(), &create_opts) == CORD_OK) {
        open_ = true;
        return true;
    }
    return false;
}

CmdVelStatus CmdVelGuard::on_cmd_vel(double vx, double vy, double vz, double wx, double wy, double wz,
                                     uint64_t now_mono_ns) {
    if (!enabled_) {
        return CmdVelStatus::kDisabled;
    }
    if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(vz) || !std::isfinite(wx) ||
        !std::isfinite(wy) || !std::isfinite(wz)) {
        ++rejected_nonfinite_;
        return CmdVelStatus::kRejectedNonFinite;
    }
    /* fail-closed：拒绝零时间戳或倒流时间戳 */
    if (now_mono_ns == 0u || (last_rx_mono_ns_ != 0u && now_mono_ns < last_rx_mono_ns_)) {
        if (stream_active_) {
            stream_active_ = false;
            timed_out_ = true;
            ++timeout_stops_;
        }
        return CmdVelStatus::kWriteError;
    }

    const SafetyVerdict sv = safety_.evaluate();
    if (!sv.allow_cmd_vel) {
        ++blocked_by_safety_;
        if (stream_active_) {
            stream_active_ = false;
            ++safety_stops_;
        }
        return CmdVelStatus::kBlockedBySafety;
    }

    if (!ensure_channel_open()) {
        return CmdVelStatus::kWriteError;
    }

    cord_twist_cmd_t cmd{};
    cmd.stamp_mono_ns = now_mono_ns;
    cmd.linear_mps[0] = clamp_finite(vx, max_linear_mps_);
    cmd.linear_mps[1] = clamp_finite(vy, max_linear_mps_);
    cmd.linear_mps[2] = clamp_finite(vz, max_linear_mps_);
    cmd.angular_rad_s[0] = clamp_finite(wx, max_angular_rad_s_);
    cmd.angular_rad_s[1] = clamp_finite(wy, max_angular_rad_s_);
    cmd.angular_rad_s[2] = clamp_finite(wz, max_angular_rad_s_);
    cmd.update_seq = ++update_seq_;
    cmd.hal_session_id = sv.global_session_id;
    cmd.control_epoch = control_epoch_;
    cmd.source_id = source_id_;
    cmd.priority = priority_;
    cmd.cmd_flags = 1u; /* VALID */
    cmd.timeout_ms = timeout_ms_;

    cord_frame_meta_t meta = CORD_FRAME_META_INIT;
    meta.write_mono_ns = now_mono_ns;
    meta.frame_seq = cmd.update_seq;
    meta.payload_bytes = static_cast<uint32_t>(sizeof(cmd));
    meta.writer_session_id = sv.global_session_id;

    int32_t rc = cord_chan_write(&handle_, &cmd, static_cast<uint32_t>(sizeof(cmd)), &meta);
    if (rc == CORD_ERR_SESSION_CHANGED) {
        close_handle();
        if (!ensure_channel_open()) {
            return CmdVelStatus::kWriteError;
        }
        rc = cord_chan_write(&handle_, &cmd, static_cast<uint32_t>(sizeof(cmd)), &meta);
    }
    if (rc != CORD_OK) {
        return CmdVelStatus::kWriteError;
    }

    ++write_count_;
    last_rx_mono_ns_ = now_mono_ns;
    stream_active_ = true;
    timed_out_ = false;
    return CmdVelStatus::kWritten;
}

bool CmdVelGuard::poll_timeout(uint64_t now_mono_ns) {
    if (!enabled_ || !stream_active_) {
        return false;
    }

    /* 1. 安全态实时复核：FAULT/ESTOP 时立即停更，绝不重放旧速度 */
    const SafetyVerdict sv = safety_.evaluate();
    if (!sv.allow_cmd_vel) {
        stream_active_ = false;
        ++safety_stops_;
        return false;
    }

    /* 2. 超时与单调时钟检查：时间戳异常(0/倒流)或超过 timeout_ms（<=300ms）立刻停更，绝不重放旧速度 */
    if (now_mono_ns == 0u || now_mono_ns < last_rx_mono_ns_ ||
        (now_mono_ns - last_rx_mono_ns_) > static_cast<uint64_t>(timeout_ms_) * kNsPerMs) {
        stream_active_ = false;
        timed_out_ = true;
        ++timeout_stops_;
        return false;
    }
    return true;
}

} /* namespace cord::ros2d */
