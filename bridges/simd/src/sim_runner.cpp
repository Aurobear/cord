/**
 * @file sim_runner.cpp
 * @brief cord-simd 通用仿真守护核心实现：可插拔后端加载、SimPlantPDI 原子发布、
 *        同源并联变换桥接、lockstep/wall_realtime 调度与 cord/sys/sim/rpc 复位互锁。
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE 1
#endif

#include "sim_runner.hpp"

#include "kinematic_backend.hpp"

#include <cord/core/transforms.hpp>
#include <cord/safety.h>
#include <cord/shm_layout.h>
#include <cord/sim_backend.h>
#include <cord/sim_plant_pdi.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <dlfcn.h>
#include <fcntl.h>
#include <linux/futex.h>
#include <string>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <vector>

namespace cord::simd {

namespace {

constexpr uint32_t kRpcMaxPayloadBytes = 4096u;
constexpr uint32_t kStepWaitSliceMs = 5u;

int32_t errno_to_code(int err) noexcept {
    switch (err) {
    case ENOENT:
        return CORD_ERR_NOENT;
    case EACCES:
    case EPERM:
        return CORD_ERR_PERM;
    case ENOMEM:
        return CORD_ERR_NOMEM;
    case EBUSY:
    case EAGAIN:
        return CORD_ERR_BUSY;
    default:
        return CORD_ERR_IO;
    }
}

inline uint32_t load_u32_acquire(const uint32_t* ptr) noexcept {
    return __atomic_load_n(ptr, __ATOMIC_ACQUIRE);
}

inline void store_u32_release(uint32_t* ptr, uint32_t value) noexcept {
    __atomic_store_n(ptr, value, __ATOMIC_RELEASE);
}

inline uint64_t load_u64_acquire(const uint64_t* ptr) noexcept {
    return __atomic_load_n(ptr, __ATOMIC_ACQUIRE);
}

inline void store_u64_release(uint64_t* ptr, uint64_t value) noexcept {
    __atomic_store_n(ptr, value, __ATOMIC_RELEASE);
}

int32_t futex_wait_word(const uint32_t* addr, uint32_t expected, uint32_t timeout_ms) noexcept {
    struct timespec ts{};
    ts.tv_sec = static_cast<time_t>(timeout_ms / 1000u);
    ts.tv_nsec = static_cast<long>((timeout_ms % 1000u) * 1000000u);
    const long rc =
        ::syscall(SYS_futex, reinterpret_cast<uintptr_t>(addr), FUTEX_WAIT, expected, &ts, nullptr, 0u);
    if (rc == 0L) {
        return CORD_OK;
    }
    if (errno == EAGAIN || errno == EINTR) {
        return CORD_OK;
    }
    if (errno == ETIMEDOUT) {
        return CORD_ERR_TIMEOUT;
    }
    return CORD_ERR_IO;
}

void futex_wake_word(uint32_t* addr) noexcept {
    (void)::syscall(SYS_futex, reinterpret_cast<uintptr_t>(addr), FUTEX_WAKE, 0x7fffffff, nullptr, nullptr,
                    0u);
}

uint64_t mono_now_ns() noexcept {
    struct timespec ts{};
    if (::clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        return 0u;
    }
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

void sleep_ms(uint32_t ms) noexcept {
    struct timespec ts{};
    ts.tv_sec = static_cast<time_t>(ms / 1000u);
    ts.tv_nsec = static_cast<long>((ms % 1000u) * 1000000u);
    (void)::nanosleep(&ts, nullptr);
}

bool valid_plant_id(const std::string& id) noexcept {
    if (id.empty() || id.size() > 48u) {
        return false;
    }
    if (id == "." || id == "..") {
        return false;
    }
    for (char ch : id) {
        const bool ok = (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9') ||
                        ch == '_' || ch == '-' || ch == '.';
        if (!ok) {
            return false;
        }
    }
    return true;
}

std::string runtime_root() {
    const char* env = std::getenv("CORD_RUNTIME_DIR");
    if (env != nullptr && env[0] != '\0') {
        return std::string(env);
    }
    return std::string("/run/cord");
}

int32_t mkdir_p(const std::string& path) {
    if (path.empty()) {
        return CORD_ERR_INVAL;
    }
    std::string current;
    current.reserve(path.size());
    for (std::size_t i = 0u; i < path.size(); ++i) {
        const char ch = path[i];
        current.push_back(ch);
        if (ch == '/' && current.size() > 1u) {
            if (::mkdir(current.c_str(), 0775) != 0 && errno != EEXIST) {
                return errno_to_code(errno);
            }
        }
    }
    if (::mkdir(current.c_str(), 0775) != 0 && errno != EEXIST) {
        return errno_to_code(errno);
    }
    return CORD_OK;
}

int32_t ensure_runtime_dirs(const std::string& root) {
    int32_t rc = mkdir_p(root);
    if (rc != CORD_OK) {
        return rc;
    }
    rc = mkdir_p(root + "/shm");
    if (rc != CORD_OK) {
        return rc;
    }
    return mkdir_p(root + "/locks");
}

int32_t open_lock_and_acquire(const std::string& lock_path, int* out_fd) {
    const int fd = ::open(lock_path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0660);
    if (fd < 0) {
        return errno_to_code(errno);
    }
    (void)::fchmod(fd, 0660);
    struct flock fl{};
    fl.l_type = F_WRLCK;
    fl.l_whence = SEEK_SET;
    fl.l_start = 0;
    fl.l_len = 1;
    if (::fcntl(fd, F_OFD_SETLK, &fl) != 0) {
        const int err = errno;
        (void)::close(fd);
        return errno_to_code(err);
    }
    *out_fd = fd;
    return CORD_OK;
}

bool copy_cstr(char* dst, std::size_t cap, const std::string& src) noexcept {
    if (cap == 0u || src.size() >= cap) {
        return false;
    }
    std::memcpy(dst, src.data(), src.size());
    dst[src.size()] = '\0';
    return true;
}

bool json_extract_string(const std::string& request, const char* key, std::string& out) {
    const std::string pattern = std::string("\"") + key + "\"";
    std::size_t pos = request.find(pattern);
    if (pos == std::string::npos) {
        return false;
    }
    pos += pattern.size();
    while (pos < request.size() &&
           (request[pos] == ' ' || request[pos] == '\t' || request[pos] == '\n' || request[pos] == '\r')) {
        ++pos;
    }
    if (pos >= request.size() || request[pos] != ':') {
        return false;
    }
    ++pos;
    while (pos < request.size() &&
           (request[pos] == ' ' || request[pos] == '\t' || request[pos] == '\n' || request[pos] == '\r')) {
        ++pos;
    }
    if (pos >= request.size() || request[pos] != '"') {
        return false;
    }
    ++pos;
    std::string value;
    while (pos < request.size()) {
        const char ch = request[pos++];
        if (ch == '"') {
            out = std::move(value);
            return true;
        }
        if (ch == '\\' && pos < request.size()) {
            const char esc = request[pos++];
            if (esc == '"' || esc == '\\' || esc == '/') {
                value.push_back(esc);
            } else if (esc == 'n') {
                value.push_back('\n');
            } else if (esc == 't') {
                value.push_back('\t');
            } else {
                value.push_back(esc);
            }
            continue;
        }
        value.push_back(ch);
    }
    return false;
}

std::string make_envelope(bool accepted, const char* reason, const std::string& message,
                          const std::string& extra_fields) {
    std::string out;
    out.reserve(192u + extra_fields.size() + message.size());
    out += "{\"accepted\":";
    out += accepted ? "true" : "false";
    out += ",\"reason_code\":\"";
    out += reason;
    out += "\",\"reason\":\"";
    out += reason;
    out += "\",\"message\":\"";
    out += message;
    out += "\"";
    if (!extra_fields.empty()) {
        out.push_back(',');
        out += extra_fields;
    }
    out.push_back('}');
    return out;
}

bool cmd_finite(const cord_hal_mech_cmd_t& cmd) noexcept {
    return cmd.mode <= CORD_ACT_MODE_HOLD && std::isfinite(cmd.q_des) && std::isfinite(cmd.dq_des) &&
           std::isfinite(cmd.tau_ff) && std::isfinite(cmd.kp) && std::isfinite(cmd.kd) &&
           std::isfinite(cmd.torque_limit);
}

/* 同源并联变换桥接：serial_coupled 走 Plant FK -> backend->step -> Plant IK。 */
struct TransformBridge {
    TransformMode mode = TransformMode::kNativeMotor;
    uint32_t count = 0u;
    const cord_hal_transform_ops_t* ops = nullptr;
    void* ctx = nullptr;
    std::vector<cord_hal_mech_cmd_t> jnt_cmds;
    std::vector<cord_hal_mech_state_t> jnt_states;
    std::vector<double> act_q_fb;
    std::vector<double> act_dq_fb;
    std::vector<double> act_tau_fb;
    std::vector<uint8_t> pair_fk_ok;

    int32_t init(TransformMode mode_in, uint32_t count_in, std::string* error) {
        mode = mode_in;
        count = count_in;
        jnt_cmds.assign(count_in, cord_hal_mech_cmd_t{});
        jnt_states.assign(count_in, cord_hal_mech_state_t{});
        act_q_fb.assign(count_in, 0.0);
        act_dq_fb.assign(count_in, 0.0);
        act_tau_fb.assign(count_in, 0.0);
        pair_fk_ok.assign(count_in, 1u);
        if (mode == TransformMode::kSerialCoupled) {
            ops = cord::core::parallel_ankle_2dof_ops();
            if (ops == nullptr || ops->create == nullptr || ops->fk == nullptr || ops->ik == nullptr) {
                if (error != nullptr) {
                    *error = "parallel_ankle_2dof 变换函数表不可用";
                }
                return CORD_ERR_UNSUPPORTED;
            }
            const int32_t rc = ops->create(nullptr, &ctx);
            if (rc != CORD_OK || ctx == nullptr) {
                if (error != nullptr) {
                    *error = "parallel_ankle_2dof create 失败";
                }
                return (rc != CORD_OK) ? rc : CORD_ERR_IO;
            }
        }
        return CORD_OK;
    }

    void reset() noexcept {
        std::fill(act_q_fb.begin(), act_q_fb.end(), 0.0);
        std::fill(act_dq_fb.begin(), act_dq_fb.end(), 0.0);
        std::fill(act_tau_fb.begin(), act_tau_fb.end(), 0.0);
        std::fill(pair_fk_ok.begin(), pair_fk_ok.end(), 1u);
        for (cord_hal_mech_cmd_t& cmd : jnt_cmds) {
            std::memset(&cmd, 0, sizeof(cmd));
            cmd.mode = CORD_ACT_MODE_DISABLE;
        }
        for (cord_hal_mech_state_t& state : jnt_states) {
            std::memset(&state, 0, sizeof(state));
            state.mode_actual = CORD_ACT_MODE_DISABLE;
        }
    }

    void destroy() noexcept {
        if (ops != nullptr && ctx != nullptr && ops->destroy != nullptr) {
            ops->destroy(ctx);
        }
        ctx = nullptr;
        ops = nullptr;
    }

    [[nodiscard]] bool pair_fk(uint32_t i, const cord_hal_mech_cmd_t& c0, const cord_hal_mech_cmd_t& c1) {
        if (!cmd_finite(c0) || !cmd_finite(c1)) {
            return false;
        }
        double act_q[2] = {c0.q_des, c1.q_des};
        double act_dq[2] = {c0.dq_des, c1.dq_des};
        double act_tau[2] = {c0.tau_ff, c1.tau_ff};
        double jnt_q[2] = {0.0, 0.0};
        double jnt_dq[2] = {0.0, 0.0};
        double jnt_tau[2] = {0.0, 0.0};
        cord_hal_transform_diag_t diag{};
        const int32_t rc = ops->fk(ctx, act_q, act_dq, act_tau, 2u, jnt_q, jnt_dq, jnt_tau, 2u, &diag);
        if (rc != CORD_OK || diag.status != CORD_HAL_TRANSFORM_OK || !std::isfinite(jnt_q[0]) ||
            !std::isfinite(jnt_q[1]) || !std::isfinite(jnt_dq[0]) || !std::isfinite(jnt_dq[1]) ||
            !std::isfinite(jnt_tau[0]) || !std::isfinite(jnt_tau[1])) {
            return false;
        }
        uint32_t op_mode = c0.mode;
        if (c1.mode != op_mode) {
            op_mode = (c0.mode == CORD_ACT_MODE_HOLD || c1.mode == CORD_ACT_MODE_HOLD) ? CORD_ACT_MODE_HOLD
                                                                                       : c0.mode;
        }
        if (op_mode > CORD_ACT_MODE_HOLD) {
            return false;
        }
        const double lim0 =
            (c0.torque_limit > 0.0 && std::isfinite(c0.torque_limit)) ? c0.torque_limit : 50.0;
        const double lim1 =
            (c1.torque_limit > 0.0 && std::isfinite(c1.torque_limit)) ? c1.torque_limit : 50.0;
        const double limit = std::min(lim0, lim1);
        for (uint32_t j = 0u; j < 2u; ++j) {
            cord_hal_mech_cmd_t& out = jnt_cmds[static_cast<std::size_t>(i + j)];
            std::memset(&out, 0, sizeof(out));
            out.mode = op_mode;
            out.q_des = jnt_q[j];
            out.dq_des = jnt_dq[j];
            out.tau_ff = jnt_tau[j];
            out.kp = c0.kp;
            out.kd = c0.kd;
            out.torque_limit = limit;
            out.cmd_flags = c0.cmd_flags;
        }
        return true;
    }

    int32_t step(const cord_sim_backend_ops_t* backend_ops, void* backend_ctx,
                 const cord_hal_mech_cmd_t* act_cmds, uint32_t act_count, cord_hal_mech_state_t* out_states,
                 cord_imu_t* out_imu, uint32_t imu_count) {
        if (backend_ops == nullptr || backend_ops->step == nullptr || backend_ctx == nullptr ||
            act_cmds == nullptr || out_states == nullptr || act_count != count) {
            return CORD_ERR_INVAL;
        }
        if (mode == TransformMode::kNativeMotor || count < 2u) {
            return backend_ops->step(backend_ctx, act_cmds, count, out_states, count, out_imu, imu_count);
        }
        for (uint32_t i = 0u; i < count; ++i) {
            cord_hal_mech_cmd_t& cmd = jnt_cmds[static_cast<std::size_t>(i)];
            std::memset(&cmd, 0, sizeof(cmd));
            cmd.mode = CORD_ACT_MODE_DISABLE;
            pair_fk_ok[static_cast<std::size_t>(i)] = 1u;
        }
        uint32_t i = 0u;
        for (; i + 1u < count; i += 2u) {
            const cord_hal_mech_cmd_t& c0 = act_cmds[i];
            const cord_hal_mech_cmd_t& c1 = act_cmds[i + 1u];
            if (c0.mode == CORD_ACT_MODE_DISABLE || c1.mode == CORD_ACT_MODE_DISABLE) {
                continue;
            }
            const bool ok = pair_fk(i, c0, c1);
            pair_fk_ok[static_cast<std::size_t>(i)] = ok ? 1u : 0u;
            pair_fk_ok[static_cast<std::size_t>(i + 1u)] = ok ? 1u : 0u;
        }
        if (i < count) {
            jnt_cmds[static_cast<std::size_t>(i)] = act_cmds[i];
        }
        const int32_t rc = backend_ops->step(backend_ctx, jnt_cmds.data(), count, jnt_states.data(), count,
                                             out_imu, imu_count);
        if (rc != CORD_OK) {
            return rc;
        }
        i = 0u;
        for (; i + 1u < count; i += 2u) {
            const std::size_t idx0 = static_cast<std::size_t>(i);
            const std::size_t idx1 = static_cast<std::size_t>(i + 1u);
            const bool fk_ok = (pair_fk_ok[idx0] != 0u) && (pair_fk_ok[idx1] != 0u);
            bool ik_ok = false;
            double out_q[2] = {0.0, 0.0};
            double out_dq[2] = {0.0, 0.0};
            double out_tau[2] = {0.0, 0.0};
            if (fk_ok) {
                double jnt_q[2] = {jnt_states[idx0].q_mech, jnt_states[idx1].q_mech};
                double jnt_dq[2] = {jnt_states[idx0].dq_mech, jnt_states[idx1].dq_mech};
                double jnt_tau[2] = {jnt_states[idx0].tau_mech, jnt_states[idx1].tau_mech};
                double act_q_fb_now[2] = {act_q_fb[idx0], act_q_fb[idx1]};
                cord_hal_transform_diag_t diag{};
                const int32_t ik_rc = ops->ik(ctx, jnt_q, jnt_dq, jnt_tau, jnt_q, act_q_fb_now, 2u, 2u, 0u,
                                              out_q, out_dq, out_tau, &diag);
                ik_ok = (ik_rc == CORD_OK && diag.status == CORD_HAL_TRANSFORM_OK &&
                         std::isfinite(out_q[0]) && std::isfinite(out_q[1]) && std::isfinite(out_dq[0]) &&
                         std::isfinite(out_dq[1]) && std::isfinite(out_tau[0]) && std::isfinite(out_tau[1]));
            }
            for (uint32_t j = 0u; j < 2u; ++j) {
                const std::size_t idx = static_cast<std::size_t>(i + j);
                out_states[idx] = jnt_states[idx];
                if (fk_ok && ik_ok) {
                    out_states[idx].q_mech = out_q[j];
                    out_states[idx].dq_mech = out_dq[j];
                    out_states[idx].tau_mech = out_tau[j];
                } else {
                    /* 绝不把关节空间 jnt_states 混拷为电机状态：保持上次有效反馈或清零 */
                    out_states[idx].q_mech = act_q_fb[idx];
                    out_states[idx].dq_mech = act_dq_fb[idx];
                    out_states[idx].tau_mech = act_tau_fb[idx];
                    out_states[idx].mode_actual = CORD_ACT_MODE_DISABLE;
                    out_states[idx].status_word = 0u;
                    out_states[idx].fault_code = CORD_FAULT_XFORM_SINGULARITY;
                }
            }
            if (fk_ok && ik_ok) {
                act_q_fb[idx0] = out_q[0];
                act_q_fb[idx1] = out_q[1];
                act_dq_fb[idx0] = out_dq[0];
                act_dq_fb[idx1] = out_dq[1];
                act_tau_fb[idx0] = out_tau[0];
                act_tau_fb[idx1] = out_tau[1];
            }
        }
        if (i < count) {
            out_states[i] = jnt_states[i];
        }
        return CORD_OK;
    }
};

bool validate_backend_ops(const cord_sim_backend_ops_t* ops, int32_t& out_rc, std::string* error) {
    if (ops == nullptr) {
        out_rc = CORD_ERR_INVAL;
        if (error != nullptr) {
            *error = "仿真后端函数表为空";
        }
        return false;
    }
    if (ops->abi_version != CORD_SIM_BACKEND_ABI_VERSION) {
        out_rc = CORD_ERR_ABI_MISMATCH;
        if (error != nullptr) {
            *error = "仿真后端 ABI 版本不匹配";
        }
        return false;
    }
    if (ops->struct_size != static_cast<uint32_t>(sizeof(cord_sim_backend_ops_t))) {
        out_rc = CORD_ERR_LAYOUT_MISMATCH;
        if (error != nullptr) {
            *error = "仿真后端函数表 struct_size 不匹配";
        }
        return false;
    }
    if (ops->name == nullptr || ops->create == nullptr || ops->destroy == nullptr || ops->reset == nullptr ||
        ops->step == nullptr || ops->get_caps == nullptr) {
        out_rc = CORD_ERR_INVAL;
        if (error != nullptr) {
            *error = "仿真后端函数表缺少必需回调";
        }
        return false;
    }
    out_rc = CORD_OK;
    return true;
}

}  // namespace

bool parse_transform_mode(const std::string& text, TransformMode& out) noexcept {
    if (text == "native_motor") {
        out = TransformMode::kNativeMotor;
        return true;
    }
    if (text == "serial_coupled") {
        out = TransformMode::kSerialCoupled;
        return true;
    }
    return false;
}

bool parse_clock_mode(const std::string& text, ClockMode& out) noexcept {
    if (text == "wall_realtime") {
        out = ClockMode::kWallRealtime;
        return true;
    }
    if (text == "lockstep") {
        out = ClockMode::kLockstep;
        return true;
    }
    return false;
}

struct SimRunner::Impl {
    SimDaemonConfig cfg;
    TransformMode transform_mode = TransformMode::kNativeMotor;
    ClockMode clock_mode = ClockMode::kLockstep;
    const cord_sim_backend_ops_t* backend_ops = nullptr;
    void* backend_lib = nullptr;
    void* backend_ctx = nullptr;
    TransformBridge bridge;

    int lock_fd = -1;
    int shm_fd = -1;
    cord_sim_plant_t* plant = nullptr;
    std::string shm_path;
    std::string lock_path;
    bool owns_shm = false;

    bool initialized = false;
    uint64_t sim_time_ns_local = 0u;
    uint64_t tick_count_local = 0u;
    uint32_t reset_seq_local = 0u;
    uint32_t last_req = 0u;

    cord_svc_t svc{};
    bool svc_created = false;
    std::atomic<bool> stop_requested{false};

    alignas(64) cord_hal_mech_cmd_t cmd_scratch[CORD_SIM_MAX_ACTUATORS]{};
    alignas(64) cord_hal_mech_state_t state_scratch[CORD_SIM_MAX_ACTUATORS]{};
    alignas(64) cord_imu_t imu_scratch[CORD_SIM_MAX_IMUS]{};
    cord_hal_safety_din_t din_scratch{};

    void destroy_resources() noexcept {
        if (plant != nullptr) {
            store_u32_release(&plant->hdr.plant_alive, 0u);
            futex_wake_word(&plant->hdr.sim_tick_ack);
        }
        if (svc_created) {
            cord_svc_close(&svc);
            svc_created = false;
        }
        bridge.destroy();
        if (backend_ctx != nullptr && backend_ops != nullptr && backend_ops->destroy != nullptr) {
            backend_ops->destroy(backend_ctx);
        }
        backend_ctx = nullptr;
        if (backend_lib != nullptr) {
            (void)::dlclose(backend_lib);
            backend_lib = nullptr;
        }
        backend_ops = nullptr;
        if (plant != nullptr) {
            (void)::munmap(plant, sizeof(cord_sim_plant_t));
            plant = nullptr;
        }
        if (shm_fd >= 0) {
            (void)::close(shm_fd);
            shm_fd = -1;
        }
        if (owns_shm && !shm_path.empty()) {
            (void)::unlink(shm_path.c_str());
            owns_shm = false;
        }
        if (lock_fd >= 0) {
            struct flock fl{};
            fl.l_type = F_UNLCK;
            fl.l_whence = SEEK_SET;
            fl.l_start = 0;
            fl.l_len = 1;
            (void)::fcntl(lock_fd, F_OFD_SETLK, &fl);
            (void)::close(lock_fd);
            lock_fd = -1;
        }
        initialized = false;
    }

    int32_t load_plugin(const std::string& path, std::string* error) {
        void* handle = ::dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
        if (handle == nullptr) {
            const char* dl_err = ::dlerror();
            if (error != nullptr) {
                *error = std::string("dlopen 仿真后端插件失败: ") + ((dl_err != nullptr) ? dl_err : path);
            }
            return CORD_ERR_NOENT;
        }
        void* sym = ::dlsym(handle, "cord_sim_backend_plugin_entry");
        if (sym == nullptr) {
            (void)::dlclose(handle);
            if (error != nullptr) {
                *error = "仿真后端插件缺少 cord_sim_backend_plugin_entry 导出符号";
            }
            return CORD_ERR_UNSUPPORTED;
        }
        using EntryFn = const cord_sim_backend_ops_t* (*)(void);
        EntryFn entry = reinterpret_cast<EntryFn>(sym);
        const cord_sim_backend_ops_t* ops = entry();
        int32_t rc = CORD_OK;
        if (!validate_backend_ops(ops, rc, error)) {
            (void)::dlclose(handle);
            return rc;
        }
        backend_lib = handle;
        backend_ops = ops;
        return CORD_OK;
    }

    int32_t load_backend_ops(std::string* error) {
        if (!cfg.backend_plugin_path.empty()) {
            return load_plugin(cfg.backend_plugin_path, error);
        }
        if (cfg.backend == "kinematic") {
            const cord_sim_backend_ops_t* ops = create_kinematic_backend_ops();
            int32_t rc = CORD_OK;
            if (!validate_backend_ops(ops, rc, error)) {
                return rc;
            }
            backend_ops = ops;
            return CORD_OK;
        }
        if (cfg.backend == "mujoco") {
            const char* env = std::getenv("CORD_SIM_MUJOCO_PLUGIN");
            std::string first_path =
                (env != nullptr && env[0] != '\0') ? std::string(env) : std::string("libcord-sim-mujoco.so");
            std::string last_error;
            int32_t rc = load_plugin(first_path, &last_error);
            if (rc == CORD_OK) {
                return CORD_OK;
            }
            char exe_path[512] = {};
            const ssize_t n = ::readlink("/proc/self/exe", exe_path, sizeof(exe_path) - 1u);
            if (n > 0) {
                exe_path[n] = '\0';
                std::string dir(exe_path);
                const std::size_t slash = dir.find_last_of('/');
                if (slash != std::string::npos) {
                    dir = dir.substr(0u, slash);
                    const std::string candidates[5] = {
                        dir + "/../lib/cord/plugins/libcord-sim-mujoco.so",
                        dir + "/../lib64/cord/plugins/libcord-sim-mujoco.so",
                        dir + "/../lib/cord/libcord-sim-mujoco.so",
                        dir + "/../lib/libcord-sim-mujoco.so",
                        dir + "/libcord-sim-mujoco.so",
                    };
                    for (const std::string& candidate : candidates) {
                        rc = load_plugin(candidate, &last_error);
                        if (rc == CORD_OK) {
                            return CORD_OK;
                        }
                    }
                }
            }
            if (error != nullptr) {
                *error = last_error.empty() ? std::string("无法加载 MuJoCo 后端插件") : last_error;
            }
            return (rc != CORD_OK) ? rc : CORD_ERR_NOENT;
        }
        if (error != nullptr) {
            *error = "未知仿真后端（仅支持 kinematic|mujoco 或 --backend-plugin）";
        }
        return CORD_ERR_UNSUPPORTED;
    }

    int32_t create_shared_plant(std::string* error) {
        const std::string root = runtime_root();
        int32_t rc = ensure_runtime_dirs(root);
        if (rc != CORD_OK) {
            if (error != nullptr) {
                *error = "无法创建 CORD_RUNTIME_DIR 目录";
            }
            return rc;
        }
        shm_path = root + "/shm/sim_plant_" + cfg.plant_id;
        lock_path = root + "/locks/sim_plant_" + cfg.plant_id + ".lock";
        rc = open_lock_and_acquire(lock_path, &lock_fd);
        if (rc != CORD_OK) {
            if (error != nullptr) {
                *error = (rc == CORD_ERR_BUSY) ? "同一 plant_id 已有 cord-simd 实例运行"
                                               : "无法获取仿真私有锁文件";
            }
            return rc;
        }
        const std::string tmp_path = shm_path + ".tmp." + std::to_string(static_cast<long>(::getpid()));
        const int fd = ::open(tmp_path.c_str(), O_RDWR | O_CREAT | O_EXCL | O_CLOEXEC, 0660);
        if (fd < 0) {
            if (error != nullptr) {
                *error = "无法创建 SimPlantPDI 私有 SHM 临时文件";
            }
            return errno_to_code(errno);
        }
        (void)::fchmod(fd, 0660);
        const off_t total_bytes = static_cast<off_t>(sizeof(cord_sim_plant_t));
        if (::ftruncate(fd, total_bytes) != 0) {
            const int err = errno;
            (void)::close(fd);
            (void)::unlink(tmp_path.c_str());
            if (error != nullptr) {
                *error = "SimPlantPDI SHM ftruncate 失败";
            }
            return errno_to_code(err);
        }
        void* mapped = ::mmap(nullptr, sizeof(cord_sim_plant_t), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        if (mapped == MAP_FAILED) {
            const int err = errno;
            (void)::close(fd);
            (void)::unlink(tmp_path.c_str());
            if (error != nullptr) {
                *error = "SimPlantPDI SHM mmap 失败";
            }
            return errno_to_code(err);
        }
        plant = static_cast<cord_sim_plant_t*>(mapped);
        shm_fd = fd;
        std::memset(plant, 0, sizeof(cord_sim_plant_t));
        cord_sim_plant_hdr_t& hdr = plant->hdr;
        hdr.abi_version = CORD_SIM_PLANT_ABI_VERSION;
        hdr.struct_size = static_cast<uint32_t>(sizeof(cord_sim_plant_hdr_t));
        hdr.lockstep_mode = (clock_mode == ClockMode::kLockstep) ? CORD_SIM_LOCKSTEP_MODE_TICK
                                                                 : CORD_SIM_LOCKSTEP_MODE_WALL_REALTIME;
        hdr.layout_hash = CORD_SIM_PLANT_LAYOUT_HASH;
        hdr.step_dt_ns = cfg.step_dt_ns;
        hdr.sim_time_ns = 0u;
        hdr.actuator_count = cfg.actuator_count;
        hdr.imu_count = cfg.imu_count;
        hdr.sim_tick_req = 0u;
        hdr.sim_tick_ack = 0u;
        hdr.plant_alive = 1u;
        hdr.hal_connected = 0u;
        hdr.reset_seq = 0u;
        hdr.cmd_seqlock = 0u;
        hdr.state_seqlock = 0u;
        store_u32_release(&hdr.magic, CORD_SIM_PLANT_MAGIC);
        if (::rename(tmp_path.c_str(), shm_path.c_str()) != 0) {
            const int err = errno;
            (void)::munmap(plant, sizeof(cord_sim_plant_t));
            plant = nullptr;
            (void)::close(shm_fd);
            shm_fd = -1;
            (void)::unlink(tmp_path.c_str());
            if (error != nullptr) {
                *error = "SimPlantPDI SHM 原子发布 rename 失败";
            }
            return errno_to_code(err);
        }
        owns_shm = true;
        return CORD_OK;
    }

    bool read_cmd_snapshot(cord_hal_mech_cmd_t* out, uint32_t count) noexcept {
        const std::size_t bytes = static_cast<std::size_t>(count) * sizeof(cord_hal_mech_cmd_t);
        const std::size_t words = bytes / sizeof(uint32_t);
        uint32_t local[CORD_SIM_MAX_ACTUATORS * sizeof(cord_hal_mech_cmd_t) / sizeof(uint32_t)]{};
        for (uint32_t attempt = 0u; attempt < 200u; ++attempt) {
            const uint32_t s1 = cord_sim_seqlock_begin_read(&plant->hdr.cmd_seqlock);
            if ((s1 & 1u) != 0u) {
                continue;
            }
            cord_sim_words_load_acquire(local, reinterpret_cast<const uint32_t*>(plant->cmd_actuators),
                                        words);
            const uint32_t s2 = cord_sim_seqlock_end_read(&plant->hdr.cmd_seqlock);
            if (s1 == s2) {
                std::memcpy(out, local, bytes);
                return true;
            }
        }
        return false;
    }

    void write_state_snapshot(uint64_t stamp_ns, uint64_t sim_time_ns, uint32_t reset_seq) noexcept {
        cord_sim_plant_hdr_t& hdr = plant->hdr;
        std::memset(&din_scratch, 0, sizeof(din_scratch));
        din_scratch.stamp_mono_ns = stamp_ns;
        din_scratch.hw_estop_asserted = 0u;
        din_scratch.sto_active = 0u;
        din_scratch.din_valid_mask = 3u;
        din_scratch.din_raw_bits = 0u;
        uint32_t local[CORD_SIM_SNAPSHOT_MAX_WORDS]{};
        const uint32_t odd = cord_sim_seqlock_begin_write(&hdr.state_seqlock);
        const std::size_t state_words =
            static_cast<std::size_t>(cfg.actuator_count) * sizeof(cord_hal_mech_state_t) / sizeof(uint32_t);
        std::memcpy(local, state_scratch, state_words * sizeof(uint32_t));
        cord_sim_words_store_release(reinterpret_cast<uint32_t*>(plant->state_actuators), local, state_words);
        if (cfg.imu_count > 0u) {
            const std::size_t imu_words =
                static_cast<std::size_t>(cfg.imu_count) * sizeof(cord_imu_t) / sizeof(uint32_t);
            std::memcpy(local, imu_scratch, imu_words * sizeof(uint32_t));
            cord_sim_words_store_release(reinterpret_cast<uint32_t*>(plant->state_imus), local, imu_words);
        }
        const std::size_t din_words = sizeof(cord_hal_safety_din_t) / sizeof(uint32_t);
        std::memcpy(local, &din_scratch, din_words * sizeof(uint32_t));
        cord_sim_words_store_release(reinterpret_cast<uint32_t*>(&plant->safety_din), local, din_words);
        store_u64_release(&hdr.sim_time_ns, sim_time_ns);
        store_u32_release(&hdr.reset_seq, reset_seq);
        cord_sim_seqlock_end_write(&hdr.state_seqlock, odd);
    }

    int32_t step_once() {
        if (!initialized || plant == nullptr || backend_ops == nullptr || backend_ctx == nullptr) {
            return CORD_ERR_INVAL;
        }
        const uint32_t count = cfg.actuator_count;
        for (uint32_t i = 0u; i < count; ++i) {
            std::memset(&cmd_scratch[i], 0, sizeof(cmd_scratch[i]));
            cmd_scratch[i].mode = CORD_ACT_MODE_DISABLE;
        }
        if (!read_cmd_snapshot(cmd_scratch, count)) {
            for (uint32_t i = 0u; i < count; ++i) {
                std::memset(&cmd_scratch[i], 0, sizeof(cmd_scratch[i]));
                cmd_scratch[i].mode = CORD_ACT_MODE_DISABLE;
            }
        }
        if (clock_mode == ClockMode::kWallRealtime && load_u32_acquire(&plant->hdr.hal_connected) == 0u) {
            for (uint32_t i = 0u; i < count; ++i) {
                std::memset(&cmd_scratch[i], 0, sizeof(cmd_scratch[i]));
                cmd_scratch[i].mode = CORD_ACT_MODE_DISABLE;
            }
        }
        const int32_t rc = bridge.step(backend_ops, backend_ctx, cmd_scratch, count, state_scratch,
                                       imu_scratch, cfg.imu_count);
        if (rc != CORD_OK) {
            return rc;
        }
        const uint64_t new_time = sim_time_ns_local + cfg.step_dt_ns;
        const uint64_t stamp_time = (clock_mode == ClockMode::kLockstep) ? new_time : mono_now_ns();
        for (uint32_t i = 0u; i < count; ++i) {
            state_scratch[i].stamp_mono_ns = stamp_time;
        }
        for (uint32_t i = 0u; i < cfg.imu_count; ++i) {
            imu_scratch[i].stamp_mono_ns = stamp_time;
            imu_scratch[i].sensor_id = i;
            imu_scratch[i].hal_session_id = 0u;
            imu_scratch[i].status_flags = CORD_SENSOR_F_ONLINE | CORD_SENSOR_F_VALID;
            imu_scratch[i].fault_code = CORD_FAULT_NONE;
        }
        sim_time_ns_local = new_time;
        ++tick_count_local;
        write_state_snapshot(stamp_time, new_time, reset_seq_local);
        return CORD_OK;
    }

    void reset_simulation() noexcept {
        if (backend_ops != nullptr && backend_ctx != nullptr && backend_ops->reset != nullptr) {
            (void)backend_ops->reset(backend_ctx);
        }
        bridge.reset();
        const uint64_t stamp_time = (clock_mode == ClockMode::kLockstep) ? 0u : mono_now_ns();
        for (uint32_t i = 0u; i < cfg.actuator_count; ++i) {
            std::memset(&state_scratch[i], 0, sizeof(state_scratch[i]));
            state_scratch[i].stamp_mono_ns = stamp_time;
            state_scratch[i].mode_actual = CORD_ACT_MODE_DISABLE;
        }
        for (uint32_t i = 0u; i < cfg.imu_count; ++i) {
            std::memset(&imu_scratch[i], 0, sizeof(imu_scratch[i]));
            imu_scratch[i].stamp_mono_ns = stamp_time;
            imu_scratch[i].quat[0] = 1.0;
            imu_scratch[i].accel[2] = 9.81;
            imu_scratch[i].status_flags = CORD_SENSOR_F_ONLINE | CORD_SENSOR_F_VALID;
        }
        sim_time_ns_local = 0u;
        tick_count_local = 0u;
        ++reset_seq_local;
        if (plant != nullptr) {
            write_state_snapshot(stamp_time, 0u, reset_seq_local);
        }
    }

    std::string status_extra() const {
        std::string extra;
        extra.reserve(192u);
        extra += "\"sim_time_ns\":";
        extra += std::to_string(sim_time_ns_local);
        extra += ",\"tick_count\":";
        extra += std::to_string(tick_count_local);
        extra += ",\"actuator_count\":";
        extra += std::to_string(cfg.actuator_count);
        extra += ",\"imu_count\":";
        extra += std::to_string(cfg.imu_count);
        extra += ",\"reset_seq\":";
        extra += std::to_string(reset_seq_local);
        extra += ",\"lockstep\":";
        extra += (clock_mode == ClockMode::kLockstep) ? "true" : "false";
        extra += ",\"backend\":\"";
        extra += (backend_ops != nullptr && backend_ops->name != nullptr) ? backend_ops->name : cfg.backend;
        extra += "\",\"plant_id\":\"";
        extra += cfg.plant_id;
        extra += "\"";
        return extra;
    }

    void poll_rpc_once() noexcept {
        if (!svc_created) {
            return;
        }
        char req_buf[kRpcMaxPayloadBytes + 1u] = {};
        cord_svc_token_t tok = CORD_SVC_TOKEN_INIT;
        uint32_t req_bytes = 0u;
        const int32_t rc = cord_svc_poll_req(&svc, &tok, req_buf, kRpcMaxPayloadBytes, &req_bytes, 0u);
        if (rc != CORD_OK) {
            return;
        }
        if (req_bytes > kRpcMaxPayloadBytes) {
            req_bytes = kRpcMaxPayloadBytes;
        }
        req_buf[req_bytes] = '\0';
        int32_t status = CORD_OK;
        std::string resp = handle_rpc_request(std::string(req_buf, req_bytes), status);
        if (resp.size() > kRpcMaxPayloadBytes) {
            resp.resize(kRpcMaxPayloadBytes);
        }
        (void)cord_svc_reply(&svc, &tok, status, resp.data(), static_cast<uint32_t>(resp.size()));
    }

    bool reset_allowed(std::string* out_reason) const {
        cord_safety_t handle{};
        const int32_t open_rc = cord_safety_open(&handle, cfg.safety_page_name.c_str(), nullptr);
        if (open_rc == CORD_ERR_NOENT) {
            if (cfg.allow_standalone_reset) {
                return true;
            }
            if (out_reason != nullptr) {
                *out_reason = "safety page absent without --allow-standalone";
            }
            return false;
        }
        if (open_rc != CORD_OK) {
            if (out_reason != nullptr) {
                *out_reason = "safety page open failed";
            }
            return false;
        }
        cord_safety_info_t info = CORD_SAFETY_INFO_INIT;
        cord_safety_snapshot_t snap{};
        snap.struct_size = static_cast<uint32_t>(sizeof(snap));
        bool allowed = false;
        const int32_t info_rc = cord_safety_get_info(&handle, &info);
        const int32_t read_rc = (info_rc == CORD_OK) ? cord_safety_read(&handle, &snap) : info_rc;
        if (info_rc == CORD_OK && read_rc == CORD_OK) {
            const uint32_t active_mask = info.active_domain_mask & 0xFFFu;
            if (active_mask == 0u) {
                if (out_reason != nullptr) {
                    *out_reason = "no active safety domain";
                }
            } else {
                allowed = true;
                for (uint32_t d = 0u; d < CORD_SAFETY_MAX_DOMAINS; ++d) {
                    const uint32_t bit = 1u << d;
                    if ((active_mask & bit) == 0u) {
                        continue;
                    }
                    if ((snap.slot_valid_mask & bit) == 0u) {
                        allowed = false;
                        if (out_reason != nullptr) {
                            *out_reason = "active domain snapshot unavailable";
                        }
                        break;
                    }
                    if (snap.domains[d].domain_fsm_state != CORD_FSM_DISABLED) {
                        allowed = false;
                        if (out_reason != nullptr) {
                            *out_reason = "active domain not DISABLED";
                        }
                        break;
                    }
                }
            }
        } else {
            if (out_reason != nullptr) {
                *out_reason = "safety page read failed";
            }
        }
        cord_safety_close(&handle);
        return allowed;
    }

    std::string handle_rpc_request(const std::string& request, int32_t& out_status) {
        try {
            std::string op;
            if (!json_extract_string(request, "op", op)) {
                out_status = CORD_ERR_INVAL;
                return make_envelope(false, "invalid_argument", "missing op", {});
            }
            if (op == "status") {
                out_status = CORD_OK;
                return make_envelope(true, "ok", "status", status_extra());
            }
            if (op == "reset") {
                std::string reason;
                if (!reset_allowed(&reason)) {
                    out_status = CORD_ERR_PERM;
                    return make_envelope(false, "state_rejected", reason, status_extra());
                }
                if (!initialized || plant == nullptr) {
                    out_status = CORD_ERR_INVAL;
                    return make_envelope(false, "invalid_argument", "runner not initialized", {});
                }
                reset_simulation();
                out_status = CORD_OK;
                return make_envelope(true, "ok", "reset completed", status_extra());
            }
            out_status = CORD_ERR_UNSUPPORTED;
            return make_envelope(false, "not_supported", "unsupported op", {});
        } catch (...) {
            out_status = CORD_ERR_IO;
            return make_envelope(false, "invalid_argument", "internal error", {});
        }
    }
};

SimRunner::SimRunner() : impl_(new (std::nothrow) Impl()) {
}

SimRunner::~SimRunner() {
    if (impl_ != nullptr) {
        impl_->destroy_resources();
        delete impl_;
        impl_ = nullptr;
    }
}

int32_t SimRunner::init(const SimDaemonConfig& config, std::string* error) {
    if (impl_ == nullptr) {
        return CORD_ERR_NOMEM;
    }
    Impl& impl = *impl_;
    if (impl.initialized) {
        return CORD_ERR_BUSY;
    }
    impl.cfg = config;
    impl.transform_mode = config.transform_mode;
    impl.clock_mode = config.clock_mode;
    if (!valid_plant_id(config.plant_id)) {
        if (error != nullptr) {
            *error = "plant_id 非法（仅允许字母/数字/_.-，长度 <= 48）";
        }
        return CORD_ERR_INVAL;
    }
    if (config.actuator_count == 0u || config.actuator_count > CORD_SIM_MAX_ACTUATORS) {
        if (error != nullptr) {
            *error = "actuator_count 必须在 1..64";
        }
        return CORD_ERR_INVAL;
    }
    if (config.imu_count > CORD_SIM_MAX_IMUS) {
        if (error != nullptr) {
            *error = "imu_count 必须在 0..4";
        }
        return CORD_ERR_INVAL;
    }
    if (config.step_dt_ns == 0u || config.step_dt_ns > 100000000ULL) {
        if (error != nullptr) {
            *error = "step_dt_ns 必须在 1..1e8 之间";
        }
        return CORD_ERR_INVAL;
    }
    int32_t rc = impl.load_backend_ops(error);
    if (rc != CORD_OK) {
        impl.destroy_resources();
        return rc;
    }
    cord_sim_backend_cfg_t backend_cfg{};
    backend_cfg.struct_size = static_cast<uint32_t>(sizeof(backend_cfg));
    backend_cfg.actuator_count = config.actuator_count;
    backend_cfg.imu_count = config.imu_count;
    backend_cfg.flags = 0u;
    backend_cfg.step_dt_ns = config.step_dt_ns;
    if (!copy_cstr(backend_cfg.model_path, sizeof(backend_cfg.model_path), config.model_path) ||
        !copy_cstr(backend_cfg.extra_args, sizeof(backend_cfg.extra_args), config.extra_args)) {
        if (error != nullptr) {
            *error = "model_path 或 extra_args 超过 255 字节";
        }
        impl.destroy_resources();
        return CORD_ERR_INVAL;
    }
    rc = impl.backend_ops->create(&backend_cfg, &impl.backend_ctx);
    if (rc != CORD_OK || impl.backend_ctx == nullptr) {
        if (error != nullptr) {
            *error = "物理引擎后端 create 失败";
        }
        impl.destroy_resources();
        return (rc != CORD_OK) ? rc : CORD_ERR_IO;
    }
    rc = impl.bridge.init(config.transform_mode, config.actuator_count, error);
    if (rc != CORD_OK) {
        impl.destroy_resources();
        return rc;
    }
    impl.bridge.reset();
    rc = impl.create_shared_plant(error);
    if (rc != CORD_OK) {
        impl.destroy_resources();
        return rc;
    }
    if (config.enable_rpc) {
        cord_svc_opts_t opts = CORD_SVC_OPTS_INIT;
        opts.max_payload_bytes = kRpcMaxPayloadBytes;
        rc = cord_svc_create(&impl.svc, config.service_name.c_str(), &opts);
        if (rc != CORD_OK) {
            if (error != nullptr) {
                *error = "cord/sys/sim/rpc 服务创建失败";
            }
            impl.destroy_resources();
            return rc;
        }
        impl.svc_created = true;
    }
    /* P1 #3：首拍握手基线取 sim_tick_ack，绝不用 sim_tick_req 覆盖 */
    impl.last_req = load_u32_acquire(&impl.plant->hdr.sim_tick_ack);
    impl.initialized = true;
    return CORD_OK;
}

void SimRunner::shutdown() noexcept {
    if (impl_ != nullptr) {
        impl_->destroy_resources();
    }
}

int32_t SimRunner::step_once() {
    if (impl_ == nullptr) {
        return CORD_ERR_INVAL;
    }
    return impl_->step_once();
}

std::string SimRunner::handle_rpc_request(const std::string& request, int32_t& out_status) {
    if (impl_ == nullptr) {
        out_status = CORD_ERR_INVAL;
        return make_envelope(false, "invalid_argument", "runner null", {});
    }
    return impl_->handle_rpc_request(request, out_status);
}

bool SimRunner::reset_allowed(std::string* out_reason) const {
    if (impl_ == nullptr) {
        if (out_reason != nullptr) {
            *out_reason = "runner null";
        }
        return false;
    }
    return impl_->reset_allowed(out_reason);
}

int32_t SimRunner::run(const std::atomic<bool>* stop_flag, const volatile sig_atomic_t* signal_flag) {
    if (impl_ == nullptr || !impl_->initialized || impl_->plant == nullptr) {
        return CORD_ERR_INVAL;
    }
    Impl& impl = *impl_;
    uint64_t next_tick_ns = mono_now_ns();
    const uint64_t dt_ns = impl.cfg.step_dt_ns;
    for (;;) {
        if (impl.stop_requested.load(std::memory_order_acquire)) {
            break;
        }
        if (stop_flag != nullptr && stop_flag->load(std::memory_order_acquire)) {
            break;
        }
        if (signal_flag != nullptr && *signal_flag != 0) {
            break;
        }
        impl.poll_rpc_once();
        if (impl.clock_mode == ClockMode::kLockstep) {
            const uint32_t req = load_u32_acquire(&impl.plant->hdr.sim_tick_req);
            if (req != impl.last_req) {
                impl.last_req = req;
                const int32_t rc = impl.step_once();
                if (rc != CORD_OK) {
                    return rc;
                }
                store_u32_release(&impl.plant->hdr.sim_tick_ack, req);
                futex_wake_word(&impl.plant->hdr.sim_tick_ack);
                continue;
            }
            (void)futex_wait_word(&impl.plant->hdr.sim_tick_req, req, kStepWaitSliceMs);
        } else {
            const uint64_t now = mono_now_ns();
            if (now >= next_tick_ns) {
                const int32_t rc = impl.step_once();
                if (rc != CORD_OK) {
                    return rc;
                }
                next_tick_ns += dt_ns;
                if (next_tick_ns <= now) {
                    next_tick_ns = now + dt_ns;
                }
            } else {
                const uint64_t delta = next_tick_ns - now;
                uint32_t wait_ms = static_cast<uint32_t>((delta + 999999ULL) / 1000000ULL);
                if (wait_ms == 0u) {
                    wait_ms = 1u;
                }
                if (wait_ms > 2u) {
                    wait_ms = 2u;
                }
                sleep_ms(wait_ms);
            }
        }
    }
    return CORD_OK;
}

void SimRunner::request_stop() noexcept {
    if (impl_ != nullptr) {
        impl_->stop_requested.store(true, std::memory_order_release);
    }
}

uint64_t SimRunner::sim_time_ns() const noexcept {
    if (impl_ == nullptr) {
        return 0u;
    }
    return impl_->sim_time_ns_local;
}

uint64_t SimRunner::tick_count() const noexcept {
    return (impl_ == nullptr) ? 0u : impl_->tick_count_local;
}

uint32_t SimRunner::reset_seq() const noexcept {
    return (impl_ == nullptr) ? 0u : impl_->reset_seq_local;
}

bool SimRunner::initialized() const noexcept {
    return impl_ != nullptr && impl_->initialized;
}

}  // namespace cord::simd
