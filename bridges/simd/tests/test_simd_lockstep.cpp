/**
 * @file test_simd_lockstep.cpp
 * @brief cord-simd + SimBridgeBackend 端到端回归（零裸 assert）。
 *
 * 覆盖：kinematic 锁步端到端、并联变换 FK/IK、quiesce_tx/stop 落盘 DISABLE、
 * cord/sys/sim/rpc 安全互锁与复位后单调时钟不倒流、SIGKILL/停步超时后健康
 * 降级与 BUS_OFF、双 cord-simd 同 plant_id 护城河、双 SimBridgeBackend 挂载
 * 拒绝、wall_realtime 与 hal_connected==0 强制 DISABLE、动态后端插件 dlopen。
 */

#include "sim_bridge.hpp"

#include <cord/core/transforms.hpp>
#include <cord/error.h>
#include <cord/hald/backend.h>
#include <cord/safety.h>
#include <cord/service.h>
#include <cord/shm_layout.h>
#include <cord/sim_plant_pdi.h>

#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#include <utility>
#include <vector>

#ifndef CORD_SIMD_BIN
#define CORD_SIMD_BIN "cord-simd"
#endif
#ifndef CORD_SIM_DUMMY_PLUGIN
#define CORD_SIM_DUMMY_PLUGIN "libcord-sim-dummy-test.so"
#endif

namespace {

uint32_t g_checks = 0u;
uint32_t g_fails = 0u;

#define CHECK(cond)                                                                \
    do {                                                                           \
        ++g_checks;                                                                \
        if (!(cond)) {                                                             \
            ++g_fails;                                                             \
            std::fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        }                                                                          \
    } while (false)

bool file_exists(const std::string& path) {
    struct stat st;
    return ::stat(path.c_str(), &st) == 0;
}

bool wait_for_file(const std::string& path, uint32_t timeout_ms) {
    const uint32_t loops = timeout_ms / 10u;
    for (uint32_t i = 0u; i < loops; ++i) {
        if (file_exists(path)) {
            return true;
        }
        ::usleep(10u * 1000u);
    }
    return file_exists(path);
}

bool open_service_retry(cord_svc_t* handle, const char* name, uint32_t timeout_ms) {
    const uint32_t loops = timeout_ms / 10u;
    for (uint32_t i = 0u; i < loops; ++i) {
        cord_svc_opts_t opts = CORD_SVC_OPTS_INIT;
        if (cord_svc_open(handle, name, &opts) == CORD_OK) {
            return true;
        }
        ::usleep(10u * 1000u);
    }
    return false;
}

int32_t call_rpc(cord_svc_t* handle, const char* request, std::string& out_response) {
    char buf[4097] = {};
    uint32_t resp_bytes = 0u;
    const int32_t rc = cord_svc_call(handle, request, static_cast<uint32_t>(std::strlen(request)), buf, 4096u,
                                     &resp_bytes, 1000u);
    if (resp_bytes > 4096u) {
        resp_bytes = 4096u;
    }
    buf[resp_bytes] = '\0';
    out_response.assign(buf, resp_bytes);
    return rc;
}

bool read_shm_cmds(const std::string& path, cord_hal_mech_cmd_t* out, uint32_t count) {
    const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }
    void* map = ::mmap(nullptr, sizeof(cord_sim_plant_t), PROT_READ, MAP_SHARED, fd, 0);
    (void)::close(fd);
    if (map == MAP_FAILED) {
        return false;
    }
    const cord_sim_plant_t* plant = static_cast<const cord_sim_plant_t*>(map);
    const std::size_t words =
        static_cast<std::size_t>(count) * sizeof(cord_hal_mech_cmd_t) / sizeof(uint32_t);
    uint32_t local[CORD_SIM_MAX_ACTUATORS * sizeof(cord_hal_mech_cmd_t) / sizeof(uint32_t)]{};
    bool ok = false;
    for (uint32_t attempt = 0u; attempt < 200u; ++attempt) {
        const uint32_t s1 = cord_sim_seqlock_begin_read(&plant->hdr.cmd_seqlock);
        if ((s1 & 1u) != 0u) {
            continue;
        }
        cord_sim_words_load_acquire(local, reinterpret_cast<const uint32_t*>(plant->cmd_actuators), words);
        const uint32_t s2 = cord_sim_seqlock_end_read(&plant->hdr.cmd_seqlock);
        if (s1 == s2) {
            std::memcpy(out, local, words * sizeof(uint32_t));
            ok = true;
            break;
        }
    }
    (void)::munmap(map, sizeof(cord_sim_plant_t));
    return ok;
}

class ChildProcess {
public:
    ChildProcess() = default;
    ~ChildProcess() { terminate(true); }
    ChildProcess(const ChildProcess&) = delete;
    ChildProcess& operator=(const ChildProcess&) = delete;

    bool spawn(const std::string& binary, const std::vector<std::string>& args) {
        std::string bin_storage = binary;
        std::vector<std::string> arg_storage = args;
        std::vector<char*> argv;
        argv.reserve(arg_storage.size() + 2u);
        argv.push_back(const_cast<char*>(bin_storage.c_str()));
        for (std::string& arg : arg_storage) {
            argv.push_back(const_cast<char*>(arg.c_str()));
        }
        argv.push_back(nullptr);
        const pid_t pid = ::fork();
        if (pid < 0) {
            return false;
        }
        if (pid == 0) {
            ::execvp(binary.c_str(), argv.data());
            ::_exit(127);
        }
        pid_ = pid;
        return true;
    }

    void signal_child(int sig) {
        if (pid_ > 0) {
            (void)::kill(pid_, sig);
        }
    }

    bool wait_exit(uint32_t timeout_ms, int& out_exit_code) {
        if (pid_ <= 0) {
            return false;
        }
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        for (;;) {
            int status = 0;
            const pid_t waited = ::waitpid(pid_, &status, WNOHANG);
            if (waited == pid_) {
                pid_ = -1;
                if (WIFEXITED(status)) {
                    out_exit_code = WEXITSTATUS(status);
                } else if (WIFSIGNALED(status)) {
                    out_exit_code = 128 + WTERMSIG(status);
                } else {
                    out_exit_code = -1;
                }
                return true;
            }
            if (waited < 0) {
                pid_ = -1;
                return false;
            }
            if (std::chrono::steady_clock::now() >= deadline) {
                return false;
            }
            ::usleep(5000u);
        }
    }

    void terminate(bool hard) {
        if (pid_ <= 0) {
            return;
        }
        (void)::kill(pid_, hard ? SIGKILL : SIGTERM);
        int status = 0;
        for (;;) {
            const pid_t waited = ::waitpid(pid_, &status, 0);
            if (waited == pid_ || waited < 0) {
                break;
            }
        }
        pid_ = -1;
    }

private:
    pid_t pid_ = -1;
};

struct TestEnv {
    char dir[128] = {};
    std::string runtime_dir;

    bool setup() {
        char tmpl[128];
        std::snprintf(tmpl, sizeof(tmpl), "/tmp/cord-simd-test-XXXXXX");
        char* made = ::mkdtemp(tmpl);
        if (made == nullptr) {
            return false;
        }
        std::snprintf(dir, sizeof(dir), "%s", made);
        runtime_dir = std::string(made) + "/run";
        (void)::setenv("CORD_RUNTIME_DIR", runtime_dir.c_str(), 1);
        (void)::setenv("CORD_ALLOW_NON_TMPFS", "1", 1);
        return true;
    }

    std::string plant_shm(const std::string& id) const { return runtime_dir + "/shm/sim_plant_" + id; }
    std::string service_shm(const std::string& name) const {
        (void)name;
        return runtime_dir + "/shm/sys.sim.rpc";
    }
};

void test_kinematic_lockstep_and_quiesce() {
    TestEnv env;
    CHECK(env.setup());
    const std::string bin = CORD_SIMD_BIN;
    ChildProcess child;
    CHECK(child.spawn(
        bin, {"--backend", "kinematic", "--plant-id", "t_kin", "--clock-mode", "lockstep", "--transform-mode",
              "serial_coupled", "--actuators", "2", "--imus", "1", "--step-dt-us", "1000"}));
    CHECK(wait_for_file(env.plant_shm("t_kin"), 3000u));

    cord::hald::SimBridgeConfig cfg;
    cfg.plant_id = "t_kin";
    cfg.actuator_count = 2u;
    cfg.imu_count = 1u;
    cfg.step_dt_ns = 1000000ULL;
    cfg.timeout_ms = 500u;
    cfg.lockstep = true;
    const cord_hal_backend_ops_t* ops = cord::hald::get_sim_bridge_backend_ops();
    CHECK(ops != nullptr);
    void* backend = nullptr;
    CHECK(ops->create(&cfg, &backend) == CORD_OK);
    CHECK(backend != nullptr);
    CHECK(ops->start(backend) == CORD_OK);
    auto* backend_obj = static_cast<cord::hald::SimBridgeBackend*>(backend);
    cord_clock_t clock = backend_obj->clock();
    CHECK(clock.now_mono_ns != nullptr);
    CHECK(clock.wait_next_tick != nullptr);

    const cord_hal_transform_ops_t* transform = cord::core::parallel_ankle_2dof_ops();
    CHECK(transform != nullptr);
    void* tf_ctx = nullptr;
    CHECK(transform->create(nullptr, &tf_ctx) == CORD_OK);
    const double target_jnt[2] = {0.2, 0.1};
    double act_q[2] = {0.0, 0.0};
    cord_hal_transform_diag_t diag{};
    CHECK(transform->ik(tf_ctx, target_jnt, nullptr, nullptr, nullptr, nullptr, 2u, 2u, 0u, act_q, nullptr,
                        nullptr, &diag) == CORD_OK);
    CHECK(diag.status == CORD_HAL_TRANSFORM_OK);

    const uint64_t dt_ns = 1000000ULL;
    bool all_ok = true;
    for (uint32_t tick = 0u; tick < 300u; ++tick) {
        cord_hal_mech_cmd_t cmds[2] = {};
        for (uint32_t i = 0u; i < 2u; ++i) {
            std::memset(&cmds[i], 0, sizeof(cmds[i]));
            cmds[i].mode = CORD_ACT_MODE_CSP;
            cmds[i].q_des = act_q[i];
            cmds[i].torque_limit = 10.0;
        }
        cord_hal_si_cmd_t si{};
        si.actuators = cmds;
        si.actuator_count = 2u;
        int64_t pll = 1;
        all_ok = all_ok && (ops->write_all(backend, &si, &pll) == CORD_OK) && (pll == 0);
        uint64_t actual = 0u;
        all_ok = all_ok && (clock.wait_next_tick(clock.ctx, (tick + 1u) * dt_ns, 0, &actual) == CORD_OK);
        all_ok = all_ok && (actual == ((tick + 1u) * dt_ns));
        cord_hal_mech_state_t states[2] = {};
        cord_imu_t imu{};
        cord_hal_si_frame_t frame{};
        frame.actuators = states;
        frame.actuator_count = 2u;
        frame.imus = &imu;
        frame.imu_count = 1u;
        cord_hal_bus_rx_meta_t meta{};
        all_ok = all_ok && (ops->read_all(backend, &frame, &meta, 1u) == CORD_OK);
        all_ok = all_ok && (meta.wkc_actual == 1u) && (meta.flags == 0u);
        all_ok = all_ok && (states[0].mode_actual == CORD_ACT_MODE_CSP);
        all_ok = all_ok && (states[1].mode_actual == CORD_ACT_MODE_CSP);
        all_ok = all_ok && std::isfinite(states[0].q_mech) && std::isfinite(states[1].q_mech);
        all_ok = all_ok && (states[0].stamp_mono_ns == actual) && (states[1].stamp_mono_ns == actual);
        all_ok = all_ok && (imu.stamp_mono_ns == actual);
        all_ok = all_ok && ((imu.status_flags & CORD_SENSOR_F_ONLINE) != 0u);
    }
    CHECK(all_ok);

    cord_hal_mech_state_t states[2] = {};
    cord_imu_t imu{};
    cord_hal_si_frame_t frame{};
    frame.actuators = states;
    frame.actuator_count = 2u;
    frame.imus = &imu;
    frame.imu_count = 1u;
    CHECK(ops->read_all(backend, &frame, nullptr, 0u) == CORD_OK);
    const double act_fb[2] = {states[0].q_mech, states[1].q_mech};
    const double act_dq_fb[2] = {states[0].dq_mech, states[1].dq_mech};
    const double act_tau_fb[2] = {states[0].tau_mech, states[1].tau_mech};
    double jnt_q[2] = {0.0, 0.0};
    double jnt_dq[2] = {0.0, 0.0};
    double jnt_tau[2] = {0.0, 0.0};
    cord_hal_transform_diag_t fk_diag{};
    CHECK(transform->fk(tf_ctx, act_fb, act_dq_fb, act_tau_fb, 2u, jnt_q, jnt_dq, jnt_tau, 2u, &fk_diag) ==
          CORD_OK);
    CHECK(fk_diag.status == CORD_HAL_TRANSFORM_OK);
    CHECK(std::fabs(jnt_q[0] - target_jnt[0]) < 0.05);
    CHECK(std::fabs(jnt_q[1] - target_jnt[1]) < 0.05);

    /* quiesce_tx 立即向 SHM 落盘 DISABLE 并递增 tx_disable_seq */
    cord_hal_tx_receipt_t before[2] = {};
    CHECK(ops->get_tx_receipts(backend, before, 2u) == CORD_OK);
    CHECK(ops->quiesce_tx(backend, 0u) == CORD_OK);
    CHECK(backend_obj->quiesce_count(0u) == 1u);
    cord_hal_tx_receipt_t after[2] = {};
    CHECK(ops->get_tx_receipts(backend, after, 2u) == CORD_OK);
    for (uint32_t i = 0u; i < 2u; ++i) {
        CHECK(after[i].actual_sent_mode == CORD_ACT_MODE_DISABLE);
        CHECK(after[i].tx_disable_seq == before[i].tx_disable_seq + 1u);
    }
    cord_hal_mech_cmd_t shm_cmds[2] = {};
    CHECK(read_shm_cmds(env.plant_shm("t_kin"), shm_cmds, 2u));
    CHECK(shm_cmds[0].mode == CORD_ACT_MODE_DISABLE);
    CHECK(shm_cmds[1].mode == CORD_ACT_MODE_DISABLE);

    /* stop 同样立即落盘 DISABLE 并递增 tx_disable_seq */
    cord_hal_tx_receipt_t before_stop[2] = {};
    CHECK(ops->get_tx_receipts(backend, before_stop, 2u) == CORD_OK);
    ops->stop(backend);
    cord_hal_tx_receipt_t after_stop[2] = {};
    CHECK(ops->get_tx_receipts(backend, after_stop, 2u) == CORD_OK);
    for (uint32_t i = 0u; i < 2u; ++i) {
        CHECK(after_stop[i].actual_sent_mode == CORD_ACT_MODE_DISABLE);
        CHECK(after_stop[i].tx_disable_seq > before_stop[i].tx_disable_seq);
    }
    CHECK(read_shm_cmds(env.plant_shm("t_kin"), shm_cmds, 2u));
    CHECK(shm_cmds[0].mode == CORD_ACT_MODE_DISABLE);
    CHECK(shm_cmds[1].mode == CORD_ACT_MODE_DISABLE);

    transform->destroy(tf_ctx);
    ops->destroy(backend);
    child.terminate(false);
}

void test_rpc_reset_and_mono_monotonic() {
    TestEnv env;
    CHECK(env.setup());
    cord_safety_t global_handle{};
    cord_safety_opts_t gopts = CORD_SAFETY_OPTS_INIT;
    gopts.flags = CORD_SAFETY_F_WRITER_GLOBAL;
    gopts.domain_id = 0u;
    gopts.active_domain_mask = 1u;
    gopts.global_critical_mask = 0u;
    gopts.estop_only_mask = 0u;
    CHECK(cord_safety_create(&global_handle, "cord/sys/safety/state", &gopts) == CORD_OK);

    cord_safety_t domain_handle{};
    cord_safety_opts_t dopts = CORD_SAFETY_OPTS_INIT;
    dopts.flags = CORD_SAFETY_F_WRITER_DOMAIN;
    dopts.domain_id = 0u;
    dopts.active_domain_mask = 1u;
    dopts.global_critical_mask = 0u;
    dopts.estop_only_mask = 0u;
    CHECK(cord_safety_open(&domain_handle, "cord/sys/safety/state", &dopts) == CORD_OK);

    auto write_domain_state = [&](uint32_t fsm_state) {
        cord_domain_safety_t ds = CORD_DOMAIN_SAFETY_INIT;
        ds.struct_size = static_cast<uint32_t>(sizeof(ds));
        ds.domain_session_id = 1u;
        ds.active_epoch = 1u;
        ds.domain_fsm_state = fsm_state;
        ds.domain_flags = CORD_DOM_F_ONLINE;
        ds.heartbeat = 1u;
        ds.last_update_mono_ns = 1u;
        ds.domain_revision = 1u;
        CHECK(cord_safety_write_domain(&domain_handle, 0u, &ds) == CORD_OK);
    };
    write_domain_state(CORD_FSM_RUN);

    const std::string bin = CORD_SIMD_BIN;
    ChildProcess child;
    CHECK(child.spawn(
        bin, {"--backend", "kinematic", "--plant-id", "t_rpc", "--clock-mode", "lockstep", "--transform-mode",
              "native_motor", "--actuators", "2", "--imus", "1", "--step-dt-us", "1000"}));
    CHECK(wait_for_file(env.plant_shm("t_rpc"), 3000u));
    CHECK(wait_for_file(env.service_shm("cord/sys/sim/rpc"), 3000u));
    cord_svc_t svc{};
    CHECK(open_service_retry(&svc, "cord/sys/sim/rpc", 3000u));

    std::string resp;
    int32_t status = call_rpc(&svc, "{\"op\":\"status\"}", resp);
    CHECK(status == CORD_OK);
    CHECK(resp.find("\"accepted\":true") != std::string::npos);
    CHECK(resp.find("\"sim_time_ns\":") != std::string::npos);

    resp.clear();
    status = call_rpc(&svc, "{\"op\":\"reset\"}", resp);
    CHECK(status == CORD_ERR_PERM);
    CHECK(resp.find("state_rejected") != std::string::npos);
    CHECK(resp.find("\"accepted\":false") != std::string::npos);

    cord::hald::SimBridgeConfig cfg;
    cfg.plant_id = "t_rpc";
    cfg.actuator_count = 2u;
    cfg.imu_count = 1u;
    cfg.step_dt_ns = 1000000ULL;
    cfg.timeout_ms = 500u;
    cfg.lockstep = true;
    const cord_hal_backend_ops_t* ops = cord::hald::get_sim_bridge_backend_ops();
    void* backend = nullptr;
    CHECK(ops->create(&cfg, &backend) == CORD_OK);
    CHECK(ops->start(backend) == CORD_OK);
    auto* backend_obj = static_cast<cord::hald::SimBridgeBackend*>(backend);
    cord_clock_t clock = backend_obj->clock();

    const uint64_t dt_ns = 1000000ULL;
    bool all_ok = true;
    for (uint32_t tick = 0u; tick < 20u; ++tick) {
        cord_hal_mech_cmd_t cmds[2] = {};
        for (uint32_t i = 0u; i < 2u; ++i) {
            std::memset(&cmds[i], 0, sizeof(cmds[i]));
            cmds[i].mode = CORD_ACT_MODE_CSP;
            cmds[i].q_des = 0.1;
            cmds[i].torque_limit = 10.0;
        }
        cord_hal_si_cmd_t si{};
        si.actuators = cmds;
        si.actuator_count = 2u;
        all_ok = all_ok && (ops->write_all(backend, &si, nullptr) == CORD_OK);
        uint64_t actual = 0u;
        all_ok = all_ok && (clock.wait_next_tick(clock.ctx, (tick + 1u) * dt_ns, 0, &actual) == CORD_OK);
        cord_hal_mech_state_t states[2] = {};
        cord_imu_t imu{};
        cord_hal_si_frame_t frame{};
        frame.actuators = states;
        frame.actuator_count = 2u;
        frame.imus = &imu;
        frame.imu_count = 1u;
        all_ok = all_ok && (ops->read_all(backend, &frame, nullptr, 0u) == CORD_OK);
    }
    CHECK(all_ok);
    const uint64_t mono_before = backend_obj->now_mono_ns();
    CHECK(mono_before == 20ULL * dt_ns);
    CHECK(backend_obj->sim_time_ns() == 20ULL * dt_ns);

    write_domain_state(CORD_FSM_DISABLED);
    resp.clear();
    status = call_rpc(&svc, "{\"op\":\"reset\"}", resp);
    CHECK(status == CORD_OK);
    CHECK(resp.find("\"accepted\":true") != std::string::npos);
    CHECK(resp.find("\"reset_seq\":1") != std::string::npos);
    CHECK(resp.find("\"sim_time_ns\":0") != std::string::npos);
    CHECK(backend_obj->reset_seq() == 1u);
    CHECK(backend_obj->sim_time_ns() == 0u);
    /* 复位后 now_mono_ns 严禁倒流 */
    CHECK(backend_obj->now_mono_ns() >= mono_before);

    uint64_t last_actual = mono_before;
    for (uint32_t tick = 0u; tick < 5u; ++tick) {
        cord_hal_mech_cmd_t cmds[2] = {};
        for (uint32_t i = 0u; i < 2u; ++i) {
            std::memset(&cmds[i], 0, sizeof(cmds[i]));
            cmds[i].mode = CORD_ACT_MODE_CSP;
            cmds[i].q_des = 0.1;
            cmds[i].torque_limit = 10.0;
        }
        cord_hal_si_cmd_t si{};
        si.actuators = cmds;
        si.actuator_count = 2u;
        CHECK(ops->write_all(backend, &si, nullptr) == CORD_OK);
        uint64_t actual = 0u;
        CHECK(clock.wait_next_tick(clock.ctx, 0u, 0, &actual) == CORD_OK);
        CHECK(actual >= last_actual);
        last_actual = actual;
        cord_hal_mech_state_t states[2] = {};
        cord_imu_t imu{};
        cord_hal_si_frame_t frame{};
        frame.actuators = states;
        frame.actuator_count = 2u;
        frame.imus = &imu;
        frame.imu_count = 1u;
        CHECK(ops->read_all(backend, &frame, nullptr, 0u) == CORD_OK);
        CHECK(states[0].stamp_mono_ns == actual);
        CHECK(states[1].stamp_mono_ns == actual);
        CHECK(imu.stamp_mono_ns == actual);
        cord_hal_safety_din_t din{};
        CHECK(ops->read_safety_din(backend, &din) == CORD_OK);
        CHECK(din.stamp_mono_ns == actual);
    }
    const uint64_t mono_after = backend_obj->now_mono_ns();
    CHECK(mono_after > mono_before);
    CHECK(mono_after == 25ULL * dt_ns);
    CHECK(backend_obj->sim_time_ns() == 5ULL * dt_ns);

    ops->destroy(backend);
    cord_svc_close(&svc);
    child.terminate(false);
    cord_safety_close(&domain_handle);
    cord_safety_close(&global_handle);
}

void test_peer_fault_sigkill_and_stall() {
    const std::string bin = CORD_SIMD_BIN;
    const cord_hal_backend_ops_t* ops = cord::hald::get_sim_bridge_backend_ops();

    /* Part A：SIGKILL 崩溃后快速失败 + 健康降级 BUS_OFF + rx_seq 不增长 */
    {
        TestEnv env;
        CHECK(env.setup());
        ChildProcess child;
        CHECK(child.spawn(bin, {"--backend", "kinematic", "--plant-id", "t_kill", "--clock-mode", "lockstep",
                                "--transform-mode", "native_motor", "--actuators", "2", "--imus", "0",
                                "--step-dt-us", "1000"}));
        CHECK(wait_for_file(env.plant_shm("t_kill"), 3000u));
        cord::hald::SimBridgeConfig cfg;
        cfg.plant_id = "t_kill";
        cfg.actuator_count = 2u;
        cfg.imu_count = 0u;
        cfg.step_dt_ns = 1000000ULL;
        cfg.timeout_ms = 500u;
        cfg.lockstep = true;
        void* backend = nullptr;
        CHECK(ops->create(&cfg, &backend) == CORD_OK);
        CHECK(ops->start(backend) == CORD_OK);
        auto* backend_obj = static_cast<cord::hald::SimBridgeBackend*>(backend);
        cord_clock_t clock = backend_obj->clock();

        cord_hal_mech_cmd_t cmds[2] = {};
        cmds[0].mode = CORD_ACT_MODE_HOLD;
        cmds[1].mode = CORD_ACT_MODE_HOLD;
        cord_hal_si_cmd_t si{};
        si.actuators = cmds;
        si.actuator_count = 2u;
        CHECK(ops->write_all(backend, &si, nullptr) == CORD_OK);
        uint64_t actual = 0u;
        CHECK(clock.wait_next_tick(clock.ctx, 0u, 0, &actual) == CORD_OK);
        cord_hal_mech_state_t states[2] = {};
        cord_hal_si_frame_t frame{};
        frame.actuators = states;
        frame.actuator_count = 2u;
        cord_hal_bus_rx_meta_t meta{};
        CHECK(ops->read_all(backend, &frame, &meta, 1u) == CORD_OK);
        CHECK(meta.wkc_actual == 1u);
        cord_hal_tx_receipt_t receipts[2] = {};
        CHECK(ops->get_tx_receipts(backend, receipts, 2u) == CORD_OK);
        CHECK(receipts[0].rx_seq == 1u);
        CHECK(receipts[0].online == 1u);

        child.terminate(true);
        const auto t0 = std::chrono::steady_clock::now();
        const int32_t trc = clock.wait_next_tick(clock.ctx, 0u, 0, &actual);
        const auto t1 = std::chrono::steady_clock::now();
        const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();
        CHECK(trc == CORD_ERR_PEER_DEAD || trc == CORD_ERR_TIMEOUT);
        CHECK(elapsed_ms < 300);

        for (uint32_t iter = 0u; iter < 3u; ++iter) {
            std::memset(&meta, 0, sizeof(meta));
            CHECK(ops->read_all(backend, &frame, &meta, 1u) == CORD_OK);
            CHECK(meta.wkc_actual == 0u);
            CHECK(meta.flags == 1u);
            CHECK(ops->get_tx_receipts(backend, receipts, 2u) == CORD_OK);
            CHECK(receipts[0].online == 0u);
            CHECK(receipts[0].has_rx == 0u);
            CHECK(receipts[0].rx_seq == 1u);
            CHECK(receipts[1].online == 0u);
            CHECK(receipts[1].rx_seq == 1u);
            cord_hal_bus_diag_t diag{};
            CHECK(ops->get_bus_diag(backend, &diag, 1u) == CORD_OK);
            CHECK(diag.bus_state == CORD_HAL_BUS_STATE_BUS_OFF);
        }
        ops->destroy(backend);
    }

    /* Part B：进程存活但停步超时（SIGSTOP）同样进入 BUS_OFF 且 rx_seq 冻结 */
    {
        TestEnv env;
        CHECK(env.setup());
        ChildProcess child;
        CHECK(child.spawn(bin, {"--backend", "kinematic", "--plant-id", "t_stall", "--clock-mode", "lockstep",
                                "--transform-mode", "native_motor", "--actuators", "2", "--imus", "0",
                                "--step-dt-us", "1000"}));
        CHECK(wait_for_file(env.plant_shm("t_stall"), 3000u));
        cord::hald::SimBridgeConfig cfg;
        cfg.plant_id = "t_stall";
        cfg.actuator_count = 2u;
        cfg.imu_count = 0u;
        cfg.step_dt_ns = 1000000ULL;
        cfg.timeout_ms = 100u;
        cfg.lockstep = true;
        void* backend = nullptr;
        CHECK(ops->create(&cfg, &backend) == CORD_OK);
        CHECK(ops->start(backend) == CORD_OK);
        auto* backend_obj = static_cast<cord::hald::SimBridgeBackend*>(backend);
        cord_clock_t clock = backend_obj->clock();
        cord_hal_mech_cmd_t cmds[2] = {};
        cmds[0].mode = CORD_ACT_MODE_HOLD;
        cmds[1].mode = CORD_ACT_MODE_HOLD;
        cord_hal_si_cmd_t si{};
        si.actuators = cmds;
        si.actuator_count = 2u;
        CHECK(ops->write_all(backend, &si, nullptr) == CORD_OK);
        uint64_t actual = 0u;
        CHECK(clock.wait_next_tick(clock.ctx, 0u, 0, &actual) == CORD_OK);
        cord_hal_mech_state_t states[2] = {};
        cord_hal_si_frame_t frame{};
        frame.actuators = states;
        frame.actuator_count = 2u;
        cord_hal_bus_rx_meta_t meta{};
        CHECK(ops->read_all(backend, &frame, &meta, 1u) == CORD_OK);
        cord_hal_tx_receipt_t receipts[2] = {};
        CHECK(ops->get_tx_receipts(backend, receipts, 2u) == CORD_OK);
        CHECK(receipts[0].rx_seq == 1u);

        child.signal_child(SIGSTOP);
        const auto t0 = std::chrono::steady_clock::now();
        const int32_t trc = clock.wait_next_tick(clock.ctx, 0u, 0, &actual);
        const auto t1 = std::chrono::steady_clock::now();
        const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();
        CHECK(trc == CORD_ERR_TIMEOUT);
        CHECK(elapsed_ms >= 80);
        CHECK(elapsed_ms < 1500);

        CHECK(ops->read_all(backend, &frame, &meta, 1u) == CORD_OK);
        CHECK(meta.wkc_actual == 0u);
        CHECK(meta.flags == 1u);
        CHECK(ops->get_tx_receipts(backend, receipts, 2u) == CORD_OK);
        CHECK(receipts[0].online == 0u);
        CHECK(receipts[0].rx_seq == 1u);
        cord_hal_bus_diag_t diag{};
        CHECK(ops->get_bus_diag(backend, &diag, 1u) == CORD_OK);
        CHECK(diag.bus_state == CORD_HAL_BUS_STATE_BUS_OFF);

        child.signal_child(SIGCONT);
        ops->destroy(backend);
        child.terminate(true);
    }
}

void test_double_simd_same_plant_guard() {
    TestEnv env;
    CHECK(env.setup());
    const std::string bin = CORD_SIMD_BIN;
    ChildProcess first;
    CHECK(first.spawn(
        bin, {"--backend", "kinematic", "--plant-id", "t_dup", "--clock-mode", "lockstep", "--transform-mode",
              "native_motor", "--actuators", "2", "--imus", "0", "--step-dt-us", "1000"}));
    CHECK(wait_for_file(env.plant_shm("t_dup"), 3000u));

    ChildProcess second;
    CHECK(second.spawn(
        bin, {"--backend", "kinematic", "--plant-id", "t_dup", "--clock-mode", "lockstep", "--transform-mode",
              "native_motor", "--actuators", "2", "--imus", "0", "--step-dt-us", "1000"}));
    int exit_code = 0;
    CHECK(second.wait_exit(3000u, exit_code));
    CHECK(exit_code != 0);
    CHECK(file_exists(env.plant_shm("t_dup")));

    cord::hald::SimBridgeConfig cfg;
    cfg.plant_id = "t_dup";
    cfg.actuator_count = 2u;
    cfg.imu_count = 0u;
    cfg.step_dt_ns = 1000000ULL;
    cfg.timeout_ms = 500u;
    cfg.lockstep = true;
    const cord_hal_backend_ops_t* ops = cord::hald::get_sim_bridge_backend_ops();
    void* backend = nullptr;
    CHECK(ops->create(&cfg, &backend) == CORD_OK);
    CHECK(ops->start(backend) == CORD_OK);
    auto* backend_obj = static_cast<cord::hald::SimBridgeBackend*>(backend);
    cord_clock_t clock = backend_obj->clock();
    cord_hal_mech_cmd_t cmds[2] = {};
    cmds[0].mode = CORD_ACT_MODE_HOLD;
    cmds[1].mode = CORD_ACT_MODE_HOLD;
    cord_hal_si_cmd_t si{};
    si.actuators = cmds;
    si.actuator_count = 2u;
    CHECK(ops->write_all(backend, &si, nullptr) == CORD_OK);
    uint64_t actual = 0u;
    CHECK(clock.wait_next_tick(clock.ctx, 0u, 0, &actual) == CORD_OK);
    cord_hal_mech_state_t states[2] = {};
    cord_hal_si_frame_t frame{};
    frame.actuators = states;
    frame.actuator_count = 2u;
    cord_hal_bus_rx_meta_t meta{};
    CHECK(ops->read_all(backend, &frame, &meta, 1u) == CORD_OK);
    CHECK(meta.wkc_actual == 1u);
    cord_hal_tx_receipt_t receipts[2] = {};
    CHECK(ops->get_tx_receipts(backend, receipts, 2u) == CORD_OK);
    CHECK(receipts[0].online == 1u);
    ops->destroy(backend);
    first.terminate(false);
}

void test_hal_double_mount_rejected() {
    TestEnv env;
    CHECK(env.setup());
    const std::string bin = CORD_SIMD_BIN;
    ChildProcess child;
    CHECK(child.spawn(
        bin, {"--backend", "kinematic", "--plant-id", "t_hal", "--clock-mode", "lockstep", "--transform-mode",
              "native_motor", "--actuators", "2", "--imus", "0", "--step-dt-us", "1000"}));
    CHECK(wait_for_file(env.plant_shm("t_hal"), 3000u));
    const cord_hal_backend_ops_t* ops = cord::hald::get_sim_bridge_backend_ops();
    cord::hald::SimBridgeConfig cfg;
    cfg.plant_id = "t_hal";
    cfg.actuator_count = 2u;
    cfg.imu_count = 0u;
    cfg.step_dt_ns = 1000000ULL;
    cfg.timeout_ms = 500u;
    cfg.lockstep = true;
    void* backend1 = nullptr;
    void* backend2 = nullptr;
    CHECK(ops->create(&cfg, &backend1) == CORD_OK);
    CHECK(ops->start(backend1) == CORD_OK);
    CHECK(ops->create(&cfg, &backend2) == CORD_OK);
    CHECK(ops->start(backend2) == CORD_ERR_BUSY);
    /* 被拒绝的 backend2 调用 stop/destroy 绝不能清除在线 backend1 的 hal_connected 或踩坏 SHM */
    ops->stop(backend2);
    ops->destroy(backend2);
    backend2 = nullptr;
    {
        cord_hal_mech_cmd_t cmds[2] = {};
        cmds[0].mode = CORD_ACT_MODE_CSP;
        cmds[0].q_des = 0.2;
        cmds[0].torque_limit = 10.0;
        cmds[1].mode = CORD_ACT_MODE_CSP;
        cmds[1].q_des = -0.2;
        cmds[1].torque_limit = 10.0;
        cord_hal_si_cmd_t si{};
        si.actuators = cmds;
        si.actuator_count = 2u;
        CHECK(ops->write_all(backend1, &si, nullptr) == CORD_OK);
        cord_clock_t clk1 = static_cast<cord::hald::SimBridgeBackend*>(backend1)->clock();
        uint64_t actual = 0u;
        CHECK(clk1.wait_next_tick(clk1.ctx, 0u, 0, &actual) == CORD_OK);
        cord_hal_mech_state_t st[2] = {};
        cord_hal_si_frame_t fr{};
        fr.actuators = st;
        fr.actuator_count = 2u;
        cord_hal_bus_rx_meta_t meta{};
        CHECK(ops->read_all(backend1, &fr, &meta, 1u) == CORD_OK);
        CHECK(meta.wkc_actual == 1u);
    }
    ops->stop(backend1);
    CHECK(ops->create(&cfg, &backend2) == CORD_OK);
    CHECK(ops->start(backend2) == CORD_OK);
    ops->stop(backend2);
    ops->destroy(backend1);
    ops->destroy(backend2);
    child.terminate(false);
}

void test_wall_realtime_and_hal_disconnected_disable() {
    TestEnv env;
    CHECK(env.setup());
    const std::string bin = CORD_SIMD_BIN;
    ChildProcess child;
    CHECK(child.spawn(bin, {"--backend", "kinematic", "--plant-id", "t_wall", "--clock-mode", "wall_realtime",
                            "--transform-mode", "native_motor", "--actuators", "2", "--imus", "1",
                            "--step-dt-us", "1000"}));
    CHECK(wait_for_file(env.plant_shm("t_wall"), 3000u));
    const cord_hal_backend_ops_t* ops = cord::hald::get_sim_bridge_backend_ops();
    cord::hald::SimBridgeConfig cfg;
    cfg.plant_id = "t_wall";
    cfg.actuator_count = 2u;
    cfg.imu_count = 1u;
    cfg.step_dt_ns = 1000000ULL;
    cfg.timeout_ms = 500u;
    cfg.lockstep = false;
    void* backend = nullptr;
    CHECK(ops->create(&cfg, &backend) == CORD_OK);
    auto* backend_obj = static_cast<cord::hald::SimBridgeBackend*>(backend);

    /* hal_connected == 0：即使写入 CSP 指令也必须强制按 DISABLE 步进 */
    cord_hal_mech_cmd_t cmds[2] = {};
    for (uint32_t i = 0u; i < 2u; ++i) {
        cmds[i].mode = CORD_ACT_MODE_CSP;
        cmds[i].q_des = 0.5;
        cmds[i].torque_limit = 10.0;
    }
    cord_hal_si_cmd_t si{};
    si.actuators = cmds;
    si.actuator_count = 2u;
    CHECK(ops->write_all(backend, &si, nullptr) == CORD_OK);
    ::usleep(30000u);
    cord_hal_mech_state_t states[2] = {};
    cord_imu_t imu{};
    cord_hal_si_frame_t frame{};
    frame.actuators = states;
    frame.actuator_count = 2u;
    frame.imus = &imu;
    frame.imu_count = 1u;
    cord_hal_bus_rx_meta_t meta{};
    CHECK(ops->read_all(backend, &frame, &meta, 1u) == CORD_OK);
    CHECK(states[0].mode_actual == CORD_ACT_MODE_DISABLE);
    CHECK(states[1].mode_actual == CORD_ACT_MODE_DISABLE);
    CHECK(meta.wkc_actual == 0u);

    /* start 后 hal_connected == 1，CSP 正常生效 */
    CHECK(ops->start(backend) == CORD_OK);
    CHECK(ops->write_all(backend, &si, nullptr) == CORD_OK);
    ::usleep(50000u);
    CHECK(ops->read_all(backend, &frame, &meta, 1u) == CORD_OK);
    CHECK(states[0].mode_actual == CORD_ACT_MODE_CSP);
    CHECK(states[1].mode_actual == CORD_ACT_MODE_CSP);
    CHECK(meta.wkc_actual == 1u);
    CHECK(std::isfinite(states[0].q_mech));
    CHECK(states[0].q_mech > 0.05);
    cord_hal_tx_receipt_t receipts[2] = {};
    CHECK(ops->get_tx_receipts(backend, receipts, 2u) == CORD_OK);
    CHECK(receipts[0].online == 1u);
    CHECK(receipts[0].has_rx == 1u);

    /* wall_realtime 时钟等待与单调性 */
    const uint64_t n1 = backend_obj->now_mono_ns();
    const uint64_t n2 = backend_obj->now_mono_ns();
    CHECK(n2 >= n1);
    const uint64_t target = backend_obj->now_mono_ns() + 2000000ULL;
    uint64_t actual = 0u;
    CHECK(backend_obj->wait_next_tick(target, 0, &actual) == CORD_OK);
    CHECK(actual >= target);
    CHECK(backend_obj->sim_time_ns() > 0u);

    /* stop 落盘 DISABLE 并递增 tx_disable_seq */
    const uint32_t before_seq = receipts[0].tx_disable_seq;
    ops->stop(backend);
    CHECK(ops->get_tx_receipts(backend, receipts, 2u) == CORD_OK);
    CHECK(receipts[0].actual_sent_mode == CORD_ACT_MODE_DISABLE);
    CHECK(receipts[0].tx_disable_seq > before_seq);
    cord_hal_mech_cmd_t shm_cmds[2] = {};
    CHECK(read_shm_cmds(env.plant_shm("t_wall"), shm_cmds, 2u));
    CHECK(shm_cmds[0].mode == CORD_ACT_MODE_DISABLE);
    CHECK(shm_cmds[1].mode == CORD_ACT_MODE_DISABLE);

    ops->destroy(backend);
    child.terminate(false);
}

void test_dynamic_plugin_load() {
    TestEnv env;
    CHECK(env.setup());
    const std::string bin = CORD_SIMD_BIN;
    ChildProcess child;
    CHECK(child.spawn(bin, {"--backend-plugin", CORD_SIM_DUMMY_PLUGIN, "--plant-id", "t_plug", "--clock-mode",
                            "lockstep", "--transform-mode", "native_motor", "--actuators", "2", "--imus", "1",
                            "--step-dt-us", "1000"}));
    CHECK(wait_for_file(env.plant_shm("t_plug"), 3000u));
    const cord_hal_backend_ops_t* ops = cord::hald::get_sim_bridge_backend_ops();
    cord::hald::SimBridgeConfig cfg;
    cfg.plant_id = "t_plug";
    cfg.actuator_count = 2u;
    cfg.imu_count = 1u;
    cfg.step_dt_ns = 1000000ULL;
    cfg.timeout_ms = 500u;
    cfg.lockstep = true;
    void* backend = nullptr;
    CHECK(ops->create(&cfg, &backend) == CORD_OK);
    CHECK(ops->start(backend) == CORD_OK);
    auto* backend_obj = static_cast<cord::hald::SimBridgeBackend*>(backend);
    cord_clock_t clock = backend_obj->clock();

    cord_hal_mech_cmd_t cmds[2] = {};
    cmds[0].mode = CORD_ACT_MODE_CSP;
    cmds[0].q_des = 0.25;
    cmds[0].torque_limit = 10.0;
    cmds[1].mode = CORD_ACT_MODE_CSP;
    cmds[1].q_des = -0.5;
    cmds[1].torque_limit = 10.0;
    cord_hal_si_cmd_t si{};
    si.actuators = cmds;
    si.actuator_count = 2u;
    CHECK(ops->write_all(backend, &si, nullptr) == CORD_OK);
    uint64_t actual = 0u;
    CHECK(clock.wait_next_tick(clock.ctx, 0u, 0, &actual) == CORD_OK);
    cord_hal_mech_state_t states[2] = {};
    cord_imu_t imu{};
    cord_hal_si_frame_t frame{};
    frame.actuators = states;
    frame.actuator_count = 2u;
    frame.imus = &imu;
    frame.imu_count = 1u;
    cord_hal_bus_rx_meta_t meta{};
    CHECK(ops->read_all(backend, &frame, &meta, 1u) == CORD_OK);
    CHECK(states[0].q_mech == 0.25);
    CHECK(states[1].q_mech == -0.5);
    CHECK(states[0].mode_actual == CORD_ACT_MODE_CSP);
    CHECK(states[1].mode_actual == CORD_ACT_MODE_CSP);
    CHECK(imu.stamp_mono_ns == actual);
    CHECK((imu.status_flags & CORD_SENSOR_F_ONLINE) != 0u);

    ops->destroy(backend);
    child.terminate(false);
}

}  // namespace

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    test_kinematic_lockstep_and_quiesce();
    test_rpc_reset_and_mono_monotonic();
    test_peer_fault_sigkill_and_stall();
    test_double_simd_same_plant_guard();
    test_hal_double_mount_rejected();
    test_wall_realtime_and_hal_disconnected_disable();
    test_dynamic_plugin_load();
    if (g_fails != 0u) {
        std::fprintf(stderr, "simd lockstep tests FAILED: %u/%u checks failed\n", g_fails, g_checks);
        return 1;
    }
    std::printf("simd lockstep tests OK: %u checks passed\n", g_checks);
    return 0;
}
