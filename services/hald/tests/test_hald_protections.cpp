/**
 * @file test_hald_protections.cpp
 * @brief cord-hald 保护与故障注入回归（确定性假时钟，零裸 assert）。
 *
 * 覆盖 M2a 核心保护：6×6 状态机与子态、四类跳闸与五步恢复、VALID/HOLD_CURRENT、
 * 会话/纪元/写者切换、标定损坏永久锁死、两阶段标定原子写、并联单轴标零拒绝、
 * 槽 0 急停毫秒级送达、多域隔离联锁、三段式静默排空与死总线、离线 MCAP 回放。
 */

#include "control_service_host.hpp"
#include "manifest_writer.hpp"
#include "master_loop.hpp"
#include "mock_backend.hpp"
#include "rdt_loader.hpp"

#include <cord/channel.h>
#include <cord/pod/joint.h>
#include <cord/service.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

using namespace cord::hald;
namespace core = cord::core;

namespace {

uint32_t g_check_count = 0u;
uint32_t g_fail_count = 0u;

#define CHECK(cond)                                                                \
    do {                                                                           \
        ++g_check_count;                                                           \
        if (!(cond)) {                                                             \
            ++g_fail_count;                                                        \
            std::fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        }                                                                          \
    } while (false)

constexpr uint32_t kSessionMain = 0x1001u;
constexpr uint32_t kSessionUpper = 0x1002u;
constexpr uint32_t kGlobalSession = 0x2001u;
const std::string kRobotModel = "cord_test_robot";
const std::string kCalHash = "1111111111111111111111111111111111111111111111111111111111111111";

bool file_exists(const std::string& path) {
    struct stat st;
    return ::stat(path.c_str(), &st) == 0;
}

std::string read_text_file(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

void write_text_file(const std::string& path, const std::string& text) {
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    out.write(text.data(), static_cast<std::streamsize>(text.size()));
}

struct TestEnv {
    std::string dir;
    std::string runtime_dir;
    std::string rdt_path;
    std::string calib_path;
    std::string factory_path;

    bool setup(const char* prefix) {
        char tmpl[128];
        std::snprintf(tmpl, sizeof(tmpl), "/tmp/cord-hald-%s-XXXXXX", prefix);
        char* made = ::mkdtemp(tmpl);
        if (made == nullptr) {
            return false;
        }
        dir = made;
        runtime_dir = dir + "/run";
        rdt_path = dir + "/resolved_rdt.json";
        calib_path = dir + "/calibration.json";
        factory_path = dir + "/factory-calibration.json";
        (void)::setenv("CORD_RUNTIME_DIR", runtime_dir.c_str(), 1);
        (void)::setenv("CORD_ALLOW_NON_TMPFS", "1", 1);
        return true;
    }
};

struct FakeClock {
    uint64_t now_ns = 1000000000ULL;
    uint64_t period_ns = 1000000ULL;
    uint64_t wait_calls = 0u;
};

uint64_t fake_now(void* ctx) {
    return static_cast<FakeClock*>(ctx)->now_ns;
}

int32_t fake_wait_next_tick(void* ctx, uint64_t target_ns, int64_t pll_delta_ns, uint64_t* out_actual_ns) {
    (void)pll_delta_ns;
    FakeClock* clock = static_cast<FakeClock*>(ctx);
    if (target_ns > clock->now_ns) {
        clock->now_ns = target_ns;
    } else {
        clock->now_ns += clock->period_ns;
    }
    if (out_actual_ns != nullptr) {
        *out_actual_ns = clock->now_ns;
    }
    ++clock->wait_calls;
    return CORD_OK;
}

cord_clock_t make_fake_clock(FakeClock* fake) {
    cord_clock_t clock{};
    clock.abi_version = CORD_ABI_VERSION;
    clock.struct_size = static_cast<uint32_t>(sizeof(clock));
    clock.ctx = fake;
    clock.now_mono_ns = fake_now;
    clock.wait_next_tick = fake_wait_next_tick;
    return clock;
}

struct DomainSpec {
    std::string name = "main";
    uint32_t id = 0u;
    std::string fault_scope = "global";
    std::vector<std::string> cascade_from;
    uint32_t cycle_us = 1000u;
    uint32_t heartbeat_timeout_ms = 20u;
};

struct DeviceSpec {
    std::string name = "axis0";
    std::string domain = "main";
    std::string bus = "main_bus";
    std::string cls = "rotary_actuator";
    std::string joint_type = "revolute";
    int32_t direction = 1;
    bool safety_critical = true;
    bool required_for_start = true;
    uint32_t enable_confirm_timeout_ms = 200u;
};

struct SlotSpec {
    uint32_t slot = 0u;
    std::string joint_name = "joint0";
    std::string source = "direct";
    std::string ref = "axis0";
    int32_t output_index = -1;
    int32_t direction = 1;
    bool sparse = false;
    bool has_pos_limit = true;
    double pos_min = -1.0;
    double pos_max = 1.0;
    bool has_effort = true;
    double effort_limit = 30.0;
    bool has_vel = true;
    double vel_limit = 5.0;
};

struct GroupSpec {
    std::string name = "main";
    std::string domain = "main";
    std::string fault_scope = "global";
    uint32_t cmd_timeout_ms = 30u;
    std::string cmd_timeout_action = "fault";
    uint32_t state_ring_depth = 16u;
    uint32_t cmd_ring_depth = 16u;
    std::vector<SlotSpec> slots;
};

struct TransformSpec {
    std::string name = "ankle";
    std::string kind = "parallel_ankle_2dof";
    std::string side = "left";
    std::vector<std::pair<std::string, int32_t>> inputs;
    std::vector<std::string> output_types;
    std::vector<std::pair<double, double>> output_limits;
};

struct RdtSpec {
    std::vector<DomainSpec> domains;
    std::vector<DeviceSpec> devices;
    std::vector<GroupSpec> groups;
    std::vector<TransformSpec> transforms;
    uint32_t active_mask = 0u;
    uint32_t global_mask = 0u;
    bool allow_missing_or_zero = true;
    std::string backend = "mock";
};

std::string make_rdt_json(const RdtSpec& spec, const TestEnv& env) {
    std::string out = "{";
    out += "\"ir_version\":\"1.0\",";
    out += "\"hashes\":{\"layout_hash\":\"0000000000001234\",\"layout_hash_u64\":4660,";
    out += "\"ic_layout_hash\":\"0000000000005678\",\"ic_layout_hash_u64\":22136,";
    out += "\"calibration_hash\":\"" + kCalHash + "\",\"calibration_hash_u64\":1},";
    out += "\"robot\":{\"model\":\"" + kRobotModel + "\",\"revision\":\"v1\"},";
    out += "\"deploy\":{\"robot_id\":\"test_bot\",\"node_id\":\"test_node\",\"robot_model\":\"" +
           kRobotModel + "\",\"backend\":\"" + spec.backend + "\",\"bsp_profile\":\"generic\",";
    out += "\"calibration\":{\"path\":\"" + json::escape_string(env.calib_path) + "\",\"factory_backup\":\"" +
           json::escape_string(env.factory_path) + "\",\"allow_missing_or_zero\":";
    out += spec.allow_missing_or_zero ? "true" : "false";
    out += "}},";
    uint32_t active_mask = spec.active_mask;
    uint32_t global_mask = spec.global_mask;
    if (active_mask == 0u) {
        for (const DomainSpec& d : spec.domains) {
            active_mask |= (1u << d.id);
        }
    }
    if (global_mask == 0u) {
        for (const DomainSpec& d : spec.domains) {
            if (d.fault_scope == "global") {
                global_mask |= (1u << d.id);
            }
        }
    }
    out += "\"safety_page\":{\"active_domain_mask\":" + std::to_string(active_mask) +
           ",\"global_critical_mask\":" + std::to_string(global_mask) +
           ",\"estop_only_mask\":0,\"periphd_safety_slot\":-1,\"domain_slot_count\":" +
           std::to_string(spec.domains.size()) + "},";
    out += "\"domains\":[";
    for (std::size_t i = 0u; i < spec.domains.size(); ++i) {
        const DomainSpec& d = spec.domains[i];
        if (i != 0u)
            out += ",";
        out += "{\"name\":\"" + json::escape_string(d.name) + "\",\"domain_id\":" + std::to_string(d.id) +
               ",\"fault_scope\":\"" + d.fault_scope + "\",\"cycle_us\":" + std::to_string(d.cycle_us) +
               ",\"heartbeat_timeout_ms\":" + std::to_string(d.heartbeat_timeout_ms) + ",\"cascade_from\":[";
        for (std::size_t j = 0u; j < d.cascade_from.size(); ++j) {
            if (j != 0u)
                out += ",";
            out += "\"" + json::escape_string(d.cascade_from[j]) + "\"";
        }
        out +=
            "],\"host_core\":\"linux\",\"process_mode\":\"shared\","
            "\"control_service\":\"cord/sys/control/rpc\"}";
    }
    out += "],\"buses\":[";
    bool first_bus = true;
    for (const DeviceSpec& dev : spec.devices) {
        if (!first_bus)
            out += ",";
        first_bus = false;
        out += "{\"name\":\"" + json::escape_string(dev.bus) + "\",\"domain\":\"" +
               json::escape_string(dev.domain) +
               "\",\"type\":\"can\",\"cycle_us\":1000,"
               "\"dc_enabled\":false}";
    }
    out += "],\"devices\":[";
    for (std::size_t i = 0u; i < spec.devices.size(); ++i) {
        const DeviceSpec& dev = spec.devices[i];
        if (i != 0u)
            out += ",";
        out += "{\"name\":\"" + json::escape_string(dev.name) + "\",\"class\":\"" + dev.cls +
               "\",\"joint_type\":\"" + dev.joint_type +
               "\",\"exec_class\":\"rt\",\"compatible\":\"generic\","
               "\"bus\":\"" +
               json::escape_string(dev.bus) + "\",\"domain\":\"" + json::escape_string(dev.domain) +
               "\",\"direction\":" + std::to_string(dev.direction) + ",\"safety_critical\":";
        out += dev.safety_critical ? "true" : "false";
        out += ",\"required_for_start\":";
        out += dev.required_for_start ? "true" : "false";
        out += ",\"enable_confirm_timeout_ms\":" + std::to_string(dev.enable_confirm_timeout_ms) + "}";
    }
    out += "],\"transforms\":[";
    for (std::size_t i = 0u; i < spec.transforms.size(); ++i) {
        const TransformSpec& tf = spec.transforms[i];
        if (i != 0u)
            out += ",";
        out += "{\"name\":\"" + json::escape_string(tf.name) + "\",\"kind\":\"" + tf.kind +
               "\",\"params\":{\"variant\":\"standard\",\"side\":\"" + tf.side +
               "\"},\"default_mode\":\"solved\",\"allow_cross_bus\":false,\"inputs\":[";
        for (std::size_t j = 0u; j < tf.inputs.size(); ++j) {
            if (j != 0u)
                out += ",";
            out += "{\"axis\":" + std::to_string(j) + ",\"device\":\"" +
                   json::escape_string(tf.inputs[j].first) +
                   "\",\"direction\":" + std::to_string(tf.inputs[j].second) + ",\"fixed_offset\":0.0}";
        }
        out += "],\"output_types\":[";
        for (std::size_t j = 0u; j < tf.output_types.size(); ++j) {
            if (j != 0u)
                out += ",";
            out += "\"" + tf.output_types[j] + "\"";
        }
        out += "],\"solved_output_limits\":[";
        for (std::size_t j = 0u; j < tf.output_limits.size(); ++j) {
            if (j != 0u)
                out += ",";
            char buf[96];
            std::snprintf(buf, sizeof(buf), "{\"min\":%.17g,\"max\":%.17g}", tf.output_limits[j].first,
                          tf.output_limits[j].second);
            out += buf;
        }
        out += "],\"solved_output_direction\":[1,1]}";
    }
    out += "],\"actuator_groups\":[";
    for (std::size_t i = 0u; i < spec.groups.size(); ++i) {
        const GroupSpec& g = spec.groups[i];
        if (i != 0u)
            out += ",";
        out += "{\"name\":\"" + json::escape_string(g.name) + "\",\"domain\":\"" +
               json::escape_string(g.domain) + "\",\"fault_scope\":\"" + g.fault_scope +
               "\",\"state_ring_depth\":" + std::to_string(g.state_ring_depth) +
               ",\"cmd_ring_depth\":" + std::to_string(g.cmd_ring_depth) +
               ",\"cmd_timeout_ms\":" + std::to_string(g.cmd_timeout_ms) + ",\"cmd_timeout_action\":\"" +
               g.cmd_timeout_action + "\",\"slots\":[";
        for (std::size_t j = 0u; j < g.slots.size(); ++j) {
            const SlotSpec& s = g.slots[j];
            if (j != 0u)
                out += ",";
            out += "{\"slot\":" + std::to_string(s.slot) + ",\"joint_name\":\"" +
                   json::escape_string(s.joint_name) + "\",\"source\":\"" + s.source +
                   "\",\"direction\":" + std::to_string(s.direction) + ",\"ignore\":false,\"sparse\":";
            out += s.sparse ? "true" : "false";
            if (!s.sparse) {
                out += ",\"ref\":\"" + json::escape_string(s.ref) + "\"";
                if (s.output_index >= 0) {
                    out += ",\"output_index\":" + std::to_string(s.output_index);
                }
                if (s.has_pos_limit) {
                    char buf[96];
                    std::snprintf(buf, sizeof(buf), ",\"pos_limit\":[%.17g,%.17g]", s.pos_min, s.pos_max);
                    out += buf;
                }
                if (s.has_effort) {
                    out += ",\"effort_limit\":" + std::to_string(s.effort_limit);
                }
                if (s.has_vel) {
                    out += ",\"velocity_limit\":" + std::to_string(s.vel_limit);
                }
            }
            out += "}";
        }
        out += "]}";
    }
    out += "],\"channels\":[";
    for (std::size_t i = 0u; i < spec.groups.size(); ++i) {
        const GroupSpec& g = spec.groups[i];
        if (i != 0u)
            out += ",";
        out += "{\"name\":\"cord/actuator/" + g.name + "/state\",\"domain\":\"" + g.domain +
               "\",\"kind\":\"snapshot_ring\",\"slot_type\":\"joint_state\","
               "\"c_struct\":\"cord_joint_state_t\",\"schema_hash\":0,\"stride\":128,\"count\":" +
               std::to_string(g.slots.size()) + ",\"ring_depth\":" + std::to_string(g.state_ring_depth) +
               ",\"shm_path\":\"\",\"total_bytes\":0,\"ic_shm\":false},";
        out += "{\"name\":\"cord/actuator/" + g.name + "/cmd\",\"domain\":\"" + g.domain +
               "\",\"kind\":\"snapshot_ring\",\"slot_type\":\"joint_cmd\","
               "\"c_struct\":\"cord_joint_cmd_t\",\"schema_hash\":0,\"stride\":128,\"count\":" +
               std::to_string(g.slots.size()) + ",\"ring_depth\":" + std::to_string(g.cmd_ring_depth) +
               ",\"shm_path\":\"\",\"total_bytes\":0,\"ic_shm\":false}";
    }
    out += "],\"services\":[]}";
    return out;
}

bool load_env_rdt(const TestEnv& env, const RdtSpec& spec, LoadedRdt& rdt, LoadedCalibration& calib,
                  std::string* error) {
    write_text_file(env.rdt_path, make_rdt_json(spec, env));
    if (load_resolved_rdt(env.rdt_path, rdt, error) != CORD_OK) {
        return false;
    }
    if (load_calibration(rdt.calibration, rdt.robot_model, rdt.hashes.calibration_hash, calib, error) !=
        CORD_OK) {
        return false;
    }
    return true;
}

RdtSpec single_axis_spec(const std::string& group_action = "fault", uint32_t cmd_timeout_ms = 30u,
                         const std::string& joint_type = "revolute", bool has_pos_limit = true) {
    RdtSpec spec;
    DomainSpec domain;
    domain.name = "main";
    domain.id = 0u;
    domain.fault_scope = "global";
    spec.domains.push_back(domain);
    DeviceSpec dev;
    dev.name = "axis0";
    dev.domain = "main";
    dev.bus = "main_bus";
    dev.joint_type = joint_type;
    spec.devices.push_back(dev);
    GroupSpec group;
    group.name = "main";
    group.domain = "main";
    group.fault_scope = "global";
    group.cmd_timeout_ms = cmd_timeout_ms;
    group.cmd_timeout_action = group_action;
    SlotSpec slot;
    slot.slot = 0u;
    slot.joint_name = "joint0";
    slot.source = "direct";
    slot.ref = "axis0";
    slot.has_pos_limit = has_pos_limit;
    slot.pos_min = -1.0;
    slot.pos_max = 1.0;
    slot.effort_limit = 30.0;
    slot.vel_limit = 5.0;
    group.slots.push_back(slot);
    spec.groups.push_back(group);
    return spec;
}

struct LoopFixture {
    TestEnv env;
    LoadedRdt rdt;
    LoadedCalibration calib;
    FakeClock fake;
    cord_clock_t clock{};
    MockBackend* backend = nullptr;
    MasterLoop loop;
    uint32_t domain_session = kSessionMain;

    bool init(const char* prefix, const RdtSpec& spec, const std::string& domain_name = "main",
              uint32_t session = kSessionMain) {
        if (!env.setup(prefix)) {
            return false;
        }
        std::string error;
        if (!load_env_rdt(env, spec, rdt, calib, &error)) {
            std::fprintf(stderr, "load_env_rdt error: %s\n", error.c_str());
            return false;
        }
        return init_with_loaded(domain_name, session);
    }

    bool init_with_loaded(const std::string& domain_name, uint32_t session) {
        domain_session = session;
        clock = make_fake_clock(&fake);
        MockBackendConfig mock_cfg;
        std::string error;
        if (fill_mock_config_from_rdt(rdt, calib, domain_name, &clock, mock_cfg, &error) != CORD_OK) {
            return false;
        }
        mock_cfg.initial_session_id = session;
        backend = mock_backend_create(mock_cfg, &error);
        if (backend == nullptr) {
            std::fprintf(stderr, "mock_backend_create error: %s\n", error.c_str());
            return false;
        }
        MasterLoopConfig cfg;
        cfg.rdt = &rdt;
        cfg.calibration = &calib;
        cfg.domain_name = domain_name;
        cfg.global_session_id = kGlobalSession;
        cfg.domain_session_id = session;
        cfg.clock = &clock;
        cfg.backend_ops = mock_backend_ops();
        cfg.backend_ctx = backend;
        cfg.owns_backend_ctx = false;
        if (loop.init(cfg, &error) != CORD_OK) {
            std::fprintf(stderr, "loop init error: %s\n", error.c_str());
            return false;
        }
        return true;
    }

    ~LoopFixture() {
        if (backend != nullptr) {
            loop.shutdown();
            mock_backend_destroy(backend);
            backend = nullptr;
        }
    }
};

void step_tick(MasterLoop& loop, FakeClock& fake, uint64_t advance_ns = 1000000ULL) {
    fake.now_ns += advance_ns;
    (void)loop.step_once();
}

void step_n(MasterLoop& loop, FakeClock& fake, uint32_t count) {
    for (uint32_t i = 0u; i < count; ++i) {
        step_tick(loop, fake);
    }
}

void tick_until_disabled_confirmed(MasterLoop& loop, FakeClock& fake) {
    for (uint32_t i = 0u; i < 12u; ++i) {
        step_tick(loop, fake);
        if (loop.snapshot_status().sub_state ==
            static_cast<uint32_t>(core::FsmSubState::kDisabledConfirmed)) {
            break;
        }
    }
}

bool queue_request(MasterLoop& loop, FakeClock& fake, const CtrlRequest& req, CtrlReply& reply,
                   uint32_t wait_ticks = 2u) {
    if (!loop.submit_ctrl(req)) {
        return false;
    }
    for (uint32_t i = 0u; i < wait_ticks; ++i) {
        step_tick(loop, fake);
        while (loop.pop_ctrl_reply(reply)) {
            if (reply.request_id == req.request_id) {
                return true;
            }
        }
    }
    return false;
}

bool queue_state_and_wait(MasterLoop& loop, FakeClock& fake, uint32_t target_state, CtrlReply& reply,
                          uint32_t request_id) {
    CtrlRequest req;
    req.request_id = request_id;
    req.op = static_cast<uint32_t>(CtrlOp::kStateSet);
    req.arg_u32 = target_state;
    if (!loop.submit_ctrl(req)) {
        return false;
    }
    for (uint32_t i = 0u; i < 4u; ++i) {
        step_tick(loop, fake);
        while (loop.pop_ctrl_reply(reply)) {
            if (reply.request_id == request_id) {
                return true;
            }
        }
    }
    return false;
}

bool enable_holding(MasterLoop& loop, FakeClock& fake, uint32_t& request_counter) {
    CtrlReply reply;
    if (!queue_state_and_wait(loop, fake, CORD_FSM_HOLDING, reply, ++request_counter)) {
        return false;
    }
    if (reply.status != CORD_OK) {
        return false;
    }
    for (uint32_t i = 0u; i < 12u; ++i) {
        step_tick(loop, fake);
        if (loop.snapshot_status().sub_state == static_cast<uint32_t>(core::FsmSubState::kHoldingReady)) {
            return true;
        }
    }
    return false;
}

bool enable_run(MasterLoop& loop, FakeClock& fake, uint32_t& request_counter) {
    CtrlReply reply;
    if (!queue_state_and_wait(loop, fake, CORD_FSM_RUN, reply, ++request_counter)) {
        return false;
    }
    return reply.status == CORD_OK && loop.snapshot_status().fsm_state == CORD_FSM_RUN;
}

cord_joint_cmd_t make_cmd(uint32_t joint_id, uint32_t session, uint32_t epoch, uint32_t mode, double q_des,
                          uint32_t flags = CORD_JCMD_F_VALID, double dq = 0.0, double tau = 0.0,
                          double kp = 0.0, double kd = 0.0, double torque_limit = 30.0,
                          double vel_limit = 5.0) {
    cord_joint_cmd_t cmd;
    std::memset(&cmd, 0, sizeof(cmd));
    cmd.stamp_mono_ns = 0u;
    cmd.q_des = q_des;
    cmd.dq_des = dq;
    cmd.tau_ff = tau;
    cmd.kp = kp;
    cmd.kd = kd;
    cmd.torque_limit = torque_limit;
    cmd.vel_limit = vel_limit;
    cmd.hal_session_id = session;
    cmd.control_epoch = epoch;
    cmd.joint_id = joint_id;
    cmd.mode = mode;
    cmd.cmd_flags = flags;
    return cmd;
}

struct CmdChannel {
    cord_chan_t handle{};
    bool open = false;
    uint32_t slot_count = 1u;

    bool open_writer(const std::string& group_name = "main", uint32_t slots = 1u) {
        cord_chan_opts_t opts = CORD_CHAN_OPTS_INIT;
        opts.flags = CORD_CHAN_F_OPEN_WRITER | CORD_CHAN_F_RT_NO_SYSCALL;
        slot_count = slots;
        const std::string name = "cord/actuator/" + group_name + "/cmd";
        const int32_t rc = cord_chan_open(&handle, name.c_str(), &opts);
        open = (rc == CORD_OK);
        return open;
    }

    void close() {
        if (open) {
            cord_chan_close(&handle);
            open = false;
        }
    }

    ~CmdChannel() { close(); }

    int32_t write(const cord_joint_cmd_t* cmds, uint32_t count, uint64_t now_ns) {
        cord_frame_meta_t meta = CORD_FRAME_META_INIT;
        meta.write_mono_ns = now_ns;
        return cord_chan_write(&handle, cmds, count * 128u, &meta);
    }
};

bool run_tick_with_cmd(MasterLoop& loop, FakeClock& fake, CmdChannel& writer, uint32_t session,
                       double q_des = 0.0, uint32_t flags = CORD_JCMD_F_VALID,
                       uint32_t mode = CORD_ACT_MODE_CSP, double dq = 0.0, double tau = 0.0) {
    fake.now_ns += 1000000ULL;
    const DomainStatus status = loop.snapshot_status();
    const cord_joint_cmd_t cmd =
        make_cmd(0u, session, status.active_epoch, mode, q_des, flags, dq, tau, 0.0, 0.0, 30.0, 5.0);
    if (writer.write(&cmd, 1u, fake.now_ns) != CORD_OK) {
        return false;
    }
    return loop.step_once() == CORD_OK;
}

void test_fsm_matrix_and_substates() {
    core::SystemFsm fsm;
    fsm.reset(false);
    CHECK(fsm.state() == CORD_FSM_INIT);
    CHECK(fsm.finish_init(true, false, 1000u) == core::TransitionReason::kOk);
    CHECK(fsm.state() == CORD_FSM_DISABLED);
    CHECK(fsm.sub_state() == core::FsmSubState::kDisablingPending);
    core::FsmTickInputs in;
    in.now_mono_ns = 2000u;
    in.all_buses_disable_confirmed = true;
    fsm.tick(in);
    CHECK(fsm.sub_state() == core::FsmSubState::kDisabledConfirmed);
    CHECK(fsm.request_state(CORD_FSM_RUN, in, true) == core::TransitionReason::kStateRejected);
    in.limits_settled_for_recovery = true;
    CHECK(fsm.request_state(CORD_FSM_HOLDING, in, true) == core::TransitionReason::kOk);
    CHECK(fsm.state() == CORD_FSM_HOLDING);
    CHECK(fsm.sub_state() == core::FsmSubState::kEnablingPending);
    CHECK(fsm.cmd_inhibit());
    in.all_critical_enabled = true;
    fsm.tick(in);
    CHECK(fsm.sub_state() == core::FsmSubState::kHoldingReady);
    CHECK(!fsm.cmd_inhibit());
    CHECK(fsm.request_state(CORD_FSM_RUN, in, true) == core::TransitionReason::kOk);
    CHECK(fsm.state() == CORD_FSM_RUN);
    CHECK(fsm.request_state(CORD_FSM_INIT, in, true) == core::TransitionReason::kStateRejected);
    CHECK(fsm.request_state(CORD_FSM_HOLDING, in, true) == core::TransitionReason::kOk);
    CHECK(fsm.state() == CORD_FSM_HOLDING);
    CHECK(fsm.request_state(CORD_FSM_DISABLED, in, true) == core::TransitionReason::kOk);
    CHECK(fsm.state() == CORD_FSM_DISABLED);
    CHECK(fsm.sub_state() == core::FsmSubState::kDisablingPending);
    fsm.tick(in);
    CHECK(fsm.sub_state() == core::FsmSubState::kDisabledConfirmed);
    fsm.trigger_estop(3000u);
    CHECK(fsm.state() == CORD_FSM_ESTOP);
    CHECK(fsm.request_state(CORD_FSM_DISABLED, in, true) == core::TransitionReason::kEstopLatched);
    CHECK(fsm.state() == CORD_FSM_ESTOP);
    core::SystemFsm locked;
    locked.reset(true);
    CHECK(locked.finish_init(true, false, 1000u) == core::TransitionReason::kOk);
    locked.tick(in);
    CHECK(locked.state() == CORD_FSM_DISABLED);
    CHECK(locked.sub_state() == core::FsmSubState::kDisabledConfirmed);
    CHECK(locked.request_state(CORD_FSM_HOLDING, in, true) == core::TransitionReason::kCalibLocked);
    CHECK(locked.state() == CORD_FSM_DISABLED);

    LoopFixture fix;
    const RdtSpec spec = single_axis_spec();
    CHECK(fix.init("fsm", spec));
    tick_until_disabled_confirmed(fix.loop, fix.fake);
    CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_DISABLED);
    CHECK(fix.loop.snapshot_status().sub_state ==
          static_cast<uint32_t>(core::FsmSubState::kDisabledConfirmed));
    uint32_t req_counter = 0u;
    CHECK(enable_holding(fix.loop, fix.fake, req_counter));
    CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_HOLDING);
    CHECK(fix.loop.snapshot_status().sub_state == static_cast<uint32_t>(core::FsmSubState::kHoldingReady));
    CHECK(enable_run(fix.loop, fix.fake, req_counter));
    CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_RUN);
    CHECK(fix.loop.snapshot_status().active_epoch >= 1u);
}

void run_axis_trip_case(const char* name, double q_override, double dq_override, double tau_override,
                        uint32_t hold_ms) {
    LoopFixture fix;
    const RdtSpec spec = single_axis_spec();
    if (!fix.init(name, spec)) {
        CHECK(false);
        return;
    }
    tick_until_disabled_confirmed(fix.loop, fix.fake);
    CmdChannel writer;
    CHECK(writer.open_writer("main", 1u));
    uint32_t req_counter = 0u;
    CHECK(enable_holding(fix.loop, fix.fake, req_counter));
    CHECK(enable_run(fix.loop, fix.fake, req_counter));
    CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.0));
    fix.backend->set_feedback_override(0u, true, q_override, dq_override, tau_override);
    for (uint32_t i = 0u; i < hold_ms; ++i) {
        if (std::strcmp(name, "drift") == 0) {
            fix.backend->set_feedback_override(0u, true, q_override + 0.001 * static_cast<double>(i),
                                               dq_override, tau_override);
        }
        CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.0));
        if (fix.loop.snapshot_status().fsm_state == CORD_FSM_FAULT) {
            break;
        }
    }
    const DomainStatus status = fix.loop.snapshot_status();
    CHECK(status.fsm_state == CORD_FSM_FAULT);
    CHECK(status.fault_code == CORD_FAULT_SAFETY_AXIS_TRIP);
    CHECK((status.group_fault_mask & 1u) != 0u);
    CHECK(fix.backend->last_command(0u).mode == CORD_ACT_MODE_DISABLE);
    for (uint32_t i = 0u; i < 2u; ++i) {
        CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.0));
        CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_FAULT);
        CHECK(fix.backend->last_command(0u).mode == CORD_ACT_MODE_DISABLE);
    }
}

void test_axis_trips_and_five_step_recovery() {
    run_axis_trip_case("torque", 0.0, 0.0, 80.0, 28u);
    run_axis_trip_case("vel", 0.0, 12.0, 0.0, 18u);
    run_axis_trip_case("pos", 1.4, 0.5, 5.0, 12u);
    run_axis_trip_case("drift", 1.02, 0.0, 0.0, 30u);

    LoopFixture fix;
    const RdtSpec spec = single_axis_spec();
    CHECK(fix.init("recover", spec));
    tick_until_disabled_confirmed(fix.loop, fix.fake);
    CmdChannel writer;
    CHECK(writer.open_writer("main", 1u));
    uint32_t req_counter = 0u;
    CHECK(enable_holding(fix.loop, fix.fake, req_counter));
    CHECK(enable_run(fix.loop, fix.fake, req_counter));
    CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.0));
    const uint32_t epoch_before = fix.loop.snapshot_status().active_epoch;
    fix.backend->set_feedback_override(0u, true, 0.0, 0.0, 80.0);
    for (uint32_t i = 0u; i < 26u; ++i) {
        CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.0));
        if (fix.loop.snapshot_status().fsm_state == CORD_FSM_FAULT) {
            break;
        }
    }
    CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_FAULT);
    fix.backend->set_feedback_override(0u, false, 0.0, 0.0, 0.0);
    for (uint32_t i = 0u; i < 8u; ++i) {
        step_tick(fix.loop, fix.fake);
        if (fix.loop.snapshot_status().sub_state ==
            static_cast<uint32_t>(core::FsmSubState::kFaultConfirmed)) {
            break;
        }
    }
    CHECK(fix.loop.snapshot_status().sub_state == static_cast<uint32_t>(core::FsmSubState::kFaultConfirmed));
    CtrlRequest clear_req;
    clear_req.request_id = ++req_counter;
    clear_req.op = static_cast<uint32_t>(CtrlOp::kFaultClear);
    CtrlReply reply;
    CHECK(queue_request(fix.loop, fix.fake, clear_req, reply));
    CHECK(reply.status == CORD_OK);
    step_tick(fix.loop, fix.fake);
    step_tick(fix.loop, fix.fake);
    CHECK(queue_state_and_wait(fix.loop, fix.fake, CORD_FSM_HOLDING, reply, ++req_counter));
    CHECK(reply.status == CORD_OK);
    CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_HOLDING);
    double max_tau_abs = 0.0;
    for (uint32_t i = 0u; i < 4u; ++i) {
        step_tick(fix.loop, fix.fake);
        const cord_hal_mech_cmd_t cmd = fix.backend->last_command(0u);
        if (std::fabs(cmd.tau_ff) > max_tau_abs) {
            max_tau_abs = std::fabs(cmd.tau_ff);
        }
        CHECK(cmd.mode == CORD_ACT_MODE_HOLD || cmd.mode == CORD_ACT_MODE_DISABLE);
    }
    CHECK(max_tau_abs <= 30.0 + 1e-9);
    CHECK(fix.loop.snapshot_status().sub_state == static_cast<uint32_t>(core::FsmSubState::kHoldingReady));
    CHECK(enable_run(fix.loop, fix.fake, req_counter));
    CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.0));
    CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_RUN);
    CHECK(fix.loop.snapshot_status().active_epoch > epoch_before);
}

void test_valid_flag_hold_current_and_timeout_hold() {
    LoopFixture fix;
    const RdtSpec spec = single_axis_spec("hold", 30u);
    CHECK(fix.init("validhold", spec));
    tick_until_disabled_confirmed(fix.loop, fix.fake);
    CmdChannel writer;
    CHECK(writer.open_writer("main", 1u));
    uint32_t req_counter = 0u;
    CHECK(enable_holding(fix.loop, fix.fake, req_counter));
    CHECK(enable_run(fix.loop, fix.fake, req_counter));
    CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.2, CORD_JCMD_F_VALID,
                            CORD_ACT_MODE_CSP));
    CHECK(std::fabs(fix.backend->last_command(0u).q_des - 0.2) < 1e-9);
    CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, -1.5, 0u, CORD_ACT_MODE_CSP, 2.0,
                            7.0));
    CHECK(fix.backend->last_command(0u).mode == CORD_ACT_MODE_CSP);
    CHECK(std::fabs(fix.backend->last_command(0u).q_des - 0.2) < 1e-9);
    CHECK(std::fabs(fix.backend->last_command(0u).dq_des) < 1e-9);
    CHECK(std::fabs(fix.backend->last_command(0u).tau_ff) < 1e-9);
    CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.0, 0u, CORD_ACT_MODE_CSV, 2.0,
                            0.0));
    CHECK(fix.backend->last_command(0u).mode == CORD_ACT_MODE_CSV);
    CHECK(std::fabs(fix.backend->last_command(0u).dq_des) < 1e-9);
    const double q_now = fix.loop.axis_position_joint(0u);
    CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.9,
                            CORD_JCMD_F_VALID | CORD_JCMD_F_HOLD_CURRENT, CORD_ACT_MODE_CSP));
    CHECK(std::fabs(fix.backend->last_command(0u).q_des - q_now) < 1e-6);
    CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, -0.8,
                            CORD_JCMD_F_VALID | CORD_JCMD_F_HOLD_CURRENT, CORD_ACT_MODE_CSP));
    CHECK(std::fabs(fix.backend->last_command(0u).q_des - q_now) < 1e-6);
    CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.3, CORD_JCMD_F_VALID,
                            CORD_ACT_MODE_CSP));
    CHECK(std::fabs(fix.backend->last_command(0u).q_des - 0.3) < 1e-9);

    for (uint32_t i = 0u; i < 35u; ++i) {
        step_tick(fix.loop, fix.fake);
    }
    CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_RUN);
    CHECK(fix.backend->last_command(0u).mode == CORD_ACT_MODE_HOLD);
    CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.25, CORD_JCMD_F_VALID,
                            CORD_ACT_MODE_CSP));
    CHECK(fix.backend->last_command(0u).mode == CORD_ACT_MODE_CSP);
}

void test_session_epoch_and_writer_switch() {
    LoopFixture fix;
    const RdtSpec spec = single_axis_spec();
    CHECK(fix.init("session", spec));
    tick_until_disabled_confirmed(fix.loop, fix.fake);
    CmdChannel writer;
    CHECK(writer.open_writer("main", 1u));
    uint32_t req_counter = 0u;
    CHECK(enable_holding(fix.loop, fix.fake, req_counter));
    CHECK(enable_run(fix.loop, fix.fake, req_counter));
    CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.2));
    fix.fake.now_ns += 1000000ULL;
    cord_joint_cmd_t bad = make_cmd(0u, fix.domain_session + 1u, fix.loop.snapshot_status().active_epoch,
                                    CORD_ACT_MODE_CSP, 0.9);
    CHECK(writer.write(&bad, 1u, fix.fake.now_ns) == CORD_OK);
    CHECK(fix.loop.step_once() == CORD_OK);
    CHECK(std::fabs(fix.backend->last_command(0u).q_des - 0.2) < 1e-9);
    fix.fake.now_ns += 1000000ULL;
    bad = make_cmd(0u, fix.domain_session, fix.loop.snapshot_status().active_epoch + 7u, CORD_ACT_MODE_CSP,
                   0.8);
    CHECK(writer.write(&bad, 1u, fix.fake.now_ns) == CORD_OK);
    CHECK(fix.loop.step_once() == CORD_OK);
    CHECK(std::fabs(fix.backend->last_command(0u).q_des - 0.2) < 1e-9);
    CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.3));
    CHECK(std::fabs(fix.backend->last_command(0u).q_des - 0.3) < 1e-9);

    writer.close();
    CHECK(writer.open_writer("main", 1u));
    CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.7));
    CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_HOLDING);
    CHECK(fix.backend->last_command(0u).mode == CORD_ACT_MODE_HOLD);
    CtrlReply reply;
    CHECK(queue_state_and_wait(fix.loop, fix.fake, CORD_FSM_RUN, reply, ++req_counter));
    CHECK(reply.status == CORD_OK);
    CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.4));
    CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_RUN);
    CHECK(std::fabs(fix.backend->last_command(0u).q_des - 0.4) < 1e-9);

    writer.close();
    CHECK(writer.open_writer("main", 1u));
    CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.6,
                            CORD_JCMD_F_VALID | CORD_JCMD_F_HOLD_CURRENT, CORD_ACT_MODE_CSP));
    CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_RUN);
    CHECK(fix.backend->last_command(0u).mode == CORD_ACT_MODE_CSP);
    CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.5));
    CHECK(std::fabs(fix.backend->last_command(0u).q_des - 0.5) < 1e-9);
}

void test_calibration_corruption_permanent_lock() {
    TestEnv env;
    CHECK(env.setup("calcorrupt"));
    RdtSpec spec = single_axis_spec();
    spec.allow_missing_or_zero = true;
    LoadedRdt rdt;
    LoadedCalibration calib;
    std::string error;
    CHECK(load_env_rdt(env, spec, rdt, calib, &error));
    std::vector<CalibrationEntry> entries;
    CalibrationEntry entry;
    entry.name = "axis0";
    entry.joint_type = "revolute";
    entry.zero_offset = 0.123;
    entries.push_back(entry);
    uint32_t crc = 0u;
    CHECK(write_calibration_atomic(env.calib_path, kRobotModel, kCalHash, entries, &crc, &error) == CORD_OK);
    CalibrationEntry factory_entry = entry;
    factory_entry.zero_offset = 0.5;
    std::vector<CalibrationEntry> factory_entries{factory_entry};
    CHECK(write_calibration_atomic(env.factory_path, kRobotModel, kCalHash, factory_entries, &crc, &error) ==
          CORD_OK);
    std::string text = read_text_file(env.calib_path);
    const std::size_t pos = text.find("0.123");
    CHECK(pos != std::string::npos);
    text.replace(pos, 5u, "0.124");
    write_text_file(env.calib_path, text);
    LoadedCalibration broken;
    CHECK(load_calibration(rdt.calibration, rdt.robot_model, rdt.hashes.calibration_hash, broken, &error) ==
          CORD_OK);
    CHECK(broken.corrupt_locked);
    CHECK(!broken.loaded);
    CHECK(!broken.used_factory_backup);
    CHECK(std::fabs(broken.zero_for("axis0")) < 1e-12);
    LoopFixture fix;
    fix.env = env;
    fix.rdt = rdt;
    fix.calib = broken;
    CHECK(fix.init_with_loaded("main", kSessionMain));
    tick_until_disabled_confirmed(fix.loop, fix.fake);
    DomainStatus status = fix.loop.snapshot_status();
    CHECK(status.fsm_state == CORD_FSM_DISABLED);
    CHECK(status.calib_locked != 0u);
    CHECK(std::fabs(fix.loop.axis_zero_offset(0u)) < 1e-12);
    CtrlReply reply;
    uint32_t req_counter = 10u;
    CHECK(queue_state_and_wait(fix.loop, fix.fake, CORD_FSM_HOLDING, reply, ++req_counter));
    CHECK(reply.status != CORD_OK);
    CHECK(reply.reason == static_cast<uint32_t>(CtrlReason::kStateRejected));
    CHECK(queue_state_and_wait(fix.loop, fix.fake, CORD_FSM_RUN, reply, ++req_counter));
    CHECK(reply.status != CORD_OK);
    step_n(fix.loop, fix.fake, 3u);
    status = fix.loop.snapshot_status();
    CHECK(status.fsm_state == CORD_FSM_DISABLED);
    CHECK(fix.backend->last_command(0u).mode == CORD_ACT_MODE_DISABLE);

    entries[0].zero_offset = 0.2;
    CHECK(write_calibration_atomic(env.calib_path, kRobotModel, "bad_hash", entries, &crc, &error) ==
          CORD_OK);
    LoadedCalibration mismatch;
    CHECK(load_calibration(rdt.calibration, rdt.robot_model, rdt.hashes.calibration_hash, mismatch, &error) ==
          CORD_OK);
    CHECK(mismatch.corrupt_locked);
}

void test_two_phase_calibration_and_parallel_reject() {
    TestEnv env;
    CHECK(env.setup("calwrite"));
    RdtSpec spec = single_axis_spec();
    LoadedRdt rdt;
    LoadedCalibration calib;
    std::string error;
    CHECK(load_env_rdt(env, spec, rdt, calib, &error));
    std::vector<CalibrationEntry> entries;
    CalibrationEntry entry;
    entry.name = "axis0";
    entry.joint_type = "revolute";
    entry.zero_offset = 0.0;
    entries.push_back(entry);
    uint32_t crc = 0u;
    CHECK(write_calibration_atomic(env.calib_path, kRobotModel, kCalHash, entries, &crc, &error) == CORD_OK);
    CHECK(load_calibration(rdt.calibration, rdt.robot_model, rdt.hashes.calibration_hash, calib, &error) ==
          CORD_OK);
    CHECK(calib.loaded);
    LoopFixture fix;
    fix.env = env;
    fix.rdt = rdt;
    fix.calib = calib;
    CHECK(fix.init_with_loaded("main", kSessionMain));
    tick_until_disabled_confirmed(fix.loop, fix.fake);
    fix.backend->set_feedback_override(0u, true, 0.25, 0.0, 0.0);
    step_tick(fix.loop, fix.fake);
    CHECK(std::fabs(fix.loop.axis_position_joint(0u) - 0.25) < 1e-9);
    CtrlRequest prep;
    prep.request_id = 101u;
    prep.op = static_cast<uint32_t>(CtrlOp::kCalPrepare);
    prep.arg_u32 = 0u;
    prep.aux_u32 = kCalFlagZeroCurrent;
    CtrlReply reply;
    CHECK(queue_request(fix.loop, fix.fake, prep, reply, 1u));
    CHECK(reply.status == CORD_OK);
    CHECK(std::fabs(reply.value_f64 - 0.25) < 1e-9);
    CHECK(queue_state_and_wait(fix.loop, fix.fake, CORD_FSM_HOLDING, reply, 202u));
    CHECK(reply.status != CORD_OK);
    CHECK(reply.reason == static_cast<uint32_t>(CtrlReason::kBusy));
    entries[0].zero_offset = 0.25;
    CHECK(write_calibration_atomic(env.calib_path, kRobotModel, kCalHash, entries, &crc, &error) == CORD_OK);
    CHECK(file_exists(env.calib_path + ".bak"));
    LoadedCalibration reloaded;
    CHECK(load_calibration(rdt.calibration, rdt.robot_model, rdt.hashes.calibration_hash, reloaded, &error) ==
          CORD_OK);
    CHECK(reloaded.loaded && !reloaded.corrupt_locked);
    CHECK(std::fabs(reloaded.zero_for("axis0") - 0.25) < 1e-9);
    CtrlRequest commit;
    commit.request_id = 303u;
    commit.op = static_cast<uint32_t>(CtrlOp::kCalCommit);
    CHECK(queue_request(fix.loop, fix.fake, commit, reply, 1u));
    CHECK(reply.status == CORD_OK);
    CHECK(std::fabs(fix.loop.axis_zero_offset(0u) - 0.25) < 1e-9);
    step_tick(fix.loop, fix.fake);
    CHECK(std::fabs(fix.loop.axis_position_joint(0u)) < 1e-9);

    fix.loop.shutdown();
    mock_backend_destroy(fix.backend);
    fix.backend = nullptr;
    LoopFixture reboot;
    reboot.env = env;
    reboot.rdt = rdt;
    reboot.calib = reloaded;
    CHECK(reboot.init_with_loaded("main", kSessionMain));
    tick_until_disabled_confirmed(reboot.loop, reboot.fake);
    reboot.backend->set_feedback_override(0u, true, 0.25, 0.0, 0.0);
    step_tick(reboot.loop, reboot.fake);
    CHECK(std::fabs(reboot.loop.axis_zero_offset(0u) - 0.25) < 1e-9);
    CHECK(std::fabs(reboot.loop.axis_position_joint(0u)) < 1e-9);

    TestEnv env2;
    CHECK(env2.setup("parallel"));
    RdtSpec pspec;
    DomainSpec pdom;
    pdom.name = "main";
    pdom.id = 0u;
    pdom.fault_scope = "global";
    pspec.domains.push_back(pdom);
    DeviceSpec d0;
    d0.name = "ankle_m0";
    d0.domain = "main";
    d0.bus = "main_bus";
    pspec.devices.push_back(d0);
    DeviceSpec d1 = d0;
    d1.name = "ankle_m1";
    pspec.devices.push_back(d1);
    TransformSpec tf;
    tf.name = "left_ankle";
    tf.kind = "parallel_ankle_2dof";
    tf.side = "left";
    tf.inputs.push_back({"ankle_m0", 1});
    tf.inputs.push_back({"ankle_m1", 1});
    tf.output_types = {"revolute", "revolute"};
    tf.output_limits.push_back({-0.85, 0.65});
    tf.output_limits.push_back({-0.35, 0.35});
    pspec.transforms.push_back(tf);
    GroupSpec pgroup;
    pgroup.name = "main";
    pgroup.domain = "main";
    pgroup.fault_scope = "global";
    SlotSpec s0;
    s0.slot = 0u;
    s0.joint_name = "left_ankle_pitch";
    s0.source = "transform";
    s0.ref = "left_ankle";
    s0.output_index = 0;
    s0.has_pos_limit = true;
    s0.pos_min = -0.85;
    s0.pos_max = 0.65;
    SlotSpec s1 = s0;
    s1.slot = 1u;
    s1.joint_name = "left_ankle_roll";
    s1.output_index = 1;
    s1.pos_min = -0.35;
    s1.pos_max = 0.35;
    pgroup.slots.push_back(s0);
    pgroup.slots.push_back(s1);
    pspec.groups.push_back(pgroup);
    LoopFixture pfix;
    CHECK(pfix.init("parallel", pspec));
    tick_until_disabled_confirmed(pfix.loop, pfix.fake);
    pfix.backend->set_feedback_override(0u, true, 0.1, 0.0, 0.0);
    pfix.backend->set_feedback_override(1u, true, 0.05, 0.0, 0.0);
    step_tick(pfix.loop, pfix.fake);
    CHECK(pfix.loop.transform_count() == 1u);
    CtrlRequest pbad;
    pbad.request_id = 11u;
    pbad.op = static_cast<uint32_t>(CtrlOp::kCalPrepare);
    pbad.arg_u32 = 0u;
    pbad.aux_u32 = kCalFlagZeroCurrent;
    CtrlReply preply;
    CHECK(queue_request(pfix.loop, pfix.fake, pbad, preply, 1u));
    CHECK(preply.status != CORD_OK);
    CHECK(!file_exists(env2.calib_path));
    CtrlRequest pwhole = pbad;
    pwhole.request_id = 12u;
    pwhole.aux_u32 = kCalFlagZeroCurrent | kCalFlagWholeTransform;
    CHECK(queue_request(pfix.loop, pfix.fake, pwhole, preply, 1u));
    CHECK(preply.status == CORD_OK);
    CHECK(preply.value_count == 2u);
    CtrlRequest pabort;
    pabort.request_id = 13u;
    pabort.op = static_cast<uint32_t>(CtrlOp::kCalAbort);
    CHECK(queue_request(pfix.loop, pfix.fake, pabort, preply, 1u));
    CHECK(preply.status == CORD_OK);
    CtrlRequest mode_req;
    mode_req.request_id = 14u;
    mode_req.op = static_cast<uint32_t>(CtrlOp::kMechModeSet);
    mode_req.arg_u32 = 0u;
    mode_req.aux_u32 = 1u;
    CHECK(queue_request(pfix.loop, pfix.fake, mode_req, preply, 1u));
    CHECK(preply.status == CORD_OK);
}

void test_slot0_emergency_during_slow_request() {
    LoopFixture fix;
    const RdtSpec spec = single_axis_spec();
    CHECK(fix.init("slot0", spec));
    std::atomic<bool> master_run{true};
    std::thread master_thread([&]() {
        while (master_run.load(std::memory_order_acquire)) {
            step_tick(fix.loop, fix.fake);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });
    for (uint32_t i = 0u; i < 500u; ++i) {
        if (fix.loop.snapshot_status().sub_state ==
            static_cast<uint32_t>(core::FsmSubState::kDisabledConfirmed)) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    CHECK(fix.loop.snapshot_status().sub_state ==
          static_cast<uint32_t>(core::FsmSubState::kDisabledConfirmed));

    ControlServiceHost host;
    ControlServiceHost::Config hcfg;
    hcfg.service_name = "cord/sys/control/rpc";
    hcfg.domain_name = "main";
    hcfg.producer = "hal_main";
    hcfg.global_session_id = kGlobalSession;
    hcfg.domain_session_id = fix.domain_session;
    hcfg.rdt = fix.rdt;
    hcfg.calibration = fix.calib;
    hcfg.master = &fix.loop;
    std::string error;
    CHECK(host.init(hcfg, &error) == CORD_OK);
    host.set_test_slow_op_delay_ms(250u);
    CHECK(host.start() == CORD_OK);

    cord_svc_t normal_client{};
    CHECK(cord_svc_open(&normal_client, "cord/sys/control/rpc", nullptr) == CORD_OK);
    const std::string slow_req =
        "{\"op\":\"calibrate\",\"domain\":\"main\",\"request_id\":\"slow-cal-1\","
        "\"target_hal_session_id\":" +
        std::to_string(fix.domain_session) + ",\"axis\":0}";
    std::string slow_resp;
    int32_t slow_rc = CORD_ERR_TIMEOUT;
    std::thread slow_thread([&]() {
        char buf[4096];
        uint32_t out_len = 0u;
        slow_rc = cord_svc_call(&normal_client, slow_req.data(), static_cast<uint32_t>(slow_req.size()), buf,
                                sizeof(buf), &out_len, 3000u);
        if (out_len > 0u) {
            slow_resp.assign(buf, out_len);
        }
    });
    bool worker_seen = false;
    for (uint32_t i = 0u; i < 1500u; ++i) {
        if (host.test_slow_worker_active()) {
            worker_seen = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    CHECK(worker_seen);

    cord_svc_t em_client{};
    cord_svc_opts_t em_opts = CORD_SVC_OPTS_INIT;
    em_opts.flags = CORD_SVC_F_EMERGENCY_SLOT;
    CHECK(cord_svc_open(&em_client, "cord/sys/control/rpc", &em_opts) == CORD_OK);
    const std::string em_req =
        "{\"op\":\"state_set\",\"state\":\"estop\",\"domain\":\"main\",\"request_id\":\"em-1\","
        "\"target_hal_session_id\":0}";
    char em_buf[4096];
    uint32_t em_len = 0u;
    const auto t0 = std::chrono::steady_clock::now();
    const int32_t em_rc = cord_svc_call(&em_client, em_req.data(), static_cast<uint32_t>(em_req.size()),
                                        em_buf, sizeof(em_buf), &em_len, 1000u);
    const auto t1 = std::chrono::steady_clock::now();
    const int64_t elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count();
    CHECK(em_rc == CORD_OK);
    const std::string em_resp(em_buf, em_len);
    CHECK(em_resp.find("\"accepted\":true") != std::string::npos);
    CHECK(em_resp.find("\"reason_code\":\"ok\"") != std::string::npos);
    CHECK(elapsed_us < 50000);
    CHECK(host.test_slow_worker_active());
    bool reached_estop = false;
    for (uint32_t i = 0u; i < 500u; ++i) {
        if (fix.loop.snapshot_status().fsm_state == CORD_FSM_ESTOP) {
            reached_estop = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    CHECK(reached_estop);
    slow_thread.join();
    master_run.store(false, std::memory_order_release);
    master_thread.join();
    CHECK(fix.backend->last_command(0u).mode == CORD_ACT_MODE_DISABLE);
    host.stop();
    cord_svc_close(&normal_client);
    cord_svc_close(&em_client);
    (void)slow_rc;
    (void)slow_resp;
}

void test_multi_domain_isolation_and_estop_cascade() {
    TestEnv env;
    CHECK(env.setup("multidomain"));
    RdtSpec spec;
    DomainSpec lower_dom;
    lower_dom.name = "lower";
    lower_dom.id = 0u;
    lower_dom.fault_scope = "global";
    DomainSpec upper_dom;
    upper_dom.name = "upper";
    upper_dom.id = 1u;
    upper_dom.fault_scope = "local";
    upper_dom.cascade_from.push_back("lower");
    spec.domains.push_back(lower_dom);
    spec.domains.push_back(upper_dom);
    spec.active_mask = 3u;
    spec.global_mask = 1u;
    DeviceSpec lower_dev;
    lower_dev.name = "lower_m";
    lower_dev.domain = "lower";
    lower_dev.bus = "lower_bus";
    DeviceSpec upper_dev;
    upper_dev.name = "upper_m";
    upper_dev.domain = "upper";
    upper_dev.bus = "upper_bus";
    spec.devices.push_back(lower_dev);
    spec.devices.push_back(upper_dev);
    GroupSpec lower_group;
    lower_group.name = "lower";
    lower_group.domain = "lower";
    lower_group.fault_scope = "global";
    lower_group.cmd_timeout_ms = 100u;
    SlotSpec lower_slot;
    lower_slot.joint_name = "lower_joint";
    lower_slot.ref = "lower_m";
    lower_slot.effort_limit = 30.0;
    lower_slot.vel_limit = 5.0;
    lower_group.slots.push_back(lower_slot);
    GroupSpec upper_group = lower_group;
    upper_group.name = "upper";
    upper_group.domain = "upper";
    upper_group.fault_scope = "local";
    upper_group.slots[0].joint_name = "upper_joint";
    upper_group.slots[0].ref = "upper_m";
    spec.groups.push_back(lower_group);
    spec.groups.push_back(upper_group);
    write_text_file(env.rdt_path, make_rdt_json(spec, env));
    LoadedRdt rdt;
    std::string error;
    CHECK(load_resolved_rdt(env.rdt_path, rdt, &error) == CORD_OK);
    LoadedCalibration calib;
    CHECK(load_calibration(rdt.calibration, rdt.robot_model, rdt.hashes.calibration_hash, calib, &error) ==
          CORD_OK);

    FakeClock fake;
    cord_clock_t clock = make_fake_clock(&fake);
    MockBackendConfig lcfg;
    MockBackendConfig ucfg;
    CHECK(fill_mock_config_from_rdt(rdt, calib, "lower", &clock, lcfg, &error) == CORD_OK);
    CHECK(fill_mock_config_from_rdt(rdt, calib, "upper", &clock, ucfg, &error) == CORD_OK);
    lcfg.initial_session_id = kSessionMain;
    ucfg.initial_session_id = kSessionUpper;
    MockBackend* lower_backend = mock_backend_create(lcfg, &error);
    MockBackend* upper_backend = mock_backend_create(ucfg, &error);
    CHECK(lower_backend != nullptr && upper_backend != nullptr);
    MasterLoop lower;
    MasterLoop upper;
    MasterLoopConfig lloop;
    lloop.rdt = &rdt;
    lloop.calibration = &calib;
    lloop.domain_name = "lower";
    lloop.global_session_id = kGlobalSession;
    lloop.domain_session_id = kSessionMain;
    lloop.clock = &clock;
    lloop.backend_ops = mock_backend_ops();
    lloop.backend_ctx = lower_backend;
    MasterLoopConfig uloop = lloop;
    uloop.domain_name = "upper";
    uloop.domain_session_id = kSessionUpper;
    uloop.backend_ctx = upper_backend;
    CHECK(lower.init(lloop, &error) == CORD_OK);
    CHECK(upper.init(uloop, &error) == CORD_OK);

    auto step_both = [&]() {
        fake.now_ns += 1000000ULL;
        (void)lower.step_once();
        (void)upper.step_once();
    };
    for (uint32_t i = 0u; i < 12u; ++i) {
        step_both();
        if (lower.snapshot_status().sub_state ==
                static_cast<uint32_t>(core::FsmSubState::kDisabledConfirmed) &&
            upper.snapshot_status().sub_state ==
                static_cast<uint32_t>(core::FsmSubState::kDisabledConfirmed)) {
            break;
        }
    }
    CtrlRequest lreq;
    lreq.request_id = 1u;
    lreq.op = static_cast<uint32_t>(CtrlOp::kStateSet);
    lreq.arg_u32 = CORD_FSM_HOLDING;
    CtrlRequest ureq = lreq;
    ureq.request_id = 2u;
    CHECK(lower.submit_ctrl(lreq));
    CHECK(upper.submit_ctrl(ureq));
    for (uint32_t i = 0u; i < 6u; ++i) {
        step_both();
    }
    CHECK(lower.snapshot_status().fsm_state == CORD_FSM_HOLDING);
    CHECK(upper.snapshot_status().fsm_state == CORD_FSM_HOLDING);
    CHECK(lower.snapshot_status().sub_state == static_cast<uint32_t>(core::FsmSubState::kHoldingReady));
    CHECK(upper.snapshot_status().sub_state == static_cast<uint32_t>(core::FsmSubState::kHoldingReady));
    CmdChannel lower_writer;
    CmdChannel upper_writer;
    CHECK(lower_writer.open_writer("lower", 1u));
    CHECK(upper_writer.open_writer("upper", 1u));
    lreq.request_id = 3u;
    lreq.arg_u32 = CORD_FSM_RUN;
    ureq.request_id = 4u;
    ureq.arg_u32 = CORD_FSM_RUN;
    CHECK(lower.submit_ctrl(lreq));
    CHECK(upper.submit_ctrl(ureq));
    auto step_both_cmds = [&](double lower_q, double upper_q) {
        fake.now_ns += 1000000ULL;
        const uint32_t lepoch = lower.snapshot_status().active_epoch;
        const uint32_t uepoch = upper.snapshot_status().active_epoch;
        cord_joint_cmd_t lcmd = make_cmd(0u, kSessionMain, lepoch, CORD_ACT_MODE_CSP, lower_q);
        cord_joint_cmd_t ucmd = make_cmd(0u, kSessionUpper, uepoch, CORD_ACT_MODE_CSP, upper_q);
        CHECK(lower_writer.write(&lcmd, 1u, fake.now_ns) == CORD_OK);
        CHECK(upper_writer.write(&ucmd, 1u, fake.now_ns) == CORD_OK);
        (void)lower.step_once();
        (void)upper.step_once();
    };
    step_both_cmds(0.0, 0.0);
    CHECK(lower.snapshot_status().fsm_state == CORD_FSM_RUN);
    CHECK(upper.snapshot_status().fsm_state == CORD_FSM_RUN);

    /* upper 局部故障不连坐 lower 承重运行 */
    upper_backend->set_feedback_override(0u, true, 0.0, 0.0, 80.0);
    for (uint32_t i = 0u; i < 26u; ++i) {
        step_both_cmds(0.0, 0.0);
        if ((upper.snapshot_status().group_fault_mask & 1u) != 0u) {
            break;
        }
    }
    const DomainStatus lower_status = lower.snapshot_status();
    const DomainStatus upper_status = upper.snapshot_status();
    CHECK((upper_status.group_fault_mask & 1u) != 0u);
    CHECK((lower_status.group_fault_mask & 1u) == 0u);
    CHECK(lower_status.fsm_state == CORD_FSM_RUN);
    CHECK(lower_status.fault_code == CORD_FAULT_NONE);
    CHECK(lower_backend->last_command(0u).mode == CORD_ACT_MODE_CSP);
    CHECK(upper_backend->last_command(0u).mode == CORD_ACT_MODE_DISABLE);
    CHECK((upper_status.fault_summary_bits & 1u) != 0u);

    /* lower 急停 1 拍联锁 upper */
    upper_backend->set_feedback_override(0u, false, 0.0, 0.0, 0.0);
    lower_backend->set_hw_estop(true);
    step_both_cmds(0.0, 0.0);
    CHECK(lower.snapshot_status().fsm_state == CORD_FSM_ESTOP);
    CHECK(upper.snapshot_status().fsm_state == CORD_FSM_ESTOP);

    lower.shutdown();
    upper.shutdown();
    mock_backend_destroy(lower_backend);
    mock_backend_destroy(upper_backend);
}

void test_quiescent_teardown_and_dead_bus() {
    LoopFixture fix;
    const RdtSpec spec = single_axis_spec();
    CHECK(fix.init("teardown", spec));
    tick_until_disabled_confirmed(fix.loop, fix.fake);
    CmdChannel writer;
    CHECK(writer.open_writer("main", 1u));
    uint32_t req_counter = 0u;
    CHECK(enable_holding(fix.loop, fix.fake, req_counter));
    CHECK(enable_run(fix.loop, fix.fake, req_counter));
    CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.0));
    const uint32_t epoch_before = fix.loop.snapshot_status().active_epoch;
    const uint32_t seq_before = fix.backend->receipt(0u).tx_disable_seq;
    writer.close();
    CHECK(fix.loop.quiescent_teardown() == CORD_OK);
    CHECK(fix.loop.torn_down());
    CHECK(!fix.backend->is_started());
    CHECK(fix.backend->receipt(0u).actual_sent_mode == CORD_ACT_MODE_DISABLE);
    CHECK(fix.backend->receipt(0u).tx_disable_seq >= seq_before + 2u);
    CHECK(fix.backend->quiesce_count(0u) >= 1u);
    cord_safety_t page{};
    CHECK(cord_safety_open(&page, "cord/sys/safety/state", nullptr) == CORD_OK);
    cord_safety_snapshot_t snap{};
    snap.struct_size = static_cast<uint32_t>(sizeof(snap));
    CHECK(cord_safety_read(&page, &snap) == CORD_OK);
    CHECK(snap.domains[0].active_epoch > epoch_before);
    CHECK((snap.domains[0].domain_flags & CORD_DOM_F_CMD_INHIBIT) != 0u);
    cord_safety_close(&page);

    LoopFixture dead_fix;
    CHECK(dead_fix.init("deadbus", single_axis_spec()));
    tick_until_disabled_confirmed(dead_fix.loop, dead_fix.fake);
    dead_fix.backend->set_bus_dead(0u, true);
    dead_fix.loop.request_fast_estop();
    step_tick(dead_fix.loop, dead_fix.fake);
    CHECK(dead_fix.loop.snapshot_status().fsm_state == CORD_FSM_ESTOP);
    CHECK(dead_fix.backend->quiesce_count(0u) == 0u);
    const auto t0 = std::chrono::steady_clock::now();
    CHECK(dead_fix.loop.quiescent_teardown() == CORD_OK);
    const auto t1 = std::chrono::steady_clock::now();
    const int64_t elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();
    CHECK(elapsed_ms < 2000);
    CHECK(dead_fix.loop.torn_down());
    CHECK(!dead_fix.backend->is_started());
}

void append_u16(std::vector<uint8_t>& out, uint16_t v) {
    out.push_back(static_cast<uint8_t>(v & 0xFFu));
    out.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
}

void append_u32(std::vector<uint8_t>& out, uint32_t v) {
    for (uint32_t i = 0u; i < 4u; ++i) {
        out.push_back(static_cast<uint8_t>((v >> (8u * i)) & 0xFFu));
    }
}

void append_u64(std::vector<uint8_t>& out, uint64_t v) {
    for (uint32_t i = 0u; i < 8u; ++i) {
        out.push_back(static_cast<uint8_t>((v >> (8u * i)) & 0xFFu));
    }
}

void append_string(std::vector<uint8_t>& out, const std::string& s) {
    append_u32(out, static_cast<uint32_t>(s.size()));
    out.insert(out.end(), s.begin(), s.end());
}

void append_record(std::vector<uint8_t>& file, uint8_t opcode, const std::vector<uint8_t>& content) {
    file.push_back(opcode);
    append_u64(file, static_cast<uint64_t>(content.size()));
    file.insert(file.end(), content.begin(), content.end());
}

void append_mcap_schema(std::vector<uint8_t>& file, uint16_t id, const std::string& name,
                        const std::string& encoding) {
    std::vector<uint8_t> content;
    append_u16(content, id);
    append_string(content, name);
    append_string(content, encoding);
    append_u32(content, 0u);
    append_record(file, 0x03u, content);
}

void append_mcap_channel(std::vector<uint8_t>& file, uint16_t id, uint16_t schema_id,
                         const std::string& topic, const std::string& encoding) {
    std::vector<uint8_t> content;
    append_u16(content, id);
    append_u16(content, schema_id);
    append_string(content, topic);
    append_string(content, encoding);
    append_u32(content, 0u);
    append_record(file, 0x04u, content);
}

void append_mcap_message(std::vector<uint8_t>& file, uint16_t channel_id, uint32_t seq, uint64_t log_time,
                         const void* payload, uint32_t payload_bytes) {
    std::vector<uint8_t> content;
    append_u16(content, channel_id);
    append_u32(content, seq);
    append_u64(content, log_time);
    append_u64(content, log_time);
    const uint8_t* ptr = static_cast<const uint8_t*>(payload);
    content.insert(content.end(), ptr, ptr + payload_bytes);
    append_record(file, 0x05u, content);
}

std::vector<uint8_t> build_replay_mcap(const cord_joint_cmd_t& original_cmd) {
    static const uint8_t kMagic[8] = {0x89u, 0x4Du, 0x43u, 0x41u, 0x50u, 0x30u, 0x0Du, 0x0Au};
    std::vector<uint8_t> file;
    file.insert(file.end(), kMagic, kMagic + 8u);
    {
        std::vector<uint8_t> header;
        append_string(header, "cord_test");
        append_string(header, "test");
        append_record(file, 0x01u, header);
    }
    append_mcap_schema(file, 1u, "cord_joint_cmd_t", "application/x-cord-pod");
    append_mcap_schema(file, 2u, "cord_joint_state_t", "application/x-cord-pod");
    append_mcap_channel(file, 1u, 1u, "cord/actuator/main/cmd", "application/x-cord-pod");
    append_mcap_channel(file, 2u, 2u, "cord/actuator/main/state", "application/x-cord-pod");
    {
        cord_joint_state_t neutral;
        std::memset(&neutral, 0, sizeof(neutral));
        neutral.joint_id = 0u;
        neutral.mode_actual = CORD_ACT_MODE_DISABLE;
        neutral.state_flags = CORD_JSTATE_F_ONLINE;
        append_mcap_message(file, 2u, 1u, 0ULL, &neutral, static_cast<uint32_t>(sizeof(neutral)));
    }
    append_mcap_message(file, 1u, 2u, 4000000ULL, &original_cmd, static_cast<uint32_t>(sizeof(original_cmd)));
    for (uint32_t i = 0u; i < 25u; ++i) {
        cord_joint_state_t st;
        std::memset(&st, 0, sizeof(st));
        st.stamp_mono_ns = 0u;
        st.q = 3.0;
        st.dq = 1.0;
        st.ddq = 0.0;
        st.tau = 10.0;
        st.update_seq = i + 1u;
        st.hal_session_id = 0xDEAD1111u;
        st.control_epoch = 0xCAFE2222u;
        st.joint_id = 0u;
        st.state_flags = CORD_JSTATE_F_ONLINE | CORD_JSTATE_F_ENABLED;
        st.mode_actual = CORD_ACT_MODE_CSP;
        st.status_word = 0x0027u;
        st.fault_code = 0u;
        st.vendor_error = 0u;
        const uint64_t log_time = 12000000ULL + static_cast<uint64_t>(i) * 1000000ULL;
        append_mcap_message(file, 2u, i + 2u, log_time, &st, static_cast<uint32_t>(sizeof(st)));
    }
    file.insert(file.end(), kMagic, kMagic + 8u);
    return file;
}

void append_mcap_chunk(std::vector<uint8_t>& file, const std::vector<uint8_t>& inner) {
    std::vector<uint8_t> content;
    append_u64(content, 0ULL);
    append_u64(content, 100000000ULL);
    append_u64(content, static_cast<uint64_t>(inner.size()));
    append_u32(content, 0u);
    append_string(content, "");
    append_u64(content, static_cast<uint64_t>(inner.size()));
    content.insert(content.end(), inner.begin(), inner.end());
    append_record(file, 0x06u, content);
}

std::vector<uint8_t> build_replay_mcap_chunked(const cord_joint_cmd_t& original_cmd) {
    static const uint8_t kMagic[8] = {0x89u, 0x4Du, 0x43u, 0x41u, 0x50u, 0x30u, 0x0Du, 0x0Au};
    std::vector<uint8_t> file;
    file.insert(file.end(), kMagic, kMagic + 8u);
    {
        std::vector<uint8_t> header;
        append_string(header, "cord_test");
        append_string(header, "test");
        append_record(file, 0x01u, header);
    }
    std::vector<uint8_t> inner;
    append_mcap_schema(inner, 1u, "cord_joint_cmd_t", "application/x-cord-pod");
    append_mcap_schema(inner, 2u, "cord_joint_state_t", "application/x-cord-pod");
    append_mcap_channel(inner, 1u, 1u, "cord/actuator/main/cmd", "application/x-cord-pod");
    append_mcap_channel(inner, 2u, 2u, "cord/actuator/main/state", "application/x-cord-pod");
    {
        cord_joint_state_t neutral;
        std::memset(&neutral, 0, sizeof(neutral));
        neutral.joint_id = 0u;
        neutral.mode_actual = CORD_ACT_MODE_DISABLE;
        neutral.state_flags = CORD_JSTATE_F_ONLINE;
        append_mcap_message(inner, 2u, 1u, 0ULL, &neutral, static_cast<uint32_t>(sizeof(neutral)));
    }
    append_mcap_message(inner, 1u, 2u, 4000000ULL, &original_cmd,
                        static_cast<uint32_t>(sizeof(original_cmd)));
    for (uint32_t i = 0u; i < 25u; ++i) {
        cord_joint_state_t st;
        std::memset(&st, 0, sizeof(st));
        st.stamp_mono_ns = 0u;
        st.q = 3.0;
        st.dq = 1.0;
        st.ddq = 0.0;
        st.tau = 10.0;
        st.update_seq = i + 1u;
        st.hal_session_id = 0xDEAD1111u;
        st.control_epoch = 0xCAFE2222u;
        st.joint_id = 0u;
        st.state_flags = CORD_JSTATE_F_ONLINE | CORD_JSTATE_F_ENABLED;
        st.mode_actual = CORD_ACT_MODE_CSP;
        st.status_word = 0x0027u;
        st.fault_code = 0u;
        st.vendor_error = 0u;
        const uint64_t log_time = 12000000ULL + static_cast<uint64_t>(i) * 1000000ULL;
        append_mcap_message(inner, 2u, i + 2u, log_time, &st, static_cast<uint32_t>(sizeof(st)));
    }
    append_mcap_chunk(file, inner);
    file.insert(file.end(), kMagic, kMagic + 8u);
    return file;
}

void test_offline_replay_mcap() {
    TestEnv env;
    CHECK(env.setup("replay"));
    RdtSpec spec = single_axis_spec("fault", 200u);
    LoadedRdt rdt;
    LoadedCalibration calib;
    std::string error;
    CHECK(load_env_rdt(env, spec, rdt, calib, &error));
    cord_joint_cmd_t original = make_cmd(0u, 0xDEAD1111u, 0xCAFE2222u, CORD_ACT_MODE_CSP, 0.1,
                                         CORD_JCMD_F_VALID, 0.0, 0.0, 0.0, 0.0, 30.0, 5.0);
    original.stamp_mono_ns = 12345u;
    const std::vector<uint8_t> mcap = build_replay_mcap(original);
    const std::string mcap_path = env.dir + "/raw.mcap";
    std::ofstream out(mcap_path, std::ios::binary | std::ios::trunc);
    out.write(reinterpret_cast<const char*>(mcap.data()), static_cast<std::streamsize>(mcap.size()));
    out.close();

    FakeClock fake;
    cord_clock_t clock = make_fake_clock(&fake);
    ReplayAnchor anchor;
    anchor.session_id = kSessionMain;
    anchor.control_epoch = 0u;
    MockBackendConfig cfg;
    CHECK(fill_mock_config_from_rdt(rdt, calib, "main", &clock, cfg, &error) == CORD_OK);
    cfg.initial_session_id = kSessionMain;
    cfg.replay_path = mcap_path;
    cfg.replay_anchor = &anchor;
    MockBackend* backend = mock_backend_create(cfg, &error);
    CHECK(backend != nullptr);
    MasterLoop loop;
    MasterLoopConfig lcfg;
    lcfg.rdt = &rdt;
    lcfg.calibration = &calib;
    lcfg.domain_name = "main";
    lcfg.global_session_id = kGlobalSession;
    lcfg.domain_session_id = kSessionMain;
    lcfg.clock = &clock;
    lcfg.backend_ops = mock_backend_ops();
    lcfg.backend_ctx = backend;
    lcfg.replay_anchor = &anchor;
    CHECK(loop.init(lcfg, &error) == CORD_OK);
    step_n(loop, fake, 3u);
    CHECK(loop.snapshot_status().sub_state == static_cast<uint32_t>(core::FsmSubState::kDisabledConfirmed));
    CtrlRequest hold_req;
    hold_req.request_id = 1u;
    hold_req.op = static_cast<uint32_t>(CtrlOp::kStateSet);
    hold_req.arg_u32 = CORD_FSM_HOLDING;
    CHECK(loop.submit_ctrl(hold_req));
    step_tick(loop, fake); /* tick4 -> HOLDING (epoch=1) */
    step_tick(loop, fake); /* tick5 elapsed 5ms -> 回放命令锚定注入，达到 HOLDING_READY */
    CHECK(loop.snapshot_status().fsm_state == CORD_FSM_HOLDING);
    CHECK(loop.snapshot_status().sub_state == static_cast<uint32_t>(core::FsmSubState::kHoldingReady));
    cord_chan_t read_chan{};
    CHECK(cord_chan_open(&read_chan, "cord/actuator/main/cmd", nullptr) == CORD_OK);
    cord_joint_cmd_t injected;
    std::memset(&injected, 0, sizeof(injected));
    cord_frame_meta_t meta = CORD_FRAME_META_INIT;
    CHECK(cord_chan_read_latest(&read_chan, &injected, static_cast<uint32_t>(sizeof(injected)), &meta) ==
          CORD_OK);
    cord_chan_close(&read_chan);
    CHECK(injected.hal_session_id == kSessionMain);
    CHECK(injected.control_epoch == 1u);
    cord_joint_cmd_t expected = original;
    expected.hal_session_id = kSessionMain;
    expected.control_epoch = 1u;
    CHECK(std::memcmp(&injected, &expected, sizeof(injected)) == 0);

    CtrlRequest run_req;
    run_req.request_id = 2u;
    run_req.op = static_cast<uint32_t>(CtrlOp::kStateSet);
    run_req.arg_u32 = CORD_FSM_RUN;
    CHECK(loop.submit_ctrl(run_req));
    step_tick(loop, fake); /* tick6 -> RUN，Step5 读取锚定重写后的命令 */
    CHECK(loop.snapshot_status().fsm_state == CORD_FSM_RUN);
    bool tripped = false;
    for (uint32_t i = 0u; i < 60u; ++i) {
        step_tick(loop, fake);
        const DomainStatus status = loop.snapshot_status();
        if (status.fsm_state == CORD_FSM_FAULT) {
            tripped = true;
            CHECK(status.fault_code == CORD_FAULT_SAFETY_AXIS_TRIP);
            break;
        }
    }
    CHECK(tripped);
    CHECK(backend->replay_injected_commands() >= 1u);
    CHECK(backend->replay_applied_states() >= 1u);
    CHECK(backend->last_command(0u).mode == CORD_ACT_MODE_DISABLE);
    loop.shutdown();
    mock_backend_destroy(backend);
}

void test_extra_injections_and_manifest() {
    /* WKC 失配：WKC_INVALID + 连续 3 拍致命急停 */
    {
        LoopFixture fix;
        CHECK(fix.init("wkc", single_axis_spec()));
        tick_until_disabled_confirmed(fix.loop, fix.fake);
        fix.backend->set_wkc_mismatch(0u, true);
        step_n(fix.loop, fix.fake, 5u);
        CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_ESTOP);
        cord_chan_t read_chan{};
        CHECK(cord_chan_open(&read_chan, "cord/actuator/main/state", nullptr) == CORD_OK);
        cord_joint_state_t st;
        std::memset(&st, 0, sizeof(st));
        CHECK(cord_chan_read_latest(&read_chan, &st, static_cast<uint32_t>(sizeof(st)), nullptr) == CORD_OK);
        cord_chan_close(&read_chan);
        CHECK((st.state_flags & CORD_JSTATE_F_WKC_INVALID) != 0u);
    }
    /* 从站离线 >50ms 致命急停 */
    {
        LoopFixture fix;
        CHECK(fix.init("offline", single_axis_spec()));
        tick_until_disabled_confirmed(fix.loop, fix.fake);
        fix.backend->set_axis_offline(0u, true);
        step_n(fix.loop, fix.fake, 60u);
        CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_ESTOP);
    }
    /* 使能超时按 per-device 超时提前退 FAULT */
    {
        RdtSpec spec = single_axis_spec();
        spec.devices[0].enable_confirm_timeout_ms = 5u;
        LoopFixture fix;
        CHECK(fix.init("enabletimeout", spec));
        tick_until_disabled_confirmed(fix.loop, fix.fake);
        fix.backend->set_enable_timeout(0u, true);
        CtrlReply reply;
        CHECK(queue_state_and_wait(fix.loop, fix.fake, CORD_FSM_HOLDING, reply, 1u));
        CHECK(reply.status == CORD_OK);
        step_n(fix.loop, fix.fake, 10u);
        CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_FAULT);
        CHECK(fix.loop.snapshot_status().fault_code == CORD_FAULT_DRV_ENABLE_TIMEOUT);
    }
    /* IMU 断流 50ms 致命 */
    {
        RdtSpec spec = single_axis_spec();
        DeviceSpec imu;
        imu.name = "imu0";
        imu.domain = "main";
        imu.bus = "main_bus";
        imu.cls = "imu";
        imu.safety_critical = true;
        spec.devices.push_back(imu);
        LoopFixture fix;
        CHECK(fix.init("imu", spec));
        step_n(fix.loop, fix.fake, 3u);
        fix.backend->set_imu_dropout(true);
        step_n(fix.loop, fix.fake, 60u);
        CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_ESTOP);
    }
    /* continuous 旁路位置保护 */
    {
        RdtSpec spec = single_axis_spec("fault", 30u, "continuous", false);
        LoopFixture fix;
        CHECK(fix.init("continuous", spec));
        tick_until_disabled_confirmed(fix.loop, fix.fake);
        CmdChannel writer;
        CHECK(writer.open_writer("main", 1u));
        uint32_t req_counter = 0u;
        CHECK(enable_holding(fix.loop, fix.fake, req_counter));
        CHECK(enable_run(fix.loop, fix.fake, req_counter));
        CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.0));
        fix.backend->set_feedback_override(0u, true, 5.0, 1.0, 10.0);
        for (uint32_t i = 0u; i < 15u; ++i) {
            CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.0));
        }
        CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_RUN);
    }
    /* 指令断流 cmd_timeout_action=fault */
    {
        LoopFixture fix;
        CHECK(fix.init("cmdfault", single_axis_spec("fault", 30u)));
        tick_until_disabled_confirmed(fix.loop, fix.fake);
        CmdChannel writer;
        CHECK(writer.open_writer("main", 1u));
        uint32_t req_counter = 0u;
        CHECK(enable_holding(fix.loop, fix.fake, req_counter));
        CHECK(enable_run(fix.loop, fix.fake, req_counter));
        CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.0));
        step_n(fix.loop, fix.fake, 36u);
        CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_FAULT);
        CHECK(fix.loop.snapshot_status().fault_code == CORD_FAULT_SAFETY_CMD_STALE);
    }
    /* effort_limit_set 受控截断 + revision 递增 */
    {
        LoopFixture fix;
        CHECK(fix.init("effort", single_axis_spec()));
        tick_until_disabled_confirmed(fix.loop, fix.fake);
        const uint32_t rev_before = fix.loop.snapshot_status().domain_revision;
        CtrlRequest req;
        req.request_id = 51u;
        req.op = static_cast<uint32_t>(CtrlOp::kEffortLimitSet);
        req.arg_u32 = 0u;
        req.value_f64 = 999.0;
        CtrlReply reply;
        CHECK(queue_request(fix.loop, fix.fake, req, reply, 1u));
        CHECK(reply.status == CORD_OK);
        CHECK(std::fabs(reply.value_f64 - 30.0) < 1e-9);
        CHECK(fix.loop.snapshot_status().domain_revision > rev_before);
        req.request_id = 52u;
        req.value_f64 = 10.0;
        CHECK(queue_request(fix.loop, fix.fake, req, reply, 1u));
        CHECK(reply.status == CORD_OK);
        CHECK(std::fabs(reply.value_f64 - 10.0) < 1e-9);
    }
    /* manifest 独立持久锁与原子分片 */
    {
        TestEnv env;
        CHECK(env.setup("manifest"));
        RdtSpec spec = single_axis_spec();
        LoadedRdt rdt;
        LoadedCalibration calib;
        std::string error;
        CHECK(load_env_rdt(env, spec, rdt, calib, &error));
        ManifestWriter writer;
        if (writer.open_and_write(rdt, calib, "hal_main", "main", "cord/sys/control/rpc", &error) !=
            CORD_OK) {
            /* 锁文件与目录由 libcord/manifest 自行创建 */
            CHECK(false);
        }
        ManifestWriter second;
        CHECK(second.open_and_write(rdt, calib, "hal_main", "main", "cord/sys/control/rpc", &error) ==
              CORD_ERR_BUSY);
        writer.release();
        CHECK(second.open_and_write(rdt, calib, "hal_main", "main", "cord/sys/control/rpc", &error) ==
              CORD_OK);
        CHECK(file_exists(env.runtime_dir + "/manifest.d/hal_main.json"));
        CHECK(file_exists(env.runtime_dir + "/locks/manifest.hal_main.lock"));
        const std::string json = read_text_file(env.runtime_dir + "/manifest.d/hal_main.json");
        CHECK(json.find("\"producer\":\"hal_main\"") != std::string::npos);
        second.release();
    }
}


void test_p0_1_disable_timer_and_queue_order() {
    {
        LoopFixture fix;
        const RdtSpec spec = single_axis_spec("fault", 100000u);
        CHECK(fix.init("p01disable", spec));
        tick_until_disabled_confirmed(fix.loop, fix.fake);
        CmdChannel writer;
        CHECK(writer.open_writer("main", 1u));
        uint32_t req_counter = 0u;
        CHECK(enable_holding(fix.loop, fix.fake, req_counter));
        CHECK(enable_run(fix.loop, fix.fake, req_counter));
        for (uint32_t i = 0u; i < 120u; ++i) {
            CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.0));
        }
        CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_RUN);
        CtrlReply reply;
        CHECK(queue_state_and_wait(fix.loop, fix.fake, CORD_FSM_DISABLED, reply, ++req_counter));
        CHECK(reply.status == CORD_OK);
        CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_DISABLED);
        CHECK(fix.loop.snapshot_status().sub_state ==
              static_cast<uint32_t>(core::FsmSubState::kDisablingPending));
        bool confirmed = false;
        bool faulted = false;
        for (uint32_t i = 0u; i < 12u; ++i) {
            step_tick(fix.loop, fix.fake);
            const DomainStatus status = fix.loop.snapshot_status();
            if (status.fsm_state == CORD_FSM_FAULT) {
                faulted = true;
            }
            if (status.sub_state == static_cast<uint32_t>(core::FsmSubState::kDisabledConfirmed)) {
                confirmed = true;
                break;
            }
        }
        CHECK(!faulted);
        CHECK(confirmed);
        CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_DISABLED);
    }
    {
        LoopFixture fix;
        const RdtSpec spec = single_axis_spec("fault", 100000u);
        CHECK(fix.init("p01trip", spec));
        tick_until_disabled_confirmed(fix.loop, fix.fake);
        CmdChannel writer;
        CHECK(writer.open_writer("main", 1u));
        uint32_t req_counter = 0u;
        CHECK(enable_holding(fix.loop, fix.fake, req_counter));
        CHECK(enable_run(fix.loop, fix.fake, req_counter));
        for (uint32_t i = 0u; i < 120u; ++i) {
            CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.0));
        }
        CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_RUN);
        fix.backend->set_feedback_override(0u, true, 0.0, 0.0, 80.0);
        bool tripped = false;
        uint32_t trip_sub = 0u;
        for (uint32_t i = 0u; i < 80u; ++i) {
            CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.0));
            const DomainStatus status = fix.loop.snapshot_status();
            if (status.fsm_state == CORD_FSM_FAULT) {
                tripped = true;
                trip_sub = status.sub_state;
                break;
            }
        }
        CHECK(tripped);
        CHECK(trip_sub == static_cast<uint32_t>(core::FsmSubState::kFaultDisabling));
    }
}

void test_p0_2_corrupt_calib_rejects_calibrate() {
    TestEnv env;
    CHECK(env.setup("p02cal"));
    RdtSpec spec = single_axis_spec();
    spec.allow_missing_or_zero = true;
    LoadedRdt rdt;
    LoadedCalibration seed;
    std::string error;
    CHECK(load_env_rdt(env, spec, rdt, seed, &error));
    std::vector<CalibrationEntry> entries;
    CalibrationEntry entry;
    entry.name = "axis0";
    entry.joint_type = "revolute";
    entry.zero_offset = 0.123;
    entries.push_back(entry);
    uint32_t crc = 0u;
    CHECK(write_calibration_atomic(env.calib_path, kRobotModel, kCalHash, entries, &crc, &error) == CORD_OK);
    std::string text = read_text_file(env.calib_path);
    const std::size_t pos = text.find("0.123");
    CHECK(pos != std::string::npos);
    text.replace(pos, 5u, "0.124");
    write_text_file(env.calib_path, text);
    const std::string corrupted = read_text_file(env.calib_path);
    LoadedCalibration broken;
    CHECK(load_calibration(rdt.calibration, rdt.robot_model, rdt.hashes.calibration_hash, broken, &error) ==
          CORD_OK);
    CHECK(broken.corrupt_locked);
    LoopFixture fix;
    fix.env = env;
    fix.rdt = rdt;
    fix.calib = broken;
    CHECK(fix.init_with_loaded("main", kSessionMain));
    tick_until_disabled_confirmed(fix.loop, fix.fake);
    CHECK(fix.loop.snapshot_status().calib_locked != 0u);

    ControlServiceHost host;
    ControlServiceHost::Config hcfg;
    hcfg.service_name = "cord/sys/control/rpc";
    hcfg.domain_name = "main";
    hcfg.producer = "hal_main";
    hcfg.global_session_id = kGlobalSession;
    hcfg.domain_session_id = fix.domain_session;
    hcfg.rdt = rdt;
    hcfg.calibration = broken;
    hcfg.master = &fix.loop;
    CHECK(host.init(hcfg, &error) == CORD_OK);
    CHECK(host.start() == CORD_OK);
    cord_svc_t client{};
    CHECK(cord_svc_open(&client, "cord/sys/control/rpc", nullptr) == CORD_OK);
    const std::string req =
        "{\"op\":\"calibrate\",\"domain\":\"main\",\"request_id\":\"p02-cal\","
        "\"target_hal_session_id\":" +
        std::to_string(fix.domain_session) + ",\"axis\":0}";
    char buf[4096];
    uint32_t out_len = 0u;
    const int32_t call_rc = cord_svc_call(&client, req.data(), static_cast<uint32_t>(req.size()), buf, sizeof(buf),
                                          &out_len, 1000u);
    const std::string resp(buf, out_len);
    CHECK(call_rc == CORD_OK);
    CHECK(resp.find("\"accepted\":false") != std::string::npos);
    CHECK(resp.find("\"reason_code\":\"state_rejected\"") != std::string::npos);
    cord_svc_close(&client);
    host.stop();
    CHECK(read_text_file(env.calib_path) == corrupted);

    CtrlRequest prep;
    prep.request_id = 901u;
    prep.op = static_cast<uint32_t>(CtrlOp::kCalPrepare);
    prep.arg_u32 = 0u;
    prep.aux_u32 = kCalFlagZeroCurrent;
    CtrlReply reply;
    CHECK(queue_request(fix.loop, fix.fake, prep, reply, 1u));
    CHECK(reply.status != CORD_OK);
    CHECK(reply.reason == static_cast<uint32_t>(CtrlReason::kStateRejected));
    CHECK(read_text_file(env.calib_path) == corrupted);
}

void test_p0_3_mit_torque_single_apply() {
    LoopFixture fix;
    const RdtSpec spec = single_axis_spec();
    CHECK(fix.init("p03mit", spec));
    tick_until_disabled_confirmed(fix.loop, fix.fake);
    CmdChannel writer;
    CHECK(writer.open_writer("main", 1u));
    uint32_t req_counter = 0u;
    CHECK(enable_holding(fix.loop, fix.fake, req_counter));
    CHECK(enable_run(fix.loop, fix.fake, req_counter));
    fix.fake.now_ns += 1000000ULL;
    const DomainStatus status = fix.loop.snapshot_status();
    const cord_joint_cmd_t cmd =
        make_cmd(0u, fix.domain_session, status.active_epoch, CORD_ACT_MODE_MIT, 0.5, CORD_JCMD_F_VALID, 0.0,
                 0.0, 10.0, 0.0, 30.0, 5.0);
    CHECK(writer.write(&cmd, 1u, fix.fake.now_ns) == CORD_OK);
    CHECK(fix.loop.step_once() == CORD_OK);
    const cord_hal_mech_cmd_t last = fix.backend->last_command(0u);
    CHECK(last.mode == CORD_ACT_MODE_MIT);
    CHECK(std::fabs(last.kp) < 1e-12);
    CHECK(std::fabs(last.kd) < 1e-12);
    CHECK(std::fabs(last.tau_ff - 5.0) < 1e-9);
}

void test_p0_4_hold_anchor_not_reused_by_state_hold() {
    {
        LoopFixture fix;
        const RdtSpec spec = single_axis_spec("hold", 30u);
        CHECK(fix.init("p04timeout", spec));
        tick_until_disabled_confirmed(fix.loop, fix.fake);
        CmdChannel writer;
        CHECK(writer.open_writer("main", 1u));
        uint32_t req_counter = 0u;
        CHECK(enable_holding(fix.loop, fix.fake, req_counter));
        CHECK(enable_run(fix.loop, fix.fake, req_counter));
        CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.0,
                                CORD_JCMD_F_VALID | CORD_JCMD_F_HOLD_CURRENT, CORD_ACT_MODE_CSP));
        CHECK(std::fabs(fix.backend->last_command(0u).q_des - 0.0) < 1e-6);
        fix.backend->set_feedback_override(0u, true, 0.5, 0.0, 0.0);
        CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.5));
        CHECK(std::fabs(fix.loop.axis_position_joint(0u) - 0.5) < 1e-9);
        CHECK(std::fabs(fix.backend->last_command(0u).q_des - 0.5) < 1e-9);
        for (uint32_t i = 0u; i < 35u; ++i) {
            step_tick(fix.loop, fix.fake);
        }
        CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_RUN);
        CHECK(fix.backend->last_command(0u).mode == CORD_ACT_MODE_HOLD);
        CHECK(std::fabs(fix.backend->last_command(0u).q_des - 0.5) < 1e-6);
        fix.backend->set_feedback_override(0u, true, 0.35, 0.0, 0.0);
        step_n(fix.loop, fix.fake, 5u);
        CHECK(std::fabs(fix.backend->last_command(0u).q_des - 0.5) < 1e-6);
    }
    {
        LoopFixture fix;
        const RdtSpec spec = single_axis_spec("fault", 100000u);
        CHECK(fix.init("p04holding", spec));
        tick_until_disabled_confirmed(fix.loop, fix.fake);
        CmdChannel writer;
        CHECK(writer.open_writer("main", 1u));
        uint32_t req_counter = 0u;
        CHECK(enable_holding(fix.loop, fix.fake, req_counter));
        CHECK(enable_run(fix.loop, fix.fake, req_counter));
        CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.0,
                                CORD_JCMD_F_VALID | CORD_JCMD_F_HOLD_CURRENT, CORD_ACT_MODE_CSP));
        fix.backend->set_feedback_override(0u, true, 0.5, 0.0, 0.0);
        CHECK(run_tick_with_cmd(fix.loop, fix.fake, writer, fix.domain_session, 0.5));
        CtrlReply reply;
        CHECK(queue_state_and_wait(fix.loop, fix.fake, CORD_FSM_HOLDING, reply, ++req_counter));
        CHECK(reply.status == CORD_OK);
        CHECK(fix.loop.snapshot_status().fsm_state == CORD_FSM_HOLDING);
        CHECK(fix.backend->last_command(0u).mode == CORD_ACT_MODE_HOLD);
        CHECK(std::fabs(fix.backend->last_command(0u).q_des - 0.5) < 1e-6);
        fix.backend->set_feedback_override(0u, true, 0.35, 0.0, 0.0);
        step_n(fix.loop, fix.fake, 5u);
        CHECK(std::fabs(fix.backend->last_command(0u).q_des - 0.5) < 1e-6);
    }
}

void test_p0_5_local_group_timeout_isolates_global_group() {
    RdtSpec spec;
    DomainSpec domain;
    domain.name = "main";
    domain.id = 0u;
    domain.fault_scope = "global";
    spec.domains.push_back(domain);
    DeviceSpec legs_dev;
    legs_dev.name = "legs_motor";
    legs_dev.domain = "main";
    legs_dev.bus = "main_bus";
    DeviceSpec arm_dev = legs_dev;
    arm_dev.name = "arm_motor";
    spec.devices.push_back(legs_dev);
    spec.devices.push_back(arm_dev);
    GroupSpec legs_group;
    legs_group.name = "legs";
    legs_group.domain = "main";
    legs_group.fault_scope = "global";
    legs_group.cmd_timeout_ms = 100000u;
    legs_group.cmd_timeout_action = "fault";
    SlotSpec legs_slot;
    legs_slot.slot = 0u;
    legs_slot.joint_name = "legs_joint";
    legs_slot.source = "direct";
    legs_slot.ref = "legs_motor";
    legs_slot.effort_limit = 30.0;
    legs_slot.vel_limit = 5.0;
    legs_group.slots.push_back(legs_slot);
    GroupSpec arm_group = legs_group;
    arm_group.name = "arm";
    arm_group.fault_scope = "local";
    arm_group.cmd_timeout_ms = 30u;
    arm_group.cmd_timeout_action = "fault";
    arm_group.slots[0].joint_name = "arm_joint";
    arm_group.slots[0].ref = "arm_motor";
    spec.groups.push_back(legs_group);
    spec.groups.push_back(arm_group);

    LoopFixture fix;
    CHECK(fix.init("p05local", spec));
    tick_until_disabled_confirmed(fix.loop, fix.fake);
    CmdChannel legs_writer;
    CmdChannel arm_writer;
    CHECK(legs_writer.open_writer("legs", 1u));
    CHECK(arm_writer.open_writer("arm", 1u));
    uint32_t req_counter = 0u;
    CHECK(enable_holding(fix.loop, fix.fake, req_counter));
    CHECK(enable_run(fix.loop, fix.fake, req_counter));
    const int32_t legs_idx = fix.loop.find_axis_index("legs_motor");
    const int32_t arm_idx = fix.loop.find_axis_index("arm_motor");
    CHECK(legs_idx >= 0 && arm_idx >= 0);
    auto tick_both = [&](bool write_arm) {
        fix.fake.now_ns += 1000000ULL;
        const DomainStatus status = fix.loop.snapshot_status();
        const cord_joint_cmd_t lcmd =
            make_cmd(0u, fix.domain_session, status.active_epoch, CORD_ACT_MODE_CSP, 0.0);
        CHECK(legs_writer.write(&lcmd, 1u, fix.fake.now_ns) == CORD_OK);
        if (write_arm) {
            const cord_joint_cmd_t acmd =
                make_cmd(0u, fix.domain_session, status.active_epoch, CORD_ACT_MODE_CSP, 0.0);
            CHECK(arm_writer.write(&acmd, 1u, fix.fake.now_ns) == CORD_OK);
        }
        CHECK(fix.loop.step_once() == CORD_OK);
    };
    tick_both(true);
    for (uint32_t i = 0u; i < 36u; ++i) {
        tick_both(false);
    }
    const DomainStatus status = fix.loop.snapshot_status();
    CHECK(status.fsm_state == CORD_FSM_RUN);
    CHECK((status.group_fault_mask & 1u) == 0u);
    CHECK((status.group_fault_mask & 2u) != 0u);
    CHECK(fix.backend->last_command(static_cast<uint32_t>(legs_idx)).mode == CORD_ACT_MODE_CSP);
    CHECK(fix.backend->last_command(static_cast<uint32_t>(arm_idx)).mode == CORD_ACT_MODE_DISABLE);
}

void test_p1_6_atomic_write_failure_preserves_original() {
    TestEnv env;
    CHECK(env.setup("p16atomic"));
    std::vector<CalibrationEntry> entries;
    CalibrationEntry entry;
    entry.name = "axis0";
    entry.joint_type = "revolute";
    entry.zero_offset = 0.123;
    entries.push_back(entry);
    uint32_t crc = 0u;
    std::string error;
    CHECK(write_calibration_atomic(env.calib_path, kRobotModel, kCalHash, entries, &crc, &error) == CORD_OK);
    const std::string before = read_text_file(env.calib_path);
    CHECK(file_exists(env.calib_path));
    const std::string blocker = env.calib_path + ".tmp";
    CHECK(::mkdir(blocker.c_str(), 0755) == 0);
    entries[0].zero_offset = 0.9;
    CHECK(write_calibration_atomic(env.calib_path, kRobotModel, kCalHash, entries, &crc, &error) != CORD_OK);
    CHECK(read_text_file(env.calib_path) == before);
    (void)::rmdir(blocker.c_str());
}

void test_p1_8_calibration_write_failure_preserves_memory() {
    TestEnv env;
    CHECK(env.setup("p18calfail"));
    RdtSpec spec = single_axis_spec();
    spec.allow_missing_or_zero = true;
    LoadedRdt rdt;
    LoadedCalibration calib;
    std::string error;
    CHECK(load_env_rdt(env, spec, rdt, calib, &error));
    LoopFixture fix;
    fix.env = env;
    fix.rdt = rdt;
    fix.calib = calib;
    CHECK(fix.init_with_loaded("main", kSessionMain));
    tick_until_disabled_confirmed(fix.loop, fix.fake);
    fix.backend->set_feedback_override(0u, true, 0.25, 0.0, 0.0);
    step_tick(fix.loop, fix.fake);
    CHECK(std::fabs(fix.loop.axis_position_joint(0u) - 0.25) < 1e-9);
    const std::string blocker = env.calib_path + ".tmp";
    CHECK(::mkdir(blocker.c_str(), 0755) == 0);

    ControlServiceHost host;
    ControlServiceHost::Config hcfg;
    hcfg.service_name = "cord/sys/control/rpc";
    hcfg.domain_name = "main";
    hcfg.producer = "hal_main";
    hcfg.global_session_id = kGlobalSession;
    hcfg.domain_session_id = fix.domain_session;
    hcfg.rdt = rdt;
    hcfg.calibration = calib;
    hcfg.master = &fix.loop;
    CHECK(host.init(hcfg, &error) == CORD_OK);
    CHECK(host.start() == CORD_OK);
    cord_svc_t client{};
    CHECK(cord_svc_open(&client, "cord/sys/control/rpc", nullptr) == CORD_OK);
    const std::string req =
        "{\"op\":\"calibrate\",\"domain\":\"main\",\"request_id\":\"p18-cal\","
        "\"target_hal_session_id\":" +
        std::to_string(fix.domain_session) + ",\"axis\":0}";
    std::atomic<bool> call_done{false};
    int32_t call_rc = CORD_ERR_TIMEOUT;
    std::string resp;
    std::thread call_thread([&]() {
        char buf[4096];
        uint32_t out_len = 0u;
        call_rc = cord_svc_call(&client, req.data(), static_cast<uint32_t>(req.size()), buf, sizeof(buf),
                                &out_len, 2500u);
        if (out_len > 0u) {
            resp.assign(buf, out_len);
        }
        call_done.store(true, std::memory_order_release);
    });
    for (uint32_t i = 0u; i < 3000u; ++i) {
        if (call_done.load(std::memory_order_acquire)) {
            break;
        }
        step_tick(fix.loop, fix.fake);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    call_thread.join();
    CHECK(call_done.load(std::memory_order_acquire));
    CHECK(call_rc == CORD_OK);
    CHECK(resp.find("\"accepted\":false") != std::string::npos);
    CHECK(resp.find("hardware_fault") != std::string::npos);
    CHECK(std::fabs(fix.loop.calibration_zero("axis0")) < 1e-12);
    CHECK(std::fabs(fix.loop.axis_zero_offset(0u)) < 1e-12);
    CHECK(!file_exists(env.calib_path));
    cord_svc_close(&client);
    host.stop();
    (void)::rmdir(blocker.c_str());
}

void test_p1_11_init_failure_destructor_safe() {
    TestEnv env;
    CHECK(env.setup("p111init"));
    RdtSpec spec;
    DomainSpec domain;
    domain.name = "main";
    domain.id = 0u;
    domain.fault_scope = "global";
    spec.domains.push_back(domain);
    DeviceSpec dev;
    dev.name = "axis0";
    dev.domain = "main";
    dev.bus = "main_bus";
    spec.devices.push_back(dev);
    TransformSpec tf;
    tf.name = "bad_tf";
    tf.kind = "no_such_kind";
    tf.inputs.push_back({"axis0", 1});
    tf.output_types = {"revolute"};
    spec.transforms.push_back(tf);
    GroupSpec group;
    group.name = "main";
    group.domain = "main";
    group.fault_scope = "global";
    SlotSpec slot;
    slot.slot = 0u;
    slot.joint_name = "joint0";
    slot.source = "transform";
    slot.ref = "bad_tf";
    slot.output_index = 0;
    group.slots.push_back(slot);
    spec.groups.push_back(group);
    LoadedRdt rdt;
    LoadedCalibration calib;
    std::string error;
    CHECK(load_env_rdt(env, spec, rdt, calib, &error));
    FakeClock fake;
    cord_clock_t clock = make_fake_clock(&fake);
    MockBackendConfig mock_cfg;
    CHECK(fill_mock_config_from_rdt(rdt, calib, "main", &clock, mock_cfg, &error) == CORD_OK);
    {
        MasterLoop bad;
        MasterLoopConfig lcfg;
        lcfg.rdt = &rdt;
        lcfg.calibration = &calib;
        lcfg.domain_name = "main";
        lcfg.global_session_id = kGlobalSession;
        lcfg.domain_session_id = kSessionMain;
        lcfg.clock = &clock;
        lcfg.backend_ops = mock_backend_ops();
        lcfg.backend_cfg = &mock_cfg;
        lcfg.backend_ctx = nullptr;
        lcfg.owns_backend_ctx = false;
        CHECK(bad.init(lcfg, &error) != CORD_OK);
        bad.shutdown();
        CHECK(bad.torn_down());
    }
}

void test_p2_4_chunked_mcap_replay() {
    TestEnv env;
    CHECK(env.setup("p24chunk"));
    RdtSpec spec = single_axis_spec("fault", 200u);
    LoadedRdt rdt;
    LoadedCalibration calib;
    std::string error;
    CHECK(load_env_rdt(env, spec, rdt, calib, &error));
    const cord_joint_cmd_t original = make_cmd(0u, 0xDEAD1111u, 0xCAFE2222u, CORD_ACT_MODE_CSP, 0.1,
                                               CORD_JCMD_F_VALID, 0.0, 0.0, 0.0, 0.0, 30.0, 5.0);
    const std::vector<uint8_t> mcap = build_replay_mcap_chunked(original);
    const std::string mcap_path = env.dir + "/chunked.mcap";
    std::ofstream out(mcap_path, std::ios::binary | std::ios::trunc);
    out.write(reinterpret_cast<const char*>(mcap.data()), static_cast<std::streamsize>(mcap.size()));
    out.close();

    FakeClock fake;
    cord_clock_t clock = make_fake_clock(&fake);
    ReplayAnchor anchor;
    anchor.session_id = kSessionMain;
    anchor.control_epoch = 0u;
    MockBackendConfig cfg;
    CHECK(fill_mock_config_from_rdt(rdt, calib, "main", &clock, cfg, &error) == CORD_OK);
    cfg.initial_session_id = kSessionMain;
    cfg.replay_path = mcap_path;
    cfg.replay_anchor = &anchor;
    MockBackend* backend = mock_backend_create(cfg, &error);
    CHECK(backend != nullptr);
    MasterLoop loop;
    MasterLoopConfig lcfg;
    lcfg.rdt = &rdt;
    lcfg.calibration = &calib;
    lcfg.domain_name = "main";
    lcfg.global_session_id = kGlobalSession;
    lcfg.domain_session_id = kSessionMain;
    lcfg.clock = &clock;
    lcfg.backend_ops = mock_backend_ops();
    lcfg.backend_ctx = backend;
    lcfg.replay_anchor = &anchor;
    CHECK(loop.init(lcfg, &error) == CORD_OK);
    step_n(loop, fake, 3u);
    CHECK(loop.snapshot_status().sub_state ==
          static_cast<uint32_t>(core::FsmSubState::kDisabledConfirmed));
    CtrlRequest hold_req;
    hold_req.request_id = 1u;
    hold_req.op = static_cast<uint32_t>(CtrlOp::kStateSet);
    hold_req.arg_u32 = CORD_FSM_HOLDING;
    CHECK(loop.submit_ctrl(hold_req));
    step_tick(loop, fake);
    step_tick(loop, fake);
    CHECK(backend->replay_injected_commands() >= 1u);
    cord_chan_t read_chan{};
    CHECK(cord_chan_open(&read_chan, "cord/actuator/main/cmd", nullptr) == CORD_OK);
    cord_joint_cmd_t injected;
    std::memset(&injected, 0, sizeof(injected));
    cord_frame_meta_t meta = CORD_FRAME_META_INIT;
    CHECK(cord_chan_read_latest(&read_chan, &injected, static_cast<uint32_t>(sizeof(injected)), &meta) ==
          CORD_OK);
    cord_chan_close(&read_chan);
    CHECK(injected.hal_session_id == kSessionMain);
    CHECK(injected.control_epoch == 1u);
    CHECK(std::fabs(injected.q_des - 0.1) < 1e-12);
    loop.shutdown();
    mock_backend_destroy(backend);
}

}  // namespace

int main() {
    test_fsm_matrix_and_substates();
    test_axis_trips_and_five_step_recovery();
    test_valid_flag_hold_current_and_timeout_hold();
    test_session_epoch_and_writer_switch();
    test_calibration_corruption_permanent_lock();
    test_two_phase_calibration_and_parallel_reject();
    test_slot0_emergency_during_slow_request();
    test_multi_domain_isolation_and_estop_cascade();
    test_quiescent_teardown_and_dead_bus();
    test_offline_replay_mcap();
    test_extra_injections_and_manifest();
    test_p0_1_disable_timer_and_queue_order();
    test_p0_2_corrupt_calib_rejects_calibrate();
    test_p0_3_mit_torque_single_apply();
    test_p0_4_hold_anchor_not_reused_by_state_hold();
    test_p0_5_local_group_timeout_isolates_global_group();
    test_p1_6_atomic_write_failure_preserves_original();
    test_p1_8_calibration_write_failure_preserves_memory();
    test_p1_11_init_failure_destructor_safe();
    test_p2_4_chunked_mcap_replay();
    std::printf("checks=%u failures=%u\n", g_check_count, g_fail_count);
    return g_fail_count == 0u ? 0 : 1;
}
