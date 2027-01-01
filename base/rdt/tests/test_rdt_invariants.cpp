// cord-rdtc 5 套去标识化模板正向测试 + 18 条硬不变量负向测试 + 解析防御/多错误/集群/ABI 生成测试。
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

#ifndef CORD_RDTC_BIN
#define CORD_RDTC_BIN "cord-rdtc"
#endif
#ifndef CORD_EXAMPLES_DIR
#define CORD_EXAMPLES_DIR "base/rdt/examples"
#endif
#ifndef CORD_ABI_SLOTS_PATH
#define CORD_ABI_SLOTS_PATH "base/contracts/abi_slots.json"
#endif

namespace {

const char* kRdtc = CORD_RDTC_BIN;
const char* kExamples = CORD_EXAMPLES_DIR;
const char* kAbiSlots = CORD_ABI_SLOTS_PATH;

void init_runtime_paths() {
    if (const char* v = std::getenv("CORD_RDTC_BIN"); v != nullptr && v[0] != '\0') {
        kRdtc = v;
    }
    if (const char* v = std::getenv("CORD_EXAMPLES_DIR"); v != nullptr && v[0] != '\0') {
        kExamples = v;
    }
    if (const char* v = std::getenv("CORD_ABI_SLOTS_PATH"); v != nullptr && v[0] != '\0') {
        kAbiSlots = v;
    }
}

int g_failures = 0;
std::string g_tmpdir;

void fail(const std::string& name, const std::string& msg) {
    ++g_failures;
    std::cerr << "[FAIL] " << name << ": " << msg << "\n";
}

void pass(const std::string& name) {
    std::cout << "[PASS] " << name << "\n";
}

std::string read_file(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        return std::string();
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

bool write_file(const std::string& path, const std::string& content) {
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out) {
        return false;
    }
    out.write(content.data(), static_cast<std::streamsize>(content.size()));
    return out.good();
}

bool file_exists(const std::string& path) {
    struct stat st;
    return ::stat(path.c_str(), &st) == 0;
}

std::string shq(const std::string& s) {
    std::string out = "'";
    for (char c : s) {
        if (c == '\'') {
            out += "'\\''";
        } else {
            out.push_back(c);
        }
    }
    out.push_back('\'');
    return out;
}

int run_rdtc(const std::vector<std::string>& args, std::string& stderr_out) {
    std::string errfile = g_tmpdir + "/stderr.txt";
    std::string cmd = shq(kRdtc);
    for (const std::string& a : args) {
        cmd += " " + shq(a);
    }
    cmd += " >/dev/null 2>" + shq(errfile);
    int rc = std::system(cmd.c_str());
    stderr_out = read_file(errfile);
    if (rc == -1) {
        return -1;
    }
    if (WIFEXITED(rc)) {
        return WEXITSTATUS(rc);
    }
    return -1;
}

bool replace_once(std::string& s, const std::string& from, const std::string& to) {
    std::size_t pos = s.find(from);
    if (pos == std::string::npos) {
        return false;
    }
    s.replace(pos, from.size(), to);
    return true;
}

bool erase_between(std::string& s, const std::string& begin_marker, const std::string& end_marker) {
    std::size_t a = s.find(begin_marker);
    if (a == std::string::npos) {
        return false;
    }
    std::size_t b = s.find(end_marker, a);
    if (b == std::string::npos) {
        return false;
    }
    s.erase(a, b - a);
    return true;
}

std::string extract_json_string(const std::string& json, const std::string& key) {
    std::string pat = "\"" + key + "\": \"";
    std::size_t pos = json.find(pat);
    if (pos == std::string::npos) {
        return std::string();
    }
    pos += pat.size();
    std::size_t end = json.find('"', pos);
    if (end == std::string::npos) {
        return std::string();
    }
    return json.substr(pos, end - pos);
}

uint64_t extract_json_uint_after(const std::string& json, std::size_t pos, const std::string& key) {
    std::string pat = "\"" + key + "\": ";
    std::size_t p = json.find(pat, pos);
    if (p == std::string::npos) {
        return 0;
    }
    p += pat.size();
    uint64_t val = 0;
    while (p < json.size() && json[p] >= '0' && json[p] <= '9') {
        val = val * 10u + static_cast<uint64_t>(json[p] - '0');
        ++p;
    }
    return val;
}

std::string extract_define(const std::string& header, const std::string& name) {
    std::string pat = "#define " + name + " ";
    std::size_t pos = header.find(pat);
    if (pos == std::string::npos) {
        return std::string();
    }
    pos += pat.size();
    std::size_t end = header.find('\n', pos);
    if (end == std::string::npos) {
        end = header.size();
    }
    std::string tok = header.substr(pos, end - pos);
    while (!tok.empty() && (tok.back() == ' ' || tok.back() == '\r')) {
        tok.pop_back();
    }
    return tok;
}

std::string extract_group_fault_scope(const std::string& json, const std::string& group_name) {
    std::size_t ag = json.find("\"actuator_groups\": [");
    if (ag == std::string::npos) {
        return std::string();
    }
    std::string pat = "\"name\": \"" + group_name + "\"";
    std::size_t p = json.find(pat, ag);
    if (p == std::string::npos) {
        return std::string();
    }
    std::size_t fs = json.find("\"fault_scope\": \"", p);
    if (fs == std::string::npos) {
        return std::string();
    }
    fs += std::string("\"fault_scope\": \"").size();
    std::size_t end = json.find('"', fs);
    if (end == std::string::npos) {
        return std::string();
    }
    return json.substr(fs, end - fs);
}

uint64_t fnv1a_64_ref(const std::string& s) {
    uint64_t h = 14695981039346656037ULL;
    for (unsigned char c : s) {
        h ^= static_cast<uint64_t>(c);
        h *= 1099511628211ULL;
    }
    return h;
}

void expect_validate_ok(const std::string& name, const std::string& robot_path,
                        const std::string& deploy_path) {
    std::string err;
    int rc =
        run_rdtc({"validate", "--robot", robot_path, "--deploy", deploy_path, "--abi-slots", kAbiSlots}, err);
    if (rc != 0) {
        fail(name, "期望通过但失败:\n" + err);
        return;
    }
    pass(name);
}

void expect_validate_fail(const std::string& name, const std::string& robot_path,
                          const std::string& deploy_path, const std::vector<std::string>& tokens) {
    std::string err;
    int rc =
        run_rdtc({"validate", "--robot", robot_path, "--deploy", deploy_path, "--abi-slots", kAbiSlots}, err);
    if (rc == 0) {
        fail(name, "期望失败但返回 0");
        return;
    }
    for (const std::string& t : tokens) {
        if (err.find(t) == std::string::npos) {
            fail(name, "stderr 缺少期望标记 '" + t + "'，实际:\n" + err);
            return;
        }
    }
    pass(name);
}

void expect_compile_ok(const std::string& name, const std::string& robot_path, const std::string& deploy_path,
                       const std::string& out_json, const std::string& out_header) {
    std::string err;
    int rc = run_rdtc({"compile", "--robot", robot_path, "--deploy", deploy_path, "--abi-slots", kAbiSlots,
                       "--out", out_json, "--emit-rtos-header", out_header},
                      err);
    if (rc != 0) {
        fail(name, "期望编译通过但失败:\n" + err);
        return;
    }
    if (read_file(out_json).empty() || read_file(out_header).empty()) {
        fail(name, "未产出 resolved_rdt.json 或 cord_rdt_layout.h");
        return;
    }
    pass(name);
}

void run_negative_case(const std::string& name, const std::string& tag, const std::string& robot_src,
                       const std::string& deploy_src, bool mutate_robot, const std::string& from,
                       const std::string& to) {
    std::string robot = robot_src;
    std::string deploy = deploy_src;
    std::string& target = mutate_robot ? robot : deploy;
    if (!replace_once(target, from, to)) {
        fail(name, "测试构造失败：未找到待替换片段: " + from);
        return;
    }
    std::string rp = g_tmpdir + "/" + name + "_robot.yaml";
    std::string dp = g_tmpdir + "/" + name + "_deploy.yaml";
    if (!write_file(rp, robot) || !write_file(dp, deploy)) {
        fail(name, "无法写入临时 YAML");
        return;
    }
    expect_validate_fail(name, rp, dp, {tag});
}

}  // namespace

int main() {
    init_runtime_paths();
    std::string pid_s = std::to_string(static_cast<long long>(::getpid()));
    g_tmpdir = "/tmp/pib_test_" + pid_s;
    ::mkdir(g_tmpdir.c_str(), 0755);

    const std::vector<std::string> templates = {"mixed_bus_biped", "wheeled_biped", "canfd_biped",
                                                "dual_ec_biped", "minimal_quadruped"};
    const std::string mixed_dir = std::string(kExamples) + "/mixed_bus_biped";
    const std::string minimal_dir = std::string(kExamples) + "/minimal_quadruped";
    const std::string mixed_robot = mixed_dir + "/robot.yaml";
    const std::string mixed_deploy = mixed_dir + "/deploy.yaml";
    const std::string minimal_robot = minimal_dir + "/robot.yaml";
    const std::string minimal_deploy = minimal_dir + "/deploy.yaml";

    std::string mixed_robot_src = read_file(mixed_robot);
    std::string mixed_deploy_src = read_file(mixed_deploy);
    std::string minimal_robot_src = read_file(minimal_robot);
    std::string minimal_deploy_src = read_file(minimal_deploy);
    if (mixed_robot_src.empty() || mixed_deploy_src.empty() || minimal_robot_src.empty() ||
        minimal_deploy_src.empty()) {
        std::cerr << "无法读取示例配置文件\n";
        return 2;
    }

    // ---------- 5 套模板正向编译 + 确定性复跑 ----------
    std::string mixed_json;
    std::string mixed_hdr;
    for (const std::string& t : templates) {
        std::string dir = std::string(kExamples) + "/" + t;
        std::string rp = dir + "/robot.yaml";
        std::string dp = dir + "/deploy.yaml";
        std::string urdf = dir + "/kinematics.urdf";
        if (!file_exists(rp) || !file_exists(dp) || !file_exists(urdf)) {
            fail("positive_template_files_" + t, "缺少 robot.yaml/deploy.yaml/kinematics.urdf");
            continue;
        }
        std::string oj1 = g_tmpdir + "/" + t + "_1.json";
        std::string oh1 = g_tmpdir + "/" + t + "_1.h";
        std::string oj2 = g_tmpdir + "/" + t + "_2.json";
        std::string oh2 = g_tmpdir + "/" + t + "_2.h";
        expect_compile_ok("positive_compile_" + t, rp, dp, oj1, oh1);
        expect_compile_ok("positive_compile_repeat_" + t, rp, dp, oj2, oh2);
        if (read_file(oj1) != read_file(oj2) || read_file(oh1) != read_file(oh2)) {
            fail("positive_determinism_" + t, "两遍编译产出不是逐字节相同");
        } else {
            pass("positive_determinism_" + t);
        }
        if (t == "mixed_bus_biped") {
            mixed_json = oj1;
            mixed_hdr = oh1;
        }
    }

    // ---------- 回归：snapshot_ring 几何（minimal_quadruped count=12, total>=25792） ----------
    {
        std::string qjson = read_file(g_tmpdir + "/minimal_quadruped_1.json");
        std::size_t pos = qjson.find("\"name\": \"cord/actuator/main/state\"");
        if (pos == std::string::npos) {
            fail("positive_snapshot_geometry", "未找到 cord/actuator/main/state 通道");
        } else {
            uint64_t count = extract_json_uint_after(qjson, pos, "count");
            uint64_t total = extract_json_uint_after(qjson, pos, "total_bytes");
            if (count != 12u || total < 25792u) {
                fail("positive_snapshot_geometry",
                     "count=" + std::to_string(count) + " total_bytes=" + std::to_string(total));
            } else {
                pass("positive_snapshot_geometry");
            }
        }
    }

    // ---------- 回归：layout header 中 HASH 与 HASH_U64 数值一致 ----------
    {
        std::string hdr = read_file(mixed_hdr);
        std::string lh = extract_define(hdr, "CORD_LAYOUT_HASH");
        std::string lh64 = extract_define(hdr, "CORD_LAYOUT_HASH_U64");
        std::string ich = extract_define(hdr, "CORD_IC_LAYOUT_HASH");
        std::string ich64 = extract_define(hdr, "CORD_IC_LAYOUT_HASH_U64");
        if (lh.empty() || lh != lh64 || ich.empty() || ich != ich64) {
            fail("positive_layout_header_hash_consistency",
                 "LAYOUT_HASH=" + lh + " U64=" + lh64 + " IC=" + ich + " IC_U64=" + ich64);
        } else {
            pass("positive_layout_header_hash_consistency");
        }
    }

    // ---------- 回归：FNV-1a 64 标准向量与 frame_id_hash ----------
    {
        bool ok = fnv1a_64_ref("foobar") == 0x85944171f73967e8ULL;
        std::string mjson = read_file(mixed_json);
        std::size_t dev_pos = mjson.find("\"devices\": [");
        std::size_t imu_pos = (dev_pos == std::string::npos) ? std::string::npos
                                                             : mjson.find("\"name\": \"imu_torso\"", dev_pos);
        uint64_t got =
            (imu_pos == std::string::npos) ? 0 : extract_json_uint_after(mjson, imu_pos, "frame_id_hash");
        uint64_t expect = fnv1a_64_ref("imu_torso_link");
        if (!ok || got != expect) {
            fail("positive_fnv1a64_vector", "foobar/imu_torso_link 校验失败 got=" + std::to_string(got) +
                                                " expect=" + std::to_string(expect));
        } else {
            pass("positive_fnv1a64_vector");
        }
    }

    // ---------- 回归：action_chunk 尺寸完整容纳步数组 ----------
    {
        std::string mjson = read_file(mixed_json);
        std::size_t pos = mjson.find("\"name\": \"cord/motion/policy/action_chunk\"");
        if (pos == std::string::npos) {
            fail("positive_action_chunk_geometry", "未找到 action_chunk 通道");
        } else {
            uint64_t stride = extract_json_uint_after(mjson, pos, "stride");
            uint64_t total = extract_json_uint_after(mjson, pos, "total_bytes");
            uint64_t max_horizon = extract_json_uint_after(mjson, pos, "max_horizon");
            uint64_t step_stride = extract_json_uint_after(mjson, pos, "step_stride");
            uint64_t ring_depth = extract_json_uint_after(mjson, pos, "ring_depth");
            uint64_t expect_stride = ((128u + max_horizon * step_stride) + 63u) & ~63u;
            uint64_t min_total = 192u + (128u + max_horizon * step_stride) * ring_depth;
            if (max_horizon == 0u || step_stride == 0u || stride != expect_stride || total < min_total) {
                fail("positive_action_chunk_geometry", "stride=" + std::to_string(stride) +
                                                           " expect=" + std::to_string(expect_stride) +
                                                           " total=" + std::to_string(total));
            } else {
                pass("positive_action_chunk_geometry");
            }
        }
        // 非法 max_horizon: 0 被拦截
        std::string robot = mixed_robot_src;
        if (!replace_once(robot, "max_horizon: 32", "max_horizon: 0")) {
            fail("neg_action_chunk_zero_horizon", "无法构造 max_horizon=0");
        } else {
            std::string rp = g_tmpdir + "/bad_ac_robot.yaml";
            write_file(rp, robot);
            expect_validate_fail("neg_action_chunk_zero_horizon", rp, mixed_deploy,
                                 {"RDT_E403", "max_horizon"});
        }
    }

    // ---------- 回归：resolved_rdt.json 承诺字段 ----------
    {
        std::string mjson = read_file(mixed_json);
        bool ok = mjson.find("\"control_service\": \"cord/sys/control/rpc\"") != std::string::npos &&
                  mjson.find("\"bsp_profile\": \"generic_x86_rt\"") != std::string::npos &&
                  mjson.find("\"solved_output_limits\": [") != std::string::npos &&
                  mjson.find("\"solved_output_direction\": [") != std::string::npos &&
                  mjson.find("\"effort_limit\": ") != std::string::npos &&
                  mjson.find("\"velocity_limit\": ") != std::string::npos;
        if (!ok) {
            fail("positive_resolved_fields", "resolved_rdt.json 缺少承诺字段");
        } else {
            pass("positive_resolved_fields");
        }
    }

    // ---------- ic_layout_hash 在增删 USB 相机后保持不变 ----------
    {
        std::string base_json = read_file(mixed_json);
        std::string base_ic = extract_json_string(base_json, "ic_layout_hash");
        std::string base_layout = extract_json_string(base_json, "layout_hash");

        std::string no_cam = mixed_robot_src;
        if (!erase_between(no_cam, "  - name: camera_head", "\ntransforms:")) {
            fail("positive_camera_remove", "无法删除相机设备块");
        } else {
            std::string rp = g_tmpdir + "/nocam_robot.yaml";
            std::string oj = g_tmpdir + "/nocam.json";
            std::string oh = g_tmpdir + "/nocam.h";
            write_file(rp, no_cam);
            expect_compile_ok("positive_camera_remove_compile", rp, mixed_deploy, oj, oh);
            std::string ic = extract_json_string(read_file(oj), "ic_layout_hash");
            if (ic.empty() || ic != base_ic) {
                fail("positive_camera_remove_ic_hash",
                     "删除相机后 ic_layout_hash 变化: " + base_ic + " -> " + ic);
            } else {
                pass("positive_camera_remove_ic_hash");
            }
            std::string lay = extract_json_string(read_file(oj), "layout_hash");
            if (lay == base_layout) {
                fail("positive_camera_remove_layout_hash", "删除相机后 layout_hash 未变化");
            } else {
                pass("positive_camera_remove_layout_hash");
            }
        }

        std::string add_cam = mixed_robot_src;
        std::string extra =
            "  - name: camera_aux\n"
            "    channel_instance: cam_aux\n"
            "    profile: rgbd_cam_usb\n"
            "    slot: \"aux_camera\"\n"
            "    frame_id: \"aux_camera_optical_link\"\n";
        if (!replace_once(add_cam, "\ntransforms:", "\n" + extra + "\ntransforms:")) {
            fail("positive_camera_add", "无法插入第二台相机");
        } else {
            std::string rp = g_tmpdir + "/addcam_robot.yaml";
            std::string oj = g_tmpdir + "/addcam.json";
            std::string oh = g_tmpdir + "/addcam.h";
            write_file(rp, add_cam);
            expect_compile_ok("positive_camera_add_compile", rp, mixed_deploy, oj, oh);
            std::string ic = extract_json_string(read_file(oj), "ic_layout_hash");
            if (ic.empty() || ic != base_ic) {
                fail("positive_camera_add_ic_hash",
                     "新增相机后 ic_layout_hash 变化: " + base_ic + " -> " + ic);
            } else {
                pass("positive_camera_add_ic_hash");
            }
        }
    }

    // ---------- 18 条不变量负向用例 ----------
    run_negative_case("neg_inv01", "INV-01", mixed_robot_src, mixed_deploy_src, true,
                      "  cia402_servo_large:\n    class: rotary_actuator",
                      "  cia402_servo_large:\n    profile: mit_can_medium\n    class: rotary_actuator");
    run_negative_case("neg_inv02", "INV-02", mixed_robot_src, mixed_deploy_src, false, "driver: igh",
                      "driver: socketcan");
    run_negative_case("neg_inv03", "INV-03", mixed_robot_src, mixed_deploy_src, true,
                      "      vendor_id: 0x00001001", "      vendor_id: 0x00000000");
    run_negative_case("neg_inv04", "INV-04", mixed_robot_src, mixed_deploy_src, true,
                      "can: { can_id: 0x20, rx_id_offset: 0x10 }",
                      "can: { can_id: 0x80, rx_id_offset: 0x10 }");
    run_negative_case("neg_inv05", "INV-05", mixed_robot_src, mixed_deploy_src, true, "duplex: full",
                      "duplex: half");
    run_negative_case(
        "neg_inv06", "INV-06", mixed_robot_src, mixed_deploy_src, true,
        "limits: { pos_limit: [-1.2, 1.2], effort_limit: 90.0, position_confirm_effort: 45.0 }",
        "limits: { pos_limit: [-1.4, 1.2], effort_limit: 90.0, position_confirm_effort: 45.0 }");
    run_negative_case("neg_inv07", "INV-07", mixed_robot_src, mixed_deploy_src, true,
                      "{ slot: 0, joint_name: waist_yaw_joint, source: direct, ref: waist_yaw_m, direction: "
                      "1, ignore: false }",
                      "{ slot: 0, joint_name: waist_yaw_joint, source: direct, ref: leg_l_ankle_m0, "
                      "direction: 1, ignore: false }");
    run_negative_case("neg_inv08", "INV-08", mixed_robot_src, mixed_deploy_src, true,
                      "{ axis: 1, device: leg_l_ankle_m1, direction: -1, fixed_offset: 0.02 }",
                      "{ axis: 2, device: leg_l_ankle_m1, direction: -1, fixed_offset: 0.02 }");
    run_negative_case(
        "neg_inv09", "INV-09", mixed_robot_src, mixed_deploy_src, true,
        "  - { name: lower,      fault_scope: global, cycle_us: 1000,  heartbeat_timeout_ms: 20 }",
        "  - { name: lower,      fault_scope: global, cycle_us: 1000,  heartbeat_timeout_ms: 20, "
        "cascade_from: [upper] }");
    run_negative_case(
        "neg_inv10", "INV-10", mixed_robot_src, mixed_deploy_src, true,
        "    frame_id: \"imu_torso_link\"\n    safety_critical: true\n    required_for_start: true",
        "    frame_id: \"imu_torso_link\"\n    safety_critical: true\n    required_for_start: false");
    run_negative_case("neg_inv11", "INV-11", mixed_robot_src, mixed_deploy_src, true,
                      "    profile: rgbd_cam_usb\n    slot: \"head_camera\"",
                      "    profile: rgbd_cam_usb\n    bus: ec_main\n    slot: \"head_camera\"");
    run_negative_case("neg_inv12", "INV-12", mixed_robot_src, mixed_deploy_src, false,
                      "isolated_cpus: [1, 2, 3]", "isolated_cpus: [0, 1, 2, 3]");
    {
        std::string deploy = mixed_deploy_src;
        const std::string from =
            "    - { channel: \"cord/actuator/lower/state\",       direction: export, rate_hz: 100, "
            "qos_class: ctrl }";
        const std::string to =
            "    - { channel: \"cord/actuator/lower/state\",       direction: export, rate_hz: 100, "
            "qos_class: ctrl }\n"
            "    - { channel: \"cord/actuator/lower/state\",       direction: import, rate_hz: 100, "
            "qos_class: ctrl }";
        if (!replace_once(deploy, from, to)) {
            fail("neg_inv13", "无法构造 INV-13 违规");
        } else {
            std::string rp = g_tmpdir + "/neg_inv13_robot.yaml";
            std::string dp = g_tmpdir + "/neg_inv13_deploy.yaml";
            write_file(rp, mixed_robot_src);
            write_file(dp, deploy);
            expect_validate_fail("neg_inv13", rp, dp, {"INV-13"});
        }
    }
    run_negative_case(
        "neg_inv14", "INV-14", mixed_robot_src, mixed_deploy_src, false,
        "master_clock: { source: ethercat_dc, bus: ec_main, period_us: 1000, dc_pll_enabled: true }",
        "master_clock: { source: ethercat_dc, bus: ec_main, period_us: 2000, dc_pll_enabled: true }");
    run_negative_case("neg_inv15", "INV-15", mixed_robot_src, mixed_deploy_src, false,
                      "allow_missing_or_zero: false", "allow_missing_or_zero: true");
    run_negative_case("neg_inv16", "INV-16", mixed_robot_src, mixed_deploy_src, true,
                      "frame_id: \"head_camera_optical_link\"", "frame_id: \"HeadCamera\"");
    run_negative_case("neg_inv17", "INV-17", mixed_robot_src, mixed_deploy_src, true,
                      "channel_instance: cam_head", "channel_instance: cam-head");
    run_negative_case("neg_inv18", "INV-18", mixed_robot_src, mixed_deploy_src, false, "safety_slot: 11",
                      "safety_slot: 0");

    // ---------- 解析防御用例 ----------
    {
        std::string robot = "schema_version: \"1.0\"\n" + mixed_robot_src;
        std::string rp = g_tmpdir + "/dupkey_robot.yaml";
        write_file(rp, robot);
        expect_validate_fail("neg_duplicate_key", rp, mixed_deploy, {"RDT_E103"});
    }
    {
        std::string robot = mixed_robot_src + "\nbogus_key: 1\n";
        std::string rp = g_tmpdir + "/unknown_robot.yaml";
        write_file(rp, robot);
        expect_validate_fail("neg_unknown_key", rp, mixed_deploy, {"RDT_E120"});
    }
    {
        std::string robot = "schema_version: \"1.0\"\nrobot: { model: \"x\", revision: \"v1\" }\ndeep: ";
        for (int i = 0; i < 40; ++i) {
            robot.push_back('[');
        }
        for (int i = 0; i < 40; ++i) {
            robot.push_back(']');
        }
        robot.push_back('\n');
        std::string rp = g_tmpdir + "/deep_robot.yaml";
        write_file(rp, robot);
        expect_validate_fail("neg_depth_limit", rp, mixed_deploy, {"RDT_E102"});
    }

    // ---------- 多错误一次收集 ----------
    {
        std::string robot = mixed_robot_src;
        bool ok = replace_once(robot, "      vendor_id: 0x00001001", "      vendor_id: 0x00000000");
        ok = ok &&
             replace_once(
                 robot,
                 "limits: { pos_limit: [-1.2, 1.2], effort_limit: 90.0, position_confirm_effort: 45.0 }",
                 "limits: { pos_limit: [-1.4, 1.2], effort_limit: 90.0, position_confirm_effort: 45.0 }");
        ok =
            ok &&
            replace_once(
                robot,
                "    frame_id: \"imu_torso_link\"\n    safety_critical: true\n    required_for_start: true",
                "    frame_id: \"imu_torso_link\"\n    safety_critical: true\n    required_for_start: false");
        if (!ok) {
            fail("neg_multi_error_collect", "无法构造 3 处违规");
        } else {
            std::string rp = g_tmpdir + "/multi_robot.yaml";
            write_file(rp, robot);
            expect_validate_fail("neg_multi_error_collect", rp, mixed_deploy, {"INV-03", "INV-06", "INV-10"});
        }
    }

    // ---------- 回归：ethercat.startup_sdos_append 冲突 ----------
    run_negative_case(
        "neg_inv01_ethercat_sdos_conflict", "INV-01", mixed_robot_src, mixed_deploy_src, true,
        "        - { index: 0x6072, subindex: 0x00, type: u16, value: 800, complete_access: false }",
        "        - { index: 0x60C2, subindex: 0x01, type: u16, value: 800, complete_access: false }");

    // ---------- 回归：跨 Domain 混槽 ----------
    run_negative_case("neg_inv09_cross_domain", "INV-09", mixed_robot_src, mixed_deploy_src, true,
                      "  - name: upper\n    domain: upper", "  - name: upper\n    domain: lower");

    // ---------- 回归：组 fault_scope 省略时继承 Domain ----------
    {
        std::string robot = mixed_robot_src;
        if (!replace_once(robot, "  - name: lower\n    domain: lower\n    fault_scope: global",
                          "  - name: lower\n    domain: lower")) {
            fail("positive_fault_scope_inherit", "无法构造省略 fault_scope 的用例");
        } else {
            std::string rp = g_tmpdir + "/inherit_robot.yaml";
            std::string oj = g_tmpdir + "/inherit.json";
            std::string oh = g_tmpdir + "/inherit.h";
            write_file(rp, robot);
            expect_compile_ok("positive_fault_scope_inherit_compile", rp, mixed_deploy, oj, oh);
            std::string fs = extract_group_fault_scope(read_file(oj), "lower");
            if (fs != "global") {
                fail("positive_fault_scope_inherit", "期望继承 global，实际: " + fs);
            } else {
                pass("positive_fault_scope_inherit");
            }
        }
    }

    // ---------- 回归：跨行流式 YAML ----------
    {
        std::string robot = minimal_robot_src;
        const std::string from =
            "  - { name: fl_hip_m,   profile: mit_canfd_medium, bus: can_main, direction: 1,  can: { can_id: "
            "0x001 }, limits: { pos_limit: [-0.8, 0.8] } }";
        const std::string to =
            "  - {\n"
            "      name: fl_hip_m,\n"
            "      profile: mit_canfd_medium,\n"
            "      bus: can_main,\n"
            "      direction: 1,\n"
            "      can: { can_id: 0x001 },\n"
            "      limits: { pos_limit: [\n"
            "        -0.8,\n"
            "        0.8\n"
            "      ] }\n"
            "    }";
        if (!replace_once(robot, from, to)) {
            fail("positive_multiline_flow", "无法构造跨行流式 YAML");
        } else {
            std::string rp = g_tmpdir + "/multiline_robot.yaml";
            write_file(rp, robot);
            expect_validate_ok("positive_multiline_flow", rp, minimal_deploy);
        }
    }

    // ---------- 回归：CAN 离散点 ID（can_id + rx_id_offset 不误判为连续区间） ----------
    {
        std::string robot =
            "schema_version: \"1.0\"\n"
            "robot: { model: \"cantest\", revision: \"v1\" }\n"
            "buses:\n"
            "  - { name: can_main, type: can, bitrate: 1000000, can_fd: false, cycle_us: 1000 }\n"
            "profiles:\n"
            "  mit_can_medium:\n"
            "    class: rotary_actuator\n"
            "    joint_type: revolute\n"
            "    exec_class: rt\n"
            "    compatible: \"generic,mit-can-actuator\"\n"
            "    safety_critical: true\n"
            "    required_for_start: true\n"
            "    motor_specs: { gear_ratio: 18.0, encoder_bits: 14, rated_effort: 20.0, peak_effort: 48.0, "
            "max_velocity: 18.0 }\n"
            "    mechanical_limits: [-1.75, 1.75]\n"
            "    limits: { effort_limit: 36.0, velocity_limit: 15.0, pos_gain: [60.0, 2.5] }\n"
            "    can:\n"
            "      frame_format: standard\n"
            "      rx_id_offset: 0x100\n"
            "      mit_bounds: { pos_rad: [-12.5, 12.5], vel_rad_s: [-30.0, 30.0], torque_nm: [-48.0, 48.0], "
            "kp: [0.0, 500.0], kd: [0.0, 5.0] }\n"
            "devices:\n"
            "  - { name: a_m, profile: mit_can_medium, bus: can_main, direction: 1, can: { can_id: 0x01 }, "
            "limits: { pos_limit: [-1.0, 1.0] } }\n"
            "  - { name: b_m, profile: mit_can_medium, bus: can_main, direction: 1, can: { can_id: 0x02 }, "
            "limits: { pos_limit: [-1.0, 1.0] } }\n"
            "channel_bindings:\n"
            "  joints:\n"
            "    ring_depth: 16\n"
            "    cmd_timeout_ms: 20\n"
            "    cmd_timeout_action: fault\n"
            "    slots:\n"
            "      - { slot: 0, joint_name: a_joint, source: direct, ref: a_m, direction: 1, ignore: false "
            "}\n"
            "      - { slot: 1, joint_name: b_joint, source: direct, ref: b_m, direction: 1, ignore: false "
            "}\n";
        std::string deploy = minimal_deploy_src;
        bool ok = replace_once(deploy, "robot_model: \"tpl_minimal_quadruped\"", "robot_model: \"cantest\"");
        ok = ok && replace_once(deploy, "robot_id: \"quad_01\"", "robot_id: \"cantest_01\"");
        ok = ok && replace_once(deploy, "node_id: \"quad_ctrl\"", "node_id: \"cantest_ctrl\"");
        if (!ok) {
            fail("positive_can_discrete_points", "无法构造 CAN 离散点用例");
        } else {
            std::string rp = g_tmpdir + "/can_discrete_robot.yaml";
            std::string dp = g_tmpdir + "/can_discrete_deploy.yaml";
            write_file(rp, robot);
            write_file(dp, deploy);
            expect_validate_ok("positive_can_discrete_points", rp, dp);
        }
    }

    // ---------- 回归：robot.yaml 子段拼错键名 ----------
    run_negative_case("neg_subsection_typo", "RDT_E120", mixed_robot_src, mixed_deploy_src, true,
                      "    mechanical_limits: [-1.35, 1.35]", "    mechanical_limts: [-1.35, 1.35]");

    // ---------- 回归：数字字段拒绝字符串冒充与浮点截断 ----------
    run_negative_case("neg_numeric_string", "RDT_E120", mixed_robot_src, mixed_deploy_src, true,
                      "cycle_us: 1000", "cycle_us: \"1000\"");
    run_negative_case("neg_numeric_float_in_int_field", "RDT_E120", mixed_robot_src, mixed_deploy_src, true,
                      "cycle_us: 1000", "cycle_us: 1000.9");

    // ---------- cluster：双板正常闭环通过 + 多源/转发闭环拦截 ----------
    {
        auto make_node_b = [&](const std::string& routes) -> std::string {
            std::string d = minimal_deploy_src;
            bool ok = replace_once(d, "node_id: \"quad_ctrl\"", "node_id: \"peer_node\"");
            ok = ok && replace_once(d, "robot_id: \"quad_01\"", "robot_id: \"quad_02\"");
            ok = ok && replace_once(d, "linkd:\n  enabled: false\n",
                                    "linkd:\n"
                                    "  enabled: true\n"
                                    "  bind_ifname: \"eth0\"\n"
                                    "  cpus: [0]\n"
                                    "  routes:\n" +
                                        routes);
            if (!ok) {
                return std::string();
            }
            return d;
        };
        std::string normal_routes =
            "    - { channel: \"cord/actuator/lower/state\", direction: import, rate_hz: 100, qos_class: "
            "ctrl }\n"
            "    - { channel: \"cord/sensor/cam_head/color\", direction: import, rate_hz: 30, "
            "qos_class: bulk }\n";
        std::string b_normal = make_node_b(normal_routes);
        if (b_normal.empty()) {
            fail("positive_cluster_two_board", "无法构造节点 B deploy");
        } else {
            std::string dp = g_tmpdir + "/node_b_normal.yaml";
            write_file(dp, b_normal);
            std::string err;
            int rc = run_rdtc({"cluster", "--abi-slots", kAbiSlots, "--node",
                               mixed_robot + ":" + mixed_deploy, "--node", minimal_robot + ":" + dp},
                              err);
            if (rc != 0) {
                fail("positive_cluster_two_board", "正常双板闭环被误拦:\n" + err);
            } else {
                pass("positive_cluster_two_board");
            }
        }
        std::string multi_routes =
            "    - { channel: \"cord/actuator/lower/state\", direction: export, rate_hz: 100, qos_class: "
            "ctrl }\n"
            "    - { channel: \"cord/motion/policy/action_chunk\", direction: export, rate_hz: 50, "
            "qos_class: ctrl }\n";
        std::string b_multi = make_node_b(multi_routes);
        if (b_multi.empty()) {
            fail("neg_cluster_multi_source", "无法构造节点 B deploy");
        } else {
            std::string dp = g_tmpdir + "/node_b_multi.yaml";
            write_file(dp, b_multi);
            std::string err;
            int rc = run_rdtc({"cluster", "--abi-slots", kAbiSlots, "--node",
                               mixed_robot + ":" + mixed_deploy, "--node", minimal_robot + ":" + dp},
                              err);
            if (rc == 0 || err.find("INV-13") == std::string::npos ||
                err.find("多个导出来源") == std::string::npos) {
                fail("neg_cluster_multi_source",
                     "期望多源导出被拦截，实际 rc=" + std::to_string(rc) + ":\n" + err);
            } else {
                pass("neg_cluster_multi_source");
            }
        }
        std::string fwd_routes =
            "    - { channel: \"cord/actuator/lower/state\", direction: import, rate_hz: 100, qos_class: "
            "ctrl }\n"
            "    - { channel: \"cord/actuator/lower/state\", direction: export, rate_hz: 100, qos_class: "
            "ctrl }\n";
        std::string b_fwd = make_node_b(fwd_routes);
        if (b_fwd.empty()) {
            fail("neg_cluster_forwarding_loop", "无法构造节点 B deploy");
        } else {
            std::string dp = g_tmpdir + "/node_b_fwd.yaml";
            write_file(dp, b_fwd);
            std::string err;
            int rc = run_rdtc({"cluster", "--abi-slots", kAbiSlots, "--node",
                               mixed_robot + ":" + mixed_deploy, "--node", minimal_robot + ":" + dp},
                              err);
            if (rc == 0 || err.find("INV-13") == std::string::npos ||
                err.find("转发闭环") == std::string::npos) {
                fail("neg_cluster_forwarding_loop",
                     "期望转发闭环被拦截，实际 rc=" + std::to_string(rc) + ":\n" + err);
            } else {
                pass("neg_cluster_forwarding_loop");
            }
        }
        std::string cycle_routes =
            "    - { channel: \"cord/actuator/lower/state\", direction: import, rate_hz: 100, qos_class: "
            "ctrl }\n"
            "    - { channel: \"cord/motion/policy/action_chunk\", direction: export, rate_hz: 50, "
            "qos_class: ctrl }\n";
        std::string b_cycle = make_node_b(cycle_routes);
        if (b_cycle.empty()) {
            fail("neg_cluster_cycle", "无法构造节点 B deploy");
        } else {
            std::string dp = g_tmpdir + "/node_b_cycle.yaml";
            write_file(dp, b_cycle);
            std::string err;
            int rc = run_rdtc({"cluster", "--abi-slots", kAbiSlots, "--node",
                               mixed_robot + ":" + mixed_deploy, "--node", minimal_robot + ":" + dp},
                              err);
            if (rc == 0 || err.find("RDT_E313") == std::string::npos ||
                err.find("INV-13") == std::string::npos || err.find("环路") == std::string::npos) {
                fail("neg_cluster_cycle",
                     "期望两节点互导成环被 INV-13 拒绝，实际 rc=" + std::to_string(rc) + ":\n" + err);
            } else {
                pass("neg_cluster_cycle");
            }
        }
    }

    // ---------- JSON 重复键 fail-closed ----------
    {
        std::string abi_src = read_file(kAbiSlots);
        std::string dup = "{\n  \"schema_version\": \"1.0\",\n  \"schema_version\": \"1.0\",\n";
        std::size_t brace = abi_src.find('{');
        if (brace == std::string::npos) {
            fail("neg_json_duplicate_key", "无法读取 abi_slots.json");
        } else {
            std::string bad_abi = abi_src;
            bad_abi.replace(brace, 1, dup);
            std::string bp = g_tmpdir + "/bad_abi.json";
            write_file(bp, bad_abi);
            std::string err;
            int rc = run_rdtc({"--emit-abi-check", "--abi-slots", bp, "--out-c", g_tmpdir + "/bad.c",
                               "--out-cpp", g_tmpdir + "/bad.cpp"},
                              err);
            if (rc == 0 || err.find("RDT_E110") == std::string::npos) {
                fail("neg_json_duplicate_key",
                     "期望 JSON 重复键被拦截，实际 rc=" + std::to_string(rc) + ":\n" + err);
            } else {
                pass("neg_json_duplicate_key");
            }
        }
    }

    // ---------- --emit-abi-check 生成校验（覆盖全部常量与 pod 尺寸） ----------
    {
        std::string out_c = g_tmpdir + "/abi_check.c";
        std::string out_cpp = g_tmpdir + "/abi_check.cpp";
        std::string err;
        int rc = run_rdtc(
            {"--emit-abi-check", "--abi-slots", kAbiSlots, "--out-c", out_c, "--out-cpp", out_cpp}, err);
        if (rc != 0) {
            fail("emit_abi_check", "生成失败:\n" + err);
        } else {
            std::string c_src = read_file(out_c);
            std::string cpp_src = read_file(out_cpp);
            bool ok = !c_src.empty() && c_src == cpp_src &&
                      c_src.find("#include <stddef.h>") != std::string::npos &&
                      c_src.find("#include \"cord/cord.h\"") != std::string::npos &&
                      c_src.find("CORD_STATIC_ASSERT") != std::string::npos &&
                      c_src.find("int main(void) { return 0; }") != std::string::npos &&
                      c_src.find("sizeof(cord_joint_state_t) == 128u") != std::string::npos &&
                      c_src.find("offsetof(cord_shm_hdr_t, magic) == 0u") != std::string::npos &&
                      c_src.find("CORD_ABI_VERSION_MAJOR") != std::string::npos &&
                      c_src.find("CORD_ABI_VERSION_MINOR") != std::string::npos;
            // 校验 abi_slots.json constants 段中的每个常量名都出现在生成源中
            std::string abi_src = read_file(kAbiSlots);
            std::size_t cs = abi_src.find("\"constants\": [");
            std::size_t ce = (cs == std::string::npos) ? std::string::npos : abi_src.find("],", cs);
            if (cs != std::string::npos && ce != std::string::npos) {
                std::string section = abi_src.substr(cs, ce - cs);
                std::size_t p = 0;
                while ((p = section.find("\"name\": \"", p)) != std::string::npos) {
                    p += std::string("\"name\": \"").size();
                    std::size_t e = section.find('"', p);
                    if (e == std::string::npos) {
                        break;
                    }
                    std::string cname = section.substr(p, e - p);
                    if (c_src.find(cname) == std::string::npos) {
                        ok = false;
                        break;
                    }
                    p = e;
                }
            }
            if (!ok) {
                fail("emit_abi_check", "生成内容不符合预期");
            } else {
                pass("emit_abi_check");
            }
        }
    }

    // 清理本次临时目录
    std::string cleanup = "rm -rf " + shq(g_tmpdir);
    int cleanup_rc = std::system(cleanup.c_str());
    (void)cleanup_rc;

    if (g_failures != 0) {
        std::cerr << "RDT INVARIANT TESTS FAILED: " << g_failures << " failure(s)\n";
        return 1;
    }
    std::cout << "ALL RDT INVARIANT TESTS PASSED\n";
    return 0;
}
