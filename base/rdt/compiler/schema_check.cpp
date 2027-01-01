// Stage 1：解析输入、顶层与子段未知键白名单检查、数值字段类型与范围检查。
#include "model.hpp"

#include <set>
#include <string>
#include <vector>

namespace cord::rdt::detail {

namespace {

void check_unknown_keys(const Value& v, const std::vector<std::string>& allowed, const std::string& path,
                        Diagnostics& diag, const std::string& code) {
    if (!v.is_map()) {
        return;
    }
    for (const auto& kv : v.map) {
        bool ok = false;
        for (const std::string& a : allowed) {
            if (a == kv.first) {
                ok = true;
                break;
            }
        }
        if (!ok) {
            diag.add(code, path, "未知键: " + kv.first);
        }
    }
}

bool is_numeric_key(const std::string& k, const Value& parent) {
    if (k == "direction") {
        return !(parent.has("qos_class") || parent.has("watchdog"));
    }
    if (k == "channel") {
        return !(parent.has("qos_class") || parent.has("direction"));
    }
    if (k == "slot") {
        return parent.has("joint_name") || parent.has("source") || parent.has("role") || parent.has("ref") ||
               parent.has("output_index") || parent.has("ignore");
    }
    if (k == "value") {
        return parent.has("index") && parent.has("subindex");
    }
    static const std::set<std::string> keys = {"cycle_us",
                                               "heartbeat_timeout_ms",
                                               "wkc_fault_cycles",
                                               "bitrate",
                                               "min_frame_gap_us",
                                               "baudrate",
                                               "alias",
                                               "position",
                                               "sub_axis",
                                               "vendor_id",
                                               "product_code",
                                               "assign_activate",
                                               "sync0_cycle_ns",
                                               "sync0_shift_ns",
                                               "sync1_cycle_ns",
                                               "sync1_shift_ns",
                                               "index",
                                               "subindex",
                                               "bit_len",
                                               "pdo_index",
                                               "sm",
                                               "gear_ratio",
                                               "encoder_bits",
                                               "screw_lead_m",
                                               "rated_effort",
                                               "peak_effort",
                                               "max_velocity",
                                               "effort_limit",
                                               "velocity_limit",
                                               "position_confirm_effort",
                                               "slot_size_bytes",
                                               "dof",
                                               "master_id",
                                               "band_stride",
                                               "rx_id_offset",
                                               "can_id",
                                               "slave_id",
                                               "aux_can_id",
                                               "status_channel",
                                               "query_period_ms",
                                               "rail_ctrl_channel",
                                               "led_channel",
                                               "fan_channel",
                                               "width",
                                               "height",
                                               "fps",
                                               "ring_depth",
                                               "blob_slot_bytes",
                                               "max_inflight",
                                               "max_inflight_per_reader",
                                               "max_readers",
                                               "raw_frame_bytes",
                                               "output_index",
                                               "start_slot",
                                               "count",
                                               "state_ring_depth",
                                               "cmd_ring_depth",
                                               "cmd_timeout_ms",
                                               "axis",
                                               "fixed_offset",
                                               "min",
                                               "max",
                                               "cpu",
                                               "sched_priority",
                                               "master_index",
                                               "ksoftirqd_prio",
                                               "rate_hz",
                                               "safety_slot",
                                               "period_us",
                                               "max_horizon",
                                               "dof_count",
                                               "step_format",
                                               "step_stride",
                                               "enable_confirm_timeout_ms",
                                               "priority",
                                               "timeout_ms",
                                               "fps"};
    return keys.find(k) != keys.end();
}

bool is_float_key(const std::string& k) {
    static const std::set<std::string> keys = {"gear_ratio",
                                               "screw_lead_m",
                                               "rated_effort",
                                               "peak_effort",
                                               "max_velocity",
                                               "effort_limit",
                                               "velocity_limit",
                                               "position_confirm_effort",
                                               "fixed_offset",
                                               "min",
                                               "max"};
    return keys.find(k) != keys.end();
}

bool is_numeric_seq_key(const std::string& k) {
    static const std::set<std::string> keys = {
        "pos_limit",   "mechanical_limits", "pos_gain",          "can_id_band", "solved_output_direction",
        "device_irqs", "isolated_cpus",     "housekeeping_cpus", "cpus",        "worker_cpus",
        "pos_rad",     "vel_rad_s",         "torque_nm",         "kp",          "kd"};
    return keys.find(k) != keys.end();
}

bool is_float_seq_key(const std::string& k) {
    static const std::set<std::string> keys = {"pos_limit", "mechanical_limits", "pos_gain", "pos_rad",
                                               "vel_rad_s", "torque_nm",         "kp",       "kd"};
    return keys.find(k) != keys.end();
}

void check_numeric_fields(const Value& v, const std::string& path, Diagnostics& diag) {
    if (v.is_map()) {
        for (const auto& kv : v.map) {
            if (kv.first == "params" || kv.first == "rail_initial") {
                continue;
            }
            std::string kp = path + "." + kv.first;
            if (is_numeric_seq_key(kv.first)) {
                bool allow_float = is_float_seq_key(kv.first);
                if (!kv.second.is_seq()) {
                    diag.add("RDT_E120", kp, "数值序列字段必须为序列");
                } else {
                    for (const Value& item : kv.second.seq) {
                        if (!item.is_number()) {
                            diag.add("RDT_E120", kp, "数值序列字段元素必须为真数值类型");
                            break;
                        }
                        if (!allow_float && !item.is_int()) {
                            diag.add("RDT_E120", kp, "整数字段必须为整数类型（拒绝浮点截断）");
                            break;
                        }
                        if (item.is_int() && !int32_in_range(item.i)) {
                            diag.add("RDT_E121", kp, "数值字段超出 int32 范围");
                            break;
                        }
                    }
                }
            } else if (is_numeric_key(kv.first, v)) {
                bool allow_float = is_float_key(kv.first);
                if (!kv.second.is_number()) {
                    diag.add("RDT_E120", kp, "数值字段必须为真数值类型（拒绝字符串冒充）");
                } else if (!allow_float && !kv.second.is_int()) {
                    diag.add("RDT_E120", kp, "整数字段必须为整数类型（拒绝浮点截断）");
                } else if (kv.second.is_int() && !int32_in_range(kv.second.i)) {
                    diag.add("RDT_E121", kp, "数值字段超出 int32 范围");
                }
            }
            check_numeric_fields(kv.second, kp, diag);
        }
    } else if (v.is_seq()) {
        for (std::size_t i = 0; i < v.seq.size(); ++i) {
            check_numeric_fields(v.seq[i], path + "[" + std::to_string(i) + "]", diag);
        }
    }
}

void check_section_keys(const Value& v, const std::vector<std::string>& allowed, const std::string& path,
                        Diagnostics& diag) {
    check_unknown_keys(v, allowed, path, diag, "RDT_E120");
}

bool is_bsp_profile_name(const std::string& s) {
    if (s.empty() || s.size() > 64) {
        return false;
    }
    if (!is_lower_alpha(s[0])) {
        return false;
    }
    for (std::size_t i = 1; i < s.size(); ++i) {
        char ch = s[i];
        if (!(is_lower_alnum_us(ch) || ch == '-')) {
            return false;
        }
    }
    return true;
}


}  // namespace

bool parse_and_schema_check(CompileContext& c) {
    std::string robot_raw;
    std::string deploy_raw;
    std::string abi_raw;
    if (!read_file_limited(c.in.robot_path, robot_raw, c.diag, "RDT_E101")) {
        return false;
    }
    if (!read_file_limited(c.in.deploy_path, deploy_raw, c.diag, "RDT_E101")) {
        return false;
    }
    if (!read_file_limited(c.in.abi_slots_path, abi_raw, c.diag, "RDT_E101")) {
        return false;
    }
    c.sha_robot = Sha256::hex(Sha256::digest(robot_raw));
    c.sha_deploy = Sha256::hex(Sha256::digest(deploy_raw));
    c.sha_abi = Sha256::hex(Sha256::digest(abi_raw));

    ParseOptions po;
    if (!parse_yaml(robot_raw, c.in.robot_path, po, c.robot, c.diag)) {
        return false;
    }
    if (!parse_yaml(deploy_raw, c.in.deploy_path, po, c.deploy, c.diag)) {
        return false;
    }
    if (!parse_json(abi_raw, c.in.abi_slots_path, po, c.abi, c.diag)) {
        return false;
    }
    if (!c.robot.is_map()) {
        c.diag.add("RDT_E120", c.in.robot_path, "robot.yaml 顶层必须为映射");
        return false;
    }
    if (!c.deploy.is_map()) {
        c.diag.add("RDT_E120", c.in.deploy_path, "deploy.yaml 顶层必须为映射");
        return false;
    }

    // 顶层未知键
    check_unknown_keys(c.robot,
                       {"schema_version", "robot", "domains", "buses", "profiles", "devices", "transforms",
                        "actuator_groups", "channel_bindings"},
                       c.in.robot_path, c.diag, "RDT_E120");
    check_unknown_keys(c.deploy,
                       {"schema_version", "deploy", "cpu_layout", "domain_bindings", "periphd",
                        "master_clock", "bus_bindings", "perception_bindings", "calibration", "linkd"},
                       c.in.deploy_path, c.diag, "RDT_E120");

    // schema_version
    const Value* rsv = c.robot.find("schema_version");
    if (rsv == nullptr || !rsv->is_str() || rsv->s != "1.0") {
        c.diag.add("RDT_E120", c.in.robot_path, "schema_version 必须为字符串 \"1.0\"");
    }
    const Value* dsv = c.deploy.find("schema_version");
    if (dsv == nullptr || !dsv->is_str() || dsv->s != "1.0") {
        c.diag.add("RDT_E120", c.in.deploy_path, "schema_version 必须为字符串 \"1.0\"");
    }
    const Value* asv = c.abi.find("schema_version");
    if (asv == nullptr || !asv->is_str() || asv->s != "1.0") {
        c.diag.add("RDT_E120", c.in.abi_slots_path, "abi_slots.json schema_version 必须为 \"1.0\"");
    }

    // robot 段
    const Value* robot = c.robot.find("robot");
    if (robot == nullptr || !robot->is_map()) {
        c.diag.add("RDT_E120", c.in.robot_path, "缺少 robot 映射段");
    } else {
        check_unknown_keys(*robot, {"model", "revision"}, c.in.robot_path + ":robot", c.diag, "RDT_E120");
        const Value* model = robot->find("model");
        if (model == nullptr || !model->is_str() || model->s.empty()) {
            c.diag.add("RDT_E120", c.in.robot_path + ":robot", "robot.model 必须为非空字符串");
        }
    }

    // deploy 段
    const Value* dep = c.deploy.find("deploy");
    std::string robot_model;
    if (robot != nullptr && robot->is_map()) {
        robot_model = get_string(*robot, "model");
    }
    if (dep == nullptr || !dep->is_map()) {
        c.diag.add("RDT_E120", c.in.deploy_path, "缺少 deploy 映射段");
    } else {
        check_unknown_keys(
            *dep, {"robot_id", "node_id", "robot_model", "backend", "bsp_profile", "safety_master", "mujoco"},
            c.in.deploy_path + ":deploy", c.diag, "RDT_E120");
        const Value* rid = dep->find("robot_id");
        if (rid == nullptr || !rid->is_str()) {
            c.diag.add("RDT_E120", c.in.deploy_path + ":deploy", "deploy.robot_id 必须为字符串");
        } else if (!is_ident16(rid->s)) {
            c.diag.add("RDT_E121", c.in.deploy_path + ":deploy.robot_id",
                       "robot_id 必须匹配 ^[a-z][a-z0-9_]{0,15}$: " + rid->s);
        }
        const Value* nid = dep->find("node_id");
        if (nid == nullptr || !nid->is_str()) {
            c.diag.add("RDT_E120", c.in.deploy_path + ":deploy", "deploy.node_id 必须为字符串");
        } else if (!is_ident16(nid->s)) {
            c.diag.add("RDT_E121", c.in.deploy_path + ":deploy.node_id",
                       "node_id 必须匹配 ^[a-z][a-z0-9_]{0,15}$: " + nid->s);
        }
        const Value* dm = dep->find("robot_model");
        if (dm == nullptr || !dm->is_str()) {
            c.diag.add("RDT_E120", c.in.deploy_path + ":deploy", "deploy.robot_model 必须为字符串");
        } else if (!robot_model.empty() && dm->s != robot_model) {
            c.diag.add("RDT_E122", c.in.deploy_path + ":deploy.robot_model",
                       "deploy.robot_model 与 robot.yaml 的 robot.model 不一致");
        }
        const Value* be = dep->find("backend");
        if (be == nullptr || !be->is_str()) {
            c.diag.add("RDT_E120", c.in.deploy_path + ":deploy", "deploy.backend 必须为字符串");
        } else if (be->s != "real" && be->s != "mock" && be->s != "mujoco") {
            c.diag.add("RDT_E123", c.in.deploy_path + ":deploy.backend",
                       "backend 仅允许 real|mock|mujoco: " + be->s);
        }
        if (const Value* bp = dep->find("bsp_profile"); bp != nullptr) {
            if (!bp->is_str()) {
                c.diag.add("RDT_E120", c.in.deploy_path + ":deploy.bsp_profile",
                           "deploy.bsp_profile 必须为字符串");
            } else if (!is_bsp_profile_name(bp->s)) {
                c.diag.add("RDT_E121", c.in.deploy_path + ":deploy.bsp_profile",
                           "bsp_profile 必须匹配 ^[a-z][a-z0-9_-]{0,63}$: " + bp->s);
            }
        }
    }

    // cpu_layout 必填
    const Value* cpu = c.deploy.find("cpu_layout");
    if (cpu == nullptr || !cpu->is_map()) {
        c.diag.add("RDT_E120", c.in.deploy_path, "缺少 cpu_layout 映射段");
    } else {
        check_unknown_keys(*cpu, {"isolated_cpus", "housekeeping_cpus"}, c.in.deploy_path + ":cpu_layout",
                           c.diag, "RDT_E120");
        const Value* iso = cpu->find("isolated_cpus");
        const Value* hk = cpu->find("housekeeping_cpus");
        if (iso == nullptr || !iso->is_seq()) {
            c.diag.add("RDT_E120", c.in.deploy_path + ":cpu_layout", "isolated_cpus 必须为序列");
        }
        if (hk == nullptr || !hk->is_seq()) {
            c.diag.add("RDT_E120", c.in.deploy_path + ":cpu_layout", "housekeeping_cpus 必须为序列");
        }
    }

    // 关键子段未知键
    const Value* calib = c.deploy.find("calibration");
    if (calib != nullptr && calib->is_map()) {
        check_unknown_keys(*calib, {"path", "factory_backup", "allow_missing_or_zero"},
                           c.in.deploy_path + ":calibration", c.diag, "RDT_E120");
    }
    const Value* linkd = c.deploy.find("linkd");
    if (linkd != nullptr && linkd->is_map()) {
        check_unknown_keys(
            *linkd,
            {"enabled", "bind_ifname", "ctrl_endpoint", "bulk_endpoint", "cpus", "routes", "service_routes"},
            c.in.deploy_path + ":linkd", c.diag, "RDT_E120");
        const Value* routes = linkd->find("routes");
        if (routes != nullptr && routes->is_seq()) {
            for (const Value& r : routes->seq) {
                check_unknown_keys(r, {"channel", "direction", "rate_hz", "qos_class"},
                                   c.in.deploy_path + ":linkd.routes", c.diag, "RDT_E120");
            }
        }
        const Value* sroutes = linkd->find("service_routes");
        if (sroutes != nullptr && sroutes->is_seq()) {
            for (const Value& r : sroutes->seq) {
                check_unknown_keys(r, {"service", "direction", "qos_class"},
                                   c.in.deploy_path + ":linkd.service_routes", c.diag, "RDT_E120");
            }
        }
    }
    const Value* periphd = c.deploy.find("periphd");
    if (periphd != nullptr && periphd->is_map()) {
        check_unknown_keys(*periphd, {"enabled", "cpus", "safety_slot"}, c.in.deploy_path + ":periphd",
                           c.diag, "RDT_E120");
    }
    const Value* mc = c.deploy.find("master_clock");
    if (mc != nullptr && mc->is_map()) {
        check_unknown_keys(*mc, {"source", "bus", "period_us", "dc_pll_enabled", "thread"},
                           c.in.deploy_path + ":master_clock", c.diag, "RDT_E120");
    }
    const Value* db = c.deploy.find("domain_bindings");
    if (db != nullptr && db->is_map()) {
        for (const auto& kv : db->map) {
            if (!kv.second.is_map()) {
                continue;
            }
            check_unknown_keys(kv.second, {"host_core", "process_mode", "master_clock", "thread"},
                               c.in.deploy_path + ":domain_bindings." + kv.first, c.diag, "RDT_E120");
            const Value* dmc = kv.second.find("master_clock");
            if (dmc != nullptr && dmc->is_map()) {
                check_unknown_keys(*dmc, {"source", "bus", "period_us", "dc_pll_enabled", "thread"},
                                   c.in.deploy_path + ":domain_bindings." + kv.first + ".master_clock",
                                   c.diag, "RDT_E120");
            }
        }
    }
    const Value* bb = c.deploy.find("bus_bindings");
    if (bb != nullptr && bb->is_map()) {
        for (const auto& kv : bb->map) {
            if (!kv.second.is_map()) {
                continue;
            }
            check_unknown_keys(
                kv.second,
                {"host_core", "driver", "master_index", "ifname", "disable_offloads", "cycle_thread",
                 "irq_affinity", "tx_thread", "rx_thread", "io_thread", "port"},
                c.in.deploy_path + ":bus_bindings." + kv.first, c.diag, "RDT_E120");
        }
    }
    const Value* pb = c.deploy.find("perception_bindings");
    if (pb != nullptr && pb->is_map()) {
        for (const auto& kv : pb->map) {
            if (!kv.second.is_map()) {
                continue;
            }
            check_unknown_keys(kv.second, {"serial_number", "worker_cpus"},
                               c.in.deploy_path + ":perception_bindings." + kv.first, c.diag, "RDT_E120");
        }
    }
    const Value* cb = c.robot.find("channel_bindings");
    if (cb != nullptr && cb->is_map()) {
        check_unknown_keys(*cb, {"imu", "hand", "power", "battery", "io_bank", "joints", "high_level"},
                           c.in.robot_path + ":channel_bindings", c.diag, "RDT_E120");
    }

    // robot.yaml 子段未知键白名单（防止拼写错误被静默忽略）
    const std::vector<std::string> domain_keys = {"name", "fault_scope", "cycle_us", "heartbeat_timeout_ms",
                                                  "cascade_from"};
    const std::vector<std::string> bus_keys = {
        "name",   "domain",           "type",       "cycle_us", "dc_enabled", "wkc_fault_cycles", "bitrate",
        "can_fd", "min_frame_gap_us", "electrical", "duplex",   "baudrate"};
    const std::vector<std::string> profile_keys = {"class",
                                                   "joint_type",
                                                   "exec_class",
                                                   "compatible",
                                                   "safety_critical",
                                                   "required_for_start",
                                                   "offline_action",
                                                   "enable_confirm_timeout_ms",
                                                   "motor_specs",
                                                   "mechanical_limits",
                                                   "limits",
                                                   "ethercat",
                                                   "can",
                                                   "slot_size_bytes",
                                                   "dof",
                                                   "serial_protocol",
                                                   "transport",
                                                   "streams",
                                                   "frame_id",
                                                   "slot",
                                                   "channel_instance",
                                                   "bus",
                                                   "direction",
                                                   "name",
                                                   "batteries",
                                                   "startup_sdos",
                                                   "startup_sdos_append"};
    const std::vector<std::string> device_keys = {"profile",
                                                  "class",
                                                  "joint_type",
                                                  "exec_class",
                                                  "compatible",
                                                  "safety_critical",
                                                  "required_for_start",
                                                  "offline_action",
                                                  "enable_confirm_timeout_ms",
                                                  "motor_specs",
                                                  "mechanical_limits",
                                                  "limits",
                                                  "ethercat",
                                                  "can",
                                                  "slot_size_bytes",
                                                  "dof",
                                                  "serial_protocol",
                                                  "transport",
                                                  "streams",
                                                  "frame_id",
                                                  "slot",
                                                  "channel_instance",
                                                  "bus",
                                                  "direction",
                                                  "name",
                                                  "batteries",
                                                  "startup_sdos",
                                                  "startup_sdos_append",
                                                  "ic_shm"};
    const std::vector<std::string> ethercat_keys = {
        "vendor_id",    "product_code",        "dc",    "sync_managers", "pdos",
        "startup_sdos", "startup_sdos_append", "alias", "position",      "sub_axis"};
    const std::vector<std::string> dc_keys = {"assign_activate", "sync0_cycle_ns", "sync0_shift_ns",
                                              "sync1_cycle_ns", "sync1_shift_ns"};
    const std::vector<std::string> sm_keys = {"index", "direction", "watchdog"};
    const std::vector<std::string> pdo_keys = {"pdo_index", "sm", "entries"};
    const std::vector<std::string> pdo_entry_keys = {"index", "subindex", "bit_len", "type", "role"};
    const std::vector<std::string> sdo_keys = {"index", "subindex", "type", "value", "complete_access"};
    const std::vector<std::string> can_keys = {"frame_format", "rx_id_offset", "mit_bounds",
                                               "master_id",    "band_stride",  "can_id",
                                               "slave_id",     "can_id_band",  "aux_can_id"};
    const std::vector<std::string> mit_keys = {"pos_rad", "vel_rad_s", "torque_nm", "kp", "kd"};
    const std::vector<std::string> motor_keys = {"gear_ratio",   "encoder_bits", "screw_lead_m",
                                                 "rated_effort", "peak_effort",  "max_velocity"};
    const std::vector<std::string> limit_keys = {"effort_limit", "velocity_limit", "pos_gain", "pos_limit",
                                                 "position_confirm_effort"};
    const std::vector<std::string> serial_keys = {"status_channel", "query_period_ms", "rail_ctrl_channel",
                                                  "led_channel",    "fan_channel",     "rail_initial"};
    const std::vector<std::string> stream_keys = {"stream_name",
                                                  "slot_type",
                                                  "width",
                                                  "height",
                                                  "pixel_format",
                                                  "fps",
                                                  "ring_depth",
                                                  "blob_slot_bytes",
                                                  "max_readers",
                                                  "max_inflight",
                                                  "max_inflight_per_reader",
                                                  "raw_frame_bytes",
                                                  "ic_shm"};
    const std::vector<std::string> battery_keys = {"name",           "channel_instance", "channel",
                                                   "presence",       "query_period_ms",  "required_for_start",
                                                   "safety_critical"};
    const std::vector<std::string> transform_keys = {"name",
                                                     "kind",
                                                     "params",
                                                     "default_mode",
                                                     "allow_cross_bus",
                                                     "inputs",
                                                     "output_types",
                                                     "solved_output_limits",
                                                     "solved_output_direction"};
    const std::vector<std::string> tinput_keys = {"axis", "device", "direction", "fixed_offset"};
    const std::vector<std::string> tlimit_keys = {"min", "max"};
    const std::vector<std::string> group_keys = {
        "name",           "domain",         "fault_scope",        "state_ring_depth",
        "cmd_ring_depth", "cmd_timeout_ms", "cmd_timeout_action", "slots",
        "groups"};
    const std::vector<std::string> gslot_keys = {"slot",         "joint_name", "source", "ref",
                                                 "output_index", "direction",  "ignore"};
    const std::vector<std::string> subgroup_keys = {"name", "start_slot", "count"};
    const std::vector<std::string> cb_group_keys = {"ring_depth", "state_ring_depth", "cmd_ring_depth",
                                                    "slots",      "cmd_timeout_ms",   "cmd_timeout_action"};
    const std::vector<std::string> cb_slot_keys = {"slot", "role", "ref"};
    const std::vector<std::string> hl_keys = {"action_chunk", "twist"};
    const std::vector<std::string> hl_ac_keys = {"enabled",   "max_horizon", "ring_depth",
                                                 "dof_count", "step_format", "step_stride"};
    const std::vector<std::string> hl_tw_keys = {"enabled", "ring_depth"};

    auto check_ethercat = [&](const Value& ec, const std::string& p) {
        check_section_keys(ec, ethercat_keys, p, c.diag);
        if (const Value* dc = ec.find("dc"); dc != nullptr && dc->is_map()) {
            check_section_keys(*dc, dc_keys, p + ".dc", c.diag);
        }
        if (const Value* sms = ec.find("sync_managers"); sms != nullptr && sms->is_seq()) {
            for (const Value& sm : sms->seq) {
                check_section_keys(sm, sm_keys, p + ".sync_managers", c.diag);
            }
        }
        if (const Value* pdos = ec.find("pdos"); pdos != nullptr && pdos->is_map()) {
            check_section_keys(*pdos, {"rx", "tx"}, p + ".pdos", c.diag);
            for (const std::string& dk : {std::string("rx"), std::string("tx")}) {
                if (const Value* list = pdos->find(dk); list != nullptr && list->is_seq()) {
                    for (const Value& pdo : list->seq) {
                        check_section_keys(pdo, pdo_keys, p + ".pdos." + dk, c.diag);
                        if (const Value* entries = pdo.find("entries");
                            entries != nullptr && entries->is_seq()) {
                            for (const Value& e : entries->seq) {
                                check_section_keys(e, pdo_entry_keys, p + ".pdos." + dk + ".entries", c.diag);
                            }
                        }
                    }
                }
            }
        }
        for (const std::string& sk : {std::string("startup_sdos"), std::string("startup_sdos_append")}) {
            if (const Value* sdos = ec.find(sk); sdos != nullptr && sdos->is_seq()) {
                for (const Value& e : sdos->seq) {
                    check_section_keys(e, sdo_keys, p + "." + sk, c.diag);
                }
            }
        }
    };
    auto check_can = [&](const Value& can, const std::string& p) {
        check_section_keys(can, can_keys, p, c.diag);
        if (const Value* mb = can.find("mit_bounds"); mb != nullptr && mb->is_map()) {
            check_section_keys(*mb, mit_keys, p + ".mit_bounds", c.diag);
        }
    };
    auto check_device_like = [&](const Value& dv, const std::string& p, bool allow_profile) {
        check_section_keys(dv, allow_profile ? device_keys : profile_keys, p, c.diag);
        if (const Value* ms = dv.find("motor_specs"); ms != nullptr && ms->is_map()) {
            check_section_keys(*ms, motor_keys, p + ".motor_specs", c.diag);
        }
        if (const Value* lim = dv.find("limits"); lim != nullptr && lim->is_map()) {
            check_section_keys(*lim, limit_keys, p + ".limits", c.diag);
        }
        if (const Value* ec = dv.find("ethercat"); ec != nullptr && ec->is_map()) {
            check_ethercat(*ec, p + ".ethercat");
        }
        if (const Value* can = dv.find("can"); can != nullptr && can->is_map()) {
            check_can(*can, p + ".can");
        }
        if (const Value* sp = dv.find("serial_protocol"); sp != nullptr && sp->is_map()) {
            check_section_keys(*sp, serial_keys, p + ".serial_protocol", c.diag);
        }
        if (const Value* streams = dv.find("streams"); streams != nullptr && streams->is_seq()) {
            for (const Value& st : streams->seq) {
                check_section_keys(st, stream_keys, p + ".streams", c.diag);
            }
        }
        if (const Value* bats = dv.find("batteries"); bats != nullptr && bats->is_seq()) {
            for (const Value& b : bats->seq) {
                check_section_keys(b, battery_keys, p + ".batteries", c.diag);
            }
        }
        for (const std::string& sk : {std::string("startup_sdos"), std::string("startup_sdos_append")}) {
            if (const Value* sdos = dv.find(sk); sdos != nullptr && sdos->is_seq()) {
                for (const Value& e : sdos->seq) {
                    check_section_keys(e, sdo_keys, p + "." + sk, c.diag);
                }
            }
        }
    };

    if (const Value* doms = c.robot.find("domains"); doms != nullptr && doms->is_seq()) {
        for (const Value& dv : doms->seq) {
            check_section_keys(dv, domain_keys, c.in.robot_path + ":domains", c.diag);
        }
    }
    if (const Value* buses = c.robot.find("buses"); buses != nullptr && buses->is_seq()) {
        for (const Value& bv : buses->seq) {
            check_section_keys(bv, bus_keys, c.in.robot_path + ":buses", c.diag);
        }
    }
    if (const Value* profs = c.robot.find("profiles"); profs != nullptr && profs->is_map()) {
        for (const auto& kv : profs->map) {
            if (kv.second.is_map()) {
                check_device_like(kv.second, c.in.robot_path + ":profiles." + kv.first, false);
            }
        }
    }
    if (const Value* devs = c.robot.find("devices"); devs != nullptr && devs->is_seq()) {
        for (const Value& dv : devs->seq) {
            if (dv.is_map()) {
                check_device_like(dv, c.in.robot_path + ":devices." + get_string(dv, "name"), true);
            }
        }
    }
    if (const Value* tfs = c.robot.find("transforms"); tfs != nullptr && tfs->is_seq()) {
        for (const Value& tv : tfs->seq) {
            check_section_keys(tv, transform_keys, c.in.robot_path + ":transforms", c.diag);
            if (const Value* ins = tv.find("inputs"); ins != nullptr && ins->is_seq()) {
                for (const Value& iv : ins->seq) {
                    check_section_keys(iv, tinput_keys, c.in.robot_path + ":transforms.inputs", c.diag);
                }
            }
            if (const Value* lims = tv.find("solved_output_limits"); lims != nullptr && lims->is_seq()) {
                for (const Value& lv : lims->seq) {
                    check_section_keys(lv, tlimit_keys, c.in.robot_path + ":transforms.solved_output_limits",
                                       c.diag);
                }
            }
        }
    }
    if (const Value* ags = c.robot.find("actuator_groups"); ags != nullptr && ags->is_seq()) {
        for (const Value& gv : ags->seq) {
            check_section_keys(gv, group_keys, c.in.robot_path + ":actuator_groups", c.diag);
            if (const Value* slots = gv.find("slots"); slots != nullptr && slots->is_seq()) {
                for (const Value& sv : slots->seq) {
                    check_section_keys(sv, gslot_keys, c.in.robot_path + ":actuator_groups.slots", c.diag);
                }
            }
            if (const Value* subs = gv.find("groups"); subs != nullptr && subs->is_seq()) {
                for (const Value& sgv : subs->seq) {
                    check_section_keys(sgv, subgroup_keys, c.in.robot_path + ":actuator_groups.groups",
                                       c.diag);
                }
            }
        }
    }
    if (cb != nullptr && cb->is_map()) {
        for (const std::string& gk :
             {std::string("imu"), std::string("hand"), std::string("power"), std::string("battery"),
              std::string("io_bank"), std::string("joints")}) {
            if (const Value* gv = cb->find(gk); gv != nullptr && gv->is_map()) {
                check_section_keys(*gv, cb_group_keys, c.in.robot_path + ":channel_bindings." + gk, c.diag);
                if (const Value* slots = gv->find("slots"); slots != nullptr && slots->is_seq()) {
                    const std::vector<std::string>& skeys = (gk == "joints") ? gslot_keys : cb_slot_keys;
                    for (const Value& sv : slots->seq) {
                        check_section_keys(sv, skeys, c.in.robot_path + ":channel_bindings." + gk + ".slots",
                                           c.diag);
                    }
                }
            }
        }
        if (const Value* hl = cb->find("high_level"); hl != nullptr && hl->is_map()) {
            check_section_keys(*hl, hl_keys, c.in.robot_path + ":channel_bindings.high_level", c.diag);
            if (const Value* ac = hl->find("action_chunk"); ac != nullptr && ac->is_map()) {
                check_section_keys(*ac, hl_ac_keys,
                                   c.in.robot_path + ":channel_bindings.high_level.action_chunk", c.diag);
            }
            if (const Value* tw = hl->find("twist"); tw != nullptr && tw->is_map()) {
                check_section_keys(*tw, hl_tw_keys, c.in.robot_path + ":channel_bindings.high_level.twist",
                                   c.diag);
            }
        }
    }
    // deploy.yaml 线程/irq 子段未知键
    const std::vector<std::string> thread_keys = {"cpu", "sched_policy", "sched_priority"};
    const std::vector<std::string> irq_keys = {"device_irqs", "ksoftirqd_prio"};
    if (mc != nullptr && mc->is_map()) {
        if (const Value* th = mc->find("thread"); th != nullptr && th->is_map()) {
            check_section_keys(*th, thread_keys, c.in.deploy_path + ":master_clock.thread", c.diag);
        }
    }
    if (db != nullptr && db->is_map()) {
        for (const auto& kv : db->map) {
            if (!kv.second.is_map()) {
                continue;
            }
            if (const Value* th = kv.second.find("thread"); th != nullptr && th->is_map()) {
                check_section_keys(*th, thread_keys,
                                   c.in.deploy_path + ":domain_bindings." + kv.first + ".thread", c.diag);
            }
            if (const Value* dmc = kv.second.find("master_clock"); dmc != nullptr && dmc->is_map()) {
                if (const Value* th = dmc->find("thread"); th != nullptr && th->is_map()) {
                    check_section_keys(
                        *th, thread_keys,
                        c.in.deploy_path + ":domain_bindings." + kv.first + ".master_clock.thread", c.diag);
                }
            }
        }
    }
    if (bb != nullptr && bb->is_map()) {
        for (const auto& kv : bb->map) {
            if (!kv.second.is_map()) {
                continue;
            }
            for (const std::string& tk : {std::string("cycle_thread"), std::string("tx_thread"),
                                          std::string("rx_thread"), std::string("io_thread")}) {
                if (const Value* th = kv.second.find(tk); th != nullptr && th->is_map()) {
                    check_section_keys(*th, thread_keys,
                                       c.in.deploy_path + ":bus_bindings." + kv.first + "." + tk, c.diag);
                }
            }
            if (const Value* irq = kv.second.find("irq_affinity"); irq != nullptr && irq->is_map()) {
                check_section_keys(*irq, irq_keys,
                                   c.in.deploy_path + ":bus_bindings." + kv.first + ".irq_affinity", c.diag);
            }
        }
    }
    // 数值字段类型与 int32 范围检查
    check_numeric_fields(c.robot, c.in.robot_path, c.diag);
    check_numeric_fields(c.deploy, c.in.deploy_path, c.diag);
    return true;
}

}  // namespace cord::rdt::detail
