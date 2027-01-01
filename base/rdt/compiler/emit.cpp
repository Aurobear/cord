// Stage 5：resolved_rdt.json 与 cord_rdt_layout.h 构造及原子落盘。
#include "model.hpp"
#include "json_io.hpp"

#include <cinttypes>
#include <cstdio>
#include <string>

namespace cord::rdt::detail {

namespace {

Value build_resolved_json_value(const CompileContext& c) {
    Value root = make_map();
    root.set("ir_version", make_string("1.0"));
    root.set("generator", make_string("cord-rdtc 0.1.0"));

    Value hashes = make_map();
    hashes.set("layout_hash", make_string(c.layout_hash.hex8));
    hashes.set("layout_hash_u64", make_uint(c.layout_hash.u64));
    hashes.set("ic_layout_hash", make_string(c.ic_layout_hash.hex8));
    hashes.set("ic_layout_hash_u64", make_uint(c.ic_layout_hash.u64));
    hashes.set("calibration_hash", make_string(c.calibration_hash.hex32));
    hashes.set("calibration_hash_u64", make_uint(c.calibration_hash.u64));
    Value src = make_map();
    src.set("robot.yaml", make_string(c.sha_robot));
    src.set("deploy.yaml", make_string(c.sha_deploy));
    src.set("abi_slots.json", make_string(c.sha_abi));
    hashes.set("source_sha256", std::move(src));
    root.set("hashes", std::move(hashes));

    const Value* robot = c.robot.find("robot");
    Value rv = make_map();
    rv.set("model", make_string(robot != nullptr && robot->is_map() ? get_string(*robot, "model") : std::string()));
    rv.set("revision",
           make_string(robot != nullptr && robot->is_map() ? get_string(*robot, "revision") : std::string()));
    root.set("robot", std::move(rv));

    const Value* dep = c.deploy.find("deploy");
    Value dv = make_map();
    dv.set("robot_id", make_string(dep != nullptr && dep->is_map() ? get_string(*dep, "robot_id") : std::string()));
    dv.set("node_id", make_string(dep != nullptr && dep->is_map() ? get_string(*dep, "node_id") : std::string()));
    dv.set("robot_model",
           make_string(dep != nullptr && dep->is_map() ? get_string(*dep, "robot_model") : std::string()));
    dv.set("backend", make_string(dep != nullptr && dep->is_map() ? get_string(*dep, "backend") : std::string()));
    dv.set("bsp_profile",
           make_string(dep != nullptr && dep->is_map() ? get_string(*dep, "bsp_profile") : std::string()));
    root.set("deploy", std::move(dv));

    Value sp = make_map();
    sp.set("active_domain_mask", make_int(static_cast<int64_t>(c.active_mask)));
    sp.set("global_critical_mask", make_int(static_cast<int64_t>(c.global_mask)));
    sp.set("estop_only_mask", make_int(static_cast<int64_t>(c.estop_mask)));
    sp.set("periphd_safety_slot", make_int(c.periphd_slot));
    sp.set("domain_slot_count", make_int(c.domain_slot_count));
    root.set("safety_page", std::move(sp));

    Value doms = make_seq();
    for (const DomainDef& d : c.domains) {
        Value o = make_map();
        o.set("name", make_string(d.name));
        o.set("domain_id", make_int(d.id));
        o.set("fault_scope", make_string(d.fault_scope));
        o.set("cycle_us", make_int(d.cycle_us));
        o.set("heartbeat_timeout_ms", make_int(d.heartbeat_timeout_ms));
        Value cf = make_seq();
        for (const std::string& x : d.cascade_from) {
            cf.seq.push_back(make_string(x));
        }
        o.set("cascade_from", std::move(cf));
        o.set("host_core", make_string(d.host_core));
        o.set("process_mode", make_string(d.process_mode));
        o.set("control_service",
              make_string(d.process_mode == "standalone" ? "cord/sys/hal_" + d.name + "/rpc"
                                                    : std::string("cord/sys/control/rpc")));
        Value bnames = make_seq();
        for (const BusDef& b : c.buses) {
            if (b.domain == d.name) {
                bnames.seq.push_back(make_string(b.name));
            }
        }
        o.set("bus_names", std::move(bnames));
        Value gnames = make_seq();
        for (const ActuatorGroupDef& g : c.groups) {
            if (g.domain == d.name) {
                gnames.seq.push_back(make_string(g.name));
            }
        }
        o.set("group_names", std::move(gnames));
        doms.seq.push_back(std::move(o));
    }
    root.set("domains", std::move(doms));

    Value groups = make_seq();
    for (const ActuatorGroupDef& g : c.groups) {
        Value o = make_map();
        o.set("name", make_string(g.name));
        o.set("domain", make_string(g.domain));
        o.set("fault_scope", make_string(g.fault_scope.empty() ? "local" : g.fault_scope));
        o.set("state_ring_depth", make_int(g.state_ring_depth));
        o.set("cmd_ring_depth", make_int(g.cmd_ring_depth));
        o.set("cmd_timeout_ms", make_int(g.cmd_timeout_ms));
        o.set("cmd_timeout_action", make_string(g.cmd_timeout_action));
        Value slots = make_seq();
        for (const GroupSlotDef& s : g.slots) {
            Value sv = make_map();
            sv.set("slot", make_int(s.slot));
            sv.set("joint_name", make_string(s.joint_name));
            sv.set("joint_type", make_string(s.joint_type));
            sv.set("source", make_string(s.source));
            sv.set("sparse", make_bool(s.sparse));
            if (!s.ref.empty()) {
                sv.set("ref", make_string(s.ref));
            }
            if (s.output_index >= 0) {
                sv.set("output_index", make_int(s.output_index));
            }
            sv.set("direction", make_int(s.direction));
            sv.set("ignore", make_bool(s.ignore));
            if (!s.sparse) {
                const DeviceDef* dev = nullptr;
                const TransformDef* tf = nullptr;
                if (s.source == "direct") {
                    dev = find_device(c, s.ref);
                } else if (s.source == "transform") {
                    tf = find_transform(c, s.ref);
                }
                bool has_pos = false;
                double pmin = 0.0;
                double pmax = 0.0;
                bool has_eff = false;
                bool has_vel = false;
                double eff = 0.0;
                double vel = 0.0;
                if (dev != nullptr) {
                    const Value* lim = dev->v.find("limits");
                    if (lim != nullptr && lim->is_map()) {
                        if (const Value* pl = lim->find("pos_limit");
                            pl != nullptr && get_pair(*pl, pmin, pmax)) {
                            has_pos = true;
                        }
                        if (lim->has("effort_limit")) {
                            eff = get_double(*lim, "effort_limit", 0.0);
                            has_eff = true;
                        }
                        if (lim->has("velocity_limit")) {
                            vel = get_double(*lim, "velocity_limit", 0.0);
                            has_vel = true;
                        }
                    }
                } else if (tf != nullptr) {
                    if (s.output_index >= 0 && static_cast<std::size_t>(s.output_index) < tf->limits.size() &&
                        tf->limits[static_cast<std::size_t>(s.output_index)].present) {
                        const TransformDef::Lim& l = tf->limits[static_cast<std::size_t>(s.output_index)];
                        pmin = l.min;
                        pmax = l.max;
                        has_pos = true;
                    }
                    for (const TransformInputDef& in : tf->inputs) {
                        const DeviceDef* id = find_device(c, in.device);
                        if (id == nullptr) {
                            continue;
                        }
                        const Value* lim = id->v.find("limits");
                        if (lim == nullptr || !lim->is_map()) {
                            continue;
                        }
                        if (lim->has("effort_limit")) {
                            double e = get_double(*lim, "effort_limit", 0.0);
                            if (!has_eff || e < eff) {
                                eff = e;
                            }
                            has_eff = true;
                        }
                        if (lim->has("velocity_limit")) {
                            double v = get_double(*lim, "velocity_limit", 0.0);
                            if (!has_vel || v < vel) {
                                vel = v;
                            }
                            has_vel = true;
                        }
                    }
                }
                if (has_pos) {
                    Value arr = make_seq();
                    arr.seq.push_back(make_double(pmin));
                    arr.seq.push_back(make_double(pmax));
                    sv.set("pos_limit", std::move(arr));
                }
                if (has_eff) {
                    sv.set("effort_limit", make_double(eff));
                }
                if (has_vel) {
                    sv.set("velocity_limit", make_double(vel));
                }
            }
            slots.seq.push_back(std::move(sv));
        }
        o.set("slots", std::move(slots));
        Value subs = make_seq();
        for (const ActuatorGroupDef::SubGroup& sg : g.subgroups) {
            Value sv = make_map();
            sv.set("name", make_string(sg.name));
            sv.set("start_slot", make_int(sg.start_slot));
            sv.set("count", make_int(sg.count));
            subs.seq.push_back(std::move(sv));
        }
        o.set("groups", std::move(subs));
        groups.seq.push_back(std::move(o));
    }
    root.set("actuator_groups", std::move(groups));

    Value chans = make_seq();
    for (const ChannelDef& ch : c.channels) {
        Value o = make_map();
        o.set("name", make_string(ch.name));
        o.set("domain", make_string(ch.domain));
        o.set("kind", make_string(ch.kind));
        o.set("slot_type", make_string(ch.slot_type));
        o.set("c_struct", make_string(ch.c_struct));
        o.set("schema_hash", make_uint(ch.schema_hash));
        o.set("stride", make_int(ch.stride));
        o.set("count", make_int(ch.count));
        o.set("ring_depth", make_int(ch.ring_depth));
        o.set("shm_path", make_string(ch.shm_path));
        o.set("total_bytes", make_uint(ch.total_bytes));
        o.set("ic_shm", make_bool(ch.ic_shm));
        o.set("slots", ch.slots);
        o.set("groups", ch.groups);
        if (ch.kind == "blob_pool") {
            o.set("blob_slot_bytes", make_uint(ch.blob_slot_bytes));
        }
        if (ch.slot_type == "action_chunk") {
            o.set("max_horizon", make_int(ch.action_max_horizon));
            o.set("dof_count", make_int(ch.action_dof_count));
            o.set("step_format", make_int(ch.action_step_format));
            o.set("step_stride", make_int(ch.action_step_stride));
        }
        chans.seq.push_back(std::move(o));
    }
    root.set("channels", std::move(chans));

    Value svcs = make_seq();
    for (const ServiceDef& s : c.services) {
        Value o = make_map();
        o.set("name", make_string(s.name));
        o.set("domain", make_string(s.domain));
        o.set("kind", make_string(s.kind));
        o.set("c_struct", make_string(s.c_struct));
        o.set("schema_hash", make_uint(s.schema_hash));
        o.set("stride", make_int(s.stride));
        o.set("count", make_int(s.count));
        o.set("ring_depth", make_int(s.ring_depth));
        o.set("max_payload_bytes", make_int(s.max_payload_bytes));
        o.set("shm_path", make_string(s.shm_path));
        o.set("total_bytes", make_uint(s.total_bytes));
        o.set("ic_shm", make_bool(s.ic_shm));
        svcs.seq.push_back(std::move(o));
    }
    root.set("services", std::move(svcs));

    Value buses = make_seq();
    for (const BusDef& b : c.buses) {
        Value o = make_map();
        o.set("name", make_string(b.name));
        o.set("domain", make_string(b.domain));
        o.set("type", make_string(b.type));
        o.set("cycle_us", make_int(b.cycle_us));
        o.set("dc_enabled", make_bool(b.dc_enabled));
        buses.seq.push_back(std::move(o));
    }
    root.set("buses", std::move(buses));

    Value devs = make_seq();
    for (const DeviceDef& d : c.devices) {
        Value o = make_map();
        o.set("name", make_string(d.name));
        o.set("channel_instance", make_string(d.channel_instance));
        o.set("class", make_string(d.cls));
        o.set("joint_type", make_string(d.joint_type));
        o.set("exec_class", make_string(d.exec_class));
        o.set("compatible", make_string(d.compatible));
        o.set("bus", make_string(d.bus));
        o.set("domain", make_string(d.domain_name));
        o.set("direction", make_int(d.direction));
        o.set("safety_critical", make_bool(d.safety_critical));
        o.set("required_for_start", make_bool(d.required_for_start));
        if (!d.frame_id.empty()) {
            o.set("frame_id", make_string(d.frame_id));
            o.set("frame_id_hash", make_uint(d.frame_id_hash));
        }
        if (!d.slot.empty()) {
            o.set("slot", make_string(d.slot));
        }
        devs.seq.push_back(std::move(o));
    }
    root.set("devices", std::move(devs));

    Value tfs = make_seq();
    for (const TransformDef& t : c.transforms) {
        Value o = make_map();
        o.set("name", make_string(t.name));
        o.set("kind", make_string(t.kind));
        o.set("allow_cross_bus", make_bool(t.allow_cross_bus));
        o.set("params", t.params);
        Value ins = make_seq();
        for (const TransformInputDef& in : t.inputs) {
            Value iv = make_map();
            iv.set("axis", make_int(in.axis));
            iv.set("device", make_string(in.device));
            iv.set("direction", make_int(in.direction));
            iv.set("fixed_offset", make_double(in.fixed_offset));
            ins.seq.push_back(std::move(iv));
        }
        o.set("inputs", std::move(ins));
        Value ots = make_seq();
        for (const std::string& ot : t.output_types) {
            ots.seq.push_back(make_string(ot));
        }
        o.set("output_types", std::move(ots));
        Value solims = make_seq();
        for (const TransformDef::Lim& lim : t.limits) {
            if (lim.present) {
                Value lm = make_map();
                lm.set("min", make_double(lim.min));
                lm.set("max", make_double(lim.max));
                solims.seq.push_back(std::move(lm));
            } else {
                Value nullv;
                nullv.type = VType::Null;
                solims.seq.push_back(std::move(nullv));
            }
        }
        o.set("solved_output_limits", std::move(solims));
        Value sodir = make_seq();
        for (int od : t.out_dir) {
            sodir.seq.push_back(make_int(od));
        }
        o.set("solved_output_direction", std::move(sodir));
        tfs.seq.push_back(std::move(o));
    }
    root.set("transforms", std::move(tfs));

    Value linkd_out = make_map();
    const Value* linkd = c.deploy.find("linkd");
    linkd_out.set("enabled", make_bool(linkd != nullptr && linkd->is_map() && get_bool(*linkd, "enabled", false)));
    if (linkd != nullptr && linkd->is_map()) {
        linkd_out.set("bind_ifname", make_string(get_string(*linkd, "bind_ifname")));
        const Value* routes = linkd->find("routes");
        Value rs = make_seq();
        if (routes != nullptr && routes->is_seq()) {
            for (const Value& r : routes->seq) {
                Value o = make_map();
                o.set("channel", make_string(get_string(r, "channel")));
                o.set("direction", make_string(get_string(r, "direction")));
                o.set("rate_hz", make_int(get_int(r, "rate_hz", 0)));
                o.set("qos_class", make_string(get_string(r, "qos_class")));
                rs.seq.push_back(std::move(o));
            }
        }
        linkd_out.set("routes", std::move(rs));
    }
    root.set("linkd", std::move(linkd_out));
    return root;
}

std::string build_rtos_header_text(const CompileContext& c) {
    std::string out;
    out += "/* CordOS RDT 自动生成布局头（请勿手工编辑） */\n";
    out += "#ifndef CORD_RDT_LAYOUT_H\n#define CORD_RDT_LAYOUT_H\n\n";
    out += "#include <stdint.h>\n\n";
    out += "#define CORD_RDT_IR_VERSION \"1.0\"\n";
    {
        char buf[96];
        std::snprintf(buf, sizeof(buf), "#define CORD_LAYOUT_HASH 0x%016" PRIx64 "ULL\n", c.layout_hash.u64);
        out += buf;
        std::snprintf(buf, sizeof(buf), "#define CORD_LAYOUT_HASH_U64 0x%016" PRIx64 "ULL\n",
                      c.layout_hash.u64);
        out += buf;
        std::snprintf(buf, sizeof(buf), "#define CORD_IC_LAYOUT_HASH 0x%016" PRIx64 "ULL\n",
                      c.ic_layout_hash.u64);
        out += buf;
        std::snprintf(buf, sizeof(buf), "#define CORD_IC_LAYOUT_HASH_U64 0x%016" PRIx64 "ULL\n",
                      c.ic_layout_hash.u64);
        out += buf;
        std::snprintf(buf, sizeof(buf), "#define CORD_CALIBRATION_HASH_U64 0x%016" PRIx64 "ULL\n",
                      c.calibration_hash.u64);
        out += buf;
    }
    {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "#define CORD_SAFETY_ACTIVE_DOMAIN_MASK 0x%08xu\n", c.active_mask);
        out += buf;
        std::snprintf(buf, sizeof(buf), "#define CORD_SAFETY_GLOBAL_CRITICAL_MASK 0x%08xu\n", c.global_mask);
        out += buf;
        std::snprintf(buf, sizeof(buf), "#define CORD_SAFETY_ESTOP_ONLY_MASK 0x%08xu\n", c.estop_mask);
        out += buf;
    }
    out += "#define CORD_PERIPHD_SAFETY_SLOT " + std::to_string(c.periphd_slot) + "\n";
    out += "#define CORD_SAFETY_DOMAIN_SLOT_COUNT " + std::to_string(c.domain_slot_count) + "\n";
    out += "#define CORD_CHANNEL_COUNT " + std::to_string(c.channels.size()) + "u\n";
    out += "#define CORD_SERVICE_COUNT " + std::to_string(c.services.size()) + "u\n\n";
    out += "#endif /* CORD_RDT_LAYOUT_H */\n";
    return out;
}

}  // namespace

bool emit_resolved_json(const CompileContext& c, const std::string& path, Diagnostics& diag) {
    Value resolved = build_resolved_json_value(c);
    std::string json = to_json(resolved, true);
    return write_file_atomic(path, json, diag);
}

bool emit_rtos_header(const CompileContext& c, const std::string& path, Diagnostics& diag) {
    std::string header = build_rtos_header_text(c);
    return write_file_atomic(path, header, diag);
}

}  // namespace cord::rdt::detail
