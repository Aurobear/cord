// Stage 2：模板展开、startup_sdos_append 合并、隐式 main 域/组展开与实体构建。
#include "model.hpp"

#include <set>
#include <string>
#include <utility>
#include <vector>

namespace cord::rdt::detail {

std::string default_exec_class(const std::string& cls) {
    if (cls == "camera" || cls == "lidar") {
        return "perception";
    }
    if (cls == "power_board" || cls == "battery" || cls == "io_bank") {
        return "peripheral";
    }
    return "rt";
}

void check_sdos_duplicates(const Value& sdos, const std::string& path, Diagnostics& diag) {
    if (!sdos.is_seq()) {
        return;
    }
    std::set<std::pair<int64_t, int64_t>> seen;
    for (const Value& e : sdos.seq) {
        if (!e.is_map()) {
            continue;
        }
        int64_t idx = get_int(e, "index", -1);
        int64_t sub = get_int(e, "subindex", -1);
        if (idx < 0 || sub < 0) {
            diag.add("RDT_E203", path, "startup_sdos 条目缺少合法 index/subindex");
            continue;
        }
        if (!seen.insert(std::make_pair(idx, sub)).second) {
            diag.add("RDT_E203", path,
                     "INV-01: startup_sdos (index, subindex) 冲突: " + std::to_string(idx) + "/" +
                         std::to_string(sub));
        }
    }
}

void check_sdos_zero_offset(const Value& sdos, const std::string& path, Diagnostics& diag) {
    if (!sdos.is_seq()) {
        return;
    }
    for (const Value& e : sdos.seq) {
        if (!e.is_map()) {
            continue;
        }
        if (get_int(e, "index", -1) == 0x607C) {
            diag.add("RDT_E203", path,
                     "INV-01: 禁止在 startup_sdos 写零偏寄存器 0x607C（零偏统一归 calibration.json）");
        }
    }
}

// 将 over_map 中的 startup_sdos / startup_sdos_append 合并进 base_map，并移除 append 键
void process_sdos_merge(Value& base_map, const Value& over_map, const std::string& path, Diagnostics& diag) {
    bool over_has_sdos = over_map.has("startup_sdos");
    bool over_has_app = over_map.has("startup_sdos_append");
    if (over_has_sdos && over_has_app) {
        diag.add("RDT_E202", path, "INV-01: startup_sdos 与 startup_sdos_append 互斥");
    }
    if (over_has_sdos) {
        base_map.set("startup_sdos", *over_map.find("startup_sdos"));
    }
    if (over_has_app) {
        const Value* app = over_map.find("startup_sdos_append");
        Value sdos = base_map.has("startup_sdos") ? *base_map.find("startup_sdos") : make_seq();
        if (!sdos.is_seq()) {
            diag.add("RDT_E202", path, "startup_sdos 必须为序列");
            sdos = make_seq();
        }
        if (app == nullptr || !app->is_seq()) {
            diag.add("RDT_E202", path, "startup_sdos_append 必须为序列");
        } else {
            for (const Value& item : app->seq) {
                sdos.seq.push_back(item);
            }
        }
        base_map.set("startup_sdos", sdos);
    }
    base_map.erase("startup_sdos_append");
}

void expand_profiles(CompileContext& c) {
    const Value* profiles = c.robot.find("profiles");
    if (profiles != nullptr && profiles->is_map()) {
        for (const auto& kv : profiles->map) {
            if (!kv.second.is_map()) {
                c.diag.add("RDT_E201", c.in.robot_path + ":profiles." + kv.first, "profile 必须为映射");
                continue;
            }
            std::string pp = c.in.robot_path + ":profiles." + kv.first;
            if (kv.second.has("profile") || kv.second.has("extends")) {
                c.diag.add("RDT_E201", pp, "INV-01: profiles 内严禁嵌套 profile/extends");
            }
            if (kv.second.has("startup_sdos") && kv.second.has("startup_sdos_append")) {
                c.diag.add("RDT_E202", pp, "INV-01: startup_sdos 与 startup_sdos_append 互斥");
            }
            if (const Value* sdos = kv.second.find("startup_sdos"); sdos != nullptr) {
                check_sdos_duplicates(*sdos, pp, c.diag);
                check_sdos_zero_offset(*sdos, pp, c.diag);
            }
            if (const Value* app = kv.second.find("startup_sdos_append"); app != nullptr) {
                check_sdos_duplicates(*app, pp, c.diag);
                check_sdos_zero_offset(*app, pp, c.diag);
            }
            if (const Value* pec = kv.second.find("ethercat"); pec != nullptr && pec->is_map()) {
                std::string ep = pp + ".ethercat";
                if (pec->has("startup_sdos") && pec->has("startup_sdos_append")) {
                    c.diag.add("RDT_E202", ep, "INV-01: startup_sdos 与 startup_sdos_append 互斥");
                }
                if (const Value* sdos = pec->find("startup_sdos"); sdos != nullptr) {
                    check_sdos_duplicates(*sdos, ep, c.diag);
                    check_sdos_zero_offset(*sdos, ep, c.diag);
                }
                if (const Value* app = pec->find("startup_sdos_append"); app != nullptr) {
                    check_sdos_duplicates(*app, ep, c.diag);
                    check_sdos_zero_offset(*app, ep, c.diag);
                }
            }
        }
    }

    // 总线
    const Value* buses = c.robot.find("buses");
    if (buses != nullptr && buses->is_seq()) {
        for (const Value& bv : buses->seq) {
            if (!bv.is_map()) {
                c.diag.add("RDT_E204", c.in.robot_path + ":buses", "总线条目必须为映射");
                continue;
            }
            BusDef b;
            b.name = get_string(bv, "name");
            b.domain = get_string(bv, "domain", "main");
            b.type = get_string(bv, "type");
            b.cycle_us = as_int32(get_int(bv, "cycle_us", 1000));
            b.dc_enabled = get_bool(bv, "dc_enabled", false);
            b.bitrate = as_int32(get_int(bv, "bitrate", 0));
            b.can_fd = get_bool(bv, "can_fd", false);
            b.min_frame_gap_us = as_int32(get_int(bv, "min_frame_gap_us", 0));
            b.electrical = get_string(bv, "electrical");
            b.duplex = get_string(bv, "duplex");
            b.baudrate = as_int32(get_int(bv, "baudrate", 0));
            b.line = bv.line;
            if (b.name.empty()) {
                c.diag.add("RDT_E204", c.in.robot_path + ":buses", "总线缺少 name");
                continue;
            }
            if (b.type.empty()) {
                c.diag.add("RDT_E204", c.in.robot_path + ":buses." + b.name, "总线缺少 type");
            }
            c.buses.push_back(std::move(b));
        }
    }

    // 域
    const Value* doms = c.robot.find("domains");
    if (doms != nullptr && doms->is_seq() && !doms->seq.empty()) {
        int idx = 0;
        for (const Value& dv : doms->seq) {
            if (!dv.is_map()) {
                c.diag.add("RDT_E204", c.in.robot_path + ":domains", "Domain 条目必须为映射");
                continue;
            }
            DomainDef d;
            d.name = get_string(dv, "name");
            d.id = idx;
            d.fault_scope = get_string(dv, "fault_scope", "local");
            d.cycle_us = as_int32(get_int(dv, "cycle_us", 1000));
            d.heartbeat_timeout_ms = as_int32(get_int(dv, "heartbeat_timeout_ms", 20));
            const Value* cf = dv.find("cascade_from");
            if (cf != nullptr && cf->is_seq()) {
                for (const Value& x : cf->seq) {
                    if (x.is_str()) {
                        d.cascade_from.push_back(x.s);
                    }
                }
            }
            d.line = dv.line;
            if (d.name.empty()) {
                c.diag.add("RDT_E204", c.in.robot_path + ":domains", "Domain 缺少 name");
            }
            c.domains.push_back(std::move(d));
            ++idx;
        }
    } else {
        DomainDef d;
        d.name = "main";
        d.id = 0;
        d.fault_scope = "global";
        d.cycle_us = c.buses.empty() ? 1000 : c.buses[0].cycle_us;
        d.heartbeat_timeout_ms = 20;
        c.domains.push_back(std::move(d));
    }

    // 合并 domain_bindings 元数据
    const Value* db = c.deploy.find("domain_bindings");
    if (db != nullptr && db->is_map()) {
        for (DomainDef& d : c.domains) {
            const Value* b = db->find(d.name);
            if (b == nullptr || !b->is_map()) {
                continue;
            }
            d.has_binding = true;
            d.host_core = get_string(*b, "host_core", "linux");
            d.process_mode = get_string(*b, "process_mode", "shared");
            const Value* mc = b->find("master_clock");
            if (mc != nullptr && mc->is_map()) {
                d.clock_source = get_string(*mc, "source");
                d.clock_bus = get_string(*mc, "bus");
                d.clock_period_us = as_int32(get_int(*mc, "period_us", 0));
                d.dc_pll_enabled = get_bool(*mc, "dc_pll_enabled", false);
            }
            const Value* th = b->find("thread");
            if (th != nullptr && th->is_map()) {
                d.thread_cpu = as_int32(get_int(*th, "cpu", -1));
            }
        }
    }

    // 设备展开
    const Value* devs = c.robot.find("devices");
    if (devs != nullptr && devs->is_seq()) {
        for (const Value& raw : devs->seq) {
            if (!raw.is_map()) {
                c.diag.add("RDT_E204", c.in.robot_path + ":devices", "设备条目必须为映射");
                continue;
            }
            std::string dev_name = get_string(raw, "name");
            std::string dev_path = c.in.robot_path + ":devices." + dev_name;
            Value merged;
            std::string pname = get_string(raw, "profile");
            if (!pname.empty()) {
                const Value* prof =
                    (profiles != nullptr && profiles->is_map()) ? profiles->find(pname) : nullptr;
                if (prof == nullptr || !prof->is_map()) {
                    c.diag.add("RDT_E201", dev_path, "引用了不存在的 profile: " + pname);
                    merged = raw;
                    merged.erase("profile");
                } else {
                    if (prof->has("profile") || prof->has("extends")) {
                        c.diag.add("RDT_E201", c.in.robot_path + ":profiles." + pname,
                                   "INV-01: profile 内严禁嵌套 profile/extends");
                    }
                    merged = *prof;
                    merged.erase("profile");
                    merged.erase("extends");
                }
            }
            for (const auto& kv : raw.map) {
                if (kv.first == "profile" || kv.first == "extends" || kv.first == "startup_sdos" ||
                    kv.first == "startup_sdos_append") {
                    continue;
                }
                if (kv.first == "ethercat" && kv.second.is_map()) {
                    Value base_ec = make_map();
                    Value* existing = merged.find_mut("ethercat");
                    if (existing != nullptr && existing->is_map()) {
                        base_ec = *existing;
                    }
                    for (const auto& ekv : kv.second.map) {
                        if (ekv.first == "startup_sdos" || ekv.first == "startup_sdos_append") {
                            continue;
                        }
                        Value* eex = base_ec.find_mut(ekv.first);
                        if (eex != nullptr && eex->is_map() && ekv.second.is_map()) {
                            *eex = deep_merge(*eex, ekv.second);
                        } else {
                            base_ec.set(ekv.first, ekv.second);
                        }
                    }
                    process_sdos_merge(base_ec, kv.second, dev_path + ".ethercat", c.diag);
                    merged.set("ethercat", base_ec);
                    continue;
                }
                Value* existing = merged.find_mut(kv.first);
                if (existing != nullptr && existing->is_map() && kv.second.is_map()) {
                    *existing = deep_merge(*existing, kv.second);
                } else {
                    merged.set(kv.first, kv.second);
                }
            }
            process_sdos_merge(merged, raw, dev_path, c.diag);
            if (merged.has("startup_sdos")) {
                check_sdos_duplicates(*merged.find("startup_sdos"), dev_path, c.diag);
                check_sdos_zero_offset(*merged.find("startup_sdos"), dev_path, c.diag);
            }
            if (const Value* ec = merged.find("ethercat"); ec != nullptr && ec->is_map()) {
                if (const Value* sdos = ec->find("startup_sdos"); sdos != nullptr) {
                    check_sdos_duplicates(*sdos, dev_path + ".ethercat", c.diag);
                    check_sdos_zero_offset(*sdos, dev_path + ".ethercat", c.diag);
                }
            }

            DeviceDef d;
            d.v = std::move(merged);
            d.name = get_string(d.v, "name");
            if (d.name.empty()) {
                c.diag.add("RDT_E204", c.in.robot_path + ":devices", "设备缺少 name");
                continue;
            }
            d.channel_instance = get_string(d.v, "channel_instance", d.name);
            d.cls = get_string(d.v, "class");
            if (d.cls.empty()) {
                c.diag.add("RDT_E204", dev_path, "设备缺少 class");
            }
            d.joint_type = get_string(d.v, "joint_type", "revolute");
            d.exec_class = get_string(d.v, "exec_class", default_exec_class(d.cls));
            d.compatible = get_string(d.v, "compatible");
            d.bus = get_string(d.v, "bus");
            d.safety_critical = get_bool(d.v, "safety_critical", false);
            d.required_for_start = get_bool(d.v, "required_for_start", false);
            d.frame_id = get_string(d.v, "frame_id");
            d.slot = get_string(d.v, "slot");
            d.direction = as_int32(get_int(d.v, "direction", 1));
            d.line = raw.line;
            c.devices.push_back(std::move(d));
        }
    }

    // 变换
    const Value* tfs = c.robot.find("transforms");
    if (tfs != nullptr && tfs->is_seq()) {
        for (const Value& tfv : tfs->seq) {
            if (!tfv.is_map()) {
                c.diag.add("RDT_E204", c.in.robot_path + ":transforms", "transform 条目必须为映射");
                continue;
            }
            TransformDef t;
            t.name = get_string(tfv, "name");
            t.kind = get_string(tfv, "kind");
            if (const Value* p = tfv.find("params"); p != nullptr) {
                t.params = *p;
            } else {
                t.params = make_map();
            }
            t.allow_cross_bus = get_bool(tfv, "allow_cross_bus", false);
            t.default_mode = get_string(tfv, "default_mode");
            const Value* inputs = tfv.find("inputs");
            if (inputs != nullptr && inputs->is_seq()) {
                for (const Value& iv : inputs->seq) {
                    if (!iv.is_map()) {
                        continue;
                    }
                    TransformInputDef ti;
                    ti.axis = as_int32(get_int(iv, "axis", 0));
                    ti.device = get_string(iv, "device");
                    ti.direction = as_int32(get_int(iv, "direction", 1));
                    ti.fixed_offset = get_double(iv, "fixed_offset", 0.0);
                    t.inputs.push_back(ti);
                }
            }
            const Value* ots = tfv.find("output_types");
            if (ots != nullptr && ots->is_seq()) {
                for (const Value& x : ots->seq) {
                    if (x.is_str()) {
                        t.output_types.push_back(x.s);
                    }
                }
            }
            const Value* lims = tfv.find("solved_output_limits");
            if (lims != nullptr && lims->is_seq()) {
                for (const Value& lv : lims->seq) {
                    TransformDef::Lim lim;
                    if (lv.is_map()) {
                        lim.min = get_double(lv, "min", 0.0);
                        lim.max = get_double(lv, "max", 0.0);
                        lim.present = true;
                    }
                    t.limits.push_back(lim);
                }
            }
            const Value* od = tfv.find("solved_output_direction");
            if (od != nullptr && od->is_seq()) {
                for (const Value& x : od->seq) {
                    t.out_dir.push_back(as_int32(x.as_int()));
                }
            }
            t.line = tfv.line;
            if (t.name.empty()) {
                c.diag.add("RDT_E204", c.in.robot_path + ":transforms", "transform 缺少 name");
            }
            c.transforms.push_back(std::move(t));
        }
    }

    // 执行器组
    const Value* ags = c.robot.find("actuator_groups");
    bool has_explicit_groups = ags != nullptr && ags->is_seq() && !ags->seq.empty();
    if (has_explicit_groups) {
        for (const Value& gv : ags->seq) {
            if (!gv.is_map()) {
                c.diag.add("RDT_E204", c.in.robot_path + ":actuator_groups", "组条目必须为映射");
                continue;
            }
            ActuatorGroupDef g;
            g.name = get_string(gv, "name");
            g.domain = get_string(gv, "domain", "main");
            g.fault_scope = get_string(gv, "fault_scope");
            g.state_ring_depth = as_int32(get_int(gv, "state_ring_depth", 16));
            g.cmd_ring_depth = as_int32(get_int(gv, "cmd_ring_depth", 16));
            g.cmd_timeout_ms = as_int32(get_int(gv, "cmd_timeout_ms", 30));
            g.cmd_timeout_action = get_string(gv, "cmd_timeout_action", "fault");
            g.line = gv.line;
            if (g.name.empty()) {
                c.diag.add("RDT_E204", c.in.robot_path + ":actuator_groups", "组缺少 name");
                continue;
            }
            const Value* slots = gv.find("slots");
            if (slots != nullptr && slots->is_seq()) {
                for (const Value& sv : slots->seq) {
                    if (!sv.is_map()) {
                        continue;
                    }
                    GroupSlotDef s;
                    s.val = sv;
                    s.slot = as_int32(get_int(sv, "slot", 0));
                    s.source = get_string(sv, "source", sv.has("ref") ? "direct" : "sparse");
                    s.sparse = (s.source == "sparse");
                    s.joint_name = get_string(sv, "joint_name");
                    s.ref = get_string(sv, "ref");
                    s.output_index = as_int32(get_int(sv, "output_index", -1));
                    s.direction = as_int32(get_int(sv, "direction", 1));
                    s.ignore = get_bool(sv, "ignore", false);
                    g.slots.push_back(std::move(s));
                }
            }
            const Value* subs = gv.find("groups");
            if (subs != nullptr && subs->is_seq()) {
                for (const Value& sgv : subs->seq) {
                    if (!sgv.is_map()) {
                        continue;
                    }
                    ActuatorGroupDef::SubGroup sg;
                    sg.name = get_string(sgv, "name");
                    sg.start_slot = as_int32(get_int(sgv, "start_slot", 0));
                    sg.count = as_int32(get_int(sgv, "count", 0));
                    g.subgroups.push_back(sg);
                }
            }
            c.groups.push_back(std::move(g));
        }
    } else {
        const Value* cb = c.robot.find("channel_bindings");
        const Value* joints = (cb != nullptr && cb->is_map()) ? cb->find("joints") : nullptr;
        if (joints != nullptr && joints->is_map()) {
            ActuatorGroupDef g;
            g.name = "main";
            g.domain = "main";
            g.fault_scope = "global";
            g.state_ring_depth = as_int32(get_int(*joints, "ring_depth", 16));
            g.cmd_ring_depth = as_int32(get_int(*joints, "ring_depth", 16));
            g.cmd_timeout_ms = as_int32(get_int(*joints, "cmd_timeout_ms", 20));
            g.cmd_timeout_action = get_string(*joints, "cmd_timeout_action", "fault");
            const Value* slots = joints->find("slots");
            if (slots != nullptr && slots->is_seq()) {
                for (const Value& sv : slots->seq) {
                    if (!sv.is_map()) {
                        continue;
                    }
                    GroupSlotDef s;
                    s.val = sv;
                    s.slot = as_int32(get_int(sv, "slot", 0));
                    s.source = get_string(sv, "source", sv.has("ref") ? "direct" : "sparse");
                    s.sparse = (s.source == "sparse");
                    s.joint_name = get_string(sv, "joint_name");
                    s.ref = get_string(sv, "ref");
                    s.output_index = as_int32(get_int(sv, "output_index", -1));
                    s.direction = as_int32(get_int(sv, "direction", 1));
                    s.ignore = get_bool(sv, "ignore", false);
                    g.slots.push_back(std::move(s));
                }
            }
            c.groups.push_back(std::move(g));
        }
    }

    // 组 fault_scope 省略时继承所属 DomainDef
    for (ActuatorGroupDef& g : c.groups) {
        if (g.fault_scope.empty()) {
            const DomainDef* dom = find_domain(c, g.domain);
            g.fault_scope = dom != nullptr ? dom->fault_scope : std::string("local");
        }
    }

    // 解析设备归属域
    for (DeviceDef& d : c.devices) {
        if (d.bus.empty()) {
            continue;
        }
        const BusDef* b = find_bus(c, d.bus);
        if (b == nullptr) {
            continue;
        }
        d.domain_name = b->domain;
        const DomainDef* dom = find_domain(c, b->domain);
        if (dom != nullptr) {
            d.domain_id = dom->id;
        }
    }

    // 解析组槽位 joint_type
    for (ActuatorGroupDef& g : c.groups) {
        for (GroupSlotDef& s : g.slots) {
            if (s.sparse) {
                continue;
            }
            if (s.source == "direct") {
                const DeviceDef* d = find_device(c, s.ref);
                if (d != nullptr) {
                    s.joint_type = d->joint_type;
                }
            } else if (s.source == "transform") {
                const TransformDef* t = find_transform(c, s.ref);
                if (t != nullptr && s.output_index >= 0 &&
                    static_cast<std::size_t>(s.output_index) < t->output_types.size()) {
                    s.joint_type = t->output_types[static_cast<std::size_t>(s.output_index)];
                }
            }
        }
    }
}

}  // namespace cord::rdt::detail
