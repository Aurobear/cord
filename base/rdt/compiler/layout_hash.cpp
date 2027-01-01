// Stage 4：通道/服务几何布局计算、规范化二进制序列化与各类确定性哈希。
#include "model.hpp"

#include <algorithm>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace cord::rdt::detail {

struct PodInfo {
    std::string c_struct;
    uint32_t stride = 0;
    bool found = false;
};

PodInfo pod_info(const CompileContext& c, const std::string& slot_type) {
    PodInfo info;
    const Value* ps = c.abi.find("pod_slot_types");
    if (ps != nullptr && ps->is_map()) {
        const Value* e = ps->find(slot_type);
        if (e != nullptr && e->is_map()) {
            info.c_struct = get_string(*e, "c_struct");
            info.stride = static_cast<uint32_t>(get_int(*e, "stride_bytes", 0));
            info.found = !info.c_struct.empty();
        }
    }
    return info;
}

uint64_t compute_schema_hash(const std::string& c_struct, uint32_t stride, uint32_t abi_major,
                             const ChannelDef* ch) {
    HashEncoder enc;
    enc.str(c_struct);
    enc.u32(stride);
    enc.u32(abi_major);
    if (ch != nullptr && ch->slot_type == "action_chunk") {
        enc.u32(ch->action_max_horizon);
        enc.u32(ch->action_dof_count);
        enc.u32(ch->action_step_format);
        enc.u32(ch->action_step_stride);
    }
    HashDigest h = finish_hash(enc);
    return h.u64;
}

void add_channel(CompileContext& c, const std::string& name, const std::string& domain, const std::string& kind,
                 const std::string& slot_type, int ring_depth, int count, const Value& slots,
                 const Value& groups, uint64_t blob_slot_bytes, uint32_t max_readers) {
    ChannelDef ch;
    ch.name = name;
    ch.domain = domain;
    ch.kind = kind;
    ch.slot_type = slot_type;
    ch.ring_depth = static_cast<uint32_t>(ring_depth > 0 ? ring_depth : 1);
    ch.count = static_cast<uint32_t>(count > 0 ? count : 1);
    ch.shm_path = shm_path_from_name(name);
    ch.slots = slots;
    ch.groups = groups;
    ch.blob_slot_bytes = blob_slot_bytes;
    ch.max_readers = max_readers;
    PodInfo pi = pod_info(c, slot_type);
    if (!pi.found) {
        c.diag.add("RDT_E401", c.in.abi_slots_path, "abi_slots.json 缺少 pod_slot_types." + slot_type);
        ch.c_struct = "unknown";
        ch.stride = 0;
    } else {
        ch.c_struct = pi.c_struct;
        ch.stride = pi.stride;
    }
    ch.ic_shm = domain_is_rtos(c, domain) && kind != "blob_pool";
    uint32_t abi_major = static_cast<uint32_t>(get_int(c.abi, "abi_major", 0));
    ch.schema_hash = compute_schema_hash(ch.c_struct, ch.stride, abi_major, &ch);
    uint64_t depth = ch.ring_depth;
    if (kind == "snapshot_ring") {
        if (ch.ring_depth < 4u || (ch.ring_depth & (ch.ring_depth - 1u)) != 0u) {
            c.diag.add("RDT_E402", c.in.robot_path, "snapshot_ring ring_depth 必须为 >=4 的 2 的幂: " + name);
        }
        uint64_t frame_stride =
            align_up(64u + static_cast<uint64_t>(ch.stride) * static_cast<uint64_t>(ch.count), 64u);
        ch.total_bytes = 192u + frame_stride * depth;
    } else if (kind == "blob_pool") {
        uint64_t slot_bytes = align_up(blob_slot_bytes, 4096u);
        ch.blob_slot_bytes = slot_bytes;
        uint64_t total = 192u + 64u * depth + 320u * static_cast<uint64_t>(max_readers) + slot_bytes * depth;
        ch.total_bytes = align_up(total, 4096u);
    } else {
        uint64_t total = 192u + 64u * depth + static_cast<uint64_t>(ch.stride) * depth;
        ch.total_bytes = align_up(total, 4096u);
    }
    c.channels.push_back(std::move(ch));
}

void add_service(CompileContext& c, const std::string& name, const std::string& domain, bool ic_shm,
                 uint32_t max_payload) {
    ServiceDef s;
    s.name = name;
    s.domain = domain;
    s.shm_path = shm_path_from_name(name);
    if (ic_shm && max_payload > 4096u) {
        max_payload = 4096u;
    }
    s.max_payload_bytes = max_payload;
    s.ic_shm = ic_shm;
    s.stride = abi_struct_size(c, "cord_svc_slot_hdr_t", 128u);
    uint32_t abi_major = static_cast<uint32_t>(get_int(c.abi, "abi_major", 0));
    s.schema_hash = compute_schema_hash(s.c_struct, s.stride, abi_major, nullptr);
    uint64_t total = 192u + 128u * 8u + 2u * 8u * static_cast<uint64_t>(max_payload);
    s.total_bytes = align_up(total, 4096u);
    c.services.push_back(std::move(s));
}

std::string first_domain_name(const CompileContext& c) {
    return c.domains.empty() ? std::string("main") : c.domains[0].name;
}

int count_non_sparse_joints(const CompileContext& c) {
    int n = 0;
    for (const ActuatorGroupDef& g : c.groups) {
        for (const GroupSlotDef& s : g.slots) {
            if (!s.sparse) {
                ++n;
            }
        }
    }
    return n;
}

void build_layout_defs(CompileContext& c) {
    // 执行器组通道
    for (const ActuatorGroupDef& g : c.groups) {
        Value slots = make_seq();
        for (const GroupSlotDef& s : g.slots) {
            Value sv = make_map();
            sv.set("slot", make_int(s.slot));
            if (!s.sparse) {
                sv.set("joint_name", make_string(s.joint_name));
                sv.set("joint_type", make_string(s.joint_type));
            }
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
            // 限位：直驱取设备 limits.pos_limit；并联输出取 solved_output_limits
            Value plim = make_seq();
            bool has_lim = false;
            if (!s.sparse && s.source == "direct") {
                const DeviceDef* d = find_device(c, s.ref);
                if (d != nullptr) {
                    const Value* lim = d->v.find("limits");
                    if (lim != nullptr && lim->is_map()) {
                        const Value* pl = lim->find("pos_limit");
                        if (pl != nullptr && pl->is_seq() && pl->seq.size() == 2) {
                            plim.seq.push_back(*pl);
                            has_lim = true;
                        }
                    }
                }
            } else if (!s.sparse && s.source == "transform") {
                const TransformDef* t = find_transform(c, s.ref);
                if (t != nullptr && s.output_index >= 0 &&
                    static_cast<std::size_t>(s.output_index) < t->limits.size() &&
                    t->limits[static_cast<std::size_t>(s.output_index)].present) {
                    const TransformDef::Lim& l = t->limits[static_cast<std::size_t>(s.output_index)];
                    Value pair = make_seq();
                    pair.seq.push_back(make_double(l.min));
                    pair.seq.push_back(make_double(l.max));
                    plim.seq.push_back(std::move(pair));
                    has_lim = true;
                }
            }
            if (has_lim) {
                sv.set("pos_limit", std::move(plim.seq[0]));
            }
            slots.seq.push_back(std::move(sv));
        }
        Value subgroups = make_seq();
        for (const ActuatorGroupDef::SubGroup& sg : g.subgroups) {
            Value sv = make_map();
            sv.set("name", make_string(sg.name));
            sv.set("start_slot", make_int(sg.start_slot));
            sv.set("count", make_int(sg.count));
            subgroups.seq.push_back(std::move(sv));
        }
        std::string state_name = "cord/actuator/" + g.name + "/state";
        std::string cmd_name = "cord/actuator/" + g.name + "/cmd";
        int slot_count = static_cast<int>(g.slots.size());
        add_channel(c, state_name, g.domain, "snapshot_ring", "joint_state", g.state_ring_depth, slot_count,
                    slots, subgroups, 0, 32);
        add_channel(c, cmd_name, g.domain, "snapshot_ring", "joint_cmd", g.cmd_ring_depth, slot_count, slots,
                    subgroups, 0, 32);
    }

    const Value* cb = c.robot.find("channel_bindings");
    if (cb != nullptr && cb->is_map()) {
        // imu
        if (const Value* imu = cb->find("imu"); imu != nullptr && imu->is_map()) {
            int ring = as_int32(get_int(*imu, "ring_depth", 16));
            const Value* slots = imu->find("slots");
            if (slots != nullptr && slots->is_seq()) {
                std::map<std::string, Value> per_inst;
                for (const Value& sv : slots->seq) {
                    if (!sv.is_map()) {
                        continue;
                    }
                    std::string ref = get_string(sv, "ref");
                    const DeviceDef* d = find_device(c, ref);
                    std::string inst = d != nullptr ? d->channel_instance : ref;
                    std::string dom = d != nullptr ? d->domain_name : std::string();
                    Value item = make_map();
                    item.set("slot", make_int(get_int(sv, "slot", 0)));
                    item.set("role", make_string(get_string(sv, "role", "main")));
                    item.set("ref", make_string(ref));
                    item.set("channel_instance", make_string(inst));
                    item.set("domain", make_string(dom));
                    per_inst[inst].seq.push_back(std::move(item));
                }
                for (auto& kv : per_inst) {
                    Value sl = make_seq();
                    sl.seq = kv.second.seq;
                    std::string dom = sl.seq.empty() ? first_domain_name(c) : get_string(sl.seq[0], "domain");
                    if (dom.empty()) {
                        dom = first_domain_name(c);
                    }
                    add_channel(c, "cord/sensor/" + kv.first + "/state", dom, "snapshot_ring", "imu", ring,
                                static_cast<int>(sl.seq.size()), sl, make_seq(), 0, 32);
                }
            }
        }
        // hand
        if (const Value* hand = cb->find("hand"); hand != nullptr && hand->is_map()) {
            int sring = as_int32(get_int(*hand, "state_ring_depth", 8));
            int cring = as_int32(get_int(*hand, "cmd_ring_depth", 8));
            const Value* slots = hand->find("slots");
            if (slots != nullptr && slots->is_seq()) {
                std::map<std::string, Value> per_inst;
                for (const Value& sv : slots->seq) {
                    if (!sv.is_map()) {
                        continue;
                    }
                    std::string ref = get_string(sv, "ref");
                    const DeviceDef* d = find_device(c, ref);
                    std::string inst = d != nullptr ? d->channel_instance : ref;
                    Value item = make_map();
                    item.set("slot", make_int(get_int(sv, "slot", 0)));
                    item.set("role", make_string(get_string(sv, "role", "main")));
                    item.set("ref", make_string(ref));
                    item.set("channel_instance", make_string(inst));
                    item.set("domain", make_string(d != nullptr ? d->domain_name : std::string()));
                    per_inst[inst].seq.push_back(std::move(item));
                }
                for (auto& kv : per_inst) {
                    Value sl = make_seq();
                    sl.seq = kv.second.seq;
                    std::string dom = sl.seq.empty() ? first_domain_name(c) : get_string(sl.seq[0], "domain");
                    if (dom.empty()) {
                        dom = first_domain_name(c);
                    }
                    int hcount = static_cast<int>(sl.seq.size());
                    add_channel(c, "cord/actuator/" + kv.first + "/state", dom, "snapshot_ring", "hand_state",
                                sring, hcount, sl, make_seq(), 0, 32);
                    add_channel(c, "cord/actuator/" + kv.first + "/cmd", dom, "snapshot_ring", "hand_cmd",
                                cring, hcount, sl, make_seq(), 0, 32);
                }
            }
        }
        // power
        if (const Value* power = cb->find("power"); power != nullptr && power->is_map()) {
            int ring = as_int32(get_int(*power, "ring_depth", 4));
            const Value* slots = power->find("slots");
            if (slots != nullptr && slots->is_seq()) {
                std::map<std::string, Value> per_inst;
                for (const Value& sv : slots->seq) {
                    if (!sv.is_map()) {
                        continue;
                    }
                    std::string ref = get_string(sv, "ref");
                    const DeviceDef* d = find_device(c, ref);
                    std::string inst = d != nullptr ? d->channel_instance : ref;
                    Value item = make_map();
                    item.set("slot", make_int(get_int(sv, "slot", 0)));
                    item.set("role", make_string(get_string(sv, "role", "main")));
                    item.set("ref", make_string(ref));
                    item.set("channel_instance", make_string(inst));
                    item.set("domain", make_string(d != nullptr ? d->domain_name : std::string()));
                    per_inst[inst].seq.push_back(std::move(item));
                }
                for (auto& kv : per_inst) {
                    Value sl = make_seq();
                    sl.seq = kv.second.seq;
                    std::string dom = sl.seq.empty() ? first_domain_name(c) : get_string(sl.seq[0], "domain");
                    if (dom.empty()) {
                        dom = first_domain_name(c);
                    }
                    add_channel(c, "cord/periph/" + kv.first + "/state", dom, "snapshot_ring", "power_state",
                                ring, static_cast<int>(sl.seq.size()), sl, make_seq(), 0, 32);
                }
            }
        }
        // battery
        if (const Value* bat = cb->find("battery"); bat != nullptr && bat->is_map()) {
            int ring = as_int32(get_int(*bat, "ring_depth", 4));
            const Value* slots = bat->find("slots");
            if (slots != nullptr && slots->is_seq()) {
                std::map<std::string, Value> per_inst;
                for (const Value& sv : slots->seq) {
                    if (!sv.is_map()) {
                        continue;
                    }
                    std::string ref = get_string(sv, "ref");
                    std::string inst;
                    std::string dom;
                    std::size_t dot = ref.find('.');
                    if (dot != std::string::npos) {
                        std::string devn = ref.substr(0, dot);
                        std::string batn = ref.substr(dot + 1);
                        const DeviceDef* d = find_device(c, devn);
                        if (d != nullptr) {
                            dom = d->domain_name;
                            const Value* bats = d->v.find("batteries");
                            if (bats != nullptr && bats->is_seq()) {
                                for (const Value& bv : bats->seq) {
                                    if (get_string(bv, "name") == batn) {
                                        inst = get_string(bv, "channel_instance", batn);
                                    }
                                }
                            }
                        }
                    }
                    if (inst.empty()) {
                        inst = ref;
                    }
                    Value item = make_map();
                    item.set("slot", make_int(get_int(sv, "slot", 0)));
                    item.set("role", make_string(get_string(sv, "role", "main")));
                    item.set("ref", make_string(ref));
                    item.set("channel_instance", make_string(inst));
                    item.set("domain", make_string(dom));
                    per_inst[inst].seq.push_back(std::move(item));
                }
                for (auto& kv : per_inst) {
                    Value sl = make_seq();
                    sl.seq = kv.second.seq;
                    std::string dom = sl.seq.empty() ? first_domain_name(c) : get_string(sl.seq[0], "domain");
                    if (dom.empty()) {
                        dom = first_domain_name(c);
                    }
                    add_channel(c, "cord/periph/" + kv.first + "/state", dom, "snapshot_ring", "battery",
                                ring, static_cast<int>(sl.seq.size()), sl, make_seq(), 0, 32);
                }
            }
        }
        // io_bank
        if (const Value* io = cb->find("io_bank"); io != nullptr && io->is_map()) {
            int sring = as_int32(get_int(*io, "state_ring_depth", 4));
            int cring = as_int32(get_int(*io, "cmd_ring_depth", 4));
            const Value* slots = io->find("slots");
            if (slots != nullptr && slots->is_seq()) {
                std::map<std::string, Value> per_inst;
                for (const Value& sv : slots->seq) {
                    if (!sv.is_map()) {
                        continue;
                    }
                    std::string ref = get_string(sv, "ref");
                    const DeviceDef* d = find_device(c, ref);
                    std::string inst = d != nullptr ? d->channel_instance : ref;
                    Value item = make_map();
                    item.set("slot", make_int(get_int(sv, "slot", 0)));
                    item.set("role", make_string(get_string(sv, "role", "aux")));
                    item.set("ref", make_string(ref));
                    item.set("channel_instance", make_string(inst));
                    item.set("domain", make_string(d != nullptr ? d->domain_name : std::string()));
                    per_inst[inst].seq.push_back(std::move(item));
                }
                for (auto& kv : per_inst) {
                    Value sl = make_seq();
                    sl.seq = kv.second.seq;
                    std::string dom = sl.seq.empty() ? first_domain_name(c) : get_string(sl.seq[0], "domain");
                    if (dom.empty()) {
                        dom = first_domain_name(c);
                    }
                    int icount = static_cast<int>(sl.seq.size());
                    add_channel(c, "cord/periph/" + kv.first + "/state", dom, "snapshot_ring", "io_bank",
                                sring, icount, sl, make_seq(), 0, 32);
                    add_channel(c, "cord/periph/" + kv.first + "/cmd", dom, "snapshot_ring", "io_bank", cring,
                                icount, sl, make_seq(), 0, 32);
                }
            }
        }
        // high_level
        if (const Value* hl = cb->find("high_level"); hl != nullptr && hl->is_map()) {
            if (const Value* ac = hl->find("action_chunk"); ac != nullptr && ac->is_map()) {
                if (get_bool(*ac, "enabled", false)) {
                    ChannelDef ch;
                    ch.name = "cord/motion/policy/action_chunk";
                    ch.domain = first_domain_name(c);
                    ch.kind = "snapshot_ring";
                    ch.slot_type = "action_chunk";
                    ch.ring_depth = static_cast<uint32_t>(get_int(*ac, "ring_depth", 8));
                    ch.count = 1;
                    int64_t max_horizon = get_int(*ac, "max_horizon", 32);
                    if (max_horizon <= 0) {
                        c.diag.add("RDT_E403", c.in.robot_path + ":channel_bindings.high_level.action_chunk",
                                   "action_chunk.max_horizon 必须 > 0");
                        max_horizon = 1;
                    }
                    int64_t dof_count = ac->has("dof_count")
                                            ? get_int(*ac, "dof_count", 0)
                                            : static_cast<int64_t>(count_non_sparse_joints(c));
                    if (dof_count <= 0) {
                        c.diag.add("RDT_E403", c.in.robot_path + ":channel_bindings.high_level.action_chunk",
                                   "action_chunk.dof_count 必须 > 0（省略时取总非 sparse 关节数）");
                        dof_count = 1;
                    }
                    int64_t step_format = get_int(*ac, "step_format", 1);
                    if (step_format != 1 && step_format != 2) {
                        c.diag.add("RDT_E403", c.in.robot_path + ":channel_bindings.high_level.action_chunk",
                                   "action_chunk.step_format 仅允许 1|2");
                        step_format = 1;
                    }
                    int64_t min_step_stride = dof_count * (step_format == 2 ? 8 : 4);
                    int64_t step_stride =
                        ac->has("step_stride") ? get_int(*ac, "step_stride", 0) : min_step_stride;
                    if (step_stride < min_step_stride) {
                        c.diag.add("RDT_E403", c.in.robot_path + ":channel_bindings.high_level.action_chunk",
                                   "action_chunk.step_stride 不得小于最小步长");
                        step_stride = min_step_stride;
                    }
                    ch.action_max_horizon = static_cast<uint32_t>(max_horizon);
                    ch.action_dof_count = static_cast<uint32_t>(dof_count);
                    ch.action_step_format = static_cast<uint32_t>(step_format);
                    ch.action_step_stride = static_cast<uint32_t>(step_stride);
                    ch.shm_path = shm_path_from_name(ch.name);
                    PodInfo pi = pod_info(c, "action_chunk");
                    if (pi.found) {
                        ch.c_struct = pi.c_struct;
                    } else {
                        c.diag.add("RDT_E401", c.in.abi_slots_path,
                                   "abi_slots.json 缺少 pod_slot_types.action_chunk");
                        ch.c_struct = "unknown";
                    }
                    uint64_t payload =
                        128u + static_cast<uint64_t>(max_horizon) * static_cast<uint64_t>(step_stride);
                    ch.stride = static_cast<uint32_t>(align_up(payload, 64u));
                    uint32_t abi_major = static_cast<uint32_t>(get_int(c.abi, "abi_major", 0));
                    ch.schema_hash = compute_schema_hash(ch.c_struct, ch.stride, abi_major, &ch);
                    uint64_t depth = ch.ring_depth;
                    if (ch.ring_depth < 4u || (ch.ring_depth & (ch.ring_depth - 1u)) != 0u) {
                        c.diag.add("RDT_E402", c.in.robot_path,
                                   "action_chunk ring_depth 必须为 >=4 的 2 的幂");
                    }
                    uint64_t frame_stride = align_up(64u + static_cast<uint64_t>(ch.stride) * ch.count, 64u);
                    ch.total_bytes = 192u + frame_stride * depth;
                    c.channels.push_back(std::move(ch));
                }
            }
            if (const Value* tw = hl->find("twist"); tw != nullptr && tw->is_map()) {
                if (get_bool(*tw, "enabled", false)) {
                    add_channel(c, "cord/motion/locomotion/twist", first_domain_name(c), "snapshot_ring",
                                "twist_cmd", as_int32(get_int(*tw, "ring_depth", 8)), 1, make_seq(), make_seq(), 0,
                                32);
                }
            }
        }
    }

    // 感知流 blob_pool
    for (const DeviceDef& d : c.devices) {
        if (d.cls != "camera" && d.cls != "lidar") {
            continue;
        }
        const Value* streams = d.v.find("streams");
        if (streams == nullptr || !streams->is_seq()) {
            continue;
        }
        for (const Value& st : streams->seq) {
            if (!st.is_map()) {
                continue;
            }
            std::string sname = get_string(st, "stream_name");
            std::string stype = get_string(st, "slot_type", "image_blob");
            int ring = as_int32(get_int(st, "ring_depth", 8));
            uint64_t slot_bytes = static_cast<uint64_t>(get_int(st, "blob_slot_bytes", 0));
            uint32_t max_readers = static_cast<uint32_t>(get_int(st, "max_readers", 32));
            std::string dom = d.domain_name.empty() ? std::string("perception") : d.domain_name;
            add_channel(c, "cord/sensor/" + d.channel_instance + "/" + sname, dom, "blob_pool", stype, ring,
                        1, make_seq(), make_seq(), slot_bytes, max_readers);
        }
    }

    // 服务
    std::string dom0 = first_domain_name(c);
    add_service(c, "cord/sys/control/rpc", dom0, false, 65536);
    const Value* periphd = c.deploy.find("periphd");
    bool periphd_enabled = periphd != nullptr && periphd->is_map() && get_bool(*periphd, "enabled", false);
    if (periphd_enabled) {
        std::string pdom = find_domain(c, "peripheral") != nullptr ? std::string("peripheral") : dom0;
        add_service(c, "cord/sys/periph/rpc", pdom, false, 65536);
    }
    for (const DomainDef& d : c.domains) {
        if (d.process_mode == "standalone") {
            add_service(c, "cord/sys/hal_" + d.name + "/rpc", d.name, d.host_core == "rtos", 65536);
        }
    }
    const Value* dep = c.deploy.find("deploy");
    std::string backend = (dep != nullptr && dep->is_map()) ? get_string(*dep, "backend") : std::string();
    if (backend == "mujoco") {
        add_service(c, "cord/sys/sim/rpc", dom0, false, 65536);
    }
}

void encode_safety_page(HashEncoder& enc, const CompileContext& c) {
    enc.u32(c.active_mask);
    enc.u32(c.global_mask);
    enc.u32(c.estop_mask);
    enc.i64(c.periphd_slot);
    enc.u32(static_cast<uint32_t>(c.domain_slot_count));
    enc.u32(static_cast<uint32_t>(c.domains.size()));
}

void encode_channel(HashEncoder& enc, const ChannelDef& ch) {
    enc.str(ch.name);
    enc.str(ch.domain);
    enc.str(ch.kind);
    enc.str(ch.slot_type);
    enc.str(ch.c_struct);
    enc.u64(ch.schema_hash);
    enc.u32(ch.stride);
    enc.u32(ch.count);
    enc.u32(ch.ring_depth);
    enc.u64(ch.total_bytes);
    enc.str(ch.shm_path);
    enc.boolean(ch.ic_shm);
    if (ch.slots.is_seq()) {
        enc.u32(static_cast<uint32_t>(ch.slots.seq.size()));
        for (const Value& s : ch.slots.seq) {
            enc.i64(get_int(s, "slot", 0));
            enc.str(get_string(s, "joint_name"));
            enc.str(get_string(s, "joint_type"));
            enc.str(get_string(s, "source"));
            enc.str(get_string(s, "ref"));
            enc.i64(get_int(s, "output_index", -1));
            enc.i64(get_int(s, "direction", 1));
            enc.boolean(get_bool(s, "ignore", false));
            enc.boolean(get_bool(s, "sparse", false));
        }
    } else {
        enc.u32(0);
    }
    if (ch.groups.is_seq()) {
        enc.u32(static_cast<uint32_t>(ch.groups.seq.size()));
        for (const Value& g : ch.groups.seq) {
            enc.str(get_string(g, "name"));
            enc.i64(get_int(g, "start_slot", 0));
            enc.i64(get_int(g, "count", 0));
        }
    } else {
        enc.u32(0);
    }
}

void encode_service(HashEncoder& enc, const ServiceDef& s) {
    enc.str(s.name);
    enc.str(s.domain);
    enc.str(s.kind);
    enc.str(s.c_struct);
    enc.u64(s.schema_hash);
    enc.u32(s.stride);
    enc.u32(s.count);
    enc.u32(s.ring_depth);
    enc.u32(s.max_payload_bytes);
    enc.u64(s.total_bytes);
    enc.str(s.shm_path);
    enc.boolean(s.ic_shm);
}

void encode_params(HashEncoder& enc, const Value& v) {
    if (v.is_map()) {
        std::vector<std::string> keys;
        for (const auto& kv : v.map) {
            keys.push_back(kv.first);
        }
        std::sort(keys.begin(), keys.end());
        enc.u32(static_cast<uint32_t>(keys.size()));
        for (const std::string& k : keys) {
            enc.str(k);
            encode_params(enc, *v.find(k));
        }
    } else if (v.is_seq()) {
        enc.u32(static_cast<uint32_t>(v.seq.size()));
        for (const Value& item : v.seq) {
            encode_params(enc, item);
        }
    } else if (v.is_str()) {
        enc.u32(1);
        enc.str(v.s);
    } else if (v.is_int()) {
        enc.u32(2);
        enc.i64(v.i);
    } else if (v.is_uint()) {
        enc.u32(5);
        enc.u64(v.u);
    } else if (v.is_double()) {
        enc.u32(3);
        enc.dbl(v.d);
    } else if (v.is_bool()) {
        enc.u32(4);
        enc.boolean(v.b);
    } else {
        enc.u32(0);
    }
}

void build_layout_and_hashes(CompileContext& c) {
    // layout_hash
    {
        HashEncoder enc;
        encode_safety_page(enc, c);
        std::vector<const ChannelDef*> chs;
        for (const ChannelDef& ch : c.channels) {
            chs.push_back(&ch);
        }
        std::sort(chs.begin(), chs.end(),
                  [](const ChannelDef* a, const ChannelDef* b) { return a->name < b->name; });
        enc.u32(static_cast<uint32_t>(chs.size()));
        for (const ChannelDef* ch : chs) {
            encode_channel(enc, *ch);
        }
        std::vector<const ServiceDef*> svcs;
        for (const ServiceDef& s : c.services) {
            svcs.push_back(&s);
        }
        std::sort(svcs.begin(), svcs.end(),
                  [](const ServiceDef* a, const ServiceDef* b) { return a->name < b->name; });
        enc.u32(static_cast<uint32_t>(svcs.size()));
        for (const ServiceDef* s : svcs) {
            encode_service(enc, *s);
        }
        c.layout_hash = finish_hash(enc);
    }
    // ic_layout_hash
    {
        HashEncoder enc;
        encode_safety_page(enc, c);
        std::vector<const ChannelDef*> chs;
        for (const ChannelDef& ch : c.channels) {
            if (ch.ic_shm) {
                chs.push_back(&ch);
            }
        }
        std::sort(chs.begin(), chs.end(),
                  [](const ChannelDef* a, const ChannelDef* b) { return a->name < b->name; });
        enc.u32(static_cast<uint32_t>(chs.size()));
        for (const ChannelDef* ch : chs) {
            encode_channel(enc, *ch);
        }
        std::vector<const ServiceDef*> svcs;
        for (const ServiceDef& s : c.services) {
            if (s.ic_shm) {
                svcs.push_back(&s);
            }
        }
        std::sort(svcs.begin(), svcs.end(),
                  [](const ServiceDef* a, const ServiceDef* b) { return a->name < b->name; });
        enc.u32(static_cast<uint32_t>(svcs.size()));
        for (const ServiceDef* s : svcs) {
            encode_service(enc, *s);
        }
        c.ic_layout_hash = finish_hash(enc);
    }
    // calibration_hash
    {
        HashEncoder enc;
        const Value* robot = c.robot.find("robot");
        enc.str(robot != nullptr && robot->is_map() ? get_string(*robot, "model") : std::string());
        std::vector<const DeviceDef*> acts;
        for (const DeviceDef& d : c.devices) {
            if (d.cls == "rotary_actuator" || d.cls == "linear_actuator" || d.cls == "hand") {
                acts.push_back(&d);
            }
        }
        std::sort(acts.begin(), acts.end(),
                  [](const DeviceDef* a, const DeviceDef* b) { return a->name < b->name; });
        enc.u32(static_cast<uint32_t>(acts.size()));
        for (const DeviceDef* d : acts) {
            enc.str(d->name);
            enc.str(d->cls);
            enc.str(d->joint_type);
            enc.str(d->compatible);
            enc.i64(d->direction);
            const Value* ms = d->v.find("motor_specs");
            enc.dbl(ms != nullptr && ms->is_map() ? get_double(*ms, "gear_ratio", 0.0) : 0.0);
            enc.dbl(ms != nullptr && ms->is_map() ? get_double(*ms, "screw_lead_m", 0.0) : 0.0);
            enc.i64(ms != nullptr && ms->is_map() ? get_int(*ms, "encoder_bits", 0) : 0);
        }
        std::vector<const TransformDef*> tfs;
        for (const TransformDef& t : c.transforms) {
            tfs.push_back(&t);
        }
        std::sort(tfs.begin(), tfs.end(),
                  [](const TransformDef* a, const TransformDef* b) { return a->name < b->name; });
        enc.u32(static_cast<uint32_t>(tfs.size()));
        for (const TransformDef* t : tfs) {
            enc.str(t->name);
            enc.str(t->kind);
            encode_params(enc, t->params);
            std::vector<TransformInputDef> ins = t->inputs;
            std::sort(ins.begin(), ins.end(),
                      [](const TransformInputDef& a, const TransformInputDef& b) { return a.axis < b.axis; });
            enc.u32(static_cast<uint32_t>(ins.size()));
            for (const TransformInputDef& in : ins) {
                enc.i64(in.axis);
                enc.str(in.device);
                enc.i64(in.direction);
                enc.dbl(in.fixed_offset);
            }
            enc.u32(static_cast<uint32_t>(t->output_types.size()));
            for (const std::string& ot : t->output_types) {
                enc.str(ot);
            }
            enc.u32(static_cast<uint32_t>(t->out_dir.size()));
            for (int od : t->out_dir) {
                enc.i64(od);
            }
        }
        std::vector<const ActuatorGroupDef*> grps;
        for (const ActuatorGroupDef& g : c.groups) {
            grps.push_back(&g);
        }
        std::sort(grps.begin(), grps.end(), [](const ActuatorGroupDef* a, const ActuatorGroupDef* b) { return a->name < b->name; });
        enc.u32(static_cast<uint32_t>(grps.size()));
        for (const ActuatorGroupDef* g : grps) {
            enc.str(g->name);
            enc.str(g->domain);
            enc.u32(static_cast<uint32_t>(g->slots.size()));
            std::vector<GroupSlotDef> slots = g->slots;
            std::sort(slots.begin(), slots.end(),
                      [](const GroupSlotDef& a, const GroupSlotDef& b) { return a.slot < b.slot; });
            for (const GroupSlotDef& s : slots) {
                enc.i64(s.slot);
                enc.str(s.joint_name);
                enc.str(s.source);
                enc.str(s.ref);
                enc.i64(s.output_index);
                enc.i64(s.direction);
                enc.boolean(s.sparse);
            }
        }
        c.calibration_hash = finish_hash(enc);
    }
}

}  // namespace cord::rdt::detail
