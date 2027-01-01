// Stage 3 不变量（拓扑与系统级语义）：INV-09 .. INV-18 与总入口 check_all_invariants()。
#include "model.hpp"

#include <algorithm>
#include <cstdint>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace cord::rdt::detail {

void check_domain_and_group_isolation(CompileContext& c) {
    // 物理总线归属唯一 DomainDef
    for (const BusDef& b : c.buses) {
        const DomainDef* dom = find_domain(c, b.domain);
        if (dom == nullptr) {
            c.diag.add("RDT_E309", c.in.robot_path + ":buses." + b.name,
                       "INV-09: 总线归属的 Domain 不存在: " + b.domain);
        }
    }
    // 重名检查
    {
        std::set<std::string> seen;
        for (const BusDef& b : c.buses) {
            if (!seen.insert(b.name).second) {
                c.diag.add("RDT_E309", c.in.robot_path + ":buses", "INV-09: 总线重名: " + b.name);
            }
        }
    }
    {
        std::set<std::string> seen;
        for (const DeviceDef& d : c.devices) {
            if (!seen.insert(d.name).second) {
                c.diag.add("RDT_E309", c.in.robot_path + ":devices", "INV-09: 设备重名: " + d.name);
            }
        }
    }
    // 设备总线存在性与外设总线归 peripheral
    for (const DeviceDef& d : c.devices) {
        std::string p = c.in.robot_path + ":devices." + d.name;
        if (d.bus.empty()) {
            if (d.exec_class != "perception") {
                c.diag.add("RDT_E309", p, "INV-09: 非感知设备必须声明 bus");
            }
            continue;
        }
        const BusDef* b = find_bus(c, d.bus);
        if (b == nullptr) {
            c.diag.add("RDT_E309", p, "INV-09: 设备引用了不存在的总线: " + d.bus);
            continue;
        }
        if (d.exec_class == "peripheral" && b->domain != "peripheral") {
            c.diag.add("RDT_E309", p, "INV-09: 外设设备所在总线必须归属 peripheral Domain");
        }
    }
    // DomainDef 名称唯一性、枚举值、cascade_from 无环、槽位总数
    std::set<std::string> domain_names;
    for (const DomainDef& d : c.domains) {
        if (!is_ident16(d.name)) {
            c.diag.add("RDT_E309", c.in.robot_path + ":domains", "INV-09: Domain 名称非法: " + d.name);
        }
        if (!domain_names.insert(d.name).second) {
            c.diag.add("RDT_E309", c.in.robot_path + ":domains", "INV-09: Domain 名称重复: " + d.name);
        }
        if (d.fault_scope != "global" && d.fault_scope != "local") {
            c.diag.add("RDT_E309", c.in.robot_path + ":domains." + d.name,
                       "INV-09: domains[].fault_scope 仅允许 global|local: " + d.fault_scope);
        }
        if (d.host_core != "linux" && d.host_core != "rtos") {
            c.diag.add("RDT_E309", c.in.deploy_path + ":domain_bindings." + d.name,
                       "INV-09: host_core 仅允许 linux|rtos: " + d.host_core);
        }
        if (d.process_mode != "shared" && d.process_mode != "standalone") {
            c.diag.add("RDT_E309", c.in.deploy_path + ":domain_bindings." + d.name,
                       "INV-09: process_mode 仅允许 shared|standalone: " + d.process_mode);
        }
        for (const std::string& cf : d.cascade_from) {
            if (find_domain(c, cf) == nullptr) {
                c.diag.add("RDT_E309", c.in.robot_path + ":domains." + d.name,
                           "INV-09: cascade_from 引用了不存在的 Domain: " + cf);
            }
        }
    }
    // 拓扑环检测（DFS 三色）
    {
        std::map<std::string, int> color;
        std::function<bool(const std::string&)> dfs = [&](const std::string& name) -> bool {
            color[name] = 1;
            const DomainDef* d = find_domain(c, name);
            if (d != nullptr) {
                for (const std::string& cf : d->cascade_from) {
                    int col = color[cf];
                    if (col == 1) {
                        return true;
                    }
                    if (col == 0 && dfs(cf)) {
                        return true;
                    }
                }
            }
            color[name] = 2;
            return false;
        };
        for (const DomainDef& d : c.domains) {
            if (color[d.name] == 0 && dfs(d.name)) {
                c.diag.add("RDT_E309", c.in.robot_path + ":domains", "INV-09: cascade_from 依赖图存在环");
                break;
            }
        }
    }
    const Value* periphd = c.deploy.find("periphd");
    bool periphd_enabled = periphd != nullptr && periphd->is_map() && get_bool(*periphd, "enabled", false);
    int slots_used = static_cast<int>(c.domains.size()) + (periphd_enabled ? 1 : 0);
    if (slots_used > 12) {
        c.diag.add("RDT_E309", c.in.robot_path + ":domains", "INV-09: domains + periphd 安全槽总数超过 12");
    }
    // 执行器组
    std::set<std::string> group_names;
    std::set<std::string> joint_names;
    for (const ActuatorGroupDef& g : c.groups) {
        std::string p = c.in.robot_path + ":actuator_groups." + g.name;
        if (!group_names.insert(g.name).second) {
            c.diag.add("RDT_E309", p, "INV-09: 执行器组重名: " + g.name);
        }
        if (find_domain(c, g.domain) == nullptr) {
            c.diag.add("RDT_E309", p, "INV-09: 执行器组归属的 Domain 不存在: " + g.domain);
        }
        if (g.fault_scope != "global" && g.fault_scope != "local") {
            c.diag.add("RDT_E309", p, "INV-09: 组 fault_scope 仅允许 global|local: " + g.fault_scope);
        }
        if (g.cmd_timeout_action != "fault" && g.cmd_timeout_action != "hold") {
            c.diag.add("RDT_E309", p,
                       "INV-09: cmd_timeout_action 仅允许 fault|hold: " + g.cmd_timeout_action);
        }
        std::set<int> slot_ids;
        for (const GroupSlotDef& s : g.slots) {
            if (s.slot < 0) {
                c.diag.add("RDT_E309", p, "INV-09: 槽位号不得为负");
            }
            if (!slot_ids.insert(s.slot).second) {
                c.diag.add("RDT_E309", p, "INV-09: 槽位号重复: " + std::to_string(s.slot));
            }
            if (!s.sparse) {
                if (s.joint_name.empty()) {
                    c.diag.add("RDT_E309", p, "INV-09: 非 sparse 槽位必须声明 joint_name");
                } else if (!joint_names.insert(s.joint_name).second) {
                    c.diag.add("RDT_E309", p, "INV-09: joint_name 全局唯一性冲突: " + s.joint_name);
                }
                if (s.source == "direct") {
                    const DeviceDef* dev = find_device(c, s.ref);
                    if (dev != nullptr && dev->domain_name != g.domain) {
                        c.diag.add("RDT_E309", p, "INV-09: 组内直驱设备跨 Domain/跨核混槽: " + s.ref);
                    }
                } else if (s.source == "transform") {
                    const TransformDef* t = find_transform(c, s.ref);
                    if (t != nullptr) {
                        for (const TransformInputDef& in : t->inputs) {
                            const DeviceDef* dev = find_device(c, in.device);
                            if (dev != nullptr && dev->domain_name != g.domain) {
                                c.diag.add("RDT_E309", p,
                                           "INV-09: 并联机构输入设备跨 Domain/跨核混槽: " + in.device);
                            }
                        }
                    }
                }
            }
        }
        int n = static_cast<int>(g.slots.size());
        for (int i = 0; i < n; ++i) {
            if (slot_ids.find(i) == slot_ids.end()) {
                c.diag.add("RDT_E309", p, "INV-09: 组内 slot 必须连续从 0 开始");
                break;
            }
        }
        // 子组不越界不重叠
        std::vector<std::pair<int, int>> ranges;
        for (const ActuatorGroupDef::SubGroup& sg : g.subgroups) {
            if (sg.start_slot < 0 || sg.count <= 0 || sg.start_slot + sg.count > n) {
                c.diag.add("RDT_E309", p, "INV-09: 子组越界: " + sg.name);
                continue;
            }
            ranges.emplace_back(sg.start_slot, sg.start_slot + sg.count);
        }
        std::sort(ranges.begin(), ranges.end());
        for (std::size_t i = 1; i < ranges.size(); ++i) {
            if (ranges[i].first < ranges[i - 1].second) {
                c.diag.add("RDT_E309", p, "INV-09: 子组槽位区间重叠");
                break;
            }
        }
    }
}

void check_safety_critical_required(CompileContext& c) {
    for (const DeviceDef& d : c.devices) {
        if (d.safety_critical && !d.required_for_start) {
            c.diag.add("RDT_E310", c.in.robot_path + ":devices." + d.name,
                       "INV-10: safety_critical==true 强制 required_for_start==true");
        }
        if (const Value* bats = d.v.find("batteries"); bats != nullptr && bats->is_seq()) {
            for (const Value& bat : bats->seq) {
                if (bat.is_map() && get_bool(bat, "safety_critical", false) &&
                    !get_bool(bat, "required_for_start", false)) {
                    c.diag.add("RDT_E310", c.in.robot_path + ":devices." + d.name,
                               "INV-10: 电池 safety_critical==true 强制 required_for_start==true");
                }
            }
        }
    }
}

void check_exec_class_isolation(CompileContext& c) {
    for (const DeviceDef& d : c.devices) {
        std::string p = c.in.robot_path + ":devices." + d.name;
        if (d.exec_class != "rt" && d.exec_class != "peripheral" && d.exec_class != "perception") {
            c.diag.add("RDT_E311", p, "INV-11: 未知 exec_class: " + d.exec_class);
        }
        if (d.exec_class == "perception" && !d.bus.empty()) {
            c.diag.add("RDT_E311", p, "INV-11: perception 设备禁止挂载实时 fieldbus");
        }
    }
    for (const BusDef& b : c.buses) {
        bool has_rt = false;
        bool has_periph = false;
        for (const DeviceDef& d : c.devices) {
            if (d.bus != b.name) {
                continue;
            }
            if (d.exec_class == "rt") {
                has_rt = true;
            }
            if (d.exec_class == "peripheral") {
                has_periph = true;
            }
        }
        if (has_rt && has_periph) {
            c.diag.add("RDT_E311", c.in.robot_path + ":buses." + b.name,
                       "INV-11: peripheral 与 rt 设备严禁共享同一总线");
        }
    }
}

bool cpu_list_contains(const Value& list, int cpu) {
    if (!list.is_seq()) {
        return false;
    }
    for (const Value& v : list.seq) {
        if (v.is_int() && as_int32(v.i) == cpu) {
            return true;
        }
    }
    return false;
}

void check_cpu_irq_isolation(CompileContext& c) {
    const Value* cpu = c.deploy.find("cpu_layout");
    if (cpu == nullptr || !cpu->is_map()) {
        return;
    }
    const Value* iso = cpu->find("isolated_cpus");
    const Value* hk = cpu->find("housekeeping_cpus");
    if (iso == nullptr || hk == nullptr || !iso->is_seq() || !hk->is_seq()) {
        return;
    }
    for (const Value& iv : iso->seq) {
        if (!iv.is_int()) {
            continue;
        }
        for (const Value& hv : hk->seq) {
            if (hv.is_int() && iv.i == hv.i) {
                c.diag.add(
                    "RDT_E312", c.in.deploy_path + ":cpu_layout",
                    "INV-12: isolated_cpus 与 housekeeping_cpus 交集必须为空: " + std::to_string(iv.i));
            }
        }
    }
    // 域线程：RT 域落隔离核，非 RT 域（外设/感知）落 housekeeping 核
    const Value* db = c.deploy.find("domain_bindings");
    if (db != nullptr && db->is_map()) {
        for (const auto& kv : db->map) {
            if (!kv.second.is_map()) {
                continue;
            }
            bool domain_has_rt = false;
            for (const DeviceDef& d : c.devices) {
                if (d.domain_name == kv.first && d.exec_class == "rt") {
                    domain_has_rt = true;
                    break;
                }
            }
            const Value* want = domain_has_rt ? iso : hk;
            const Value* th = kv.second.find("thread");
            if (th != nullptr && th->is_map() && th->has("cpu")) {
                int tcpu = as_int32(get_int(*th, "cpu", -1));
                if (tcpu < 0) {
                    c.diag.add("RDT_E312", c.in.deploy_path + ":domain_bindings." + kv.first,
                               "INV-12: thread.cpu 不得为负");
                } else if (!cpu_list_contains(*want, tcpu)) {
                    c.diag.add("RDT_E312", c.in.deploy_path + ":domain_bindings." + kv.first,
                               "INV-12: 域线程核归属错误");
                }
            }
        }
    }
    const Value* mc = c.deploy.find("master_clock");
    if (mc != nullptr && mc->is_map()) {
        const Value* th = mc->find("thread");
        if (th != nullptr && th->is_map() && th->has("cpu")) {
            int tcpu = as_int32(get_int(*th, "cpu", -1));
            if (tcpu < 0) {
                c.diag.add("RDT_E312", c.in.deploy_path + ":master_clock", "INV-12: thread.cpu 不得为负");
            } else if (!cpu_list_contains(*iso, tcpu)) {
                c.diag.add("RDT_E312", c.in.deploy_path + ":master_clock",
                           "INV-12: 主时钟线程必须落在 isolated_cpus");
            }
        }
    }
    // 总线绑定线程与 IRQ
    const Value* bb = c.deploy.find("bus_bindings");
    if (bb != nullptr && bb->is_map()) {
        for (const auto& kv : bb->map) {
            if (!kv.second.is_map()) {
                continue;
            }
            const BusDef* b = find_bus(c, kv.first);
            bool periph_bus = (b != nullptr && b->domain == "peripheral");
            const Value* target = periph_bus ? hk : iso;
            for (const std::string& tk : {std::string("cycle_thread"), std::string("tx_thread"),
                                          std::string("rx_thread"), std::string("io_thread")}) {
                const Value* th = kv.second.find(tk);
                if (th != nullptr && th->is_map() && th->has("cpu")) {
                    int tcpu = as_int32(get_int(*th, "cpu", -1));
                    if (tcpu < 0) {
                        c.diag.add("RDT_E312", c.in.deploy_path + ":bus_bindings." + kv.first,
                                   "INV-12: thread.cpu 不得为负: " + tk);
                    } else if (!cpu_list_contains(*target, tcpu)) {
                        c.diag.add("RDT_E312", c.in.deploy_path + ":bus_bindings." + kv.first,
                                   "INV-12: 总线线程核归属错误: " + tk);
                    }
                }
            }
            const Value* irq = kv.second.find("irq_affinity");
            if (irq != nullptr && irq->is_map()) {
                const Value* dev_irqs = irq->find("device_irqs");
                if (dev_irqs != nullptr && dev_irqs->is_seq()) {
                    for (const Value& iv : dev_irqs->seq) {
                        if (iv.is_int() && !cpu_list_contains(*iso, as_int32(iv.i))) {
                            c.diag.add("RDT_E312", c.in.deploy_path + ":bus_bindings." + kv.first,
                                       "INV-12: EC/CAN IRQ 必须落在 isolated_cpus");
                            break;
                        }
                    }
                }
            }
        }
    }
    // linkd / periphd / 感知落 housekeeping
    const Value* linkd = c.deploy.find("linkd");
    if (linkd != nullptr && linkd->is_map()) {
        const Value* cpus = linkd->find("cpus");
        if (cpus != nullptr && cpus->is_seq()) {
            for (const Value& cv : cpus->seq) {
                if (cv.is_int() && !cpu_list_contains(*hk, as_int32(cv.i))) {
                    c.diag.add("RDT_E312", c.in.deploy_path + ":linkd.cpus",
                               "INV-12: linkd 必须落在 housekeeping_cpus");
                    break;
                }
            }
        }
        std::string bind_if = get_string(*linkd, "bind_ifname");
        if (!bind_if.empty() && bb != nullptr && bb->is_map()) {
            for (const auto& kv : bb->map) {
                if (!kv.second.is_map()) {
                    continue;
                }
                const BusDef* b = find_bus(c, kv.first);
                if (b != nullptr && b->type == "ethercat" && get_string(kv.second, "ifname") == bind_if) {
                    c.diag.add("RDT_E312", c.in.deploy_path + ":linkd.bind_ifname",
                               "INV-12: linkd.bind_ifname 严禁与 EtherCAT 网卡重叠: " + bind_if);
                }
            }
        }
    }
    const Value* periphd = c.deploy.find("periphd");
    if (periphd != nullptr && periphd->is_map()) {
        const Value* cpus = periphd->find("cpus");
        if (cpus != nullptr && cpus->is_seq()) {
            for (const Value& cv : cpus->seq) {
                if (cv.is_int() && !cpu_list_contains(*hk, as_int32(cv.i))) {
                    c.diag.add("RDT_E312", c.in.deploy_path + ":periphd.cpus",
                               "INV-12: periphd 必须落在 housekeeping_cpus");
                    break;
                }
            }
        }
    }
    const Value* pb = c.deploy.find("perception_bindings");
    if (pb != nullptr && pb->is_map()) {
        for (const auto& kv : pb->map) {
            if (!kv.second.is_map()) {
                continue;
            }
            const Value* cpus = kv.second.find("worker_cpus");
            if (cpus != nullptr && cpus->is_seq()) {
                for (const Value& cv : cpus->seq) {
                    if (cv.is_int() && !cpu_list_contains(*hk, as_int32(cv.i))) {
                        c.diag.add("RDT_E312", c.in.deploy_path + ":perception_bindings." + kv.first,
                                   "INV-12: 感知进程必须落在 housekeeping_cpus");
                        break;
                    }
                }
            }
        }
    }
}

std::set<std::string> hal_produced_channels(const CompileContext& c) {
    std::set<std::string> out;
    for (const ActuatorGroupDef& g : c.groups) {
        out.insert("cord/actuator/" + g.name + "/state");
    }
    const Value* cb = c.robot.find("channel_bindings");
    if (cb != nullptr && cb->is_map()) {
        if (const Value* hand = cb->find("hand"); hand != nullptr && hand->is_map()) {
            if (const Value* slots = hand->find("slots"); slots != nullptr && slots->is_seq()) {
                for (const Value& sv : slots->seq) {
                    std::string ref = get_string(sv, "ref");
                    const DeviceDef* d = find_device(c, ref);
                    std::string inst = d != nullptr ? d->channel_instance : ref;
                    out.insert("cord/actuator/" + inst + "/state");
                }
            }
        }
        if (const Value* imu = cb->find("imu"); imu != nullptr && imu->is_map()) {
            if (const Value* slots = imu->find("slots"); slots != nullptr && slots->is_seq()) {
                for (const Value& sv : slots->seq) {
                    std::string ref = get_string(sv, "ref");
                    const DeviceDef* d = find_device(c, ref);
                    std::string inst = d != nullptr ? d->channel_instance : ref;
                    out.insert("cord/sensor/" + inst + "/state");
                }
            }
        }
        if (const Value* power = cb->find("power"); power != nullptr && power->is_map()) {
            if (const Value* slots = power->find("slots"); slots != nullptr && slots->is_seq()) {
                for (const Value& sv : slots->seq) {
                    std::string ref = get_string(sv, "ref");
                    const DeviceDef* d = find_device(c, ref);
                    std::string inst = d != nullptr ? d->channel_instance : ref;
                    out.insert("cord/periph/" + inst + "/state");
                }
            }
        }
        if (const Value* bat = cb->find("battery"); bat != nullptr && bat->is_map()) {
            if (const Value* slots = bat->find("slots"); slots != nullptr && slots->is_seq()) {
                for (const Value& sv : slots->seq) {
                    std::string ref = get_string(sv, "ref");
                    std::size_t dot = ref.find('.');
                    std::string inst = ref;
                    if (dot != std::string::npos) {
                        std::string devn = ref.substr(0, dot);
                        std::string batn = ref.substr(dot + 1);
                        const DeviceDef* d = find_device(c, devn);
                        if (d != nullptr) {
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
                    out.insert("cord/periph/" + inst + "/state");
                }
            }
        }
        if (const Value* io = cb->find("io_bank"); io != nullptr && io->is_map()) {
            if (const Value* slots = io->find("slots"); slots != nullptr && slots->is_seq()) {
                for (const Value& sv : slots->seq) {
                    std::string ref = get_string(sv, "ref");
                    const DeviceDef* d = find_device(c, ref);
                    std::string inst = d != nullptr ? d->channel_instance : ref;
                    out.insert("cord/periph/" + inst + "/state");
                }
            }
        }
    }
    // 本板感知 blob_pool 通道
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
            out.insert("cord/sensor/" + d.channel_instance + "/" + get_string(st, "stream_name"));
        }
    }
    out.insert("cord/sys/control/rpc");
    out.insert("cord/sys/periph/rpc");
    for (const DomainDef& d : c.domains) {
        if (d.process_mode == "standalone") {
            out.insert("cord/sys/hal_" + d.name + "/rpc");
        }
    }
    return out;
}

void check_linkd_routes(CompileContext& c) {
    const Value* linkd = c.deploy.find("linkd");
    if (linkd == nullptr || !linkd->is_map()) {
        return;
    }
    std::set<std::string> hal = hal_produced_channels(c);
    std::map<std::string, std::string> dirs;
    if (const Value* routes = linkd->find("routes"); routes != nullptr && routes->is_seq()) {
        for (const Value& r : routes->seq) {
            if (!r.is_map()) {
                continue;
            }
            std::string ch = get_string(r, "channel");
            std::string dir = get_string(r, "direction");
            if (dir != "export" && dir != "import") {
                c.diag.add("RDT_E313", c.in.deploy_path + ":linkd.routes",
                           "INV-13: 路由 direction 仅允许 export|import: " + dir);
                continue;
            }
            auto it = dirs.find(ch);
            if (it != dirs.end() && it->second != dir) {
                c.diag.add("RDT_E313", c.in.deploy_path + ":linkd.routes",
                           "INV-13: 同板同通道禁止双向同时声明: " + ch);
            } else {
                dirs[ch] = dir;
            }
            if (dir == "import" && hal.find(ch) != hal.end()) {
                c.diag.add("RDT_E313", c.in.deploy_path + ":linkd.routes",
                           "INV-13: 禁止 import 覆盖本板 HAL 已生产的本地通道: " + ch);
            }
        }
    }
    std::set<std::string> local_services;
    for (const ServiceDef& s : c.services) {
        local_services.insert(s.name);
    }
    std::map<std::string, std::string> sdirs;
    if (const Value* sroutes = linkd->find("service_routes"); sroutes != nullptr && sroutes->is_seq()) {
        for (const Value& r : sroutes->seq) {
            if (!r.is_map()) {
                continue;
            }
            std::string svc = get_string(r, "service");
            std::string dir = get_string(r, "direction");
            if (dir != "export" && dir != "import") {
                c.diag.add("RDT_E313", c.in.deploy_path + ":linkd.service_routes",
                           "INV-13: 服务路由 direction 仅允许 export|import: " + dir);
                continue;
            }
            auto it = sdirs.find(svc);
            if (it != sdirs.end() && it->second != dir) {
                c.diag.add("RDT_E313", c.in.deploy_path + ":linkd.service_routes",
                           "INV-13: 同板同服务禁止双向同时声明: " + svc);
            } else {
                sdirs[svc] = dir;
            }
            if (dir == "import" && local_services.find(svc) != local_services.end()) {
                c.diag.add("RDT_E313", c.in.deploy_path + ":linkd.service_routes",
                           "INV-13: 禁止 import 本板宿主的 RPC 服务: " + svc);
            }
        }
    }
}

void validate_master_clock_config(CompileContext& c, const Value& mc, const std::string& path, const std::string& domain_name,
                        const std::string& backend) {
    std::string source = get_string(mc, "source");
    std::string bus_name = get_string(mc, "bus");
    int period_us = as_int32(get_int(mc, "period_us", 0));
    if (period_us <= 0) {
        c.diag.add("RDT_E314", path, "INV-14: master_clock.period_us 必须 > 0");
    }
    if (source != "ethercat_dc" && source != "rt_timer") {
        c.diag.add("RDT_E314", path, "INV-14: master_clock.source 仅允许 ethercat_dc|rt_timer");
        return;
    }
    if (backend != "real" && source != "rt_timer") {
        c.diag.add("RDT_E314", path, "INV-14: 非 real 后端强制 master_clock.source == rt_timer");
    }
    if (source == "ethercat_dc") {
        const BusDef* b = find_bus(c, bus_name);
        if (b == nullptr) {
            c.diag.add("RDT_E314", path, "INV-14: ethercat_dc 指向不存在的总线: " + bus_name);
            return;
        }
        if (b->type != "ethercat") {
            c.diag.add("RDT_E314", path, "INV-14: ethercat_dc 必须指向 ethercat 总线");
        }
        if (!b->dc_enabled) {
            c.diag.add("RDT_E314", path, "INV-14: ethercat_dc 总线必须启用 dc_enabled: true");
        }
        if (period_us != b->cycle_us) {
            c.diag.add("RDT_E314", path, "INV-14: master_clock.period_us 必须等于 bus.cycle_us");
        }
    }
    // 纯 CAN 域强制 rt_timer
    bool has_any_bus = false;
    bool has_ethercat = false;
    for (const BusDef& b : c.buses) {
        if (!domain_name.empty() && b.domain != domain_name) {
            continue;
        }
        has_any_bus = true;
        if (b.type == "ethercat") {
            has_ethercat = true;
        }
    }
    if (has_any_bus && !has_ethercat && source != "rt_timer") {
        c.diag.add("RDT_E314", path, "INV-14: 纯 CAN 域强制 master_clock.source == rt_timer");
    }
}

void check_master_clock(CompileContext& c) {
    const Value* dep = c.deploy.find("deploy");
    std::string backend = (dep != nullptr && dep->is_map()) ? get_string(*dep, "backend") : std::string();
    const Value* db = c.deploy.find("domain_bindings");
    bool has_db = db != nullptr && db->is_map() && !db->map.empty();
    if (has_db) {
        for (const DomainDef& d : c.domains) {
            const Value* bind = db->find(d.name);
            if (bind == nullptr || !bind->is_map()) {
                c.diag.add("RDT_E314", c.in.deploy_path + ":domain_bindings",
                           "INV-14: 缺少域绑定: " + d.name);
                continue;
            }
            const Value* mc = bind->find("master_clock");
            if (mc == nullptr || !mc->is_map()) {
                c.diag.add("RDT_E314", c.in.deploy_path + ":domain_bindings." + d.name,
                           "INV-14: 缺少 master_clock");
                continue;
            }
            validate_master_clock_config(c, *mc, c.in.deploy_path + ":domain_bindings." + d.name + ".master_clock",
                               d.name, backend);
        }
    } else {
        const Value* mc = c.deploy.find("master_clock");
        if (mc == nullptr || !mc->is_map()) {
            c.diag.add("RDT_E314", c.in.deploy_path, "INV-14: 缺少 master_clock");
            return;
        }
        validate_master_clock_config(c, *mc, c.in.deploy_path + ":master_clock", std::string(), backend);
    }
}

void check_calibration_policy(CompileContext& c) {
    const Value* dep = c.deploy.find("deploy");
    std::string backend = (dep != nullptr && dep->is_map()) ? get_string(*dep, "backend") : std::string();
    if (backend != "real") {
        return;
    }
    const Value* calib = c.deploy.find("calibration");
    if (calib == nullptr || !calib->is_map()) {
        c.diag.add("RDT_E315", c.in.deploy_path + ":calibration",
                   "INV-15: backend==real 必须声明 calibration");
        return;
    }
    const Value* allow = calib->find("allow_missing_or_zero");
    if (allow == nullptr || !allow->is_bool() || allow->b) {
        c.diag.add("RDT_E315", c.in.deploy_path + ":calibration",
                   "INV-15: backend==real 强制 allow_missing_or_zero == false");
    }
    std::string path = get_string(*calib, "path");
    if (path.empty() || path[0] != '/') {
        c.diag.add("RDT_E315", c.in.deploy_path + ":calibration.path",
                   "INV-15: calibration.path 必须以 '/' 开头");
    }
}

uint64_t raw_frame_bytes_of(const Value& st, bool& known) {
    known = true;
    if (st.has("raw_frame_bytes")) {
        int64_t rb = get_int(st, "raw_frame_bytes", -1);
        if (rb < 0) {
            known = false;
            return 0;
        }
        return static_cast<uint64_t>(rb);
    }
    int64_t w = get_int(st, "width", 0);
    int64_t h = get_int(st, "height", 0);
    if (w <= 0 || h <= 0) {
        known = false;
        return 0;
    }
    uint64_t pix = static_cast<uint64_t>(w) * static_cast<uint64_t>(h);
    std::string pf = get_string(st, "pixel_format");
    if (pf == "nv12") {
        return (pix * 3u) / 2u;
    }
    uint64_t bpp = 0;
    if (pf == "rgb8" || pf == "bgr8") {
        bpp = 3;
    } else if (pf == "rgba8" || pf == "bgra8") {
        bpp = 4;
    } else if (pf == "mono8") {
        bpp = 1;
    } else if (pf == "mono16" || pf == "depth16" || pf == "yuyv") {
        bpp = 2;
    } else {
        known = false;
        return 0;
    }
    return pix * bpp;
}

void check_perception_and_blob(CompileContext& c) {
    std::map<std::string, std::string> slot_owner;
    for (DeviceDef& d : c.devices) {
        std::string p = c.in.robot_path + ":devices." + d.name;
        bool need_frame = (d.cls == "imu") || (d.exec_class == "perception");
        if (need_frame) {
            if (d.frame_id.empty() || !is_frame_id(d.frame_id)) {
                c.diag.add("RDT_E316", p, "INV-16: 感知设备与 IMU 的 frame_id 必须非空且仅含 [a-z0-9_-]");
            } else {
                d.frame_id_hash = fnv1a_64(d.frame_id);
                d.has_frame_hash = true;
            }
        }
        if (d.exec_class == "perception") {
            if (d.slot.empty()) {
                c.diag.add("RDT_E316", p, "INV-16: 感知设备必须声明 slot");
            } else {
                auto it = slot_owner.find(d.slot);
                if (it != slot_owner.end()) {
                    c.diag.add("RDT_E316", p,
                               "INV-16: slot 全机唯一性冲突: " + d.slot + " 已被 " + it->second + " 使用");
                } else {
                    slot_owner[d.slot] = d.name;
                }
            }
        }
        if (get_bool(d.v, "ic_shm", false)) {
            c.diag.add("RDT_E316", p, "INV-16: 感知设备禁止挂入 ic_shm");
        }
        const Value* streams = d.v.find("streams");
        if (streams != nullptr && streams->is_seq()) {
            for (const Value& st : streams->seq) {
                if (!st.is_map()) {
                    continue;
                }
                if (st.has("raw_frame_bytes") && get_int(st, "raw_frame_bytes", 0) < 0) {
                    c.diag.add("RDT_E316", p, "INV-16: raw_frame_bytes 不得为负");
                    continue;
                }
                bool known = true;
                uint64_t raw = raw_frame_bytes_of(st, known);
                if (!known) {
                    c.diag.add("RDT_E316", p,
                               "INV-16: 无法计算 blob 原始帧字节数（width/height/pixel_format）");
                    continue;
                }
                int64_t ring = get_int(st, "ring_depth", 0);
                int64_t max_inflight = 1;
                if (st.has("max_inflight")) {
                    max_inflight = get_int(st, "max_inflight", 1);
                    if (max_inflight < 0) {
                        c.diag.add("RDT_E316", p, "INV-16: max_inflight 不得为负");
                        max_inflight = 0;
                    }
                } else if (st.has("max_inflight_per_reader")) {
                    int64_t per = get_int(st, "max_inflight_per_reader", 1);
                    int64_t readers = get_int(st, "max_readers", 32);
                    if (per < 0 || readers < 0) {
                        c.diag.add("RDT_E316", p, "INV-16: max_inflight_per_reader/max_readers 不得为负");
                        per = 0;
                        readers = 0;
                    }
                    max_inflight = per * readers;
                }
                if (!(max_inflight + 2 <= ring && ring <= 64)) {
                    c.diag.add("RDT_E316", p,
                               "INV-16: blob_pool 必须满足 sum(max_inflight)+2 <= ring_depth <= 64");
                }
                int64_t slot_bytes = get_int(st, "blob_slot_bytes", 0);
                if (slot_bytes < static_cast<int64_t>(128u + raw)) {
                    c.diag.add("RDT_E316", p, "INV-16: blob_slot_bytes 必须 >= 128 + raw_frame_bytes");
                }
                if (get_bool(st, "ic_shm", false)) {
                    c.diag.add("RDT_E316", p, "INV-16: blob_pool 通道禁止挂入 ic_shm");
                }
            }
        }
    }
}

void check_channel_naming(CompileContext& c) {
    std::set<std::string> names;
    for (const ChannelDef& ch : c.channels) {
        if (!is_channel_name(ch.name)) {
            c.diag.add("RDT_E317", c.in.robot_path, "INV-17: 通道名不符合四级命名或超过 47B: " + ch.name);
        }
        if (!names.insert(ch.name).second) {
            c.diag.add("RDT_E317", c.in.robot_path, "INV-17: 通道名重复: " + ch.name);
        }
    }
    for (const ServiceDef& s : c.services) {
        if (!is_channel_name(s.name)) {
            c.diag.add("RDT_E317", c.in.deploy_path, "INV-17: 服务名不符合四级命名或超过 47B: " + s.name);
        }
        if (!names.insert(s.name).second) {
            c.diag.add("RDT_E317", c.in.deploy_path, "INV-17: 通道/服务名重复: " + s.name);
        }
    }
    const Value* linkd = c.deploy.find("linkd");
    if (linkd != nullptr && linkd->is_map()) {
        if (const Value* routes = linkd->find("routes"); routes != nullptr && routes->is_seq()) {
            for (const Value& r : routes->seq) {
                std::string ch = get_string(r, "channel");
                if (!is_channel_name(ch)) {
                    c.diag.add("RDT_E317", c.in.deploy_path + ":linkd.routes",
                               "INV-17: 路由通道名非法: " + ch);
                }
            }
        }
        if (const Value* sroutes = linkd->find("service_routes"); sroutes != nullptr && sroutes->is_seq()) {
            for (const Value& r : sroutes->seq) {
                std::string svc = get_string(r, "service");
                if (!is_channel_name(svc)) {
                    c.diag.add("RDT_E317", c.in.deploy_path + ":linkd.service_routes",
                               "INV-17: 服务路由名非法: " + svc);
                }
            }
        }
    }
}

void check_periphd_safety_slot(CompileContext& c) {
    const Value* periphd = c.deploy.find("periphd");
    bool enabled = periphd != nullptr && periphd->is_map() && get_bool(*periphd, "enabled", false);
    std::set<int> used;
    for (const DomainDef& d : c.domains) {
        used.insert(d.id);
    }
    int slot = -1;
    if (enabled) {
        if (periphd->has("safety_slot")) {
            slot = as_int32(get_int(*periphd, "safety_slot", -1));
            if (slot < 0 || slot > 11) {
                c.diag.add("RDT_E318", c.in.deploy_path + ":periphd.safety_slot",
                           "INV-18: periphd safety_slot 必须位于 [0..11]");
                slot = -1;
            } else if (used.find(slot) != used.end()) {
                c.diag.add(
                    "RDT_E318", c.in.deploy_path + ":periphd.safety_slot",
                    "INV-18: periphd safety_slot 与 domains[].domain_id 冲突: " + std::to_string(slot));
                slot = -1;
            }
        }
        if (slot < 0) {
            for (int cand = 11; cand >= 0; --cand) {
                if (used.find(cand) == used.end()) {
                    slot = cand;
                    break;
                }
            }
            if (slot < 0) {
                c.diag.add("RDT_E318", c.in.deploy_path + ":periphd", "INV-18: 无可用安全页保留槽位");
            }
        }
    }
    c.periphd_slot = enabled ? slot : -1;
    uint32_t active = 0;
    uint32_t global = 0;
    for (const DomainDef& d : c.domains) {
        if (d.id >= 0 && d.id < 32) {
            active |= (1u << static_cast<unsigned>(d.id));
            if (d.fault_scope == "global") {
                global |= (1u << static_cast<unsigned>(d.id));
            }
        }
    }
    uint32_t estop = 0;
    if (enabled && c.periphd_slot >= 0) {
        uint32_t bit = 1u << static_cast<unsigned>(c.periphd_slot);
        active |= bit;
        estop |= bit;
        if ((global & bit) != 0) {
            c.diag.add("RDT_E318", c.in.deploy_path + ":periphd.safety_slot",
                       "INV-18: periphd 槽位严禁落入 global_critical_mask");
        }
    }
    c.active_mask = active;
    c.global_mask = global;
    c.estop_mask = estop;
    c.domain_slot_count = static_cast<int>(c.domains.size()) + (enabled ? 1 : 0);
}

void check_all_invariants(CompileContext& c) {
    check_profile_templates(c);
    check_bus_bindings(c);
    check_ethercat_topology(c);
    check_can_id_ranges(c);
    check_serial_protocol(c);
    check_safety_limits(c);
    check_actuator_exclusivity(c);
    check_parallel_transforms(c);
    check_domain_and_group_isolation(c);
    check_safety_critical_required(c);
    check_exec_class_isolation(c);
    check_cpu_irq_isolation(c);
    check_linkd_routes(c);
    check_master_clock(c);
    check_calibration_policy(c);
    check_perception_and_blob(c);
    check_channel_naming(c);
    check_periphd_safety_slot(c);
}

}  // namespace cord::rdt::detail
