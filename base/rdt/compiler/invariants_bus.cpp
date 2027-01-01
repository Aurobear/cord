// Stage 3 不变量（总线与执行器语义）：INV-01 .. INV-08。
#include "model.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace cord::rdt::detail {

void check_profile_templates(CompileContext& c) {
    const Value* profiles = c.robot.find("profiles");
    if (profiles != nullptr && profiles->is_map()) {
        for (const auto& kv : profiles->map) {
            if (!kv.second.is_map()) {
                continue;
            }
            if (kv.second.has("profile") || kv.second.has("extends")) {
                c.diag.add("RDT_E301", c.in.robot_path + ":profiles." + kv.first,
                           "INV-01: profiles 内严禁嵌套 profile/extends");
            }
            if (const Value* pec = kv.second.find("ethercat"); pec != nullptr && pec->is_map()) {
                std::string ep = c.in.robot_path + ":profiles." + kv.first + ".ethercat";
                if (pec->has("startup_sdos") && pec->has("startup_sdos_append")) {
                    c.diag.add("RDT_E302", ep, "INV-01: startup_sdos 与 startup_sdos_append 互斥");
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
    for (const DeviceDef& d : c.devices) {
        std::string p = c.in.robot_path + ":devices." + d.name;
        if (d.v.has("profile") || d.v.has("extends")) {
            c.diag.add("RDT_E301", p, "INV-01: 展开后的设备残留 profile/extends");
        }
        if (d.v.has("startup_sdos") && d.v.has("startup_sdos_append")) {
            c.diag.add("RDT_E302", p, "INV-01: startup_sdos 与 startup_sdos_append 互斥");
        }
        if (const Value* sdos = d.v.find("startup_sdos"); sdos != nullptr) {
            check_sdos_duplicates(*sdos, p, c.diag);
        }
        if (const Value* app = d.v.find("startup_sdos_append"); app != nullptr) {
            check_sdos_duplicates(*app, p, c.diag);
        }
        if (const Value* ec = d.v.find("ethercat"); ec != nullptr && ec->is_map()) {
            std::string ep = p + ".ethercat";
            if (ec->has("startup_sdos") && ec->has("startup_sdos_append")) {
                c.diag.add("RDT_E302", ep, "INV-01: startup_sdos 与 startup_sdos_append 互斥");
            }
            if (const Value* sdos = ec->find("startup_sdos"); sdos != nullptr) {
                check_sdos_duplicates(*sdos, ep, c.diag);
                check_sdos_zero_offset(*sdos, ep, c.diag);
            }
            if (const Value* app = ec->find("startup_sdos_append"); app != nullptr) {
                check_sdos_duplicates(*app, ep, c.diag);
                check_sdos_zero_offset(*app, ep, c.diag);
            }
        }
    }
}

void check_bus_bindings(CompileContext& c) {
    const Value* dep = c.deploy.find("deploy");
    std::string backend = (dep != nullptr && dep->is_map()) ? get_string(*dep, "backend") : std::string();
    if (backend != "real") {
        return;
    }
    const Value* bb = c.deploy.find("bus_bindings");
    if (bb == nullptr || !bb->is_map()) {
        c.diag.add("RDT_E320", c.in.deploy_path, "INV-02: backend==real 时缺少 bus_bindings");
        return;
    }
    // 每条逻辑总线必须有唯一绑定
    for (const BusDef& b : c.buses) {
        const Value* bind = bb->find(b.name);
        if (bind == nullptr || !bind->is_map()) {
            c.diag.add("RDT_E321", c.in.deploy_path + ":bus_bindings",
                       "INV-02: 逻辑总线缺少 bus_bindings 条目: " + b.name);
            continue;
        }
        std::string driver = get_string(*bind, "driver");
        bool ok = false;
        if (b.type == "ethercat") {
            ok = (driver == "igh");
        } else if (b.type == "can") {
            ok = (driver == "socketcan" || driver == "zephyr_can");
        } else if (b.type == "serial") {
            ok = (driver == "posix_serial" || driver == "zephyr_uart");
        }
        if (!ok) {
            c.diag.add("RDT_E322", c.in.deploy_path + ":bus_bindings." + b.name,
                       "INV-02: 驱动类型与总线协议不匹配: type=" + b.type + " driver=" + driver);
        }
    }
    // 未知绑定条目
    for (const auto& kv : bb->map) {
        if (find_bus(c, kv.first) == nullptr) {
            c.diag.add("RDT_E321", c.in.deploy_path + ":bus_bindings",
                       "INV-02: 绑定了不存在的逻辑总线: " + kv.first);
        }
    }
    // 物理口与主站号不复用
    std::map<std::string, std::string> ifname_owner;
    std::map<std::string, std::string> port_owner;
    std::map<int, std::string> master_owner;
    for (const auto& kv : bb->map) {
        if (!kv.second.is_map()) {
            continue;
        }
        std::string ifname = get_string(kv.second, "ifname");
        if (!ifname.empty()) {
            auto it = ifname_owner.find(ifname);
            if (it != ifname_owner.end()) {
                c.diag.add("RDT_E323", c.in.deploy_path + ":bus_bindings." + kv.first,
                           "INV-02: ifname 物理口复用: " + ifname + " 已被 " + it->second + " 占用");
            } else {
                ifname_owner[ifname] = kv.first;
            }
        }
        std::string port = get_string(kv.second, "port");
        if (!port.empty()) {
            auto it = port_owner.find(port);
            if (it != port_owner.end()) {
                c.diag.add("RDT_E323", c.in.deploy_path + ":bus_bindings." + kv.first,
                           "INV-02: 串口物理口复用: " + port + " 已被 " + it->second + " 占用");
            } else {
                port_owner[port] = kv.first;
            }
        }
        if (kv.second.has("master_index")) {
            int mi = as_int32(get_int(kv.second, "master_index", -1));
            if (mi >= 0) {
                auto it = master_owner.find(mi);
                if (it != master_owner.end()) {
                    c.diag.add(
                        "RDT_E323", c.in.deploy_path + ":bus_bindings." + kv.first,
                        "INV-02: master_index 复用: " + std::to_string(mi) + " 已被 " + it->second + " 占用");
                } else {
                    master_owner[mi] = kv.first;
                }
            }
        }
    }
}

void check_ethercat_topology(CompileContext& c) {
    std::map<std::string, std::set<std::tuple<int64_t, int64_t, int64_t>>> ec_addr;
    for (const DeviceDef& d : c.devices) {
        const BusDef* b = find_bus(c, d.bus);
        if (b == nullptr || b->type != "ethercat") {
            continue;
        }
        std::string p = c.in.robot_path + ":devices." + d.name;
        const Value* ec = d.v.find("ethercat");
        if (ec == nullptr || !ec->is_map()) {
            c.diag.add("RDT_E303", p, "INV-03: EtherCAT 设备缺少 ethercat 配置段");
            continue;
        }
        int64_t alias = 0;
        int64_t position = -1;
        int64_t sub_axis = 0;
        if (const Value* e2 = ec->find("ethercat"); e2 != nullptr && e2->is_map()) {
            alias = get_int(*e2, "alias", 0);
            position = get_int(*e2, "position", -1);
            sub_axis = get_int(*e2, "sub_axis", 0);
        }
        alias = get_int(*ec, "alias", alias);
        position = get_int(*ec, "position", position);
        sub_axis = get_int(*ec, "sub_axis", sub_axis);
        if (position < 0) {
            c.diag.add("RDT_E303", p, "INV-03: EtherCAT 设备缺少 position");
        }
        auto key = std::make_tuple(alias, position, sub_axis);
        if (!ec_addr[d.bus].insert(key).second) {
            c.diag.add("RDT_E303", p,
                       "INV-03: 同总线 (alias, position, sub_axis) 冲突: " + std::to_string(alias) + "/" +
                           std::to_string(position) + "/" + std::to_string(sub_axis));
        }
        int64_t vid = get_int(*ec, "vendor_id", 0);
        int64_t pid = get_int(*ec, "product_code", 0);
        if (vid == 0 || pid == 0) {
            c.diag.add("RDT_E303", p, "INV-03: vendor_id/product_code 不得为零");
        }
        // sync_managers
        std::map<int64_t, std::string> sm_dir;
        if (const Value* sms = ec->find("sync_managers"); sms != nullptr && sms->is_seq()) {
            for (const Value& sm : sms->seq) {
                if (!sm.is_map()) {
                    continue;
                }
                int64_t idx = get_int(sm, "index", -1);
                std::string dir = get_string(sm, "direction");
                if (dir != "output" && dir != "input") {
                    c.diag.add("RDT_E303", p, "INV-03: sync_manager direction 仅允许 input|output");
                }
                if (idx >= 0) {
                    sm_dir[idx] = dir;
                }
            }
        } else {
            c.diag.add("RDT_E303", p, "INV-03: 缺少 sync_managers");
        }
        // PDO 检查
        std::set<std::string> roles;
        const Value* pdos = ec->find("pdos");
        if (pdos != nullptr && pdos->is_map()) {
            for (const std::string& dir_name : {std::string("rx"), std::string("tx")}) {
                const Value* list = pdos->find(dir_name);
                if (list == nullptr || !list->is_seq()) {
                    continue;
                }
                std::string want = (dir_name == "rx") ? "output" : "input";
                for (const Value& pdo : list->seq) {
                    if (!pdo.is_map()) {
                        continue;
                    }
                    int64_t sm_idx = get_int(pdo, "sm", -1);
                    auto it = sm_dir.find(sm_idx);
                    if (it == sm_dir.end()) {
                        c.diag.add("RDT_E303", p,
                                   "INV-03: PDO 引用了不存在的 sync_manager: " + std::to_string(sm_idx));
                    } else if (it->second != want) {
                        c.diag.add("RDT_E303", p,
                                   "INV-03: PDO sm 方向不一致: " + dir_name + " 需要 " + want + "，实际 " +
                                       it->second);
                    }
                    const Value* entries = pdo.find("entries");
                    if (entries == nullptr || !entries->is_seq()) {
                        c.diag.add("RDT_E303", p, "INV-03: PDO 缺少 entries");
                        continue;
                    }
                    for (const Value& e : entries->seq) {
                        if (!e.is_map()) {
                            continue;
                        }
                        std::string role = get_string(e, "role");
                        if (role.empty()) {
                            c.diag.add("RDT_E303", p, "INV-03: PDO entry 缺少 role");
                        } else {
                            roles.insert(role);
                        }
                        if (!e.has("index") || !e.has("subindex") || !e.has("bit_len") ||
                            get_int(e, "bit_len", 0) <= 0) {
                            c.diag.add("RDT_E303", p, "INV-03: PDO entry 字段不完整或 bit_len 非法");
                        }
                    }
                }
            }
        } else {
            c.diag.add("RDT_E303", p, "INV-03: 缺少 pdos");
        }
        // cia402 驱动必选 role
        bool is_cia402 = d.compatible.find("cia402") != std::string::npos || d.cls == "rotary_actuator" ||
                         d.cls == "linear_actuator";
        if (is_cia402) {
            for (const std::string& req :
                 {std::string("controlword"), std::string("statusword"), std::string("actual_position")}) {
                if (roles.find(req) == roles.end()) {
                    c.diag.add("RDT_E303", p, "INV-03: cia402 驱动缺少必选 PDO role: " + req);
                }
            }
        }
        // DC 检查
        if (b->dc_enabled) {
            const Value* dc = ec->find("dc");
            int64_t sync0_cycle = 0;
            int64_t sync0_shift = 0;
            if (dc != nullptr && dc->is_map()) {
                sync0_cycle = get_int(*dc, "sync0_cycle_ns", 0);
                sync0_shift = get_int(*dc, "sync0_shift_ns", 0);
            }
            int64_t bus_cycle_ns = static_cast<int64_t>(b->cycle_us) * 1000;
            if (sync0_cycle <= 0) {
                c.diag.add("RDT_E303", p, "INV-03: DC 启用时 sync0_cycle_ns 必须 > 0");
            } else {
                if (bus_cycle_ns > 0 && (sync0_cycle % bus_cycle_ns) != 0) {
                    c.diag.add("RDT_E303", p, "INV-03: sync0_cycle_ns 必须与 bus.cycle_us 整倍对齐");
                }
                if (sync0_shift < 0 || sync0_shift >= sync0_cycle) {
                    c.diag.add("RDT_E303", p, "INV-03: sync0_shift_ns 必须满足 0 <= shift < sync0_cycle_ns");
                }
            }
        }
    }
}

void check_can_id_ranges(CompileContext& c) {
    std::map<std::string, std::vector<std::tuple<int64_t, int64_t, std::string>>> ranges;
    for (const DeviceDef& d : c.devices) {
        const BusDef* b = find_bus(c, d.bus);
        if (b == nullptr || b->type != "can") {
            continue;
        }
        std::string p = c.in.robot_path + ":devices." + d.name;
        const Value* can = d.v.find("can");
        if (can == nullptr || !can->is_map()) {
            c.diag.add("RDT_E304", p, "INV-04: CAN 设备缺少 can 配置段");
            continue;
        }
        std::string fmt = get_string(*can, "frame_format", "standard");
        int64_t max_id = 0x7FF;
        if (fmt == "extended") {
            max_id = 0x1FFFFFFF;
        } else if (fmt != "standard") {
            c.diag.add("RDT_E304", p, "INV-04: 未知 can.frame_format: " + fmt);
        }
        auto add_point = [&](int64_t id, const std::string& who) {
            if (id < 0 || id > max_id) {
                c.diag.add("RDT_E304", p, "INV-04: CAN ID 超出 frame_format 上限: " + std::to_string(id));
                return;
            }
            ranges[b->name].emplace_back(id, id, who);
        };
        bool added = false;
        if (can->has("can_id")) {
            int64_t cid = get_int(*can, "can_id", -1);
            int64_t off = get_int(*can, "rx_id_offset", 0);
            if (cid < 0 || off < 0) {
                c.diag.add("RDT_E304", p, "INV-04: can_id/rx_id_offset 非法");
            } else {
                add_point(cid, d.name);
                if (off > 0) {
                    add_point(cid + off, d.name + ".rx");
                }
                added = true;
            }
            if (can->has("aux_can_id")) {
                int64_t aux = get_int(*can, "aux_can_id", -1);
                if (aux >= 0) {
                    add_point(aux, d.name + ".aux");
                }
            }
        }
        if (can->has("can_id_band")) {
            const Value* band = can->find("can_id_band");
            if (band != nullptr && band->is_seq() && band->seq.size() == 2) {
                int64_t lo = band->seq[0].as_int();
                int64_t hi = band->seq[1].as_int();
                if (lo < 0 || hi < lo || hi > max_id) {
                    c.diag.add("RDT_E304", p, "INV-04: can_id_band 区间非法或超出上限");
                } else {
                    ranges[b->name].emplace_back(lo, hi, d.name);
                    added = true;
                }
            }
        } else if (can->has("slave_id")) {
            int64_t sid = get_int(*can, "slave_id", -1);
            int64_t stride = get_int(*can, "band_stride", 128);
            if (sid < 0 || stride <= 0) {
                c.diag.add("RDT_E304", p, "INV-04: slave_id/band_stride 非法");
            } else {
                int64_t lo = sid * stride;
                int64_t hi = lo + stride - 1;
                if (hi > max_id) {
                    c.diag.add("RDT_E304", p, "INV-04: slave_id 推导区间超出上限");
                } else {
                    ranges[b->name].emplace_back(lo, hi, d.name);
                    added = true;
                }
            }
        }
        if (!added) {
            c.diag.add("RDT_E304", p, "INV-04: 无法推导 CAN ID 区间");
        }
    }
    for (auto& kv : ranges) {
        auto& vec = kv.second;
        for (std::size_t i = 0; i < vec.size(); ++i) {
            for (std::size_t j = i + 1; j < vec.size(); ++j) {
                int64_t lo1 = std::get<0>(vec[i]);
                int64_t hi1 = std::get<1>(vec[i]);
                int64_t lo2 = std::get<0>(vec[j]);
                int64_t hi2 = std::get<1>(vec[j]);
                if (std::max(lo1, lo2) <= std::min(hi1, hi2)) {
                    c.diag.add("RDT_E304", c.in.robot_path + ":buses." + kv.first,
                               "INV-04: CAN ID 区间冲突: " + std::get<2>(vec[i]) + " [" +
                                   std::to_string(lo1) + "," + std::to_string(hi1) + "] 与 " +
                                   std::get<2>(vec[j]) + " [" + std::to_string(lo2) + "," +
                                   std::to_string(hi2) + "]");
                }
            }
        }
    }
}

void check_serial_protocol(CompileContext& c) {
    for (const BusDef& b : c.buses) {
        if (b.type != "serial") {
            continue;
        }
        std::string bp = c.in.robot_path + ":buses." + b.name;
        std::map<int64_t, std::string> chan_owner;
        for (const DeviceDef& d : c.devices) {
            if (d.bus != b.name) {
                continue;
            }
            std::string p = c.in.robot_path + ":devices." + d.name;
            // duplex 一致性
            if (!b.duplex.empty()) {
                std::string comp_lower = d.compatible;
                for (char& ch : comp_lower) {
                    if (ch >= 'A' && ch <= 'Z') {
                        ch = static_cast<char>(ch - 'A' + 'a');
                    }
                }
                if (comp_lower.find("full") != std::string::npos && b.duplex != "full") {
                    c.diag.add("RDT_E305", p,
                               "INV-05: 设备要求 full 双工，但总线 " + b.name + " duplex=" + b.duplex);
                }
                if (comp_lower.find("half") != std::string::npos && b.duplex != "half") {
                    c.diag.add("RDT_E305", p,
                               "INV-05: 设备要求 half 双工，但总线 " + b.name + " duplex=" + b.duplex);
                }
                if (d.cls == "imu" && b.duplex != "full") {
                    c.diag.add("RDT_E305", p, "INV-05: IMU 需要 full 双工串口");
                }
            }
            // 半双工共享串口子设备必须全为 peripheral
            if (b.duplex == "half" && d.exec_class != "peripheral") {
                c.diag.add("RDT_E305", p,
                           "INV-05: 半双工共享串口 " + b.name + " 仅允许 exec_class==peripheral 子设备");
            }
            // 共享命令通道号唯一
            if (const Value* sp = d.v.find("serial_protocol"); sp != nullptr && sp->is_map()) {
                for (const std::string& key :
                     {std::string("status_channel"), std::string("rail_ctrl_channel"),
                      std::string("led_channel"), std::string("fan_channel")}) {
                    if (sp->has(key)) {
                        int64_t ch = get_int(*sp, key, -1);
                        auto it = chan_owner.find(ch);
                        if (it != chan_owner.end()) {
                            c.diag.add("RDT_E305", p,
                                       "INV-05: 串口命令通道号冲突: " + std::to_string(ch) + " 已被 " +
                                           it->second + " 占用");
                        } else {
                            chan_owner[ch] = d.name;
                        }
                    }
                }
            }
            if (const Value* bats = d.v.find("batteries"); bats != nullptr && bats->is_seq()) {
                for (const Value& bat : bats->seq) {
                    if (!bat.is_map() || !bat.has("channel")) {
                        continue;
                    }
                    int64_t ch = get_int(bat, "channel", -1);
                    auto it = chan_owner.find(ch);
                    if (it != chan_owner.end()) {
                        c.diag.add("RDT_E305", p,
                                   "INV-05: 串口命令通道号冲突: " + std::to_string(ch) + " 已被 " +
                                       it->second + " 占用");
                    } else {
                        chan_owner[ch] = d.name;
                    }
                }
            }
        }
        (void)bp;
    }
}


void check_safety_limits(CompileContext& c) {
    for (const DeviceDef& d : c.devices) {
        bool is_act = d.cls == "rotary_actuator" || d.cls == "linear_actuator";
        if (!is_act) {
            continue;
        }
        std::string p = c.in.robot_path + ":devices." + d.name;
        const Value* ms = d.v.find("motor_specs");
        const Value* lim = d.v.find("limits");
        if (ms == nullptr || !ms->is_map()) {
            c.diag.add("RDT_E306", p, "INV-06: 执行器缺少 motor_specs");
            continue;
        }
        double peak = get_double(*ms, "peak_effort", 0.0);
        double maxv = get_double(*ms, "max_velocity", 0.0);
        double eff = 0.0;
        double vel = 0.0;
        double confirm = 0.0;
        bool has_confirm = false;
        if (lim == nullptr || !lim->is_map()) {
            c.diag.add("RDT_E306", p, "INV-06: 执行器缺少 limits");
            continue;
        }
        eff = get_double(*lim, "effort_limit", 0.0);
        vel = get_double(*lim, "velocity_limit", 0.0);
        if (lim->has("position_confirm_effort")) {
            confirm = get_double(*lim, "position_confirm_effort", 0.0);
            has_confirm = true;
        }
        if (!(eff > 0.0 && eff <= peak)) {
            c.diag.add("RDT_E306", p, "INV-06: 必须满足 0 < effort_limit <= peak_effort");
        }
        if (!(vel > 0.0 && vel <= maxv)) {
            c.diag.add("RDT_E306", p, "INV-06: 必须满足 0 < velocity_limit <= max_velocity");
        }
        if (has_confirm && !(confirm >= 0.0 && confirm <= eff)) {
            c.diag.add("RDT_E306", p, "INV-06: 必须满足 position_confirm_effort <= effort_limit");
        }
        double screw = get_double(*ms, "screw_lead_m", 0.0);
        if (d.joint_type == "prismatic" && !(screw > 0.0)) {
            c.diag.add("RDT_E306", p, "INV-06: prismatic 关节强制 screw_lead_m > 0");
        }
        const Value* plim = lim->find("pos_limit");
        const Value* mlim = d.v.find("mechanical_limits");
        if (d.joint_type == "revolute" || d.joint_type == "prismatic") {
            double pmin = 0.0;
            double pmax = 0.0;
            if (plim == nullptr || !get_pair(*plim, pmin, pmax)) {
                c.diag.add("RDT_E306", p, "INV-06: revolute/prismatic 必须声明有限 pos_limit");
            } else if (!(pmin < pmax)) {
                c.diag.add("RDT_E306", p, "INV-06: pos_limit 必须满足 min < max");
            } else if (mlim != nullptr) {
                double mmin = 0.0;
                double mmax = 0.0;
                if (!get_pair(*mlim, mmin, mmax)) {
                    c.diag.add("RDT_E306", p, "INV-06: mechanical_limits 非法");
                } else if (!(mmin < pmin && pmin < pmax && pmax < mmax)) {
                    c.diag.add("RDT_E306", p, "INV-06: 必须满足 mech_min < pos_min < pos_max < mech_max");
                }
            }
        } else if (d.joint_type == "continuous") {
            if (plim != nullptr) {
                double pmin = 0.0;
                double pmax = 0.0;
                if (!get_pair(*plim, pmin, pmax) || !(pmin < pmax)) {
                    c.diag.add("RDT_E306", p, "INV-06: continuous pos_limit 若声明必须合法");
                }
            }
        } else {
            c.diag.add("RDT_E306", p, "INV-06: 未知 joint_type: " + d.joint_type);
        }
        // CAN MIT 限值
        const BusDef* b = find_bus(c, d.bus);
        if (b != nullptr && b->type == "can") {
            const Value* can = d.v.find("can");
            const Value* mb = (can != nullptr && can->is_map()) ? can->find("mit_bounds") : nullptr;
            if (mb != nullptr && mb->is_map()) {
                double lo = 0.0;
                double hi = 0.0;
                if (const Value* tb = mb->find("torque_nm"); tb != nullptr && get_pair(*tb, lo, hi)) {
                    if (!(eff >= lo && eff <= hi)) {
                        c.diag.add("RDT_E306", p, "INV-06: effort_limit 超出 mit_bounds.torque_nm");
                    }
                    if (!(-eff >= lo && -eff <= hi)) {
                        c.diag.add("RDT_E306", p, "INV-06: -effort_limit 超出 mit_bounds.torque_nm");
                    }
                }
                if (const Value* vb = mb->find("vel_rad_s"); vb != nullptr && get_pair(*vb, lo, hi)) {
                    if (!(vel >= lo && vel <= hi)) {
                        c.diag.add("RDT_E306", p, "INV-06: velocity_limit 超出 mit_bounds.vel_rad_s");
                    }
                }
                if (d.joint_type != "continuous") {
                    if (const Value* pb = mb->find("pos_rad"); pb != nullptr && get_pair(*pb, lo, hi)) {
                        double pmin = 0.0;
                        double pmax = 0.0;
                        if (plim != nullptr && get_pair(*plim, pmin, pmax)) {
                            if (!(pmin >= lo && pmax <= hi)) {
                                c.diag.add("RDT_E306", p, "INV-06: pos_limit 超出 mit_bounds.pos_rad");
                            }
                        }
                    }
                }
                if (const Value* pg = lim->find("pos_gain");
                    pg != nullptr && pg->is_seq() && pg->seq.size() == 2) {
                    double kp = pg->seq[0].as_double();
                    double kd = pg->seq[1].as_double();
                    if (const Value* kpb = mb->find("kp"); kpb != nullptr && get_pair(*kpb, lo, hi)) {
                        if (!(kp >= lo && kp <= hi)) {
                            c.diag.add("RDT_E306", p, "INV-06: pos_gain[0] 超出 mit_bounds.kp");
                        }
                    }
                    if (const Value* kdb = mb->find("kd"); kdb != nullptr && get_pair(*kdb, lo, hi)) {
                        if (!(kd >= lo && kd <= hi)) {
                            c.diag.add("RDT_E306", p, "INV-06: pos_gain[1] 超出 mit_bounds.kd");
                        }
                    }
                }
            }
        }
    }
}

void check_actuator_exclusivity(CompileContext& c) {
    std::map<std::string, int> bind_count;
    std::set<std::pair<std::string, int>> transform_outs;
    for (const ActuatorGroupDef& g : c.groups) {
        for (const GroupSlotDef& s : g.slots) {
            if (s.sparse) {
                continue;
            }
            if (s.source == "direct") {
                const DeviceDef* dev = find_device(c, s.ref);
                if (dev == nullptr) {
                    c.diag.add("RDT_E307", c.in.robot_path + ":actuator_groups." + g.name,
                               "INV-07: 槽位引用了不存在的设备: " + s.ref);
                } else if (!(dev->cls == "rotary_actuator" || dev->cls == "linear_actuator" ||
                             dev->cls == "hand")) {
                    c.diag.add("RDT_E307", c.in.robot_path + ":actuator_groups." + g.name,
                               "INV-07: direct 槽位必须指向执行器: " + s.ref);
                }
                bind_count[s.ref]++;
            } else if (s.source == "transform") {
                const TransformDef* t = find_transform(c, s.ref);
                if (t == nullptr) {
                    c.diag.add("RDT_E307", c.in.robot_path + ":actuator_groups." + g.name,
                               "INV-07: 槽位引用了不存在的 transform: " + s.ref);
                } else {
                    if (s.output_index < 0 ||
                        static_cast<std::size_t>(s.output_index) >= t->output_types.size()) {
                        c.diag.add("RDT_E307", c.in.robot_path + ":actuator_groups." + g.name,
                                   "INV-07: transform output_index 越界: " + s.ref);
                    }
                    if (!transform_outs.insert(std::make_pair(s.ref, s.output_index)).second) {
                        c.diag.add("RDT_E307", c.in.robot_path + ":actuator_groups." + g.name,
                                   "INV-07: (transform, output_index) 重复绑定: " + s.ref + "/" +
                                       std::to_string(s.output_index));
                    }
                }
            } else if (s.source != "sparse") {
                c.diag.add("RDT_E307", c.in.robot_path + ":actuator_groups." + g.name,
                           "INV-07: 未知 slot source: " + s.source);
            }
        }
    }
    for (const TransformDef& t : c.transforms) {
        for (const TransformInputDef& in : t.inputs) {
            if (find_device(c, in.device) == nullptr) {
                c.diag.add("RDT_E307", c.in.robot_path + ":transforms." + t.name,
                           "INV-07: transform 输入引用了不存在的设备: " + in.device);
            }
            bind_count[in.device]++;
        }
    }
    for (const auto& kv : bind_count) {
        if (kv.second > 1) {
            c.diag.add("RDT_E307", c.in.robot_path + ":devices." + kv.first,
                       "INV-07: 执行器被绑定 " + std::to_string(kv.second) + " 处（至多允许 1 处）");
        }
    }
}

void check_parallel_transforms(CompileContext& c) {
    for (const TransformDef& t : c.transforms) {
        std::string p = c.in.robot_path + ":transforms." + t.name;
        if (t.inputs.empty()) {
            c.diag.add("RDT_E308", p, "INV-08: transform inputs 不得为空");
            continue;
        }
        std::set<int> axes;
        for (const TransformInputDef& in : t.inputs) {
            axes.insert(in.axis);
        }
        int n = static_cast<int>(t.inputs.size());
        for (int i = 0; i < n; ++i) {
            if (axes.find(i) == axes.end()) {
                c.diag.add("RDT_E308", p, "INV-08: inputs.axis 必须连续覆盖 0..N-1");
                break;
            }
        }
        if (static_cast<int>(t.output_types.size()) != n) {
            c.diag.add("RDT_E308", p, "INV-08: output_types 长度必须等于输入轴数");
        }
        if (!t.limits.empty() && static_cast<int>(t.limits.size()) != n) {
            c.diag.add("RDT_E308", p, "INV-08: solved_output_limits 长度必须等于输出自由度");
        }
        if (!t.out_dir.empty() && static_cast<int>(t.out_dir.size()) != n) {
            c.diag.add("RDT_E308", p, "INV-08: solved_output_direction 长度必须等于输出自由度");
        }
        for (const TransformDef::Lim& lim : t.limits) {
            if (lim.present && !(lim.min < lim.max)) {
                c.diag.add("RDT_E308", p, "INV-08: solved_output_limits 必须满足 min < max");
            }
        }
        std::string first_bus;
        std::string first_domain;
        std::string first_core;
        bool have_first = false;
        for (const TransformInputDef& in : t.inputs) {
            const DeviceDef* d = find_device(c, in.device);
            if (d == nullptr) {
                continue;
            }
            const BusDef* b = find_bus(c, d->bus);
            std::string domain_name = b != nullptr ? b->domain : d->domain_name;
            const DomainDef* dom = find_domain(c, domain_name);
            std::string core = dom != nullptr ? dom->host_core : std::string("linux");
            if (!have_first) {
                first_bus = d->bus;
                first_domain = domain_name;
                first_core = core;
                have_first = true;
            } else {
                if (!t.allow_cross_bus && d->bus != first_bus) {
                    c.diag.add("RDT_E308", p, "INV-08: 并联机构跨总线但未声明 allow_cross_bus: true");
                }
                if (domain_name != first_domain) {
                    c.diag.add("RDT_E308", p, "INV-08: 严禁跨 Domain 拆分并联机构输入电机");
                }
                if (core != first_core) {
                    c.diag.add("RDT_E308", p, "INV-08: 严禁跨 host_core 拆分并联机构输入电机");
                }
            }
        }
    }
}

}  // namespace cord::rdt::detail
