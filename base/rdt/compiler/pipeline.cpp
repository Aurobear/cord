// RDT 5 阶段编译流水线编排入口。
#include "pipeline.hpp"

#include "model.hpp"

#include <functional>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace cord::rdt {

namespace {

bool run_compile_pipeline(detail::CompileContext& c) {
    if (!detail::parse_and_schema_check(c)) {
        return false;
    }
    detail::expand_profiles(c);
    detail::build_layout_defs(c);
    // Stage 3：完整执行全部 18 条不变量并收集全部错误
    detail::check_all_invariants(c);
    detail::build_layout_and_hashes(c);
    if (!c.diag.empty()) {
        return false;
    }
    if (!c.in.out_json_path.empty()) {
        if (!detail::emit_resolved_json(c, c.in.out_json_path, c.diag)) {
            return false;
        }
    }
    if (!c.in.out_header_path.empty()) {
        if (!detail::emit_rtos_header(c, c.in.out_header_path, c.diag)) {
            return false;
        }
    }
    return true;
}

bool run_pipeline_common(const PipelineInput& in, Diagnostics& diag) {
    detail::CompileContext c;
    c.in = in;
    bool ok = run_compile_pipeline(c);
    for (const Diag& d : c.diag.items) {
        diag.add(d.code, d.path, d.message);
    }
    return ok && diag.empty();
}

}  // namespace

bool compile_rdt(const PipelineInput& in, Diagnostics& diag) {
    return run_pipeline_common(in, diag);
}

bool validate_rdt(const PipelineInput& in, Diagnostics& diag) {
    return run_pipeline_common(in, diag);
}

bool check_cluster(const std::string& abi_slots_path, const std::vector<ClusterNodeInput>& nodes,
                   Diagnostics& diag) {
    if (nodes.size() < 2) {
        diag.add("RDT_E313", abi_slots_path, "cluster 模式至少需要 2 个 --node");
        return false;
    }
    struct NodeInfo {
        std::string node_id;
        std::set<std::string> exports;
        std::set<std::string> imports;
        std::set<std::string> svc_exports;
        std::set<std::string> svc_imports;
    };
    std::vector<NodeInfo> infos;
    bool all_ok = true;
    std::set<std::string> node_ids;
    for (const ClusterNodeInput& n : nodes) {
        PipelineInput in;
        in.robot_path = n.robot_path;
        in.deploy_path = n.deploy_path;
        in.abi_slots_path = abi_slots_path;
        detail::CompileContext c;
        c.in = in;
        bool ok = run_compile_pipeline(c);
        for (const Diag& d : c.diag.items) {
            diag.add(d.code, d.path, d.message);
        }
        if (!ok) {
            all_ok = false;
        }
        NodeInfo info;
        const Value* dep = c.deploy.find("deploy");
        info.node_id = (dep != nullptr && dep->is_map()) ? detail::get_string(*dep, "node_id") : std::string();
        if (!info.node_id.empty() && !node_ids.insert(info.node_id).second) {
            diag.add("RDT_E313", abi_slots_path, "INV-13: 跨板 node_id 重复: " + info.node_id);
            all_ok = false;
        }
        const Value* linkd = c.deploy.find("linkd");
        if (linkd != nullptr && linkd->is_map()) {
            if (const Value* routes = linkd->find("routes"); routes != nullptr && routes->is_seq()) {
                for (const Value& r : routes->seq) {
                    std::string ch = detail::get_string(r, "channel");
                    std::string dir = detail::get_string(r, "direction");
                    if (dir == "export") {
                        info.exports.insert(ch);
                    } else if (dir == "import") {
                        info.imports.insert(ch);
                    }
                }
            }
            if (const Value* sroutes = linkd->find("service_routes");
                sroutes != nullptr && sroutes->is_seq()) {
                for (const Value& r : sroutes->seq) {
                    std::string svc = detail::get_string(r, "service");
                    std::string dir = detail::get_string(r, "direction");
                    if (dir == "export") {
                        info.svc_exports.insert(svc);
                    } else if (dir == "import") {
                        info.svc_imports.insert(svc);
                    }
                }
            }
        }
        infos.push_back(std::move(info));
    }
    // 单目的单源（按节点去重）
    std::map<std::string, std::set<std::string>> exporters;
    std::map<std::string, std::set<std::string>> importers;
    std::map<std::string, std::set<std::string>> svc_exporters;
    for (const NodeInfo& info : infos) {
        for (const std::string& ch : info.exports) {
            exporters[ch].insert(info.node_id);
        }
        for (const std::string& ch : info.imports) {
            importers[ch].insert(info.node_id);
        }
        for (const std::string& svc : info.svc_exports) {
            svc_exporters[svc].insert(info.node_id);
        }
        // 同通道转发闭环：同一节点既 import 又 export 同一通道/服务
        for (const std::string& ch : info.imports) {
            if (info.exports.find(ch) != info.exports.end()) {
                diag.add("RDT_E313", abi_slots_path,
                         "INV-13: 同通道转发闭环（同一节点既 import 又 export）: " + ch);
                all_ok = false;
            }
        }
        for (const std::string& svc : info.svc_imports) {
            if (info.svc_exports.find(svc) != info.svc_exports.end()) {
                diag.add("RDT_E313", abi_slots_path,
                         "INV-13: 同服务转发闭环（同一节点既 import 又 export）: " + svc);
                all_ok = false;
            }
        }
    }
    for (const auto& kv : exporters) {
        if (kv.second.size() > 1) {
            diag.add("RDT_E313", abi_slots_path, "INV-13: 跨板通道存在多个导出来源（单源约束）: " + kv.first);
            all_ok = false;
        }
    }
    for (const auto& kv : importers) {
        if (kv.second.size() > 1) {
            diag.add("RDT_E313", abi_slots_path,
                     "INV-13: 跨板通道存在多个导入目的（单目的约束）: " + kv.first);
            all_ok = false;
        }
    }
    for (const auto& kv : svc_exporters) {
        if (kv.second.size() > 1) {
            diag.add("RDT_E313", abi_slots_path, "INV-13: 跨板服务存在多个导出来源（单源约束）: " + kv.first);
            all_ok = false;
        }
    }
    // 跨板通道导出→导入依赖图：三色 DFS 检测任意长度环路（INV-13 无环）
    {
        std::map<std::string, std::set<std::string>> edges;
        for (const auto& kv : exporters) {
            if (kv.second.size() != 1u) {
                continue;
            }
            const std::string& src = *kv.second.begin();
            auto imps = importers.find(kv.first);
            if (imps == importers.end()) {
                continue;
            }
            for (const std::string& dst : imps->second) {
                if (!src.empty() && !dst.empty() && src != dst) {
                    edges[src].insert(dst);
                }
            }
        }
        std::map<std::string, int> color;
        std::function<bool(const std::string&)> dfs = [&](const std::string& u) -> bool {
            color[u] = 1;
            auto it = edges.find(u);
            if (it != edges.end()) {
                for (const std::string& v : it->second) {
                    int c = color[v];
                    if (c == 1) {
                        return true;
                    }
                    if (c == 0 && dfs(v)) {
                        return true;
                    }
                }
            }
            color[u] = 2;
            return false;
        };
        bool cycle_found = false;
        for (const NodeInfo& info : infos) {
            if (!info.node_id.empty() && color[info.node_id] == 0 && dfs(info.node_id)) {
                cycle_found = true;
                break;
            }
        }
        if (!cycle_found) {
            for (const auto& kv : edges) {
                if (color[kv.first] == 0 && dfs(kv.first)) {
                    cycle_found = true;
                    break;
                }
            }
        }
        if (cycle_found) {
            diag.add("RDT_E313", abi_slots_path, "INV-13: 跨板路由依赖图存在环路");
            all_ok = false;
        }
    }
    return all_ok && diag.empty();
}

}  // namespace cord::rdt
