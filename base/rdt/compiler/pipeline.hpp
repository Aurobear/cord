// RDT 5 阶段编译流水线与 18 条硬不变量入口。
#pragma once

#include "common.hpp"

#include <string>
#include <vector>

namespace cord::rdt {

struct PipelineInput {
    std::string robot_path;
    std::string deploy_path;
    std::string abi_slots_path;
    std::string out_json_path;    // 仅 compile 模式使用
    std::string out_header_path;  // 可选 --emit-rtos-header
};

struct ClusterNodeInput {
    std::string robot_path;
    std::string deploy_path;
};

// compile 模式：执行完整流水线并输出 resolved_rdt.json / 可选布局头。
bool compile_rdt(const PipelineInput& in, Diagnostics& diag);

// validate 模式：执行完整校验但不落盘输出。
bool validate_rdt(const PipelineInput& in, Diagnostics& diag);

// 跨板集群校验模式（INV-13 多板无环 + 单目的单源）。
bool check_cluster(const std::string& abi_slots_path, const std::vector<ClusterNodeInput>& nodes,
                   Diagnostics& diag);

}  // namespace cord::rdt
