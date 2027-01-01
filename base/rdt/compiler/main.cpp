// cord-rdtc 命令行入口：compile / validate / cluster / --emit-abi-check。
#include "abi_codegen.hpp"
#include "common.hpp"
#include "pipeline.hpp"
#include "yaml_parser.hpp"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace {

using namespace cord::rdt;

void print_usage() {
    std::fprintf(
        stderr,
        "用法:\n"
        "  cord-rdtc compile --robot <robot.yaml> --deploy <deploy.yaml> --abi-slots <abi_slots.json> "
        "--out <resolved_rdt.json> [--emit-rtos-header <cord_rdt_layout.h>]\n"
        "  cord-rdtc validate --robot <robot.yaml> --deploy <deploy.yaml> --abi-slots <abi_slots.json>\n"
        "  cord-rdtc cluster --abi-slots <abi_slots.json> --node <robot.yaml>:<deploy.yaml> [...]\n"
        "  cord-rdtc --emit-abi-check --abi-slots <abi_slots.json> --out-c <abi_check_gen.c> "
        "--out-cpp <abi_check_gen.cpp>\n");
}

int run_emit_abi_check(int argc, char** argv) {
    std::string abi_path;
    std::string out_c;
    std::string out_cpp;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--abi-slots" && i + 1 < argc) {
            abi_path = argv[++i];
        } else if (arg == "--out-c" && i + 1 < argc) {
            out_c = argv[++i];
        } else if (arg == "--out-cpp" && i + 1 < argc) {
            out_cpp = argv[++i];
        } else if (arg == "--emit-abi-check") {
            continue;
        } else {
            std::fprintf(stderr, "[RDT_E001] 未知参数: %s\n", arg.c_str());
            print_usage();
            return 2;
        }
    }
    if (abi_path.empty() || out_c.empty() || out_cpp.empty()) {
        std::fprintf(stderr, "[RDT_E001] --emit-abi-check 需要 --abi-slots、--out-c、--out-cpp\n");
        return 2;
    }
    Diagnostics diag;
    std::string raw;
    if (!read_file_limited(abi_path, raw, diag, "RDT_E101")) {
        diag.print();
        return 1;
    }
    Value abi;
    ParseOptions po;
    if (!parse_json(raw, abi_path, po, abi, diag)) {
        diag.print();
        return 1;
    }
    if (!emit_abi_check(abi, abi_path, out_c, out_cpp, diag)) {
        diag.print();
        return 1;
    }
    return 0;
}

int run_cluster_mode(int argc, char** argv) {
    std::string abi_path;
    std::vector<ClusterNodeInput> nodes;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "cluster") {
            continue;
        }
        if (arg == "--abi-slots" && i + 1 < argc) {
            abi_path = argv[++i];
        } else if (arg == "--node" && i + 1 < argc) {
            std::string spec = argv[++i];
            std::size_t colon = spec.find(':');
            if (colon == std::string::npos) {
                std::fprintf(stderr, "[RDT_E001] --node 格式必须为 <robot.yaml>:<deploy.yaml>\n");
                return 2;
            }
            ClusterNodeInput n;
            n.robot_path = spec.substr(0, colon);
            n.deploy_path = spec.substr(colon + 1);
            nodes.push_back(std::move(n));
        } else {
            std::fprintf(stderr, "[RDT_E001] 未知参数: %s\n", arg.c_str());
            print_usage();
            return 2;
        }
    }
    if (abi_path.empty() || nodes.empty()) {
        std::fprintf(stderr, "[RDT_E001] cluster 需要 --abi-slots 与至少一个 --node\n");
        return 2;
    }
    Diagnostics diag;
    bool ok = check_cluster(abi_path, nodes, diag);
    if (!ok) {
        diag.print();
        return 1;
    }
    return 0;
}

int run_compile_like(int argc, char** argv, bool is_compile) {
    PipelineInput in;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "compile" || arg == "validate") {
            continue;
        }
        if (arg == "--robot" && i + 1 < argc) {
            in.robot_path = argv[++i];
        } else if (arg == "--deploy" && i + 1 < argc) {
            in.deploy_path = argv[++i];
        } else if (arg == "--abi-slots" && i + 1 < argc) {
            in.abi_slots_path = argv[++i];
        } else if (arg == "--out" && i + 1 < argc) {
            in.out_json_path = argv[++i];
        } else if (arg == "--emit-rtos-header" && i + 1 < argc) {
            in.out_header_path = argv[++i];
        } else {
            std::fprintf(stderr, "[RDT_E001] 未知参数: %s\n", arg.c_str());
            print_usage();
            return 2;
        }
    }
    if (in.robot_path.empty() || in.deploy_path.empty() || in.abi_slots_path.empty()) {
        std::fprintf(stderr, "[RDT_E001] 需要 --robot、--deploy、--abi-slots\n");
        return 2;
    }
    if (is_compile && in.out_json_path.empty()) {
        std::fprintf(stderr, "[RDT_E001] compile 模式需要 --out\n");
        return 2;
    }
    Diagnostics diag;
    bool ok = is_compile ? compile_rdt(in, diag) : validate_rdt(in, diag);
    if (!ok) {
        diag.print();
        return 1;
    }
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        print_usage();
        return 2;
    }
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--emit-abi-check") == 0) {
            return run_emit_abi_check(argc, argv);
        }
    }
    std::string cmd = argv[1];
    if (cmd == "compile") {
        return run_compile_like(argc, argv, true);
    }
    if (cmd == "validate") {
        return run_compile_like(argc, argv, false);
    }
    if (cmd == "cluster") {
        return run_cluster_mode(argc, argv);
    }
    if (cmd == "--emit-abi-check") {
        return run_emit_abi_check(argc, argv);
    }
    std::fprintf(stderr, "[RDT_E001] 未知子命令: %s\n", cmd.c_str());
    print_usage();
    return 2;
}
