/**
 * @file main.cpp
 * @brief cordctl 统一运维 CLI 入口（退出码 0..8 与 130 冻结）。
 *
 * 唯一职责：解析全局选项与子命令，直读安全页/manifest 或经控制面 JSON 信封
 * 调用 SVC_RING，输出 JSON/人类可读结果；--json 模式 stdout 仅输出 JSON。
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "chan_inspect.hpp"
#include "manifest_client.hpp"
#include "rpc_client.hpp"

#include <cord/cord.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <dirent.h>
#include <fcntl.h>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

namespace {

volatile std::sig_atomic_t g_sigint = 0;

void handle_sigint(int sig) {
    (void)sig;
    g_sigint = 1;
}

struct GlobalOptions {
    bool json = false;
    bool yes = false;
    uint32_t timeout_ms = 1000u;
    std::string config_path;
};

int emit_error(const GlobalOptions& global, int32_t code, const std::string& message) {
    if (global.json) {
        std::printf("{\"error\":%s,\"exit_code\":%d}\n", cord::tools::json_escape_string(message).c_str(),
                    code);
        std::fflush(stdout);
    }
    std::fprintf(stderr, "cordctl: %s\n", message.c_str());
    return code;
}

bool parse_u32_text(const std::string& text, uint32_t& out) {
    if (text.empty() || text[0] == '-') {
        return false;
    }
    errno = 0;
    char* end = nullptr;
    const unsigned long value = std::strtoul(text.c_str(), &end, 10);
    if (errno != 0 || end == text.c_str() || end == nullptr || *end != '\0') {
        return false;
    }
    if (value > 0xFFFFFFFFUL) {
        return false;
    }
    out = static_cast<uint32_t>(value);
    return true;
}

bool parse_u32_base0(const std::string& text, uint32_t& out) {
    if (text.empty() || text[0] == '-') {
        return false;
    }
    errno = 0;
    char* end = nullptr;
    const unsigned long value = std::strtoul(text.c_str(), &end, 0);
    if (errno != 0 || end == text.c_str() || end == nullptr || *end != '\0' || value > 0xFFFFFFFFUL) {
        return false;
    }
    out = static_cast<uint32_t>(value);
    return true;
}

bool parse_global_args(int argc, char** argv, GlobalOptions& global, std::vector<std::string>& args,
                       std::string& error) {
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--json") == 0) {
            global.json = true;
        }
    }
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        if (arg == "--json") {
            continue;
        }
        if (arg == "--yes") {
            global.yes = true;
            continue;
        }
        if (arg == "--timeout-ms") {
            if (i + 1 >= argc) {
                error = "--timeout-ms requires a value";
                return false;
            }
            uint32_t value = 0u;
            if (!parse_u32_text(argv[++i], value) || value > 600000u) {
                error = "invalid --timeout-ms value";
                return false;
            }
            global.timeout_ms = value;
            continue;
        }
        if (arg.rfind("--timeout-ms=", 0u) == 0u) {
            const std::string value_text = arg.substr(std::strlen("--timeout-ms="));
            uint32_t value = 0u;
            if (!parse_u32_text(value_text, value) || value > 600000u) {
                error = "invalid --timeout-ms value";
                return false;
            }
            global.timeout_ms = value;
            continue;
        }
        if (arg == "--config") {
            if (i + 1 >= argc) {
                error = "--config requires a path";
                return false;
            }
            global.config_path = argv[++i];
            continue;
        }
        if (arg.rfind("--config=", 0u) == 0u) {
            global.config_path = arg.substr(std::strlen("--config="));
            continue;
        }
        args.push_back(arg);
    }
    return true;
}

std::string self_dir() {
    char buffer[4096];
    const ssize_t length = ::readlink("/proc/self/exe", buffer, sizeof(buffer) - 1u);
    if (length <= 0) {
        return std::string();
    }
    buffer[length] = '\0';
    std::string path(buffer);
    const size_t slash = path.find_last_of('/');
    if (slash == std::string::npos) {
        return std::string();
    }
    return path.substr(0u, slash);
}

std::string find_sibling_binary(const std::string& name) {
    const std::string dir = self_dir();
    if (dir.empty()) {
        return std::string();
    }
    const std::string candidate = dir + "/" + name;
    if (::access(candidate.c_str(), X_OK) == 0) {
        return candidate;
    }
    return std::string();
}

bool read_safety_snapshot(cord_safety_snapshot_t& snapshot, uint32_t& active_mask, int32_t& out_rc) {
    active_mask = 0u;
    cord_safety_t handle;
    std::memset(&handle, 0, sizeof(handle));
    int32_t rc = cord_safety_open(&handle, "cord/sys/safety/state", nullptr);
    if (rc != CORD_OK) {
        out_rc = rc;
        return false;
    }
    cord_safety_info_t info = CORD_SAFETY_INFO_INIT;
    info.struct_size = static_cast<uint32_t>(sizeof(info));
    rc = cord_safety_get_info(&handle, &info);
    if (rc == CORD_OK) {
        active_mask = info.active_domain_mask;
    }
    std::memset(&snapshot, 0, sizeof(snapshot));
    snapshot.struct_size = static_cast<uint32_t>(sizeof(snapshot));
    rc = cord_safety_read(&handle, &snapshot);
    cord_safety_close(&handle);
    out_rc = rc;
    return rc == CORD_OK;
}

uint32_t find_domain_id(const cord::tools::ManifestSnapshot& snapshot, const std::string& domain) {
    const cord::tools::ManifestDomain* entry = cord::tools::find_domain_by_name(snapshot, domain);
    if (entry != nullptr) {
        return entry->domain_id;
    }
    if (domain == "main") {
        return 0u;
    }
    uint32_t value = 0u;
    if (parse_u32_text(domain, value) && value < 12u) {
        return value;
    }
    return 0xFFFFFFFFu;
}

const char* fsm_state_name(uint32_t state) {
    switch (state) {
    case CORD_FSM_INIT:
        return "INIT";
    case CORD_FSM_DISABLED:
        return "DISABLED";
    case CORD_FSM_HOLDING:
        return "HOLDING";
    case CORD_FSM_RUN:
        return "RUN";
    case CORD_FSM_FAULT:
        return "FAULT";
    case CORD_FSM_ESTOP:
        return "ESTOP";
    default:
        return "UNKNOWN";
    }
}

void resolve_target_state(const cord::tools::ManifestSnapshot& snapshot, const std::string& domain,
                          uint32_t& target_session, bool& has_revision, uint32_t& revision) {
    target_session = 0u;
    has_revision = false;
    revision = 0u;
    cord_safety_snapshot_t safety_snapshot;
    uint32_t active_mask = 0u;
    int32_t rc = CORD_OK;
    if (read_safety_snapshot(safety_snapshot, active_mask, rc)) {
        if (domain.empty() || domain == "all") {
            target_session = safety_snapshot.global.global_session_id;
            revision = safety_snapshot.global.state_revision;
            has_revision = true;
        } else {
            const uint32_t domain_id = find_domain_id(snapshot, domain);
            if (domain_id < CORD_SAFETY_MAX_DOMAINS) {
                target_session = safety_snapshot.domains[domain_id].domain_session_id;
                revision = safety_snapshot.domains[domain_id].domain_revision;
                has_revision = true;
            }
        }
        if (target_session != 0u) {
            return;
        }
    }
    if (domain.empty() || domain == "all") {
        for (const cord::tools::ManifestDomain& entry : snapshot.domains) {
            if (entry.global_session_id != 0u) {
                target_session = entry.global_session_id;
                revision = entry.state_revision;
                has_revision = true;
                return;
            }
            if (entry.domain_session_id != 0u) {
                target_session = entry.domain_session_id;
                revision = entry.domain_revision;
                has_revision = true;
            }
        }
        return;
    }
    const cord::tools::ManifestDomain* entry = cord::tools::find_domain_by_name(snapshot, domain);
    if (entry != nullptr && entry->domain_session_id != 0u) {
        target_session = entry->domain_session_id;
        revision = entry->domain_revision;
        has_revision = true;
    }
}

std::string resolve_service(const cord::tools::ManifestSnapshot& snapshot, const std::string& domain) {
    std::string service = cord::tools::resolve_control_service(snapshot, domain);
    if (!service.empty()) {
        return service;
    }
    if (domain.empty() || domain == "all") {
        return std::string("cord/sys/control/rpc");
    }
    return std::string("cord/sys/hal_") + domain + "/rpc";
}

std::string find_service_with_keyword(const cord::tools::ManifestSnapshot& snapshot,
                                      const std::string& keyword) {
    for (const cord::tools::ManifestShard& shard : snapshot.shards) {
        if (shard.producer.find(keyword) != std::string::npos ||
            shard.control_service.find(keyword) != std::string::npos) {
            if (!shard.control_service.empty()) {
                return shard.control_service;
            }
        }
    }
    return std::string();
}

struct ControlRequest {
    std::string service;
    std::string request_json;
};

bool target_is_cross_board(const cord::tools::ManifestSnapshot& snapshot, const std::string& domain) {
    if (!domain.empty() && domain != "all") {
        const cord::tools::ManifestDomain* entry = cord::tools::find_domain_by_name(snapshot, domain);
        if (entry != nullptr) {
            for (const cord::tools::ManifestShard& shard : snapshot.shards) {
                if (shard.producer == entry->producer && !shard.origin_node_id.empty() &&
                    shard.origin_node_id != "local") {
                    return true;
                }
            }
            for (const cord::tools::ManifestShard& shard : snapshot.shards) {
                if (!entry->control_service.empty() && shard.control_service == entry->control_service &&
                    !shard.origin_node_id.empty() && shard.origin_node_id != "local") {
                    return true;
                }
            }
        } else {
            const std::string service = resolve_service(snapshot, domain);
            for (const cord::tools::ManifestShard& shard : snapshot.shards) {
                if (shard.control_service == service && !shard.origin_node_id.empty() &&
                    shard.origin_node_id != "local") {
                    return true;
                }
            }
        }
    } else {
        for (const cord::tools::ManifestShard& shard : snapshot.shards) {
            if (!shard.origin_node_id.empty() && shard.origin_node_id != "local") {
                return true;
            }
        }
    }
    cord_safety_snapshot_t safety_snapshot;
    uint32_t active_mask = 0u;
    int32_t rc = CORD_OK;
    if (read_safety_snapshot(safety_snapshot, active_mask, rc) &&
        safety_snapshot.global.proxy_rx_mono_ns != 0u) {
        return true;
    }
    return false;
}

ControlRequest make_control_request(const cord::tools::ManifestSnapshot& snapshot, const std::string& op,
                                    const std::string& domain, const std::string& extra_fields,
                                    bool emergency) {
    ControlRequest result;
    result.service = resolve_service(snapshot, domain);
    uint32_t target = 0u;
    bool has_revision = false;
    uint32_t revision = 0u;
    const bool cross_board = target_is_cross_board(snapshot, domain);
    if (!emergency || cross_board) {
        resolve_target_state(snapshot, domain, target, has_revision, revision);
    }
    std::string body = "{";
    body += "\"op\":" + cord::tools::json_escape_string(op);
    body += ",\"domain\":" + cord::tools::json_escape_string(domain.empty() ? "all" : domain);
    body += ",\"request_id\":" + cord::tools::json_escape_string(cord::tools::make_request_id());
    body += ",\"target_hal_session_id\":" + std::to_string(target);
    if (!emergency && has_revision) {
        body += ",\"expected_revision\":" + std::to_string(revision);
    }
    if (!extra_fields.empty()) {
        body += "," + extra_fields;
    }
    body += "}";
    result.request_json = body;
    return result;
}

void print_rpc_result(const GlobalOptions& global, const cord::tools::RpcResult& result) {
    if (global.json) {
        std::printf("%s\n", cord::tools::format_rpc_result_json(result).c_str());
        std::fflush(stdout);
        return;
    }
    if (result.transport_ok) {
        std::printf("accepted=%s reason_code=%s current_revision=%u message=%s\n",
                    result.accepted ? "true" : "false", result.reason_code.c_str(), result.current_revision,
                    result.message.c_str());
    } else {
        std::fprintf(stderr, "cordctl: transport error: %s\n", result.message.c_str());
    }
}

int execute_rpc(const GlobalOptions& global, const std::string& service, const std::string& request_json,
                bool emergency) {
    const cord::tools::RpcResult result =
        cord::tools::call_control_service(service, request_json, global.timeout_ms, emergency);
    print_rpc_result(global, result);
    return result.exit_code;
}

bool next_arg(const std::vector<std::string>& args, size_t& index, std::string& out) {
    if (index + 1u >= args.size()) {
        return false;
    }
    ++index;
    out = args[index];
    return true;
}

/* ------------------------------------------------------------------------- */
/* 子命令：rdt / record                                                       */
/* ------------------------------------------------------------------------- */

int command_rdt(const GlobalOptions& global, const std::vector<std::string>& args) {
    if (args.empty()) {
        return emit_error(global, 2, "usage: cordctl rdt <compile|validate|show> ...");
    }
    const std::string sibling = find_sibling_binary("cord-rdtc");
    std::vector<std::string> child_args;
    if (!sibling.empty()) {
        child_args.push_back(sibling);
    } else {
        child_args.push_back("cord-rdtc");
    }
    if (global.json) {
        child_args.push_back("--json");
    }
    for (const std::string& arg : args) {
        child_args.push_back(arg);
    }
    const pid_t pid = ::fork();
    if (pid < 0) {
        return emit_error(global, 1, "fork failed");
    }
    if (pid == 0) {
        std::vector<char*> argv;
        argv.reserve(child_args.size() + 1u);
        for (std::string& arg : child_args) {
            argv.push_back(const_cast<char*>(arg.c_str()));
        }
        argv.push_back(nullptr);
        if (sibling.empty()) {
            ::execvp(child_args[0].c_str(), argv.data());
        } else {
            ::execv(child_args[0].c_str(), argv.data());
        }
        std::fprintf(stderr, "cordctl: cannot execute cord-rdtc: %s\n", std::strerror(errno));
        ::_exit(127);
    }
    int status = 0;
    while (::waitpid(pid, &status, 0) < 0) {
        if (errno != EINTR) {
            return emit_error(global, 1, "waitpid failed");
        }
        if (g_sigint != 0) {
            return static_cast<int>(cord::tools::ToolExitCode::Interrupted);
        }
    }
    if (WIFEXITED(status)) {
        const int code = WEXITSTATUS(status);
        return (code == 127) ? 3 : code;
    }
    if (WIFSIGNALED(status)) {
        return 128 + WTERMSIG(status);
    }
    return 1;
}

int command_record(const GlobalOptions& global, const std::vector<std::string>& args) {
    const std::string sibling = find_sibling_binary("cord-record");
    std::vector<std::string> storage;
    storage.push_back(sibling.empty() ? std::string("cord-record") : sibling);
    for (const std::string& arg : args) {
        storage.push_back(arg);
    }
    std::vector<char*> argv;
    argv.reserve(storage.size() + 1u);
    for (std::string& arg : storage) {
        argv.push_back(const_cast<char*>(arg.c_str()));
    }
    argv.push_back(nullptr);
    if (sibling.empty()) {
        ::execvp(storage[0].c_str(), argv.data());
    } else {
        ::execv(storage[0].c_str(), argv.data());
    }
    return emit_error(global, 3, "cannot execute cord-record: " + std::string(std::strerror(errno)));
}

/* ------------------------------------------------------------------------- */
/* 子命令：manifest show                                                      */
/* ------------------------------------------------------------------------- */

int command_manifest(const GlobalOptions& global, const std::vector<std::string>& args) {
    if (args.empty() || args[0] != "show") {
        return emit_error(global, 2, "usage: cordctl manifest show");
    }
    if (args.size() > 1u) {
        return emit_error(global, 2, "unexpected manifest argument: " + args[1]);
    }
    const cord::tools::ManifestSnapshot snapshot = cord::tools::scan_manifest_dir();
    if (global.json) {
        std::printf("%s\n", cord::tools::render_manifest_json(snapshot).c_str());
        std::fflush(stdout);
    } else {
        std::printf("%s", cord::tools::render_manifest_table(snapshot).c_str());
    }
    for (const std::string& diagnostic : snapshot.diagnostics) {
        std::fprintf(stderr, "cordctl: %s\n", diagnostic.c_str());
    }
    if (snapshot.schema_conflict || snapshot.duplicate_producer) {
        return static_cast<int>(cord::tools::ToolExitCode::HashMismatch);
    }
    return static_cast<int>(cord::tools::ToolExitCode::Ok);
}

/* ------------------------------------------------------------------------- */
/* 子命令：state get / set                                                    */
/* ------------------------------------------------------------------------- */

void print_safety_snapshot_json(const cord_safety_snapshot_t& snapshot, uint32_t active_mask,
                                const cord::tools::ManifestSnapshot& manifest, bool filter_domain,
                                uint32_t filter_id) {
    std::string out = "{";
    out += "\"schema_version\":\"1.0\"";
    out += ",\"global\":{\"session_id\":" + std::to_string(snapshot.global.global_session_id) +
           ",\"global_session_id\":" + std::to_string(snapshot.global.global_session_id) +
           ",\"estop_latch\":" + std::to_string(snapshot.global.global_estop_latch) +
           ",\"estop_source_mask\":" + std::to_string(snapshot.global.estop_source_mask) +
           ",\"proxy_flags\":" + std::to_string(snapshot.global.proxy_flags) +
           ",\"state_revision\":" + std::to_string(snapshot.global.state_revision) + "}";
    out += ",\"domains\":[";
    bool first = true;
    for (uint32_t id = 0u; id < CORD_SAFETY_MAX_DOMAINS; ++id) {
        if ((active_mask & (1u << id)) == 0u) {
            continue;
        }
        if (filter_domain && id != filter_id) {
            continue;
        }
        const cord_domain_safety_t& domain = snapshot.domains[id];
        std::string name = (id == 0u) ? std::string("main") : ("domain_" + std::to_string(id));
        for (const cord::tools::ManifestDomain& entry : manifest.domains) {
            if (entry.domain_id == id && !entry.name.empty()) {
                name = entry.name;
                break;
            }
        }
        if (!first) {
            out += ",";
        }
        first = false;
        out += "{\"name\":" + cord::tools::json_escape_string(name) + ",\"domain_id\":" + std::to_string(id) +
               ",\"session_id\":" + std::to_string(domain.domain_session_id) +
               ",\"domain_session_id\":" + std::to_string(domain.domain_session_id) +
               ",\"active_epoch\":" + std::to_string(domain.active_epoch) +
               ",\"fsm\":" + cord::tools::json_escape_string(fsm_state_name(domain.domain_fsm_state)) +
               ",\"fsm_state\":" + std::to_string(domain.domain_fsm_state) +
               ",\"flags\":" + std::to_string(domain.domain_flags) +
               ",\"fault_scope\":" + std::to_string(domain.fault_scope) +
               ",\"fault_summary_bits\":" + std::to_string(domain.fault_summary_bits) +
               ",\"heartbeat\":" + std::to_string(domain.heartbeat) +
               ",\"heartbeat_timeout_ms\":" + std::to_string(domain.heartbeat_timeout_ms) +
               ",\"domain_revision\":" + std::to_string(domain.domain_revision) + "}";
    }
    out += "]}";
    std::printf("%s\n", out.c_str());
    std::fflush(stdout);
}

int command_state_get(const GlobalOptions& global, const std::vector<std::string>& args) {
    std::string domain = "all";
    for (size_t i = 0u; i < args.size(); ++i) {
        if (args[i] == "--domain") {
            if (!next_arg(args, i, domain)) {
                return emit_error(global, 2, "--domain requires a value");
            }
        } else {
            return emit_error(global, 2, "unexpected state get argument: " + args[i]);
        }
    }
    const cord::tools::ManifestSnapshot manifest = cord::tools::scan_manifest_dir();
    bool filter_domain = false;
    uint32_t filter_id = 0u;
    if (domain != "all") {
        filter_id = find_domain_id(manifest, domain);
        if (filter_id >= CORD_SAFETY_MAX_DOMAINS) {
            return emit_error(global, 3, "unknown domain: " + domain);
        }
        filter_domain = true;
    }
    cord_safety_snapshot_t snapshot;
    uint32_t active_mask = 0u;
    int32_t rc = CORD_OK;
    if (read_safety_snapshot(snapshot, active_mask, rc)) {
        if (filter_domain && (active_mask & (1u << filter_id)) == 0u) {
            return emit_error(global, 3, "domain not active: " + domain);
        }
        if (global.json) {
            print_safety_snapshot_json(snapshot, active_mask, manifest, filter_domain, filter_id);
        } else {
            std::printf("global: session=%u revision=%u estop_latch=%u proxy_flags=0x%x\n",
                        snapshot.global.global_session_id, snapshot.global.state_revision,
                        snapshot.global.global_estop_latch, snapshot.global.proxy_flags);
            for (uint32_t id = 0u; id < CORD_SAFETY_MAX_DOMAINS; ++id) {
                if ((active_mask & (1u << id)) == 0u) {
                    continue;
                }
                if (filter_domain && id != filter_id) {
                    continue;
                }
                const cord_domain_safety_t& entry = snapshot.domains[id];
                std::string name = (id == 0u) ? std::string("main") : ("domain_" + std::to_string(id));
                for (const cord::tools::ManifestDomain& manifest_domain : manifest.domains) {
                    if (manifest_domain.domain_id == id && !manifest_domain.name.empty()) {
                        name = manifest_domain.name;
                        break;
                    }
                }
                std::printf("%s: id=%u session=%u fsm=%s flags=0x%x epoch=%u revision=%u\n", name.c_str(), id,
                            entry.domain_session_id, fsm_state_name(entry.domain_fsm_state),
                            entry.domain_flags, entry.active_epoch, entry.domain_revision);
            }
        }
        return static_cast<int>(cord::tools::ToolExitCode::Ok);
    }
    /* 回退到控制面 state_get RPC */
    const ControlRequest request = make_control_request(manifest, "state_get", domain, std::string(), false);
    const cord::tools::RpcResult result =
        cord::tools::call_control_service(request.service, request.request_json, global.timeout_ms, false);
    if (!result.transport_ok) {
        return emit_error(global, result.exit_code, result.message);
    }
    if (global.json) {
        if (!result.raw_response.empty()) {
            std::printf("%s\n", result.raw_response.c_str());
        } else {
            std::printf("%s\n", cord::tools::format_rpc_result_json(result).c_str());
        }
        std::fflush(stdout);
    } else {
        std::printf("accepted=%s reason_code=%s message=%s\n", result.accepted ? "true" : "false",
                    result.reason_code.c_str(), result.message.c_str());
    }
    return result.exit_code;
}

int command_state_set(const GlobalOptions& global, const std::vector<std::string>& args) {
    if (args.empty()) {
        return emit_error(global, 2, "usage: cordctl state set <disabled|holding|run|estop>");
    }
    const std::string state = args[0];
    if (state != "disabled" && state != "holding" && state != "run" && state != "estop") {
        return emit_error(global, 2, "invalid state: " + state);
    }
    std::string domain = "all";
    for (size_t i = 1u; i < args.size(); ++i) {
        if (args[i] == "--domain") {
            if (!next_arg(args, i, domain)) {
                return emit_error(global, 2, "--domain requires a value");
            }
        } else {
            return emit_error(global, 2, "unexpected state set argument: " + args[i]);
        }
    }
    const bool emergency = (state == "estop" || state == "disabled");
    const cord::tools::ManifestSnapshot manifest = cord::tools::scan_manifest_dir();
    const std::string extra = "\"state\":" + cord::tools::json_escape_string(state);
    const ControlRequest request = make_control_request(manifest, "state_set", domain, extra, emergency);
    return execute_rpc(global, request.service, request.request_json, emergency);
}

/* ------------------------------------------------------------------------- */
/* 子命令：chan / watch                                                       */
/* ------------------------------------------------------------------------- */

int command_chan(const GlobalOptions& global, const std::vector<std::string>& args) {
    return cord::tools::run_chan_command(global.json, args);
}

int command_watch(const GlobalOptions& global, const std::vector<std::string>& args) {
    return cord::tools::run_watch_command(global.json, args);
}

/* ------------------------------------------------------------------------- */
/* 子命令：calibrate / fault / mech / limit / sdo / power / diag              */
/* ------------------------------------------------------------------------- */

int command_calibrate(const GlobalOptions& global, const std::vector<std::string>& args) {
    if (args.empty()) {
        return emit_error(global, 2, "usage: cordctl calibrate <zero|verify|restore-factory|backup-list>");
    }
    const std::string action = args[0];
    if (action == "backup-list") {
        const char* dir_path = "/etc/cord/factory-calib";
        DIR* dir = ::opendir(dir_path);
        std::vector<std::string> files;
        if (dir != nullptr) {
            struct dirent* entry = nullptr;
            while ((entry = ::readdir(dir)) != nullptr) {
                const std::string name(entry->d_name);
                if (name == "." || name == "..") {
                    continue;
                }
                files.push_back(name);
            }
            ::closedir(dir);
        }
        std::sort(files.begin(), files.end());
        if (global.json) {
            std::string out = "{\"factory_calib_dir\":\"";
            out += dir_path;
            out += "\",\"files\":[";
            for (size_t i = 0u; i < files.size(); ++i) {
                if (i > 0u) {
                    out += ",";
                }
                out += cord::tools::json_escape_string(files[i]);
            }
            out += "]}";
            std::printf("%s\n", out.c_str());
            std::fflush(stdout);
        } else {
            for (const std::string& file : files) {
                std::printf("%s/%s\n", dir_path, file.c_str());
            }
        }
        return 0;
    }
    if (action != "zero" && action != "verify" && action != "restore-factory") {
        return emit_error(global, 2, "invalid calibrate action: " + action);
    }
    std::string domain = "all";
    std::string axis;
    for (size_t i = 1u; i < args.size(); ++i) {
        if (args[i] == "--domain") {
            if (!next_arg(args, i, domain)) {
                return emit_error(global, 2, "--domain requires a value");
            }
        } else if (args[i] == "--axis") {
            if (!next_arg(args, i, axis)) {
                return emit_error(global, 2, "--axis requires a value");
            }
        } else {
            return emit_error(global, 2, "unexpected calibrate argument: " + args[i]);
        }
    }
    std::string extra = "\"action\":" + cord::tools::json_escape_string(action);
    if (!axis.empty()) {
        uint32_t axis_number = 0u;
        if (parse_u32_text(axis, axis_number)) {
            extra += ",\"axis\":" + std::to_string(axis_number);
        } else {
            extra += ",\"axis\":" + cord::tools::json_escape_string(axis);
        }
    }
    const cord::tools::ManifestSnapshot manifest = cord::tools::scan_manifest_dir();
    const ControlRequest request = make_control_request(manifest, "calibrate", domain, extra, false);
    return execute_rpc(global, request.service, request.request_json, false);
}

int command_fault(const GlobalOptions& global, const std::vector<std::string>& args) {
    if (args.empty()) {
        return emit_error(global, 2, "usage: cordctl fault <list|clear|snapshot> [--domain <name|all>]");
    }
    const std::string action = args[0];
    std::string op;
    if (action == "list") {
        op = "fault_list";
    } else if (action == "clear") {
        op = "fault_clear";
    } else if (action == "snapshot") {
        op = "fault_snapshot";
    } else {
        return emit_error(global, 2, "invalid fault action: " + action);
    }
    std::string domain = "all";
    for (size_t i = 1u; i < args.size(); ++i) {
        if (args[i] == "--domain") {
            if (!next_arg(args, i, domain)) {
                return emit_error(global, 2, "--domain requires a value");
            }
        } else {
            return emit_error(global, 2, "unexpected fault argument: " + args[i]);
        }
    }
    const cord::tools::ManifestSnapshot manifest = cord::tools::scan_manifest_dir();
    const ControlRequest request = make_control_request(manifest, op, domain, std::string(), false);
    return execute_rpc(global, request.service, request.request_json, false);
}

int command_mech(const GlobalOptions& global, const std::vector<std::string>& args) {
    if (args.empty()) {
        return emit_error(global, 2, "usage: cordctl mech <get|set> ...");
    }
    const std::string action = args[0];
    const cord::tools::ManifestSnapshot manifest = cord::tools::scan_manifest_dir();
    if (action == "get") {
        const ControlRequest request =
            make_control_request(manifest, "manifest_get", "all", std::string(), false);
        return execute_rpc(global, request.service, request.request_json, false);
    }
    if (action == "set") {
        if (args.size() < 3u) {
            return emit_error(global, 2, "usage: cordctl mech set <name> <solved|bypass>");
        }
        const std::string name = args[1];
        const std::string mode = args[2];
        if (mode != "solved" && mode != "bypass") {
            return emit_error(global, 2, "invalid mech mode: " + mode);
        }
        const std::string extra = "\"mech\":" + cord::tools::json_escape_string(name) +
                                  ",\"mode\":" + cord::tools::json_escape_string(mode);
        const ControlRequest request = make_control_request(manifest, "mech_mode_set", "all", extra, false);
        return execute_rpc(global, request.service, request.request_json, false);
    }
    return emit_error(global, 2, "invalid mech action: " + action);
}

int command_limit(const GlobalOptions& global, const std::vector<std::string>& args) {
    if (args.size() < 3u || args[0] != "set") {
        return emit_error(global, 2, "usage: cordctl limit set <joint> <torque_nm>");
    }
    const std::string joint = args[1];
    errno = 0;
    char* end = nullptr;
    const double torque = std::strtod(args[2].c_str(), &end);
    if (errno != 0 || end == args[2].c_str() || end == nullptr || *end != '\0' || !std::isfinite(torque) ||
        torque < 0.0) {
        return emit_error(global, 2, "invalid torque value: " + args[2]);
    }
    char torque_text[64];
    std::snprintf(torque_text, sizeof(torque_text), "%.9g", torque);
    const std::string extra =
        "\"joint\":" + cord::tools::json_escape_string(joint) + ",\"torque_nm\":" + torque_text;
    const cord::tools::ManifestSnapshot manifest = cord::tools::scan_manifest_dir();
    const ControlRequest request = make_control_request(manifest, "effort_limit_set", "all", extra, false);
    return execute_rpc(global, request.service, request.request_json, false);
}

int command_sdo(const GlobalOptions& global, const std::vector<std::string>& args) {
    if (args.size() < 4u) {
        return emit_error(global, 2, "usage: cordctl sdo <read|write> <axis> <index> <subindex> [value]");
    }
    const std::string action = args[0];
    std::string op;
    if (action == "read") {
        op = "sdo_read";
    } else if (action == "write") {
        op = "sdo_write";
    } else {
        return emit_error(global, 2, "invalid sdo action: " + action);
    }
    if (action == "write" && args.size() < 5u) {
        return emit_error(global, 2, "sdo write requires a value");
    }
    uint32_t index = 0u;
    uint32_t subindex = 0u;
    if (!parse_u32_base0(args[2], index) || !parse_u32_base0(args[3], subindex) || index > 0xFFFFu ||
        subindex > 0xFFu) {
        return emit_error(global, 2, "invalid sdo index/subindex");
    }
    std::string extra = "\"axis\":" + cord::tools::json_escape_string(args[1]) +
                        ",\"index\":" + std::to_string(index) + ",\"subindex\":" + std::to_string(subindex);
    if (action == "write") {
        const std::string value = args[4];
        errno = 0;
        char* end = nullptr;
        const long long numeric = std::strtoll(value.c_str(), &end, 0);
        if (errno == 0 && end != value.c_str() && end != nullptr && *end == '\0') {
            extra += ",\"value\":" + std::to_string(numeric);
        } else {
            extra += ",\"value\":" + cord::tools::json_escape_string(value);
        }
    }
    const cord::tools::ManifestSnapshot manifest = cord::tools::scan_manifest_dir();
    const ControlRequest request = make_control_request(manifest, op, "all", extra, false);
    return execute_rpc(global, request.service, request.request_json, false);
}

int command_power(const GlobalOptions& global, const std::vector<std::string>& args) {
    if (args.empty()) {
        return emit_error(global, 2, "usage: cordctl power <status|rail> ...");
    }
    const std::string action = args[0];
    if (action == "status") {
        cord_chan_t handle;
        std::memset(&handle, 0, sizeof(handle));
        int32_t rc = cord_chan_open(&handle, "cord/periph/power_main/state", nullptr);
        if (rc == CORD_OK) {
            cord_power_state_t state;
            std::memset(&state, 0, sizeof(state));
            rc = cord_chan_read_latest(&handle, &state, static_cast<uint32_t>(sizeof(state)), nullptr);
            cord_chan_close(&handle);
            if (rc == CORD_OK) {
                if (global.json) {
                    auto format_double = [](double value) -> std::string {
                        if (!std::isfinite(value)) {
                            return "null";
                        }
                        char buf[64];
                        std::snprintf(buf, sizeof(buf), "%.3f", value);
                        return std::string(buf);
                    };
                    const std::string bus_v = format_double(static_cast<double>(state.bus_v));
                    const std::string bus_i = format_double(static_cast<double>(state.bus_i));
                    const std::string bus_w = format_double(static_cast<double>(state.bus_w));
                    std::printf(
                        "{\"bus_v\":%s,\"bus_i\":%s,\"bus_w\":%s,\"status_flags\":%u,"
                        "\"fault_code\":%u,\"rail_enable_mask\":%u,\"estop_source_mask\":%u}\n",
                        bus_v.c_str(), bus_i.c_str(), bus_w.c_str(), state.status_flags, state.fault_code,
                        state.rail_enable_mask, state.estop_source_mask);
                    std::fflush(stdout);
                } else {
                    std::printf("bus=%.2fV %.2fA %.2fW flags=0x%x rails=0x%x\n",
                                static_cast<double>(state.bus_v), static_cast<double>(state.bus_i),
                                static_cast<double>(state.bus_w), state.status_flags, state.rail_enable_mask);
                }
                return 0;
            }
        }
        const cord::tools::ManifestSnapshot manifest = cord::tools::scan_manifest_dir();
        const ControlRequest request =
            make_control_request(manifest, "diag", "all", "\"subsystem\":\"power\"", false);
        return execute_rpc(global, request.service, request.request_json, false);
    }
    if (action == "rail") {
        if (args.size() < 3u) {
            return emit_error(global, 2, "usage: cordctl power rail <rail_id> <on|off>");
        }
        uint32_t rail_id = 0u;
        if (!parse_u32_text(args[1], rail_id)) {
            return emit_error(global, 2, "invalid rail id: " + args[1]);
        }
        bool enable = false;
        if (args[2] == "on") {
            enable = true;
        } else if (args[2] == "off") {
            enable = false;
        } else {
            return emit_error(global, 2, "rail state must be on|off");
        }
        const std::string extra =
            "\"rail\":" + std::to_string(rail_id) + ",\"enable\":" + (enable ? "true" : "false");
        const cord::tools::ManifestSnapshot manifest = cord::tools::scan_manifest_dir();
        ControlRequest request = make_control_request(manifest, "power_rail", "all", extra, false);
        const std::string periph_service = find_service_with_keyword(manifest, "periph");
        if (!periph_service.empty()) {
            request.service = periph_service;
        }
        return execute_rpc(global, request.service, request.request_json, false);
    }
    return emit_error(global, 2, "invalid power action: " + action);
}

int command_diag(const GlobalOptions& global, const std::vector<std::string>& args) {
    std::string domain = "all";
    bool full = false;
    bool linkd = false;
    for (size_t i = 0u; i < args.size(); ++i) {
        if (args[i] == "--full") {
            full = true;
        } else if (args[i] == "--linkd") {
            linkd = true;
        } else if (args[i] == "--domain") {
            if (!next_arg(args, i, domain)) {
                return emit_error(global, 2, "--domain requires a value");
            }
        } else {
            return emit_error(global, 2, "unexpected diag argument: " + args[i]);
        }
    }
    std::string extra = "\"full\":";
    extra += full ? "true" : "false";
    extra += ",\"linkd\":";
    extra += linkd ? "true" : "false";
    const cord::tools::ManifestSnapshot manifest = cord::tools::scan_manifest_dir();
    const ControlRequest request = make_control_request(manifest, "diag", domain, extra, false);
    return execute_rpc(global, request.service, request.request_json, false);
}

/* ------------------------------------------------------------------------- */
/* 子命令：up / down / status                                                 */
/* ------------------------------------------------------------------------- */

void ensure_runtime_subdir(const std::string& subdir) {
    const std::string base = cord::tools::runtime_dir();
    ::mkdir(base.c_str(), 0755);
    const std::string path = base + "/" + subdir;
    ::mkdir(path.c_str(), 0755);
}

int command_status(const GlobalOptions& global) {
    const cord::tools::ManifestSnapshot manifest = cord::tools::scan_manifest_dir();
    const std::string pid_dir = cord::tools::runtime_dir() + "/run";
    std::vector<std::pair<std::string, int>> processes;
    DIR* dir = ::opendir(pid_dir.c_str());
    if (dir != nullptr) {
        struct dirent* entry = nullptr;
        while ((entry = ::readdir(dir)) != nullptr) {
            const std::string name(entry->d_name);
            if (name.size() <= 4u || name.compare(name.size() - 4u, 4u, ".pid") != 0) {
                continue;
            }
            int fd = ::open((pid_dir + "/" + name).c_str(), O_RDONLY | O_CLOEXEC);
            if (fd < 0) {
                continue;
            }
            char buf[64];
            const ssize_t got = ::read(fd, buf, sizeof(buf) - 1u);
            ::close(fd);
            if (got <= 0) {
                continue;
            }
            buf[got] = '\0';
            const long pid = std::strtol(buf, nullptr, 10);
            bool alive = false;
            if (pid > 0) {
                alive = (::kill(static_cast<pid_t>(pid), 0) == 0);
            }
            processes.emplace_back(name.substr(0u, name.size() - 4u), static_cast<int>(pid));
            if (!alive) {
                /* 保留记录以诊断，不在 status 中清理 */
            }
        }
        ::closedir(dir);
    }
    if (global.json) {
        std::string out = "{\"shards\":[";
        for (size_t i = 0u; i < manifest.shards.size(); ++i) {
            if (i > 0u) {
                out += ",";
            }
            out += cord::tools::json_escape_string(manifest.shards[i].producer);
        }
        out += "],\"processes\":[";
        for (size_t i = 0u; i < processes.size(); ++i) {
            if (i > 0u) {
                out += ",";
            }
            out += "{\"name\":" + cord::tools::json_escape_string(processes[i].first) +
                   ",\"pid\":" + std::to_string(processes[i].second) + "}";
        }
        out += "]}";
        std::printf("%s\n", out.c_str());
        std::fflush(stdout);
    } else {
        std::printf("active shards: %zu\n", manifest.shards.size());
        for (const cord::tools::ManifestShard& shard : manifest.shards) {
            std::printf("  shard %s service=%s\n", shard.producer.c_str(), shard.control_service.c_str());
        }
        for (const auto& proc : processes) {
            std::printf("  process %s pid=%d\n", proc.first.c_str(), proc.second);
        }
    }
    return 0;
}

bool pid_file_live(const std::string& path) {
    FILE* file = std::fopen(path.c_str(), "r");
    if (file == nullptr) {
        return false;
    }
    long pid = 0;
    const int got = std::fscanf(file, "%ld", &pid);
    std::fclose(file);
    if (got != 1 || pid <= 0) {
        return false;
    }
    if (::kill(static_cast<pid_t>(pid), 0) == 0) {
        return true;
    }
    return errno == EPERM;
}

int command_up(const GlobalOptions& global, const std::vector<std::string>& args) {
    std::string config = global.config_path;
    for (size_t i = 0u; i < args.size(); ++i) {
        if (args[i] == "-c" || args[i] == "--config") {
            if (!next_arg(args, i, config)) {
                return emit_error(global, 2, "up requires a config path");
            }
        } else {
            return emit_error(global, 2, "unexpected up argument: " + args[i]);
        }
    }
    int started = 0;
    if (!config.empty()) {
        FILE* file = std::fopen(config.c_str(), "r");
        if (file == nullptr) {
            return emit_error(global, 2, "cannot open config: " + config);
        }
        ensure_runtime_subdir("run");
        const std::string pid_dir = cord::tools::runtime_dir() + "/run";
        char line[1024];
        int index = 0;
        while (std::fgets(line, sizeof(line), file) != nullptr) {
            std::string command(line);
            while (!command.empty() && (command.back() == '\n' || command.back() == '\r' ||
                                        command.back() == ' ' || command.back() == '\t')) {
                command.pop_back();
            }
            size_t start = 0u;
            while (start < command.size() && (command[start] == ' ' || command[start] == '\t')) {
                ++start;
            }
            command = command.substr(start);
            if (command.empty() || command[0] == '#') {
                continue;
            }
            if (command.rfind("- ", 0u) == 0u) {
                command = command.substr(2u);
                while (!command.empty() && (command[0] == ' ' || command[0] == '\t')) {
                    command.erase(command.begin());
                }
            }
            if (command.rfind("cmd:", 0u) != 0u) {
                continue;
            }
            command = command.substr(4u);
            while (!command.empty() && (command[0] == ' ' || command[0] == '\t')) {
                command.erase(command.begin());
            }
            if (command.size() >= 2u && ((command.front() == '"' && command.back() == '"') ||
                                         (command.front() == '\'' && command.back() == '\''))) {
                command = command.substr(1u, command.size() - 2u);
            }
            if (command.empty()) {
                continue;
            }
            char name_buf[64];
            std::snprintf(name_buf, sizeof(name_buf), "proc_%d.pid", index);
            const std::string pid_path = pid_dir + "/" + name_buf;
            if (pid_file_live(pid_path)) {
                ++index;
                continue;
            }
            const pid_t pid = ::fork();
            if (pid < 0) {
                std::fclose(file);
                return emit_error(global, 1, "fork failed");
            }
            if (pid == 0) {
                (void)::setsid();
                const int devnull = ::open("/dev/null", O_RDWR);
                if (devnull >= 0) {
                    (void)::dup2(devnull, STDIN_FILENO);
                    (void)::dup2(devnull, STDOUT_FILENO);
                    (void)::dup2(devnull, STDERR_FILENO);
                    if (devnull > 2) {
                        ::close(devnull);
                    }
                }
                ::execl("/bin/sh", "sh", "-c", command.c_str(), static_cast<char*>(nullptr));
                ::_exit(127);
            }
            FILE* pid_file = std::fopen(pid_path.c_str(), "w");
            if (pid_file != nullptr) {
                std::fprintf(pid_file, "%ld\n", static_cast<long>(pid));
                std::fclose(pid_file);
            }
            ++index;
            ++started;
        }
        std::fclose(file);
    }
    if (global.json) {
        std::printf("{\"started\":%d}\n", started);
        std::fflush(stdout);
    } else {
        std::printf("started %d process(s)\n", started);
    }
    return 0;
}

int command_down(const GlobalOptions& global) {
    const std::string pid_dir = cord::tools::runtime_dir() + "/run";
    int stopped = 0;
    DIR* dir = ::opendir(pid_dir.c_str());
    if (dir != nullptr) {
        struct dirent* entry = nullptr;
        std::vector<std::string> pid_files;
        while ((entry = ::readdir(dir)) != nullptr) {
            const std::string name(entry->d_name);
            if (name.size() > 4u && name.compare(name.size() - 4u, 4u, ".pid") == 0) {
                pid_files.push_back(pid_dir + "/" + name);
            }
        }
        ::closedir(dir);
        for (const std::string& path : pid_files) {
            FILE* file = std::fopen(path.c_str(), "r");
            if (file == nullptr) {
                continue;
            }
            long pid = 0;
            if (std::fscanf(file, "%ld", &pid) != 1 || pid <= 0) {
                std::fclose(file);
                (void)::unlink(path.c_str());
                continue;
            }
            std::fclose(file);
            const pid_t target = static_cast<pid_t>(pid);
            if (::kill(target, SIGTERM) == 0) {
                stopped += 1;
                for (int attempt = 0; attempt < 40; ++attempt) {
                    if (::kill(target, 0) != 0) {
                        break;
                    }
                    struct timespec ts;
                    ts.tv_sec = 0;
                    ts.tv_nsec = 50000000L;
                    (void)::nanosleep(&ts, nullptr);
                }
                if (::kill(target, 0) == 0) {
                    (void)::kill(target, SIGKILL);
                }
            }
            (void)::unlink(path.c_str());
        }
    }
    if (global.json) {
        std::printf("{\"stopped\":%d}\n", stopped);
        std::fflush(stdout);
    } else {
        std::printf("stopped %d process(s)\n", stopped);
    }
    return 0;
}

void print_usage() {
    std::printf(
        "usage: cordctl [--json] [--timeout-ms N] [--config PATH] [--yes] <command>\n"
        "commands:\n"
        "  rdt {compile|validate|show} ...\n"
        "  manifest show\n"
        "  chan list [--all]\n"
        "  chan info <channel>\n"
        "  chan hz <channel> [--window N] [--count M]\n"
        "  watch <channel> [--decode [auto|<pod>|raw]] [--rate-hz N] [--slot K] [--count N]\n"
        "  state {get|set} [--domain <name|all>] ...\n"
        "  calibrate {zero|verify|restore-factory|backup-list} [--domain <name>]\n"
        "  fault {list|clear|snapshot} [--domain <name|all>]\n"
        "  mech {get|set} ... / limit set ... / sdo {read|write} ...\n"
        "  power {status|rail} ... / diag [--full|--linkd] [--domain <name|all>]\n"
        "  record ... / up / down / status\n");
}

}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, handle_sigint);

    GlobalOptions global;
    std::vector<std::string> args;
    std::string parse_error;
    if (!parse_global_args(argc, argv, global, args, parse_error)) {
        return emit_error(global, 2, parse_error);
    }
    if (args.empty()) {
        return emit_error(global, 2,
                          "usage: cordctl [--json] [--timeout-ms N] [--config PATH] [--yes] <command>");
    }
    const std::string command = args[0];
    if (command == "--help" || command == "-h" || command == "help") {
        print_usage();
        return 0;
    }
    std::vector<std::string> rest(args.begin() + 1, args.end());

    if (command == "rdt") {
        return command_rdt(global, rest);
    }
    if (command == "manifest") {
        return command_manifest(global, rest);
    }
    if (command == "state") {
        if (rest.empty()) {
            return emit_error(global, 2, "usage: cordctl state <get|set> ...");
        }
        const std::string action = rest[0];
        std::vector<std::string> action_args(rest.begin() + 1, rest.end());
        if (action == "get") {
            return command_state_get(global, action_args);
        }
        if (action == "set") {
            return command_state_set(global, action_args);
        }
        return emit_error(global, 2, "invalid state action: " + action);
    }
    if (command == "chan") {
        return command_chan(global, rest);
    }
    if (command == "watch") {
        return command_watch(global, rest);
    }
    if (command == "calibrate") {
        return command_calibrate(global, rest);
    }
    if (command == "fault") {
        return command_fault(global, rest);
    }
    if (command == "mech") {
        return command_mech(global, rest);
    }
    if (command == "limit") {
        return command_limit(global, rest);
    }
    if (command == "sdo") {
        return command_sdo(global, rest);
    }
    if (command == "power") {
        return command_power(global, rest);
    }
    if (command == "diag") {
        return command_diag(global, rest);
    }
    if (command == "record") {
        return command_record(global, rest);
    }
    if (command == "up") {
        return command_up(global, rest);
    }
    if (command == "down") {
        return command_down(global);
    }
    if (command == "status") {
        return command_status(global);
    }
    return emit_error(global, 2, "unknown command: " + command);
}
