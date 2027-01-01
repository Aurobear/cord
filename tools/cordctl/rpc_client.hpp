/**
 * @file rpc_client.hpp
 * @brief 控制面 SVC_RING JSON 幂等信封客户端与冻结退出码映射。
 *
 * 唯一职责：构造请求/解析应答字段、按槽 0 急停或常规槽发送 JSON 信封，
 * 并把传输错误与 reason_code 精确映射到 cordctl 冻结退出码 0..8。
 */

#ifndef CORD_TOOLS_RPC_CLIENT_HPP
#define CORD_TOOLS_RPC_CLIENT_HPP

#include <cstdint>
#include <string>

namespace cord::tools {

enum class ToolExitCode : int32_t {
    Ok = 0,
    InternalError = 1,
    UsageError = 2,
    Unreachable = 3,
    Timeout = 4,
    Rejected = 5,
    HashMismatch = 6,
    Hardware = 7,
    LockConflict = 8,
    Interrupted = 130,
};

struct RpcResult {
    bool transport_ok = false;
    int32_t transport_error = 0;
    bool accepted = false;
    std::string reason_code;
    uint32_t current_revision = 0u;
    std::string message;
    int32_t exit_code = 1;
    std::string raw_response;
    bool used_emergency_slot = false;
};

[[nodiscard]] std::string json_escape_string(const std::string& text);
[[nodiscard]] std::string make_request_id();
[[nodiscard]] int32_t reason_code_to_exit(const std::string& reason_code, bool accepted);
[[nodiscard]] int32_t cord_error_to_exit(int32_t rc);
[[nodiscard]] bool parse_json_string_field(const std::string& json, const std::string& key, std::string& out);
[[nodiscard]] bool parse_json_bool_field(const std::string& json, const std::string& key, bool& out);
[[nodiscard]] bool parse_json_u32_field(const std::string& json, const std::string& key, uint32_t& out);
[[nodiscard]] RpcResult call_control_service(const std::string& service_name, const std::string& request_json,
                                             uint32_t timeout_ms, bool emergency_slot);
[[nodiscard]] std::string format_rpc_result_json(const RpcResult& result);

}  // namespace cord::tools

#endif /* CORD_TOOLS_RPC_CLIENT_HPP */
