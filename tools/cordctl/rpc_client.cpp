/**
 * @file rpc_client.cpp
 * @brief 控制面 SVC_RING 信封发送与应答解析实现。
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "rpc_client.hpp"

#include <cord/error.h>
#include <cord/service.h>
#include <cord/version.h>

#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unistd.h>
#include <vector>

namespace cord::tools {
namespace {

void skip_ws(const std::string& text, size_t& pos) {
    while (pos < text.size()) {
        const char ch = text[pos];
        if (ch == ' ' || ch == '\t' || ch == '\n' || ch == '\r') {
            ++pos;
        } else {
            break;
        }
    }
}

bool skip_string(const std::string& text, size_t& pos) {
    if (pos >= text.size() || text[pos] != '"') {
        return false;
    }
    ++pos;
    while (pos < text.size()) {
        const char ch = text[pos++];
        if (ch == '\\') {
            if (pos >= text.size()) {
                return false;
            }
            ++pos;
            continue;
        }
        if (ch == '"') {
            return true;
        }
    }
    return false;
}

bool parse_string_token(const std::string& text, size_t& pos, std::string& out) {
    if (pos >= text.size() || text[pos] != '"') {
        return false;
    }
    ++pos;
    out.clear();
    while (pos < text.size()) {
        const char ch = text[pos++];
        if (ch == '"') {
            return true;
        }
        if (ch != '\\') {
            out.push_back(ch);
            continue;
        }
        if (pos >= text.size()) {
            return false;
        }
        const char esc = text[pos++];
        switch (esc) {
        case '"':
            out.push_back('"');
            break;
        case '\\':
            out.push_back('\\');
            break;
        case '/':
            out.push_back('/');
            break;
        case 'b':
            out.push_back('\b');
            break;
        case 'f':
            out.push_back('\f');
            break;
        case 'n':
            out.push_back('\n');
            break;
        case 'r':
            out.push_back('\r');
            break;
        case 't':
            out.push_back('\t');
            break;
        case 'u': {
            if (pos + 4u > text.size()) {
                return false;
            }
            pos += 4u;
            out.push_back('?');
            break;
        }
        default:
            out.push_back(esc);
            break;
        }
    }
    return false;
}

constexpr int kMaxJsonDepth = 64;

bool skip_value(const std::string& text, size_t& pos, int depth);

bool skip_object(const std::string& text, size_t& pos, int depth) {
    if (depth > kMaxJsonDepth || pos >= text.size() || text[pos] != '{') {
        return false;
    }
    ++pos;
    skip_ws(text, pos);
    if (pos < text.size() && text[pos] == '}') {
        ++pos;
        return true;
    }
    while (pos < text.size()) {
        skip_ws(text, pos);
        if (!skip_string(text, pos)) {
            return false;
        }
        skip_ws(text, pos);
        if (pos >= text.size() || text[pos] != ':') {
            return false;
        }
        ++pos;
        skip_ws(text, pos);
        if (!skip_value(text, pos, depth + 1)) {
            return false;
        }
        skip_ws(text, pos);
        if (pos >= text.size()) {
            return false;
        }
        if (text[pos] == ',') {
            ++pos;
            continue;
        }
        if (text[pos] == '}') {
            ++pos;
            return true;
        }
        return false;
    }
    return false;
}

bool skip_array(const std::string& text, size_t& pos, int depth) {
    if (depth > kMaxJsonDepth || pos >= text.size() || text[pos] != '[') {
        return false;
    }
    ++pos;
    skip_ws(text, pos);
    if (pos < text.size() && text[pos] == ']') {
        ++pos;
        return true;
    }
    while (pos < text.size()) {
        skip_ws(text, pos);
        if (!skip_value(text, pos, depth + 1)) {
            return false;
        }
        skip_ws(text, pos);
        if (pos >= text.size()) {
            return false;
        }
        if (text[pos] == ',') {
            ++pos;
            continue;
        }
        if (text[pos] == ']') {
            ++pos;
            return true;
        }
        return false;
    }
    return false;
}

bool skip_value(const std::string& text, size_t& pos, int depth) {
    if (depth > kMaxJsonDepth || pos >= text.size()) {
        return false;
    }
    const char ch = text[pos];
    if (ch == '"') {
        return skip_string(text, pos);
    }
    if (ch == '{') {
        return skip_object(text, pos, depth);
    }
    if (ch == '[') {
        return skip_array(text, pos, depth);
    }
    const size_t start = pos;
    while (pos < text.size()) {
        const char c = text[pos];
        if (c == ',' || c == '}' || c == ']' || c == ' ' || c == '\t' || c == '\n' || c == '\r') {
            break;
        }
        ++pos;
    }
    return pos > start;
}

bool find_top_field(const std::string& json, const std::string& key, size_t& value_pos) {
    size_t pos = 0u;
    skip_ws(json, pos);
    if (pos >= json.size() || json[pos] != '{') {
        return false;
    }
    ++pos;
    skip_ws(json, pos);
    if (pos < json.size() && json[pos] == '}') {
        return false;
    }
    while (pos < json.size()) {
        skip_ws(json, pos);
        std::string member_name;
        if (!parse_string_token(json, pos, member_name)) {
            return false;
        }
        skip_ws(json, pos);
        if (pos >= json.size() || json[pos] != ':') {
            return false;
        }
        ++pos;
        skip_ws(json, pos);
        if (member_name == key) {
            value_pos = pos;
            return true;
        }
        if (!skip_value(json, pos, 0)) {
            return false;
        }
        skip_ws(json, pos);
        if (pos < json.size() && json[pos] == ',') {
            ++pos;
            continue;
        }
        return false;
    }
    return false;
}

}  // namespace

std::string json_escape_string(const std::string& text) {
    std::string out;
    out.reserve(text.size() + 2u);
    out.push_back('"');
    for (char ch : text) {
        switch (ch) {
        case '"':
            out += "\\\"";
            break;
        case '\\':
            out += "\\\\";
            break;
        case '\n':
            out += "\\n";
            break;
        case '\r':
            out += "\\r";
            break;
        case '\t':
            out += "\\t";
            break;
        default:
            if (static_cast<unsigned char>(ch) < 0x20u) {
                char buf[8];
                std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned int>(ch));
                out += buf;
            } else {
                out.push_back(ch);
            }
            break;
        }
    }
    out.push_back('"');
    return out;
}

std::string make_request_id() {
    static std::atomic<uint64_t> counter{0u};
    const uint64_t seq = counter.fetch_add(1u, std::memory_order_relaxed);
    const long pid = static_cast<long>(::getpid());
    return std::to_string(pid) + "-" + std::to_string(cord_now_mono_ns()) + "-" + std::to_string(seq);
}

int32_t reason_code_to_exit(const std::string& reason_code, bool accepted) {
    if (accepted && (reason_code.empty() || reason_code == "ok")) {
        return static_cast<int32_t>(ToolExitCode::Ok);
    }
    if (reason_code == "ok") {
        return accepted ? static_cast<int32_t>(ToolExitCode::Ok)
                        : static_cast<int32_t>(ToolExitCode::Rejected);
    }
    if (reason_code == "invalid_argument" || reason_code == "not_supported" || reason_code == "inval" ||
        reason_code == "INVAL" || reason_code == "invalid" || reason_code == "range") {
        return static_cast<int32_t>(ToolExitCode::UsageError);
    }
    if (reason_code == "state_rejected" || reason_code == "session_mismatch" ||
        reason_code == "revision_conflict") {
        return static_cast<int32_t>(ToolExitCode::Rejected);
    }
    if (reason_code == "timeout" || reason_code == "TIMEOUT") {
        return static_cast<int32_t>(ToolExitCode::Timeout);
    }
    if (reason_code == "busy" || reason_code == "perm" || reason_code == "PERM" ||
        reason_code == "permission" || reason_code == "permission_denied" || reason_code == "perm_denied") {
        return static_cast<int32_t>(ToolExitCode::LockConflict);
    }
    if (reason_code == "hardware_fault" || reason_code == "hardware" || reason_code == "corrupt" ||
        reason_code == "corrupt_data" || reason_code == "CORRUPT") {
        return static_cast<int32_t>(ToolExitCode::Hardware);
    }
    if (reason_code == "schema_mismatch" || reason_code == "layout_mismatch" ||
        reason_code == "abi_mismatch" || reason_code == "SCHEMA_MISMATCH" ||
        reason_code == "LAYOUT_MISMATCH" || reason_code == "ABI_MISMATCH" || reason_code == "hash_mismatch") {
        return static_cast<int32_t>(ToolExitCode::HashMismatch);
    }
    return accepted ? static_cast<int32_t>(ToolExitCode::Ok)
                    : static_cast<int32_t>(ToolExitCode::InternalError);
}

int32_t cord_error_to_exit(int32_t rc) {
    switch (rc) {
    case CORD_ERR_NOENT:
    case CORD_ERR_PEER_DEAD:
        return static_cast<int32_t>(ToolExitCode::Unreachable);
    case CORD_ERR_TIMEOUT:
        return static_cast<int32_t>(ToolExitCode::Timeout);
    case CORD_ERR_BUSY:
    case CORD_ERR_PERM:
        return static_cast<int32_t>(ToolExitCode::LockConflict);
    case CORD_ERR_INVAL:
    case CORD_ERR_RANGE:
    case CORD_ERR_UNSUPPORTED:
        return static_cast<int32_t>(ToolExitCode::UsageError);
    case CORD_ERR_SCHEMA_MISMATCH:
    case CORD_ERR_LAYOUT_MISMATCH:
    case CORD_ERR_ABI_MISMATCH:
        return static_cast<int32_t>(ToolExitCode::HashMismatch);
    case CORD_ERR_CORRUPT:
        return static_cast<int32_t>(ToolExitCode::Hardware);
    case CORD_ERR_SESSION_CHANGED:
        return static_cast<int32_t>(ToolExitCode::Rejected);
    default:
        return static_cast<int32_t>(ToolExitCode::InternalError);
    }
}

bool parse_json_string_field(const std::string& json, const std::string& key, std::string& out) {
    size_t pos = 0u;
    if (!find_top_field(json, key, pos)) {
        return false;
    }
    return parse_string_token(json, pos, out);
}

bool parse_json_bool_field(const std::string& json, const std::string& key, bool& out) {
    size_t pos = 0u;
    if (!find_top_field(json, key, pos)) {
        return false;
    }
    if (json.compare(pos, 4u, "true") == 0) {
        out = true;
        return true;
    }
    if (json.compare(pos, 5u, "false") == 0) {
        out = false;
        return true;
    }
    return false;
}

bool parse_json_u32_field(const std::string& json, const std::string& key, uint32_t& out) {
    size_t pos = 0u;
    if (!find_top_field(json, key, pos)) {
        return false;
    }
    const size_t start = pos;
    while (pos < json.size() && json[pos] >= '0' && json[pos] <= '9') {
        ++pos;
    }
    if (pos == start) {
        return false;
    }
    if (pos < json.size()) {
        const char next = json[pos];
        if (next != ' ' && next != '\t' && next != '\n' && next != '\r' && next != ',' && next != '}' &&
            next != ']') {
            return false;
        }
    }
    errno = 0;
    char* end = nullptr;
    const std::string number = json.substr(start, pos - start);
    const unsigned long long value = std::strtoull(number.c_str(), &end, 10);
    if (errno != 0 || end == number.c_str() || end == nullptr || *end != '\0' || value > 0xFFFFFFFFULL) {
        return false;
    }
    out = static_cast<uint32_t>(value);
    return true;
}

RpcResult call_control_service(const std::string& service_name, const std::string& request_json,
                               uint32_t timeout_ms, bool emergency_slot) {
    RpcResult result;
    result.used_emergency_slot = emergency_slot;

    cord_svc_t handle;
    std::memset(&handle, 0, sizeof(handle));
    cord_svc_opts_t opts = CORD_SVC_OPTS_INIT;
    opts.struct_size = static_cast<uint32_t>(sizeof(opts));
    if (emergency_slot) {
        opts.flags = CORD_SVC_F_EMERGENCY_SLOT;
    }
    int32_t rc = cord_svc_open(&handle, service_name.c_str(), &opts);
    if (rc != CORD_OK) {
        result.transport_ok = false;
        result.transport_error = rc;
        result.exit_code = cord_error_to_exit(rc);
        result.message = std::string("service open failed: ") + cord_err_str(rc);
        return result;
    }
    std::vector<uint8_t> response(65536u);
    uint32_t response_bytes = 0u;
    rc = cord_svc_call(&handle, request_json.data(), static_cast<uint32_t>(request_json.size()),
                       response.data(), static_cast<uint32_t>(response.size()), &response_bytes, timeout_ms);
    cord_svc_close(&handle);
    if (rc != CORD_OK) {
        result.transport_ok = false;
        result.transport_error = rc;
        result.exit_code = cord_error_to_exit(rc);
        result.message = std::string("service call failed: ") + cord_err_str(rc);
        return result;
    }
    result.transport_ok = true;
    result.raw_response.assign(reinterpret_cast<const char*>(response.data()),
                               static_cast<size_t>(response_bytes));
    (void)parse_json_bool_field(result.raw_response, "accepted", result.accepted);
    (void)parse_json_string_field(result.raw_response, "reason_code", result.reason_code);
    (void)parse_json_string_field(result.raw_response, "message", result.message);
    (void)parse_json_u32_field(result.raw_response, "current_revision", result.current_revision);
    result.exit_code = reason_code_to_exit(result.reason_code, result.accepted);
    return result;
}

std::string format_rpc_result_json(const RpcResult& result) {
    std::string out = "{";
    out += "\"transport_ok\":";
    out += result.transport_ok ? "true" : "false";
    out += ",\"exit_code\":" + std::to_string(result.exit_code);
    out += ",\"accepted\":";
    out += result.accepted ? "true" : "false";
    out += ",\"reason_code\":" + json_escape_string(result.reason_code);
    out += ",\"current_revision\":" + std::to_string(result.current_revision);
    out += ",\"message\":" + json_escape_string(result.message);
    out += ",\"emergency_slot\":";
    out += result.used_emergency_slot ? "true" : "false";
    out.push_back('}');
    return out;
}

}  // namespace cord::tools
