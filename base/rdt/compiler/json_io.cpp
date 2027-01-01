// 确定性 JSON 序列化实现。
#include "json_io.hpp"

#include <charconv>
#include <cmath>
#include <cstdio>

namespace cord::rdt {

namespace {

std::string format_double(double v) {
    if (v == 0.0) {
        return "0.0";
    }
    char buf[64];
    auto res = std::to_chars(buf, buf + sizeof(buf), v);
    if (res.ec != std::errc()) {
        return "0.0";
    }
    std::string s(buf, res.ptr);
    if (s.find('.') == std::string::npos && s.find('e') == std::string::npos &&
        s.find('E') == std::string::npos) {
        s += ".0";
    }
    return s;
}

void escape_string(const std::string& s, std::string& out) {
    out.push_back('"');
    for (unsigned char c : s) {
        switch (c) {
        case '"':
            out += "\\\"";
            break;
        case '\\':
            out += "\\\\";
            break;
        case '\b':
            out += "\\b";
            break;
        case '\f':
            out += "\\f";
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
            if (c < 0x20u) {
                char buf[8];
                std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned>(c));
                out += buf;
            } else {
                out.push_back(static_cast<char>(c));
            }
        }
    }
    out.push_back('"');
}

void write_indent(std::string& out, int level) {
    for (int i = 0; i < level; ++i) {
        out += "  ";
    }
}

void write_value(const Value& v, std::string& out, bool pretty, int level) {
    switch (v.type) {
    case VType::Null:
        out += "null";
        break;
    case VType::Bool:
        out += v.b ? "true" : "false";
        break;
    case VType::Int:
        out += std::to_string(v.i);
        break;
    case VType::Uint:
        out += std::to_string(v.u);
        break;
    case VType::Double:
        out += format_double(v.d);
        break;
    case VType::Str:
        escape_string(v.s, out);
        break;
    case VType::Seq: {
        if (v.seq.empty()) {
            out += "[]";
            break;
        }
        out.push_back('[');
        if (pretty) {
            out.push_back('\n');
        }
        for (std::size_t i = 0; i < v.seq.size(); ++i) {
            if (pretty) {
                write_indent(out, level + 1);
            }
            write_value(v.seq[i], out, pretty, level + 1);
            if (i + 1 < v.seq.size()) {
                out.push_back(',');
            }
            if (pretty) {
                out.push_back('\n');
            }
        }
        if (pretty) {
            write_indent(out, level);
        }
        out.push_back(']');
        break;
    }
    case VType::Map: {
        if (v.map.empty()) {
            out += "{}";
            break;
        }
        out.push_back('{');
        if (pretty) {
            out.push_back('\n');
        }
        for (std::size_t i = 0; i < v.map.size(); ++i) {
            if (pretty) {
                write_indent(out, level + 1);
            }
            escape_string(v.map[i].first, out);
            out += pretty ? ": " : ":";
            write_value(v.map[i].second, out, pretty, level + 1);
            if (i + 1 < v.map.size()) {
                out.push_back(',');
            }
            if (pretty) {
                out.push_back('\n');
            }
        }
        if (pretty) {
            write_indent(out, level);
        }
        out.push_back('}');
        break;
    }
    }
}

}  // namespace

std::string to_json(const Value& v, bool pretty) {
    std::string out;
    write_value(v, out, pretty, 0);
    if (pretty) {
        out.push_back('\n');
    }
    return out;
}

}  // namespace cord::rdt
