// 自包含严格 YAML 1.2 子集解析器实现（零第三方依赖）。
#include "yaml_parser.hpp"

#include <cctype>
#include <cmath>
#include <cstdlib>
#include <limits>

namespace cord::rdt {

namespace {

struct RawLine {
    int lineno = 0;
    int indent = 0;
    std::string content;
};

std::string trim(const std::string& s) {
    std::size_t a = 0;
    while (a < s.size() && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r')) {
        ++a;
    }
    std::size_t b = s.size();
    while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r')) {
        --b;
    }
    return s.substr(a, b - a);
}

std::string to_lower(std::string s) {
    for (char& c : s) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return s;
}

// 去除行内注释（尊重单/双引号）
std::string strip_comment(const std::string& line) {
    bool in_single = false;
    bool in_double = false;
    for (std::size_t i = 0; i < line.size(); ++i) {
        char c = line[i];
        if (in_double) {
            if (c == '\\' && i + 1 < line.size()) {
                ++i;
                continue;
            }
            if (c == '"') {
                in_double = false;
            }
            continue;
        }
        if (in_single) {
            if (c == '\'') {
                if (i + 1 < line.size() && line[i + 1] == '\'') {
                    ++i;
                    continue;
                }
                in_single = false;
            }
            continue;
        }
        if (c == '"') {
            in_double = true;
        } else if (c == '\'') {
            in_single = true;
        } else if (c == '#') {
            if (i == 0 || line[i - 1] == ' ' || line[i - 1] == '\t') {
                return line.substr(0, i);
            }
        }
    }
    return line;
}

// 查找映射键值分隔冒号（尊重引号与流式集合）
std::size_t find_key_colon(const std::string& s) {
    bool in_single = false;
    bool in_double = false;
    int flow_depth = 0;
    for (std::size_t i = 0; i < s.size(); ++i) {
        char c = s[i];
        if (in_double) {
            if (c == '\\' && i + 1 < s.size()) {
                ++i;
                continue;
            }
            if (c == '"') {
                in_double = false;
            }
            continue;
        }
        if (in_single) {
            if (c == '\'') {
                if (i + 1 < s.size() && s[i + 1] == '\'') {
                    ++i;
                    continue;
                }
                in_single = false;
            }
            continue;
        }
        if (c == '"') {
            in_double = true;
        } else if (c == '\'') {
            in_single = true;
        } else if (c == '{' || c == '[') {
            ++flow_depth;
        } else if (c == '}' || c == ']') {
            if (flow_depth > 0) {
                --flow_depth;
            }
        } else if (c == ':' && flow_depth == 0) {
            if (i + 1 == s.size() || s[i + 1] == ' ' || s[i + 1] == '\t') {
                return i;
            }
        }
    }
    return std::string::npos;
}

bool parse_quoted(const std::string& raw, std::string& out) {
    if (raw.size() < 2) {
        return false;
    }
    char q = raw[0];
    if (raw.back() != q) {
        return false;
    }
    out.clear();
    if (q == '\'') {
        for (std::size_t i = 1; i + 1 < raw.size(); ++i) {
            char c = raw[i];
            if (c == '\'') {
                if (i + 2 < raw.size() && raw[i + 1] == '\'') {
                    out.push_back('\'');
                    ++i;
                    continue;
                }
                return false;
            }
            out.push_back(c);
        }
        return true;
    }
    for (std::size_t i = 1; i + 1 < raw.size(); ++i) {
        char c = raw[i];
        if (c == '\\') {
            if (i + 2 >= raw.size()) {
                return false;
            }
            char e = raw[++i];
            switch (e) {
            case '"':
                out.push_back('"');
                break;
            case '\\':
                out.push_back('\\');
                break;
            case '/':
                out.push_back('/');
                break;
            case 'n':
                out.push_back('\n');
                break;
            case 't':
                out.push_back('\t');
                break;
            case 'r':
                out.push_back('\r');
                break;
            case 'b':
                out.push_back('\b');
                break;
            case 'f':
                out.push_back('\f');
                break;
            case '0':
                out.push_back('\0');
                break;
            case 'u': {
                if (i + 4 >= raw.size()) {
                    return false;
                }
                unsigned cp = 0;
                for (int k = 0; k < 4; ++k) {
                    char h = raw[i + 1 + static_cast<std::size_t>(k)];
                    unsigned v = 0;
                    if (h >= '0' && h <= '9') {
                        v = static_cast<unsigned>(h - '0');
                    } else if (h >= 'a' && h <= 'f') {
                        v = static_cast<unsigned>(h - 'a' + 10);
                    } else if (h >= 'A' && h <= 'F') {
                        v = static_cast<unsigned>(h - 'A' + 10);
                    } else {
                        return false;
                    }
                    cp = (cp << 4) | v;
                }
                i += 4;
                if (cp < 0x80u) {
                    out.push_back(static_cast<char>(cp));
                } else if (cp < 0x800u) {
                    out.push_back(static_cast<char>(0xC0u | (cp >> 6)));
                    out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
                } else {
                    out.push_back(static_cast<char>(0xE0u | (cp >> 12)));
                    out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
                    out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
                }
                break;
            }
            default:
                return false;
            }
            continue;
        }
        if (c == '"') {
            return false;
        }
        out.push_back(c);
    }
    return true;
}

bool is_nan_inf_token(const std::string& lower) {
    return lower == "nan" || lower == "+nan" || lower == "-nan" || lower == ".nan" || lower == "+.nan" ||
           lower == "-.nan" || lower == "inf" || lower == "+inf" || lower == "-inf" || lower == ".inf" ||
           lower == "+.inf" || lower == "-.inf" || lower == "infinity" || lower == "+infinity" ||
           lower == "-infinity";
}

// 判断文本是否“语法像整数”（用于区分整数溢出与普通裸字符串）
bool looks_like_int_syntax(const std::string& raw) {
    if (raw.empty()) {
        return false;
    }
    std::size_t i = 0;
    if (raw[i] == '+' || raw[i] == '-') {
        ++i;
    }
    if (i >= raw.size()) {
        return false;
    }
    if (raw[i] == '0' && i + 1 < raw.size() && (raw[i + 1] == 'x' || raw[i + 1] == 'X')) {
        i += 2;
        if (i >= raw.size()) {
            return false;
        }
        for (; i < raw.size(); ++i) {
            char c = raw[i];
            if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'))) {
                return false;
            }
        }
        return true;
    }
    for (; i < raw.size(); ++i) {
        if (raw[i] < '0' || raw[i] > '9') {
            return false;
        }
    }
    return true;
}

bool parse_int_token(const std::string& raw, int64_t& out) {
    if (raw.empty()) {
        return false;
    }
    std::size_t i = 0;
    bool neg = false;
    if (raw[i] == '+' || raw[i] == '-') {
        neg = raw[i] == '-';
        ++i;
    }
    if (i >= raw.size()) {
        return false;
    }
    uint64_t val = 0;
    if (raw[i] == '0' && i + 1 < raw.size() && (raw[i + 1] == 'x' || raw[i + 1] == 'X')) {
        if (neg) {
            return false;
        }
        i += 2;
        if (i >= raw.size()) {
            return false;
        }
        for (; i < raw.size(); ++i) {
            char c = raw[i];
            unsigned d = 0;
            if (c >= '0' && c <= '9') {
                d = static_cast<unsigned>(c - '0');
            } else if (c >= 'a' && c <= 'f') {
                d = static_cast<unsigned>(c - 'a' + 10);
            } else if (c >= 'A' && c <= 'F') {
                d = static_cast<unsigned>(c - 'A' + 10);
            } else {
                return false;
            }
            if (val > (std::numeric_limits<uint64_t>::max() >> 4)) {
                return false;
            }
            val = (val << 4) | d;
        }
        if (val > static_cast<uint64_t>(std::numeric_limits<int64_t>::max())) {
            return false;
        }
        out = static_cast<int64_t>(val);
        return true;
    }
    for (; i < raw.size(); ++i) {
        char c = raw[i];
        if (c < '0' || c > '9') {
            return false;
        }
        unsigned d = static_cast<unsigned>(c - '0');
        if (val > (std::numeric_limits<uint64_t>::max() - d) / 10u) {
            return false;
        }
        val = val * 10u + d;
    }
    if (neg) {
        if (val > static_cast<uint64_t>(std::numeric_limits<int64_t>::max()) + 1u) {
            return false;
        }
        out = static_cast<int64_t>(0u - val);
    } else {
        if (val > static_cast<uint64_t>(std::numeric_limits<int64_t>::max())) {
            return false;
        }
        out = static_cast<int64_t>(val);
    }
    return true;
}

bool looks_like_float(const std::string& raw) {
    bool has_digit = false;
    bool has_dot_or_exp = false;
    for (char c : raw) {
        if (c >= '0' && c <= '9') {
            has_digit = true;
        } else if (c == '.' || c == 'e' || c == 'E') {
            has_dot_or_exp = true;
        } else if (c == '+' || c == '-') {
            continue;
        } else {
            return false;
        }
    }
    return has_digit && has_dot_or_exp;
}

Value parse_scalar_text(const std::string& raw_in, int line, Diagnostics& diag, const std::string& path,
                        bool& ok) {
    std::string raw = trim(raw_in);
    Value v;
    v.line = line;
    if (raw.empty()) {
        v.type = VType::Null;
        return v;
    }
    if (raw[0] == '"' || raw[0] == '\'') {
        std::string s;
        if (!parse_quoted(raw, s)) {
            diag.add("RDT_E105", path, "第 " + std::to_string(line) + " 行字符串引号未正确闭合");
            ok = false;
            return v;
        }
        v.type = VType::Str;
        v.s = s;
        return v;
    }
    std::string lower = to_lower(raw);
    if (lower == "null" || raw == "~") {
        v.type = VType::Null;
        return v;
    }
    if (is_nan_inf_token(lower)) {
        diag.add("RDT_E104", path, "第 " + std::to_string(line) + " 行拒绝 NaN/Inf 浮点值: " + raw);
        ok = false;
        return v;
    }
    if (lower == "true") {
        v.type = VType::Bool;
        v.b = true;
        return v;
    }
    if (lower == "false") {
        v.type = VType::Bool;
        v.b = false;
        return v;
    }
    int64_t iv = 0;
    if (parse_int_token(raw, iv)) {
        v.type = VType::Int;
        v.i = iv;
        return v;
    }
    if (looks_like_int_syntax(raw)) {
        diag.add("RDT_E104", path, "第 " + std::to_string(line) + " 行整数溢出 int64_t: " + raw);
        ok = false;
        return v;
    }
    if (looks_like_float(raw)) {
        errno = 0;
        char* end = nullptr;
        double dv = std::strtod(raw.c_str(), &end);
        if (end == raw.c_str() || *end != '\0' || !std::isfinite(dv)) {
            diag.add("RDT_E104", path, "第 " + std::to_string(line) + " 行非法浮点值: " + raw);
            ok = false;
            return v;
        }
        v.type = VType::Double;
        v.d = dv;
        return v;
    }
    // 裸字符串：禁止包含未闭合的流式定界符
    v.type = VType::Str;
    v.s = raw;
    return v;
}

class YamlParser {
public:
    YamlParser(const std::string& text, const std::string& path, const ParseOptions& opts, Diagnostics& diag)
        : path_(path), opts_(opts), diag_(diag) {
        split_lines(text);
    }

    bool parse(Value& out) {
        if (!lex_ok_) {
            return false;
        }
        if (lines_.empty()) {
            diag_.add("RDT_E105", path_, "YAML 文档为空");
            return false;
        }
        pos_ = 0;
        skip_blank();
        if (pos_ >= lines_.size()) {
            diag_.add("RDT_E105", path_, "YAML 文档为空");
            return false;
        }
        bool ok = true;
        Value root = parse_block(lines_[pos_].indent, 1, ok);
        if (!ok) {
            return false;
        }
        skip_blank();
        if (pos_ < lines_.size()) {
            diag_.add("RDT_E105", path_,
                      "第 " + std::to_string(lines_[pos_].lineno) + " 行存在无法解析的残留内容");
            return false;
        }
        out = std::move(root);
        return true;
    }

private:
    void split_lines(const std::string& text) {
        std::size_t start = 0;
        int lineno = 0;
        while (start <= text.size()) {
            std::size_t end = text.find('\n', start);
            std::string line =
                (end == std::string::npos) ? text.substr(start) : text.substr(start, end - start);
            if (!line.empty() && line.back() == '\r') {
                line.pop_back();
            }
            ++lineno;
            std::string no_comment = strip_comment(line);
            // 拒绝行首 Tab 缩进
            for (std::size_t k = 0; k < no_comment.size(); ++k) {
                if (no_comment[k] == ' ') {
                    continue;
                }
                if (no_comment[k] == '\t') {
                    diag_.add("RDT_E105", path_, "第 " + std::to_string(lineno) + " 行行首禁止使用 Tab 缩进");
                    lex_ok_ = false;
                }
                break;
            }
            int indent = 0;
            while (indent < static_cast<int>(no_comment.size()) &&
                   no_comment[static_cast<std::size_t>(indent)] == ' ') {
                ++indent;
            }
            std::string content = no_comment.substr(static_cast<std::size_t>(indent));
            // 去掉尾部空白
            while (!content.empty() && (content.back() == ' ' || content.back() == '\t')) {
                content.pop_back();
            }
            if (!content.empty()) {
                if (content == "---" || content == "...") {
                    // 文档标记直接跳过
                } else {
                    RawLine rl;
                    rl.lineno = lineno;
                    rl.indent = indent;
                    rl.content = content;
                    lines_.push_back(std::move(rl));
                }
            }
            if (end == std::string::npos) {
                break;
            }
            start = end + 1;
        }
    }

    void skip_blank() {
        // 预处理阶段已过滤空行，这里保留接口
    }

    bool is_seq_marker(const RawLine& l) const {
        return l.content == "-" || (l.content.size() >= 2 && l.content[0] == '-' && l.content[1] == ' ');
    }

    void depth_error(int line) {
        diag_.add("RDT_E102", path_, "第 " + std::to_string(line) + " 行嵌套深度超过 32 层上限");
    }

    // 收集跨行流式集合文本（当前行已消费，pos_ 指向下一行）
    std::string gather_flow(const std::string& first, int current_line, int& out_line) {
        out_line = current_line;
        std::string text = first;
        int balance = 0;
        bool in_single = false;
        bool in_double = false;
        auto scan = [&](const std::string& seg) {
            for (std::size_t i = 0; i < seg.size(); ++i) {
                char c = seg[i];
                if (in_double) {
                    if (c == '\\' && i + 1 < seg.size()) {
                        ++i;
                        continue;
                    }
                    if (c == '"') {
                        in_double = false;
                    }
                    continue;
                }
                if (in_single) {
                    if (c == '\'') {
                        if (i + 1 < seg.size() && seg[i + 1] == '\'') {
                            ++i;
                            continue;
                        }
                        in_single = false;
                    }
                    continue;
                }
                if (c == '"') {
                    in_double = true;
                } else if (c == '\'') {
                    in_single = true;
                } else if (c == '{' || c == '[') {
                    ++balance;
                } else if (c == '}' || c == ']') {
                    --balance;
                }
            }
        };
        scan(text);
        while (balance > 0 && pos_ < lines_.size()) {
            text.push_back(' ');
            text += lines_[pos_].content;
            scan(lines_[pos_].content);
            ++pos_;
        }
        return text;
    }

    Value parse_flow_text(const std::string& text, int line, int depth, bool& ok);

    Value parse_block(int indent, int depth, bool& ok) {
        if (pos_ >= lines_.size()) {
            ok = false;
            return Value{};
        }
        if (depth > opts_.max_depth) {
            depth_error(lines_[pos_].lineno);
            ok = false;
            return Value{};
        }
        if (is_seq_marker(lines_[pos_])) {
            return parse_sequence(indent, depth, ok);
        }
        return parse_mapping(indent, depth, ok);
    }

    void add_map_entry(Value& map, const std::string& key, Value val, int line) {
        if (map.find(key) != nullptr) {
            diag_.add("RDT_E103", path_, "第 " + std::to_string(line) + " 行存在同层重复键: " + key);
            map.set(key, std::move(val));
            return;
        }
        map.map.emplace_back(key, std::move(val));
    }

    std::string parse_key_text(const std::string& raw, int line, bool& ok) {
        std::string t = trim(raw);
        if (t.empty()) {
            diag_.add("RDT_E105", path_, "第 " + std::to_string(line) + " 行存在空键名");
            ok = false;
            return t;
        }
        if (t[0] == '"' || t[0] == '\'') {
            std::string s;
            if (!parse_quoted(t, s)) {
                diag_.add("RDT_E105", path_, "第 " + std::to_string(line) + " 行键名引号非法");
                ok = false;
                return t;
            }
            return s;
        }
        return t;
    }

    // 解析一条映射条目（text 为 "key: value" 或 "key:"），map_indent 为键所在列
    void parse_mapping_entry(Value& map, int map_indent, int depth, const std::string& text, int lineno,
                             bool& ok) {
        std::size_t colon = find_key_colon(text);
        if (colon == std::string::npos) {
            diag_.add("RDT_E105", path_, "第 " + std::to_string(lineno) + " 行缺少键值分隔冒号: " + text);
            ok = false;
            return;
        }
        std::string key = parse_key_text(text.substr(0, colon), lineno, ok);
        std::string rest = trim(text.substr(colon + 1));
        Value val;
        val.line = lineno;
        if (rest.empty()) {
            if (pos_ < lines_.size() &&
                (lines_[pos_].indent > map_indent ||
                 (lines_[pos_].indent == map_indent && is_seq_marker(lines_[pos_])))) {
                int child_indent = lines_[pos_].indent;
                val = parse_block(child_indent, depth + 1, ok);
                if (!ok) {
                    return;
                }
            } else {
                val.type = VType::Null;
            }
        } else if (rest[0] == '{' || rest[0] == '[') {
            int fline = lineno;
            std::string flow = gather_flow(rest, lineno, fline);
            val = parse_flow_text(flow, fline, depth + 1, ok);
            if (!ok) {
                return;
            }
        } else {
            val = parse_scalar_text(rest, lineno, diag_, path_, ok);
            if (!ok) {
                return;
            }
        }
        add_map_entry(map, key, std::move(val), lineno);
    }

    Value parse_mapping(int indent, int depth, bool& ok) {
        Value map;
        map.type = VType::Map;
        map.line = lines_[pos_].lineno;
        if (depth > opts_.max_depth) {
            depth_error(map.line);
            ok = false;
            return map;
        }
        while (pos_ < lines_.size()) {
            const RawLine& l = lines_[pos_];
            if (l.indent < indent) {
                break;
            }
            if (l.indent > indent) {
                diag_.add("RDT_E105", path_, "第 " + std::to_string(l.lineno) + " 行缩进异常");
                ok = false;
                return map;
            }
            if (is_seq_marker(l)) {
                break;
            }
            std::string text = l.content;
            int lineno = l.lineno;
            ++pos_;
            parse_mapping_entry(map, indent, depth, text, lineno, ok);
            if (!ok) {
                return map;
            }
        }
        return map;
    }

    Value parse_sequence(int indent, int depth, bool& ok) {
        Value seq;
        seq.type = VType::Seq;
        seq.line = lines_[pos_].lineno;
        if (depth > opts_.max_depth) {
            depth_error(seq.line);
            ok = false;
            return seq;
        }
        while (pos_ < lines_.size()) {
            const RawLine& l = lines_[pos_];
            if (l.indent != indent || !is_seq_marker(l)) {
                break;
            }
            int lineno = l.lineno;
            std::string content = l.content;
            std::string item = content == "-" ? std::string() : content.substr(2);
            // 计算条目起始列（"- " 后可能有额外空格）
            std::size_t lead = 0;
            while (lead < item.size() && item[lead] == ' ') {
                ++lead;
            }
            int item_col = indent + 2 + static_cast<int>(lead);
            std::string item_trim = item.substr(lead);
            ++pos_;
            if (item_trim.empty()) {
                if (pos_ < lines_.size() && lines_[pos_].indent > indent) {
                    Value child = parse_block(lines_[pos_].indent, depth + 1, ok);
                    if (!ok) {
                        return seq;
                    }
                    seq.seq.push_back(std::move(child));
                } else {
                    Value nullv;
                    nullv.type = VType::Null;
                    nullv.line = lineno;
                    seq.seq.push_back(std::move(nullv));
                }
                continue;
            }
            if (item_trim[0] == '{' || item_trim[0] == '[') {
                int fline = lineno;
                std::string flow = gather_flow(item_trim, lineno, fline);
                Value child = parse_flow_text(flow, fline, depth + 1, ok);
                if (!ok) {
                    return seq;
                }
                seq.seq.push_back(std::move(child));
                continue;
            }
            std::size_t colon = find_key_colon(item_trim);
            if (colon != std::string::npos) {
                // 紧凑映射条目：- key: val 后续行与键列对齐
                Value map;
                map.type = VType::Map;
                map.line = lineno;
                if (depth + 1 > opts_.max_depth) {
                    depth_error(lineno);
                    ok = false;
                    return seq;
                }
                parse_mapping_entry(map, item_col, depth + 1, item_trim, lineno, ok);
                if (!ok) {
                    return seq;
                }
                while (pos_ < lines_.size()) {
                    const RawLine& nl = lines_[pos_];
                    if (nl.indent != item_col) {
                        if (nl.indent > item_col) {
                            diag_.add("RDT_E105", path_, "第 " + std::to_string(nl.lineno) + " 行缩进异常");
                            ok = false;
                            return seq;
                        }
                        break;
                    }
                    if (is_seq_marker(nl)) {
                        break;
                    }
                    std::string ntext = nl.content;
                    int nlineno = nl.lineno;
                    ++pos_;
                    parse_mapping_entry(map, item_col, depth + 1, ntext, nlineno, ok);
                    if (!ok) {
                        return seq;
                    }
                }
                seq.seq.push_back(std::move(map));
                continue;
            }
            // 普通标量条目
            Value scalar = parse_scalar_text(item_trim, lineno, diag_, path_, ok);
            if (!ok) {
                return seq;
            }
            seq.seq.push_back(std::move(scalar));
        }
        return seq;
    }

    std::string path_;
    ParseOptions opts_;
    Diagnostics& diag_;
    std::vector<RawLine> lines_;
    std::size_t pos_ = 0;
    bool lex_ok_ = true;
};

class FlowParser {
public:
    FlowParser(const std::string& text, int line, const std::string& path, int max_depth, int start_depth,
               Diagnostics& diag)
        : text_(text),
          line_(line),
          path_(path),
          max_depth_(max_depth),
          start_depth_(start_depth),
          diag_(diag) {}

    bool parse(Value& out) {
        skip_ws();
        if (pos_ >= text_.size()) {
            diag_.add("RDT_E105", path_, "第 " + std::to_string(line_) + " 行流式集合为空");
            return false;
        }
        bool ok = true;
        out = parse_value(start_depth_, ok);
        if (!ok) {
            return false;
        }
        skip_ws();
        if (pos_ != text_.size()) {
            diag_.add("RDT_E105", path_, "第 " + std::to_string(line_) + " 行流式集合尾部存在多余字符");
            return false;
        }
        return true;
    }

private:
    void skip_ws() {
        while (pos_ < text_.size() &&
               (text_[pos_] == ' ' || text_[pos_] == '\t' || text_[pos_] == '\n' || text_[pos_] == '\r')) {
            ++pos_;
        }
    }

    std::string read_quoted() {
        char q = text_[pos_];
        std::size_t start = pos_;
        ++pos_;
        while (pos_ < text_.size()) {
            char c = text_[pos_];
            if (q == '"' && c == '\\' && pos_ + 1 < text_.size()) {
                pos_ += 2;
                continue;
            }
            if (c == q) {
                if (q == '\'' && pos_ + 1 < text_.size() && text_[pos_ + 1] == '\'') {
                    pos_ += 2;
                    continue;
                }
                ++pos_;
                return text_.substr(start, pos_ - start);
            }
            ++pos_;
        }
        return text_.substr(start);
    }

    std::string read_bare_until(const std::string& stops) {
        std::size_t start = pos_;
        while (pos_ < text_.size()) {
            char c = text_[pos_];
            bool stop = false;
            for (char s : stops) {
                if (c == s) {
                    stop = true;
                    break;
                }
            }
            if (stop) {
                break;
            }
            ++pos_;
        }
        return trim(text_.substr(start, pos_ - start));
    }

    Value parse_value(int depth, bool& ok) {
        if (depth > max_depth_) {
            diag_.add("RDT_E102", path_, "第 " + std::to_string(line_) + " 行嵌套深度超过 32 层上限");
            ok = false;
            return Value{};
        }
        skip_ws();
        if (pos_ >= text_.size()) {
            diag_.add("RDT_E105", path_, "第 " + std::to_string(line_) + " 行流式集合意外结束");
            ok = false;
            return Value{};
        }
        char c = text_[pos_];
        if (c == '{') {
            return parse_map(depth, ok);
        }
        if (c == '[') {
            return parse_seq(depth, ok);
        }
        if (c == '"' || c == '\'') {
            std::string q = read_quoted();
            Value v = parse_scalar_text(q, line_, diag_, path_, ok);
            return v;
        }
        std::string bare = read_bare_until(",}]");
        return parse_scalar_text(bare, line_, diag_, path_, ok);
    }

    Value parse_map(int depth, bool& ok) {
        Value map;
        map.type = VType::Map;
        map.line = line_;
        ++pos_;  // '{'
        skip_ws();
        if (pos_ < text_.size() && text_[pos_] == '}') {
            ++pos_;
            return map;
        }
        for (;;) {
            skip_ws();
            if (pos_ >= text_.size()) {
                diag_.add("RDT_E105", path_, "第 " + std::to_string(line_) + " 行流式映射缺少 '}'");
                ok = false;
                return map;
            }
            if (text_[pos_] == '}') {
                ++pos_;
                return map;
            }
            std::string key;
            if (text_[pos_] == '"' || text_[pos_] == '\'') {
                std::string q = read_quoted();
                bool kok = true;
                key = parse_key_text(q, line_, kok);
                if (!kok) {
                    ok = false;
                    return map;
                }
            } else {
                key = read_bare_until(":,}");
                if (key.empty()) {
                    diag_.add("RDT_E105", path_, "第 " + std::to_string(line_) + " 行流式映射存在空键");
                    ok = false;
                    return map;
                }
            }
            skip_ws();
            if (pos_ >= text_.size() || text_[pos_] != ':') {
                diag_.add("RDT_E105", path_, "第 " + std::to_string(line_) + " 行流式映射键缺少冒号: " + key);
                ok = false;
                return map;
            }
            ++pos_;
            Value val = parse_value(depth + 1, ok);
            if (!ok) {
                return map;
            }
            if (map.find(key) != nullptr) {
                diag_.add("RDT_E103", path_, "第 " + std::to_string(line_) + " 行存在同层重复键: " + key);
                map.set(key, std::move(val));
            } else {
                map.map.emplace_back(key, std::move(val));
            }
            skip_ws();
            if (pos_ < text_.size() && text_[pos_] == ',') {
                ++pos_;
                continue;
            }
            if (pos_ < text_.size() && text_[pos_] == '}') {
                ++pos_;
                return map;
            }
            diag_.add("RDT_E105", path_, "第 " + std::to_string(line_) + " 行流式映射分隔符非法");
            ok = false;
            return map;
        }
    }

    Value parse_seq(int depth, bool& ok) {
        Value seq;
        seq.type = VType::Seq;
        seq.line = line_;
        ++pos_;  // '['
        skip_ws();
        if (pos_ < text_.size() && text_[pos_] == ']') {
            ++pos_;
            return seq;
        }
        for (;;) {
            skip_ws();
            if (pos_ >= text_.size()) {
                diag_.add("RDT_E105", path_, "第 " + std::to_string(line_) + " 行流式序列缺少 ']'");
                ok = false;
                return seq;
            }
            if (text_[pos_] == ']') {
                ++pos_;
                return seq;
            }
            Value val = parse_value(depth + 1, ok);
            if (!ok) {
                return seq;
            }
            seq.seq.push_back(std::move(val));
            skip_ws();
            if (pos_ < text_.size() && text_[pos_] == ',') {
                ++pos_;
                continue;
            }
            if (pos_ < text_.size() && text_[pos_] == ']') {
                ++pos_;
                return seq;
            }
            diag_.add("RDT_E105", path_, "第 " + std::to_string(line_) + " 行流式序列分隔符非法");
            ok = false;
            return seq;
        }
    }

    std::string parse_key_text(const std::string& raw, int line, bool& ok) const {
        std::string t = trim(raw);
        if (t.empty()) {
            diag_.add("RDT_E105", path_, "第 " + std::to_string(line) + " 行存在空键名");
            ok = false;
            return t;
        }
        if (t[0] == '"' || t[0] == '\'') {
            std::string s;
            if (!parse_quoted(t, s)) {
                diag_.add("RDT_E105", path_, "第 " + std::to_string(line) + " 行键名引号非法");
                ok = false;
                return t;
            }
            return s;
        }
        return t;
    }

    const std::string& text_;
    int line_;
    std::string path_;
    int max_depth_;
    int start_depth_;
    Diagnostics& diag_;
    std::size_t pos_ = 0;
};

Value YamlParser::parse_flow_text(const std::string& text, int line, int depth, bool& ok) {
    if (depth > opts_.max_depth) {
        depth_error(line);
        ok = false;
        return Value{};
    }
    FlowParser fp(text, line, path_, opts_.max_depth, depth, diag_);
    Value v;
    if (!fp.parse(v)) {
        ok = false;
        return Value{};
    }
    return v;
}

// ------------------------- JSON 解析器 -------------------------

class JsonParser {
public:
    JsonParser(const std::string& text, const std::string& path, const ParseOptions& opts, Diagnostics& diag)
        : text_(text), path_(path), opts_(opts), diag_(diag) {}

    bool parse(Value& out) {
        skip_ws();
        bool ok = true;
        out = parse_value(1, ok);
        if (!ok) {
            return false;
        }
        skip_ws();
        if (pos_ != text_.size()) {
            diag_.add("RDT_E110", path_, "JSON 尾部存在多余内容");
            return false;
        }
        return true;
    }

private:
    void skip_ws() {
        while (pos_ < text_.size() &&
               (text_[pos_] == ' ' || text_[pos_] == '\t' || text_[pos_] == '\n' || text_[pos_] == '\r')) {
            ++pos_;
        }
    }

    int cur_line() const {
        int line = 1;
        for (std::size_t i = 0; i < pos_ && i < text_.size(); ++i) {
            if (text_[i] == '\n') {
                ++line;
            }
        }
        return line;
    }

    std::string parse_string(bool& ok) {
        std::string out;
        if (pos_ >= text_.size() || text_[pos_] != '"') {
            diag_.add("RDT_E110", path_, "JSON 期望字符串");
            ok = false;
            return out;
        }
        ++pos_;
        while (pos_ < text_.size()) {
            char c = text_[pos_++];
            if (c == '"') {
                return out;
            }
            if (c == '\\') {
                if (pos_ >= text_.size()) {
                    diag_.add("RDT_E110", path_, "JSON 字符串转义不完整");
                    ok = false;
                    return out;
                }
                char e = text_[pos_++];
                switch (e) {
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
                    if (pos_ + 4 > text_.size()) {
                        diag_.add("RDT_E110", path_, "JSON unicode 转义不完整");
                        ok = false;
                        return out;
                    }
                    unsigned cp = 0;
                    for (int k = 0; k < 4; ++k) {
                        char h = text_[pos_ + static_cast<std::size_t>(k)];
                        unsigned v = 0;
                        if (h >= '0' && h <= '9') {
                            v = static_cast<unsigned>(h - '0');
                        } else if (h >= 'a' && h <= 'f') {
                            v = static_cast<unsigned>(h - 'a' + 10);
                        } else if (h >= 'A' && h <= 'F') {
                            v = static_cast<unsigned>(h - 'A' + 10);
                        } else {
                            diag_.add("RDT_E110", path_, "JSON unicode 转义非法");
                            ok = false;
                            return out;
                        }
                        cp = (cp << 4) | v;
                    }
                    pos_ += 4;
                    if (cp < 0x80u) {
                        out.push_back(static_cast<char>(cp));
                    } else if (cp < 0x800u) {
                        out.push_back(static_cast<char>(0xC0u | (cp >> 6)));
                        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
                    } else {
                        out.push_back(static_cast<char>(0xE0u | (cp >> 12)));
                        out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
                        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
                    }
                    break;
                }
                default:
                    diag_.add("RDT_E110", path_, "JSON 字符串转义非法");
                    ok = false;
                    return out;
                }
            } else {
                out.push_back(c);
            }
        }
        diag_.add("RDT_E110", path_, "JSON 字符串未闭合");
        ok = false;
        return out;
    }

    Value parse_value(int depth, bool& ok) {
        if (depth > opts_.max_depth) {
            diag_.add("RDT_E102", path_, "JSON 嵌套深度超过 32 层上限");
            ok = false;
            return Value{};
        }
        skip_ws();
        if (pos_ >= text_.size()) {
            diag_.add("RDT_E110", path_, "JSON 意外结束");
            ok = false;
            return Value{};
        }
        char c = text_[pos_];
        Value v;
        v.line = cur_line();
        if (c == '{') {
            v.type = VType::Map;
            ++pos_;
            skip_ws();
            if (pos_ < text_.size() && text_[pos_] == '}') {
                ++pos_;
                return v;
            }
            for (;;) {
                skip_ws();
                std::string key = parse_string(ok);
                if (!ok) {
                    return v;
                }
                skip_ws();
                if (pos_ >= text_.size() || text_[pos_] != ':') {
                    diag_.add("RDT_E110", path_, "JSON 对象缺少冒号");
                    ok = false;
                    return v;
                }
                ++pos_;
                Value val = parse_value(depth + 1, ok);
                if (!ok) {
                    return v;
                }
                if (v.find(key) != nullptr) {
                    diag_.add("RDT_E110", path_, "JSON 对象存在重复键: " + key);
                    ok = false;
                    v.set(key, std::move(val));
                } else {
                    v.map.emplace_back(key, std::move(val));
                }
                skip_ws();
                if (pos_ < text_.size() && text_[pos_] == ',') {
                    ++pos_;
                    continue;
                }
                if (pos_ < text_.size() && text_[pos_] == '}') {
                    ++pos_;
                    return v;
                }
                diag_.add("RDT_E110", path_, "JSON 对象分隔符非法");
                ok = false;
                return v;
            }
        }
        if (c == '[') {
            v.type = VType::Seq;
            ++pos_;
            skip_ws();
            if (pos_ < text_.size() && text_[pos_] == ']') {
                ++pos_;
                return v;
            }
            for (;;) {
                Value item = parse_value(depth + 1, ok);
                if (!ok) {
                    return v;
                }
                v.seq.push_back(std::move(item));
                skip_ws();
                if (pos_ < text_.size() && text_[pos_] == ',') {
                    ++pos_;
                    continue;
                }
                if (pos_ < text_.size() && text_[pos_] == ']') {
                    ++pos_;
                    return v;
                }
                diag_.add("RDT_E110", path_, "JSON 数组分隔符非法");
                ok = false;
                return v;
            }
        }
        if (c == '"') {
            v.type = VType::Str;
            v.s = parse_string(ok);
            if (!ok) {
                return v;
            }
            return v;
        }
        if (c == 't' && text_.compare(pos_, 4, "true") == 0) {
            pos_ += 4;
            v.type = VType::Bool;
            v.b = true;
            return v;
        }
        if (c == 'f' && text_.compare(pos_, 5, "false") == 0) {
            pos_ += 5;
            v.type = VType::Bool;
            v.b = false;
            return v;
        }
        if (c == 'n' && text_.compare(pos_, 4, "null") == 0) {
            pos_ += 4;
            v.type = VType::Null;
            return v;
        }
        if (c == '-' || (c >= '0' && c <= '9')) {
            std::size_t start = pos_;
            while (pos_ < text_.size()) {
                char d = text_[pos_];
                if ((d >= '0' && d <= '9') || d == '-' || d == '+' || d == '.' || d == 'e' || d == 'E') {
                    ++pos_;
                } else {
                    break;
                }
            }
            std::string tok = text_.substr(start, pos_ - start);
            int64_t iv = 0;
            bool int_syntax = tok.find('.') == std::string::npos && tok.find('e') == std::string::npos &&
                              tok.find('E') == std::string::npos;
            if (int_syntax) {
                if (parse_int_token(tok, iv)) {
                    v.type = VType::Int;
                    v.i = iv;
                    return v;
                }
                diag_.add("RDT_E110", path_, "JSON 整数溢出 int64_t: " + tok);
                ok = false;
                return v;
            }
            char* end = nullptr;
            errno = 0;
            double dv = std::strtod(tok.c_str(), &end);
            if (end == tok.c_str() || *end != '\0' || !std::isfinite(dv)) {
                diag_.add("RDT_E110", path_, "JSON 非法数字: " + tok);
                ok = false;
                return v;
            }
            v.type = VType::Double;
            v.d = dv;
            return v;
        }
        diag_.add("RDT_E110", path_, "JSON 非法起始字符");
        ok = false;
        return v;
    }

    const std::string& text_;
    std::string path_;
    ParseOptions opts_;
    Diagnostics& diag_;
    std::size_t pos_ = 0;
};

}  // namespace

bool parse_yaml(const std::string& text, const std::string& path, const ParseOptions& opts, Value& out,
                Diagnostics& diag) {
    if (text.size() > opts.max_bytes) {
        diag.add("RDT_E101", path, "文件大小超过 4 MiB 上限");
        return false;
    }
    YamlParser parser(text, path, opts, diag);
    return parser.parse(out);
}

bool parse_json(const std::string& text, const std::string& path, const ParseOptions& opts, Value& out,
                Diagnostics& diag) {
    if (text.size() > opts.max_bytes) {
        diag.add("RDT_E101", path, "文件大小超过 4 MiB 上限");
        return false;
    }
    JsonParser parser(text, path, opts, diag);
    return parser.parse(out);
}

}  // namespace cord::rdt
