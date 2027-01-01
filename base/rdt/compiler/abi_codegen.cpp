// ABI 静态断言代码生成实现（零外部依赖，fail-closed 纯文本生成）。
#include "abi_codegen.hpp"

#include <set>
#include <string>
#include <utility>
#include <vector>

namespace cord::rdt {

namespace {

std::string get_str(const Value& v, const std::string& key) {
    const Value* p = v.find(key);
    if (p != nullptr && p->is_str()) {
        return p->s;
    }
    return std::string();
}

bool get_int_field(const Value& v, const std::string& key, int64_t& out) {
    const Value* p = v.find(key);
    if (p == nullptr || !p->is_int()) {
        return false;
    }
    out = p->i;
    return true;
}

std::string generate_source(const Value& abi, const std::string& abi_path, Diagnostics& diag) {
    std::string out;
    out += "/* CordOS ABI 静态断言自动生成文件（请勿手工编辑） */\n";
    out += "/* 来源: " + abi_path + " */\n";
    out += "#include <stddef.h>\n";
    out += "#include <stdint.h>\n";
    out += "#include \"cord/cord.h\"\n";

    int64_t abi_major = 0;
    int64_t abi_minor = 0;
    if (!get_int_field(abi, "abi_major", abi_major) || !get_int_field(abi, "abi_minor", abi_minor)) {
        diag.add("RDT_E111", abi_path, "abi_slots.json 缺少整数 abi_major/abi_minor");
    }

    const Value* structs = abi.find("structs");
    if (structs == nullptr || !structs->is_seq() || structs->seq.empty()) {
        diag.add("RDT_E111", abi_path, "abi_slots.json structs 必须为非空序列");
        structs = nullptr;
    }
    const Value* constants = abi.find("constants");
    if (constants == nullptr || !constants->is_seq() || constants->seq.empty()) {
        diag.add("RDT_E111", abi_path, "abi_slots.json constants 必须为非空序列");
        constants = nullptr;
    }
    const Value* pods = abi.find("pod_slot_types");
    if (pods == nullptr || !pods->is_map() || pods->map.empty()) {
        diag.add("RDT_E111", abi_path, "abi_slots.json pod_slot_types 必须为非空映射");
        pods = nullptr;
    }

    // 按 structs[].header 去重 include
    std::set<std::string> headers;
    if (structs != nullptr) {
        for (const Value& s : structs->seq) {
            std::string h = get_str(s, "header");
            if (h.empty()) {
                diag.add("RDT_E111", abi_path, "structs 条目缺少 header");
                continue;
            }
            headers.insert(h);
        }
    }
    for (const std::string& h : headers) {
        out += "#include \"" + h + "\"\n";
    }
    out += "\n";

    // 兼容宏：若头文件未定义 CORD_ABI_VERSION_MAJOR/MINOR，则映射至 CORD_ABI_MAJOR/MINOR
    out += "#ifndef CORD_ABI_VERSION_MAJOR\n";
    out += "#define CORD_ABI_VERSION_MAJOR CORD_ABI_MAJOR\n";
    out += "#endif\n";
    out += "#ifndef CORD_ABI_VERSION_MINOR\n";
    out += "#define CORD_ABI_VERSION_MINOR CORD_ABI_MINOR\n";
    out += "#endif\n\n";

    out +=
        "CORD_STATIC_ASSERT(CORD_ABI_VERSION_MAJOR == " + std::to_string(abi_major) + "u, \"abi_major\");\n";
    out += "CORD_STATIC_ASSERT(CORD_ABI_VERSION_MINOR == " + std::to_string(abi_minor) +
           "u, \"abi_minor\");\n\n";

    // 常量断言
    if (constants != nullptr) {
        for (const Value& c : constants->seq) {
            std::string name = get_str(c, "name");
            int64_t val = 0;
            if (name.empty() || !get_int_field(c, "value", val)) {
                diag.add("RDT_E111", abi_path, "constants 条目缺少 name 或 value 非整数");
                continue;
            }
            out += "CORD_STATIC_ASSERT((int64_t)(" + name + ") == (int64_t)(" + std::to_string(val) +
                   "), \"constant " + name + "\");\n";
        }
    }
    out += "\n";

    // pod_slot_types 尺寸断言（按 c_struct+stride 去重）
    if (pods != nullptr) {
        std::set<std::pair<std::string, int64_t>> seen;
        for (const auto& kv : pods->map) {
            if (!kv.second.is_map()) {
                diag.add("RDT_E111", abi_path, "pod_slot_types." + kv.first + " 必须为映射");
                continue;
            }
            std::string cstruct = get_str(kv.second, "c_struct");
            int64_t stride = 0;
            if (cstruct.empty() || !get_int_field(kv.second, "stride_bytes", stride)) {
                diag.add("RDT_E111", abi_path,
                         "pod_slot_types." + kv.first + " 缺少 c_struct 或 stride_bytes 非整数");
                continue;
            }
            if (!seen.insert(std::make_pair(cstruct, stride)).second) {
                continue;
            }
            out += "CORD_STATIC_ASSERT(sizeof(" + cstruct + ") == " + std::to_string(stride) +
                   "u, \"pod_slot_types " + kv.first + "\");\n";
        }
    }
    out += "\n";

    // 结构体尺寸、对齐与字段偏移断言
    if (structs != nullptr) {
        for (const Value& s : structs->seq) {
            std::string name = get_str(s, "name");
            int64_t size = 0;
            int64_t align = 0;
            if (name.empty() || !get_int_field(s, "size", size) || !get_int_field(s, "align", align)) {
                diag.add("RDT_E111", abi_path, "structs 条目缺少 name 或 size/align 非整数");
                continue;
            }
            out += "CORD_STATIC_ASSERT(sizeof(" + name + ") == " + std::to_string(size) + "u, \"sizeof " +
                   name + "\");\n";
            out += "CORD_STATIC_ASSERT(CORD_ALIGNOF(" + name + ") == " + std::to_string(align) +
                   "u, \"alignof " + name + "\");\n";
            const Value* fields = s.find("fields");
            if (fields != nullptr && fields->is_seq()) {
                for (const Value& f : fields->seq) {
                    std::string fname = get_str(f, "name");
                    int64_t off = 0;
                    if (fname.empty() || !get_int_field(f, "offset", off)) {
                        diag.add("RDT_E111", abi_path, "structs." + name + " 字段缺少 name 或 offset 非整数");
                        continue;
                    }
                    out += "CORD_STATIC_ASSERT(offsetof(" + name + ", " + fname +
                           ") == " + std::to_string(off) + "u, \"offsetof " + name + "." + fname + "\");\n";
                }
            }
            out += "\n";
        }
    }

    out += "int main(void) { return 0; }\n";
    return out;
}

}  // namespace

bool emit_abi_check(const Value& abi, const std::string& abi_path, const std::string& out_c,
                    const std::string& out_cpp, Diagnostics& diag) {
    std::string src = generate_source(abi, abi_path, diag);
    if (!diag.empty()) {
        return false;
    }
    if (!write_file_atomic(out_c, src, diag)) {
        return false;
    }
    if (!write_file_atomic(out_cpp, src, diag)) {
        return false;
    }
    return true;
}

}  // namespace cord::rdt
