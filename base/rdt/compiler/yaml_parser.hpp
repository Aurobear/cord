// 自包含严格 YAML 1.2 子集解析器与通用值树。
#pragma once

#include "common.hpp"

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace cord::rdt {

enum class VType { Null, Bool, Int, Uint, Double, Str, Seq, Map };

struct Value {
    VType type = VType::Null;
    bool b = false;
    int64_t i = 0;
    uint64_t u = 0;
    double d = 0.0;
    std::string s;
    std::vector<Value> seq;
    std::vector<std::pair<std::string, Value>> map;
    int line = 0;

    bool is_null() const { return type == VType::Null; }
    bool is_map() const { return type == VType::Map; }
    bool is_seq() const { return type == VType::Seq; }
    bool is_str() const { return type == VType::Str; }
    bool is_int() const { return type == VType::Int; }
    bool is_uint() const { return type == VType::Uint; }
    bool is_double() const { return type == VType::Double; }
    bool is_bool() const { return type == VType::Bool; }
    bool is_number() const { return type == VType::Int || type == VType::Uint || type == VType::Double; }

    const Value* find(const std::string& key) const {
        if (type != VType::Map) {
            return nullptr;
        }
        for (const auto& kv : map) {
            if (kv.first == key) {
                return &kv.second;
            }
        }
        return nullptr;
    }
    Value* find_mut(const std::string& key) {
        if (type != VType::Map) {
            return nullptr;
        }
        for (auto& kv : map) {
            if (kv.first == key) {
                return &kv.second;
            }
        }
        return nullptr;
    }
    bool has(const std::string& key) const { return find(key) != nullptr; }
    void erase(const std::string& key) {
        if (type != VType::Map) {
            return;
        }
        for (std::size_t idx = 0; idx < map.size(); ++idx) {
            if (map[idx].first == key) {
                map.erase(map.begin() + static_cast<std::ptrdiff_t>(idx));
                return;
            }
        }
    }
    void set(const std::string& key, Value v) {
        if (type != VType::Map) {
            type = VType::Map;
        }
        for (auto& kv : map) {
            if (kv.first == key) {
                kv.second = std::move(v);
                return;
            }
        }
        map.emplace_back(key, std::move(v));
    }
    double as_double() const {
        if (type == VType::Double) {
            return d;
        }
        if (type == VType::Int) {
            return static_cast<double>(i);
        }
        if (type == VType::Uint) {
            return static_cast<double>(u);
        }
        return 0.0;
    }
    int64_t as_int() const {
        if (type == VType::Int) {
            return i;
        }
        if (type == VType::Uint) {
            return static_cast<int64_t>(u);
        }
        if (type == VType::Double) {
            return static_cast<int64_t>(d);
        }
        return 0;
    }
    std::string as_string() const { return type == VType::Str ? s : std::string(); }
};

struct ParseOptions {
    std::size_t max_bytes = kMaxInputBytes;
    int max_depth = 32;
};

// 解析 YAML 文本；成功返回 true 并写入 out，失败返回 false 并收集诊断。
bool parse_yaml(const std::string& text, const std::string& path, const ParseOptions& opts, Value& out,
                Diagnostics& diag);

// 解析 JSON 文本（用于 abi_slots.json）；成功返回 true。
bool parse_json(const std::string& text, const std::string& path, const ParseOptions& opts, Value& out,
                Diagnostics& diag);

}  // namespace cord::rdt
