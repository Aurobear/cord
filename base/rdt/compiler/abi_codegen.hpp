// 从 os/contracts/abi_slots.json 单源生成 C11/C++20 静态断言校验程序。
#pragma once

#include "common.hpp"
#include "yaml_parser.hpp"

#include <string>

namespace cord::rdt {

// 生成并原子落盘 out_c 与 out_cpp 两个完整可编译程序。
bool emit_abi_check(const Value& abi, const std::string& abi_path, const std::string& out_c,
                    const std::string& out_cpp, Diagnostics& diag);

}  // namespace cord::rdt
