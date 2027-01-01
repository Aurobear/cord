// 确定性 JSON 序列化（固定键顺序、跨架构稳定浮点文本）。
#pragma once

#include "yaml_parser.hpp"

#include <string>

namespace cord::rdt {

// 将 Value 序列化为确定性紧凑/缩进 JSON（整数十进制、浮点最短往返且 -0.0 归零）。
std::string to_json(const Value& v, bool pretty = true);

}  // namespace cord::rdt
