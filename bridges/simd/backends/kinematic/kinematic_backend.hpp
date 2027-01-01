/**
 * @file kinematic_backend.hpp
 * @brief 内置零依赖运动学/弹簧阻尼物理后端（cord-simd --backend kinematic）。
 *
 * 唯一职责：实现 cord_sim_backend_ops_t 纯 C ABI 函数表；确定性无随机数、
 * 无墙钟、无堆分配热路径，支持 DISABLE/CSP/CSV/CST/MIT/HOLD、力矩限幅与
 * NaN/Inf 拒绝强制 DISABLE。
 */

#pragma once

#include <cord/sim_backend.h>

namespace cord::simd {

/* 返回内置 kinematic 后端静态函数表（进程内直连，无需 dlopen） */
const cord_sim_backend_ops_t* create_kinematic_backend_ops() noexcept;

}  // namespace cord::simd
