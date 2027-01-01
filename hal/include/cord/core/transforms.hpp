/**
 * @file cord/core/transforms.hpp
 * @brief L1 平台无关同步并联机构变换纯核心接口（cord-hald 与 cord-mujocod 静态同源）。
 */

#pragma once

#include <cstdint>

#include "cord/hal/transform.h"

namespace cord::core {

struct ParallelAnkleConfig {
    double   d_bar = 0.045;      /* 左右推杆水平半距 (m) */
    double   l_arm = 0.045;      /* 驱动曲柄有效臂长 (m) */
    double   side_sign = 1.0;    /* 左脚 +1.0 / 右脚 -1.0 */
    double   pitch_min = -0.85;
    double   pitch_max = 0.65;
    double   roll_min = -0.35;
    double   roll_max = 0.35;
    double   min_sigma = 1e-3;
    uint32_t max_iterations = 20u;
};

/* 返回 parallel_ankle_2dof 的静态纯 C 函数表指针 */
const cord_hal_transform_ops_t* parallel_ankle_2dof_ops() noexcept;

/* 按 RDT transform kind 名称查找静态注册表（无堆分配、无全局可变状态） */
const cord_hal_transform_ops_t* find_transform_ops(const char* kind) noexcept;

}  // namespace cord::core
