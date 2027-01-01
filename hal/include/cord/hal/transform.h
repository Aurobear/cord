/**
 * @file cord/hal/transform.h
 * @brief 同步并联与肌腱耦合机构变换纯 C11 插件 ABI（cord-hald 与 cord-simd 静态共享）。
 */

#ifndef CORD_HAL_TRANSFORM_H
#define CORD_HAL_TRANSFORM_H

#include <stdint.h>

#include "cord/error.h"
#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_HAL_TRANSFORM_MAX_DOF 8u

/* 机构变换状态码 (cord_hal_transform_diag_t.status) */
#define CORD_HAL_TRANSFORM_OK           0u
#define CORD_HAL_TRANSFORM_DIM_MISMATCH 1u
#define CORD_HAL_TRANSFORM_NON_FINITE   2u
#define CORD_HAL_TRANSFORM_OUT_OF_SPACE 3u
#define CORD_HAL_TRANSFORM_SINGULARITY  4u
#define CORD_HAL_TRANSFORM_NO_CONVERGE  5u
#define CORD_HAL_TRANSFORM_INVALID_MODE 6u

/* 变换奇异度与迭代诊断（32B） */
typedef struct cord_hal_transform_diag_s {
    double   sigma_min;
    double   cond_number;
    uint32_t status;
    uint32_t iterations;
    uint32_t reserved[2];
} cord_hal_transform_diag_t;

CORD_STATIC_ASSERT(sizeof(cord_hal_transform_diag_t) == 32u,
                   "cord_hal_transform_diag_t must be 32B");

/* 同步机构变换函数表 */
typedef struct cord_hal_transform_ops_s {
    uint32_t abi_version;
    uint32_t struct_size;
    uint32_t input_dof;
    uint32_t output_dof;
    int32_t (*create)(const void* cfg, void** out_ctx);
    void (*destroy)(void* ctx);
    int32_t (*fk)(const void* ctx, const double* act_q, const double* act_dq, const double* act_tau,
                  uint32_t act_count, double* out_jnt_q, double* out_jnt_dq, double* out_jnt_tau,
                  uint32_t jnt_count, cord_hal_transform_diag_t* out_diag);
    int32_t (*ik)(const void* ctx, const double* jnt_q_des, const double* jnt_dq_des,
                  const double* jnt_tau_des, const double* jnt_q_fb, const double* act_q_fb,
                  uint32_t jnt_count, uint32_t act_count, uint32_t bypass_mode, double* out_act_q,
                  double* out_act_dq, double* out_act_tau, cord_hal_transform_diag_t* out_diag);
    int32_t (*ik_zero_pose)(const void* ctx, const double* jnt_zero, uint32_t jnt_count,
                            double* out_act_zero, uint32_t act_count,
                            cord_hal_transform_diag_t* out_diag);
} cord_hal_transform_ops_t;

#ifdef __cplusplus
}
#endif

#endif /* CORD_HAL_TRANSFORM_H */
