/**
 * @file cord/sim_backend.h
 * @brief 物理引擎无关的纯 C11/C++20 可插拔仿真后端 ABI。
 *
 * 唯一职责：冻结 cord-simd 与内置/动态物理引擎后端（kinematic / MuJoCo /
 * 未来 Isaac / Gazebo / Genesis）之间的创建、复位、步进与能力查询契约。
 * 严禁包含 POSIX/Linux 头、STL、异常或私有厂商标识。
 */

#ifndef CORD_SIM_BACKEND_H
#define CORD_SIM_BACKEND_H

#include "cord/error.h"
#include "cord/hal/driver.h"
#include "cord/version.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_SIM_BACKEND_ABI_VERSION CORD_ABI_VERSION
#define CORD_SIM_BACKEND_MODEL_PATH_BYTES 256u
#define CORD_SIM_BACKEND_EXTRA_ARGS_BYTES 256u

/* 支持模式位图：bit n 表示支持 CORD_ACT_MODE_* == n（0..5） */
#define CORD_SIM_BACKEND_MODE_BIT(mode) (1u << (mode))

/* 后端创建配置（536B，零隐式 padding） */
typedef struct cord_sim_backend_cfg_s {
    uint32_t struct_size;
    uint32_t actuator_count;
    uint32_t imu_count;
    uint32_t flags;
    uint64_t step_dt_ns;
    char model_path[CORD_SIM_BACKEND_MODEL_PATH_BYTES];
    char extra_args[CORD_SIM_BACKEND_EXTRA_ARGS_BYTES];
} cord_sim_backend_cfg_t;

CORD_STATIC_ASSERT(sizeof(cord_sim_backend_cfg_t) == 536u, "cord_sim_backend_cfg_t must be 536B");
CORD_STATIC_ASSERT(offsetof(cord_sim_backend_cfg_t, model_path) == 24u, "model_path must start at offset 24");

/*
 * 物理引擎后端函数表（纯 C ABI）。
 *   - step() 必须对 out_states[0..state_count) 与 out_imu[0..imu_count) 全量清零后填写；
 *     非法模式/NaN/Inf 指令必须强制按 CORD_ACT_MODE_DISABLE 处理。
 *   - get_caps() 返回支持模式位图（CORD_SIM_BACKEND_MODE_BIT 组合）。
 */
typedef struct cord_sim_backend_ops_s {
    uint32_t abi_version;
    uint32_t struct_size;
    const char* name;
    int32_t (*create)(const cord_sim_backend_cfg_t* cfg, void** out_ctx);
    void (*destroy)(void* ctx);
    int32_t (*reset)(void* ctx);
    int32_t (*step)(void* ctx, const cord_hal_mech_cmd_t* cmds, uint32_t cmd_count,
                    cord_hal_mech_state_t* out_states, uint32_t state_count, cord_imu_t* out_imu,
                    uint32_t imu_count);
    int32_t (*get_caps)(const void* ctx, uint32_t* out_supported_modes_mask);
} cord_sim_backend_ops_t;

CORD_STATIC_ASSERT(offsetof(cord_sim_backend_ops_t, name) == 8u, "name must start at offset 8");

/* 动态插件唯一导出符号（隐藏其余全部内部符号） */
CORD_ABI_EXPORT const cord_sim_backend_ops_t* cord_sim_backend_plugin_entry(void);

#ifdef __cplusplus
}
#endif

#endif /* CORD_SIM_BACKEND_H */
