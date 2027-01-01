/**
 * @file mit_can_actuator.h
 * @brief 平台无关纯 C11 MIT-CAN 通用协议执行器驱动（16/12/12/12/12 位控制帧）。
 *
 * 纯核心红线：零 POSIX/Linux 头、零堆分配、零全局可变跨上下文状态；
 * 实例来自固定容量静态槽位池（CORD_ACTUATOR_MAX_INSTANCES = 64）。
 */

#ifndef CORD_MIT_CAN_ACTUATOR_H
#define CORD_MIT_CAN_ACTUATOR_H

#include "cord/error.h"
#include "cord/hal/driver.h"
#include "cord/shm_layout.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_MIT_CAN_COMPATIBLE "generic,mit-can-motor"

#ifndef CORD_ACTUATOR_MAX_INSTANCES
#define CORD_ACTUATOR_MAX_INSTANCES 64u
#endif

/* MIT-CAN 命令/反馈 8B 魔数帧尾字节 */
#define CORD_MIT_CAN_CMD_ENABLE ((uint8_t)0xFCu)
#define CORD_MIT_CAN_CMD_DISABLE ((uint8_t)0xFDu)
#define CORD_MIT_CAN_CMD_CLEAR_FAULT ((uint8_t)0xFBu)

/*
 * MIT-CAN 线帧布局（大端位域）：
 *   指令帧 8B（byte0..7）: p_des(16) | v_des(12) | kp(12) | kd(12) | t_ff(12)
 *   反馈帧 6B/8B: byte0=motor_id(8), byte1..2=pos(16), byte3..5=vel(12)+tau(12),
 *                 byte6=temp_c(int8, 可选), byte7=error_code(uint8, 可选)
 *   魔数帧 8B: byte0..6=0xFF, byte7=0xFC 使能 / 0xFD 失能 / 0xFB 清错。
 */

/* 配置结构：零初始化后可由 cord_mit_can_cfg_defaults() 补齐全默认值 */
typedef struct cord_mit_can_cfg_s {
    uint32_t struct_size;
    uint32_t can_id;      /* 指令帧 CAN ID */
    uint32_t feedback_id; /* 反馈帧 CAN ID（0 表示不校验） */
    uint32_t default_offline_timeout_ms;
    uint32_t default_enable_grace_ms;
    uint32_t flags; /* 保留位，置 0 */
    double p_min;
    double p_max;
    double v_min;
    double v_max;
    double kp_min;
    double kp_max;
    double kd_min;
    double kd_max;
    double t_min;
    double t_max;
    double hold_kp; /* HOLD 模式安全默认位置刚度（>0，避免 HOLDING 失撑掉落） */
    double hold_kd; /* HOLD 模式安全默认阻尼 */
    uint32_t reserved[4];
} cord_mit_can_cfg_t;

/* 填充默认量程：p ±12.5 rad、v ±30 rad/s、kp 0..500、kd 0..5、t ±18 Nm。 */
void cord_mit_can_cfg_defaults(cord_mit_can_cfg_t* cfg);

const cord_hal_drv_base_ops_t* cord_drv_mit_can_base_ops(void);
const cord_hal_actuator_ops_t* cord_drv_mit_can_actuator_ops(void);

#ifdef __cplusplus
}
#endif

#endif /* CORD_MIT_CAN_ACTUATOR_H */
