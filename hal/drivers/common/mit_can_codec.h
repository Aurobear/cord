/**
 * @file mit_can_codec.h
 * @brief 纯 C11 MIT-CAN 8 字节位打包/解包与 NaN 安全限幅公共基库。
 *
 * 唯一职责：提供平台无关、零堆分配、NaN 安全的 MIT-CAN 定点数与浮点互转及标准 8B 指令/反馈帧编解码。
 *
 * 帧变体说明：本通用基库采用达妙/常见 MIT-CAN 反馈布局（byte0 高 4 位为 err_code、低 4 位为 motor_id）；
 * `os/core/drivers/actuator/mit_can_actuator.c` 采用独立 byte7 错误码变体，两者按各自协议文档解码，不混用。
 */

#ifndef CORD_DRV_COMMON_MIT_CAN_CODEC_H
#define CORD_DRV_COMMON_MIT_CAN_CODEC_H

#include "cord/error.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct cord_mit_limits_s {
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
} cord_mit_limits_t;

typedef struct cord_mit_cmd_s {
    double q_des;
    double dq_des;
    double kp;
    double kd;
    double tau_ff;
} cord_mit_cmd_t;

typedef struct cord_mit_feedback_s {
    uint8_t motor_id;
    uint8_t err_code;
    double q_mech;
    double dq_mech;
    double tau_mech;
    float mos_temp_c;
    float rotor_temp_c;
} cord_mit_feedback_t;

typedef enum cord_mit_special_e {
    CORD_MIT_SPECIAL_ENTER_MODE = 0xFC,
    CORD_MIT_SPECIAL_EXIT_MODE = 0xFD,
    CORD_MIT_SPECIAL_SET_ZERO = 0xFE,
    CORD_MIT_SPECIAL_CLEAR_ERR = 0xFB,
} cord_mit_special_t;

/* 校验限幅配置合法性（全部有限且 min < max）。 */
uint32_t cord_mit_limits_valid(const cord_mit_limits_t* lim);

/* NaN 安全浮点转无符号定点（输入 NaN/Inf 或 bit 越界返 CORD_ERR_RANGE）。 */
int32_t cord_mit_float_to_uint(double x, double x_min, double x_max, uint32_t bits, uint32_t* out_val);

/* 无符号定点转浮点（掩码防高位污染）。 */
double cord_mit_uint_to_float(uint32_t x_int, double x_min, double x_max, uint32_t bits);

/* 打包标准 8B MIT-CAN 控制帧（16b pos | 12b vel | 12b kp | 12b kd | 12b tau）。 */
int32_t cord_mit_pack_cmd(const cord_mit_limits_t* lim, const cord_mit_cmd_t* cmd, uint8_t out_data[8]);

/* 解包 6B 或 8B MIT-CAN 反馈帧（6B 不含温度，8B 含 MOS/转子温度字节）。 */
int32_t cord_mit_unpack_feedback(const cord_mit_limits_t* lim, const uint8_t* data, uint32_t len,
                                 cord_mit_feedback_t* out_fb);

/* 构造 8B MIT-CAN 特殊控制帧（7 个 0xFF + 尾字节命令）。 */
void cord_mit_pack_special(cord_mit_special_t special, uint8_t out_data[8]);

#ifdef __cplusplus
}
#endif

#endif /* CORD_DRV_COMMON_MIT_CAN_CODEC_H */
