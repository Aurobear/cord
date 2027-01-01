/**
 * @file mit_can_codec.c
 * @brief 纯 C11 MIT-CAN 8 字节位打包/解包与 NaN 安全限幅实现。
 */

#include "common/mit_can_codec.h"

#include "common/byte_order.h"

#include <stddef.h>
#include <string.h>

static uint32_t range_valid(double min_v, double max_v) {
    if (cord_f64_is_finite(min_v) == 0u || cord_f64_is_finite(max_v) == 0u) {
        return 0u;
    }
    if (!(min_v < max_v)) {
        return 0u;
    }
    return cord_f64_is_finite(max_v - min_v);
}

uint32_t cord_mit_limits_valid(const cord_mit_limits_t* lim) {
    if (lim == NULL) {
        return 0u;
    }
    if (range_valid(lim->p_min, lim->p_max) == 0u || range_valid(lim->v_min, lim->v_max) == 0u ||
        range_valid(lim->kp_min, lim->kp_max) == 0u || range_valid(lim->kd_min, lim->kd_max) == 0u ||
        range_valid(lim->t_min, lim->t_max) == 0u) {
        return 0u;
    }
    return 1u;
}

int32_t cord_mit_float_to_uint(double x, double x_min, double x_max, uint32_t bits, uint32_t* out_val) {
    if (out_val == NULL || bits == 0u || bits > 16u) {
        return CORD_ERR_INVAL;
    }
    if (range_valid(x_min, x_max) == 0u) {
        return CORD_ERR_INVAL;
    }
    if (cord_f64_is_finite(x) == 0u) {
        return CORD_ERR_RANGE;
    }

    double clamped = x;
    if (clamped < x_min) {
        clamped = x_min;
    } else if (clamped > x_max) {
        clamped = x_max;
    }

    const uint32_t max_int = (1u << bits) - 1u;
    const double span = x_max - x_min;
    const double normalized = (clamped - x_min) / span;
    const double scaled = (normalized * (double)max_int) + 0.5;

    if (scaled <= 0.0) {
        *out_val = 0u;
    } else if (scaled >= (double)max_int) {
        *out_val = max_int;
    } else {
        *out_val = (uint32_t)scaled;
    }
    return CORD_OK;
}

double cord_mit_uint_to_float(uint32_t x_int, double x_min, double x_max, uint32_t bits) {
    if (bits == 0u || bits > 16u || range_valid(x_min, x_max) == 0u) {
        return 0.0;
    }
    const uint32_t max_int = (1u << bits) - 1u;
    const uint32_t masked = x_int & max_int;
    const double span = x_max - x_min;
    return (((double)masked * span) / (double)max_int) + x_min;
}

int32_t cord_mit_pack_cmd(const cord_mit_limits_t* lim, const cord_mit_cmd_t* cmd, uint8_t out_data[8]) {
    if (lim == NULL || cmd == NULL || out_data == NULL) {
        return CORD_ERR_INVAL;
    }
    if (cord_mit_limits_valid(lim) == 0u) {
        return CORD_ERR_INVAL;
    }

    uint32_t p_int = 0u;
    uint32_t v_int = 0u;
    uint32_t kp_int = 0u;
    uint32_t kd_int = 0u;
    uint32_t t_int = 0u;

    int32_t rc = cord_mit_float_to_uint(cmd->q_des, lim->p_min, lim->p_max, 16u, &p_int);
    if (rc != CORD_OK) {
        return rc;
    }
    rc = cord_mit_float_to_uint(cmd->dq_des, lim->v_min, lim->v_max, 12u, &v_int);
    if (rc != CORD_OK) {
        return rc;
    }
    rc = cord_mit_float_to_uint(cmd->kp, lim->kp_min, lim->kp_max, 12u, &kp_int);
    if (rc != CORD_OK) {
        return rc;
    }
    rc = cord_mit_float_to_uint(cmd->kd, lim->kd_min, lim->kd_max, 12u, &kd_int);
    if (rc != CORD_OK) {
        return rc;
    }
    rc = cord_mit_float_to_uint(cmd->tau_ff, lim->t_min, lim->t_max, 12u, &t_int);
    if (rc != CORD_OK) {
        return rc;
    }

    out_data[0] = (uint8_t)((p_int >> 8) & 0xFFu);
    out_data[1] = (uint8_t)(p_int & 0xFFu);
    out_data[2] = (uint8_t)((v_int >> 4) & 0xFFu);
    out_data[3] = (uint8_t)(((v_int & 0x0Fu) << 4) | ((kp_int >> 8) & 0x0Fu));
    out_data[4] = (uint8_t)(kp_int & 0xFFu);
    out_data[5] = (uint8_t)((kd_int >> 4) & 0xFFu);
    out_data[6] = (uint8_t)(((kd_int & 0x0Fu) << 4) | ((t_int >> 8) & 0x0Fu));
    out_data[7] = (uint8_t)(t_int & 0xFFu);
    return CORD_OK;
}

int32_t cord_mit_unpack_feedback(const cord_mit_limits_t* lim, const uint8_t* data, uint32_t len,
                                 cord_mit_feedback_t* out_fb) {
    if (lim == NULL || data == NULL || out_fb == NULL) {
        return CORD_ERR_INVAL;
    }
    if (cord_mit_limits_valid(lim) == 0u) {
        return CORD_ERR_INVAL;
    }
    if (len < 6u) {
        return CORD_ERR_INVAL;
    }

    memset(out_fb, 0, sizeof(*out_fb));
    out_fb->motor_id = (uint8_t)(data[0] & 0x0Fu);
    out_fb->err_code = (uint8_t)((data[0] >> 4) & 0x0Fu);

    const uint32_t p_int = ((uint32_t)data[1] << 8) | (uint32_t)data[2];
    const uint32_t v_int = ((uint32_t)data[3] << 4) | (((uint32_t)data[4] >> 4) & 0x0Fu);
    const uint32_t t_int = (((uint32_t)data[4] & 0x0Fu) << 8) | (uint32_t)data[5];

    out_fb->q_mech = cord_mit_uint_to_float(p_int, lim->p_min, lim->p_max, 16u);
    out_fb->dq_mech = cord_mit_uint_to_float(v_int, lim->v_min, lim->v_max, 12u);
    out_fb->tau_mech = cord_mit_uint_to_float(t_int, lim->t_min, lim->t_max, 12u);

    if (len >= 8u) {
        int8_t mos_i8 = 0;
        int8_t rotor_i8 = 0;
        memcpy(&mos_i8, &data[6], sizeof(mos_i8));
        memcpy(&rotor_i8, &data[7], sizeof(rotor_i8));
        out_fb->mos_temp_c = (float)mos_i8;
        out_fb->rotor_temp_c = (float)rotor_i8;
    }
    return CORD_OK;
}

void cord_mit_pack_special(cord_mit_special_t special, uint8_t out_data[8]) {
    if (out_data == NULL) {
        return;
    }
    for (uint32_t i = 0u; i < 7u; ++i) {
        out_data[i] = 0xFFu;
    }
    out_data[7] = (uint8_t)special;
}
