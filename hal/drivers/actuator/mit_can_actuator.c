/**
 * @file mit_can_actuator.c
 * @brief MIT-CAN 通用协议执行器驱动纯 C11 实现。
 */

#include "mit_can_actuator.h"

#include <math.h>
#include <string.h>

#define MIT_CAN_MAGIC_LEN 8u

#define MIT_SEV_INFO 1u
#define MIT_SEV_ERROR 3u
#define MIT_SEV_FATAL 4u

/* ------------------------------ 内部上下文 ------------------------------ */

typedef struct cord_mit_can_ro_s {
    uint32_t struct_size;
    uint32_t can_id;
    uint32_t feedback_id;
    uint32_t default_offline_timeout_ms;
    uint32_t default_enable_grace_ms;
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
    double hold_kp;
    double hold_kd;
} cord_mit_can_ro_t;

typedef struct cord_mit_can_rx_ctx_s {
    const cord_mit_can_ro_t* ro;
    uint32_t last_motor_id;
    uint32_t last_error;
    uint32_t last_fault_code;
    uint32_t last_mode_actual;
    uint32_t frames_decoded;
} cord_mit_can_rx_ctx_t;

typedef struct cord_mit_can_tx_ctx_s {
    const cord_mit_can_ro_t* ro;
    uint32_t last_mode;
    double last_kp;
    double last_kd;
    double last_p;
    uint32_t frames_encoded;
} cord_mit_can_tx_ctx_t;

typedef struct cord_mit_can_slot_s {
    uint32_t in_use;
    cord_mit_can_ro_t ro;
    CORD_ALIGNAS(64) cord_mit_can_rx_ctx_t rx;
    CORD_ALIGNAS(64) cord_mit_can_tx_ctx_t tx;
} cord_mit_can_slot_t;

static cord_mit_can_slot_t g_mit_can_pool[CORD_ACTUATOR_MAX_INSTANCES];

/* ------------------------------ 通用工具 ------------------------------ */

static int finite_d(double v) { return isfinite(v) ? 1 : 0; }

static int range_valid(double lo, double hi) { return (finite_d(lo) && finite_d(hi) && lo < hi) ? 1 : 0; }

static double clamp_d(double v, double lo, double hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static uint32_t quantize_bits(double x, double lo, double hi, uint32_t bits) {
    const uint32_t max_raw = (1u << bits) - 1u;
    double c = clamp_d(x, lo, hi);
    double norm = (c - lo) / (hi - lo);
    double scaled = norm * (double)max_raw;
    if (!(scaled > 0.0)) {
        return 0u;
    }
    if (scaled >= (double)max_raw) {
        return max_raw;
    }
    return (uint32_t)(scaled + 0.5);
}

static double dequantize_bits(uint32_t raw, double lo, double hi, uint32_t bits) {
    const uint32_t max_raw = (1u << bits) - 1u;
    return lo + (((double)raw / (double)max_raw) * (hi - lo));
}

static void copy_text(char* dst, size_t cap, const char* src) {
    if (cap == 0u || dst == NULL) {
        return;
    }
    size_t i = 0u;
    while ((i + 1u) < cap && src[i] != '\0') {
        dst[i] = src[i];
        ++i;
    }
    dst[i] = '\0';
}

static void format_unmapped(char* dst, size_t cap, const char* prefix, uint32_t raw) {
    if (cap == 0u || dst == NULL) {
        return;
    }
    size_t i = 0u;
    size_t p = 0u;
    while (prefix[p] != '\0' && (i + 1u) < cap) {
        dst[i] = prefix[p];
        ++i;
        ++p;
    }
    static const char k_hex[] = "0123456789ABCDEF";
    if ((i + 3u) < cap) {
        dst[i] = ' ';
        ++i;
        dst[i] = '0';
        ++i;
        dst[i] = 'x';
        ++i;
        for (uint32_t n = 0u; n < 2u; ++n) {
            uint32_t shift = 4u - (n * 4u);
            uint32_t nib = (raw >> shift) & 0x0Fu;
            if ((i + 1u) < cap) {
                dst[i] = k_hex[(size_t)nib];
                ++i;
            }
        }
    }
    dst[i] = '\0';
}

/* ------------------------------ 错误码映射 ------------------------------ */

typedef struct mit_err_entry_s {
    uint32_t code;
    uint32_t fault_code;
    uint32_t severity;
    const char* text;
} mit_err_entry_t;

static const mit_err_entry_t k_mit_err_table[] = {
    {0x00u, CORD_FAULT_NONE, MIT_SEV_INFO, "MIT-CAN no error"},
    {0x01u, CORD_FAULT_SAFETY_AXIS_TRIP, MIT_SEV_ERROR, "MIT-CAN overvoltage"},
    {0x02u, CORD_FAULT_SAFETY_AXIS_TRIP, MIT_SEV_ERROR, "MIT-CAN undervoltage"},
    {0x03u, CORD_FAULT_SAFETY_AXIS_TRIP, MIT_SEV_ERROR, "MIT-CAN overcurrent"},
    {0x04u, CORD_FAULT_SAFETY_AXIS_TRIP, MIT_SEV_ERROR, "MIT-CAN overtemperature"},
    {0x05u, CORD_FAULT_SAFETY_AXIS_TRIP, MIT_SEV_ERROR, "MIT-CAN MOS fault"},
    {0x06u, CORD_FAULT_SAFETY_AXIS_TRIP, MIT_SEV_ERROR, "MIT-CAN encoder error"},
    {0x07u, CORD_FAULT_DRV_OFFLINE, MIT_SEV_ERROR, "MIT-CAN communication error"},
    {0x08u, CORD_FAULT_SAFETY_AXIS_TRIP, MIT_SEV_ERROR, "MIT-CAN calibration error"},
    {0x09u, CORD_FAULT_SAFETY_HW_ESTOP, MIT_SEV_FATAL, "MIT-CAN emergency stop / STO"},
};

static const mit_err_entry_t* mit_lookup(uint32_t raw) {
    const size_t count = sizeof(k_mit_err_table) / sizeof(k_mit_err_table[0]);
    for (size_t i = 0u; i < count; ++i) {
        if (k_mit_err_table[i].code == raw) {
            return &k_mit_err_table[i];
        }
    }
    return NULL;
}

static uint32_t mit_map_fault(uint32_t raw) {
    if (raw == 0u) {
        return CORD_FAULT_NONE;
    }
    const mit_err_entry_t* e = mit_lookup(raw & 0xFFu);
    if (e != NULL) {
        return e->fault_code;
    }
    return CORD_FAULT_DRV_VENDOR_UNMAPPED;
}

/* ------------------------------ 生命周期 ------------------------------ */

void cord_mit_can_cfg_defaults(cord_mit_can_cfg_t* cfg) {
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->struct_size = (uint32_t)sizeof(*cfg);
    cfg->can_id = 1u;
    cfg->feedback_id = 0x101u;
    cfg->default_offline_timeout_ms = 50u;
    cfg->default_enable_grace_ms = 200u;
    cfg->p_min = -12.5;
    cfg->p_max = 12.5;
    cfg->v_min = -30.0;
    cfg->v_max = 30.0;
    cfg->kp_min = 0.0;
    cfg->kp_max = 500.0;
    cfg->kd_min = 0.0;
    cfg->kd_max = 5.0;
    cfg->t_min = -18.0;
    cfg->t_max = 18.0;
    cfg->hold_kp = 20.0;
    cfg->hold_kd = 1.0;
}

static int32_t mit_create_pair(const void* cfg_in, void** out_rx, void** out_tx, const void** out_ro) {
    if (cfg_in == NULL || out_rx == NULL || out_tx == NULL || out_ro == NULL) {
        return CORD_ERR_INVAL;
    }
    const cord_mit_can_cfg_t* cfg = (const cord_mit_can_cfg_t*)cfg_in;
    if (cfg->struct_size != 0u && cfg->struct_size != (uint32_t)sizeof(*cfg)) {
        return CORD_ERR_INVAL;
    }
    if (!range_valid(cfg->p_min, cfg->p_max) || !range_valid(cfg->v_min, cfg->v_max) ||
        !range_valid(cfg->kp_min, cfg->kp_max) || !range_valid(cfg->kd_min, cfg->kd_max) ||
        !range_valid(cfg->t_min, cfg->t_max)) {
        return CORD_ERR_INVAL;
    }

    cord_mit_can_slot_t* slot = NULL;
    for (uint32_t i = 0u; i < CORD_ACTUATOR_MAX_INSTANCES; ++i) {
        uint32_t expected = 0u;
        if (__atomic_compare_exchange_n(&g_mit_can_pool[i].in_use, &expected, 1u, 0, __ATOMIC_ACQ_REL,
                                        __ATOMIC_ACQUIRE)) {
            slot = &g_mit_can_pool[i];
            break;
        }
    }
    if (slot == NULL) {
        return CORD_ERR_POOL_EXHAUSTED;
    }

    memset(&slot->ro, 0, sizeof(slot->ro));
    memset(&slot->rx, 0, sizeof(slot->rx));
    memset(&slot->tx, 0, sizeof(slot->tx));

    cord_mit_can_ro_t* ro = &slot->ro;
    ro->struct_size = (uint32_t)sizeof(*ro);
    ro->can_id = cfg->can_id;
    ro->feedback_id = cfg->feedback_id;
    ro->default_offline_timeout_ms =
        (cfg->default_offline_timeout_ms != 0u) ? cfg->default_offline_timeout_ms : 50u;
    ro->default_enable_grace_ms = (cfg->default_enable_grace_ms != 0u) ? cfg->default_enable_grace_ms : 200u;
    ro->p_min = cfg->p_min;
    ro->p_max = cfg->p_max;
    ro->v_min = cfg->v_min;
    ro->v_max = cfg->v_max;
    ro->kp_min = cfg->kp_min;
    ro->kp_max = cfg->kp_max;
    ro->kd_min = cfg->kd_min;
    ro->kd_max = cfg->kd_max;
    ro->t_min = cfg->t_min;
    ro->t_max = cfg->t_max;
    ro->hold_kp = (finite_d(cfg->hold_kp) && cfg->hold_kp > 0.0) ? cfg->hold_kp : 20.0;
    ro->hold_kd = (finite_d(cfg->hold_kd) && cfg->hold_kd > 0.0) ? cfg->hold_kd : 1.0;

    slot->rx.ro = ro;
    slot->rx.last_mode_actual = CORD_ACT_MODE_DISABLE;

    slot->tx.ro = ro;
    slot->tx.last_mode = CORD_ACT_MODE_DISABLE;

    *out_rx = (void*)&slot->rx;
    *out_tx = (void*)&slot->tx;
    *out_ro = (const void*)ro;
    return CORD_OK;
}

static void mit_destroy_pair(void* rx_ctx, void* tx_ctx, const void* ro_shared) {
    (void)ro_shared;
    if (rx_ctx == NULL || tx_ctx == NULL) {
        return;
    }
    for (uint32_t i = 0u; i < CORD_ACTUATOR_MAX_INSTANCES; ++i) {
        cord_mit_can_slot_t* slot = &g_mit_can_pool[i];
        if (__atomic_load_n(&slot->in_use, __ATOMIC_ACQUIRE) != 0u && (void*)&slot->rx == rx_ctx &&
            (void*)&slot->tx == tx_ctx) {
            memset(&slot->ro, 0, sizeof(slot->ro));
            memset(&slot->rx, 0, sizeof(slot->rx));
            memset(&slot->tx, 0, sizeof(slot->tx));
            __atomic_store_n(&slot->in_use, 0u, __ATOMIC_RELEASE);
            return;
        }
    }
}

static int32_t mit_bind_pdo(void* rx_ctx, void* tx_ctx, const cord_hal_pdo_map_t* map) {
    if (rx_ctx == NULL || tx_ctx == NULL) {
        return CORD_ERR_INVAL;
    }
    const cord_mit_can_rx_ctx_t* rx = (const cord_mit_can_rx_ctx_t*)rx_ctx;
    const cord_mit_can_tx_ctx_t* tx = (const cord_mit_can_tx_ctx_t*)tx_ctx;
    if (rx->ro == NULL || tx->ro == NULL) {
        return CORD_ERR_INVAL;
    }
    if (map != NULL && map->struct_size != (uint32_t)sizeof(cord_hal_pdo_map_t)) {
        return CORD_ERR_INVAL;
    }
    return CORD_OK;
}

/* ------------------------------ 能力与错误查询 ------------------------------ */

static int32_t mit_get_caps(const void* ro_in, cord_hal_drv_caps_t* out_caps) {
    if (ro_in == NULL || out_caps == NULL) {
        return CORD_ERR_INVAL;
    }
    const cord_mit_can_ro_t* ro = (const cord_mit_can_ro_t*)ro_in;
    memset(out_caps, 0, sizeof(*out_caps));
    out_caps->struct_size = (uint32_t)sizeof(*out_caps);
    out_caps->cap_flags = CORD_HAL_DRV_CAP_POLL_ON_DISABLE | CORD_HAL_DRV_CAP_FAULT_CLEAR_ON_ENABLE |
                          CORD_HAL_DRV_CAP_SW_MIT_FALLBACK;
    uint32_t native = (1u << CORD_ACT_MODE_DISABLE) | (1u << CORD_ACT_MODE_HOLD) | (1u << CORD_ACT_MODE_MIT);
    out_caps->native_modes_mask = native;
    out_caps->supported_modes_mask = native | (1u << CORD_ACT_MODE_CST);
    memset(out_caps->supported_ff_mask, 0, sizeof(out_caps->supported_ff_mask));
    out_caps->supported_ff_mask[CORD_ACT_MODE_MIT] = 0xFu; /* p+v+kp+kd+tau */
    out_caps->supported_ff_mask[CORD_ACT_MODE_HOLD] = 0x3u;
    out_caps->supported_ff_mask[CORD_ACT_MODE_CST] = 0x4u;
    out_caps->default_offline_timeout_ms = ro->default_offline_timeout_ms;
    out_caps->default_enable_grace_ms = ro->default_enable_grace_ms;
    return CORD_OK;
}

static int32_t mit_lookup_vendor_error(const void* ro_in, uint32_t raw_code,
                                       cord_hal_vendor_err_t* out_info) {
    (void)ro_in;
    if (out_info == NULL) {
        return CORD_ERR_INVAL;
    }
    memset(out_info, 0, sizeof(*out_info));
    out_info->raw_code = raw_code;
    if (raw_code == 0u) {
        out_info->fault_code = CORD_FAULT_NONE;
        out_info->severity = MIT_SEV_INFO;
        copy_text(out_info->text, sizeof(out_info->text), "MIT-CAN no error");
        return CORD_OK;
    }
    const mit_err_entry_t* e = mit_lookup(raw_code & 0xFFu);
    if (e != NULL) {
        out_info->fault_code = e->fault_code;
        out_info->severity = e->severity;
        copy_text(out_info->text, sizeof(out_info->text), e->text);
        return CORD_OK;
    }
    out_info->fault_code = CORD_FAULT_DRV_VENDOR_UNMAPPED;
    out_info->severity = MIT_SEV_ERROR;
    format_unmapped(out_info->text, sizeof(out_info->text), "MIT-CAN unmapped", raw_code & 0xFFu);
    return CORD_OK;
}

/* ------------------------------ 帧编解码 ------------------------------ */

static void fill_magic_frame(cord_hal_frame_t* f, uint32_t id, uint8_t tail) {
    memset(f, 0, sizeof(*f));
    f->id = id;
    f->len = MIT_CAN_MAGIC_LEN;
    for (uint32_t i = 0u; i < 7u; ++i) {
        f->data[i] = 0xFFu;
    }
    f->data[7] = tail;
}

static void pack_mit_command(uint8_t* d, uint32_t p, uint32_t v, uint32_t kp, uint32_t kd, uint32_t t) {
    d[0] = (uint8_t)((p >> 8) & 0xFFu);
    d[1] = (uint8_t)(p & 0xFFu);
    d[2] = (uint8_t)((v >> 4) & 0xFFu);
    d[3] = (uint8_t)(((v & 0x0Fu) << 4) | ((kp >> 8) & 0x0Fu));
    d[4] = (uint8_t)(kp & 0xFFu);
    d[5] = (uint8_t)((kd >> 4) & 0xFFu);
    d[6] = (uint8_t)(((kd & 0x0Fu) << 4) | ((t >> 8) & 0x0Fu));
    d[7] = (uint8_t)(t & 0xFFu);
}

static int32_t mit_rx_decode(void* rx_ctx, const cord_hal_frame_t* in_frame, cord_hal_mech_state_t* out_state,
                             uint32_t* out_rx_flags) {
    if (rx_ctx == NULL || in_frame == NULL || out_state == NULL || out_rx_flags == NULL) {
        return CORD_ERR_INVAL;
    }
    cord_mit_can_rx_ctx_t* rx = (cord_mit_can_rx_ctx_t*)rx_ctx;
    if (rx->ro == NULL) {
        return CORD_ERR_INVAL;
    }
    *out_rx_flags = 0u;
    if (in_frame->len < 6u) {
        return CORD_ERR_RANGE;
    }
    if (rx->ro->feedback_id != 0u && in_frame->id != rx->ro->feedback_id) {
        return CORD_ERR_INVAL;
    }

    const uint8_t* d = in_frame->data;
    uint8_t motor_id = d[0];
    uint16_t pos_raw = (uint16_t)(((uint16_t)d[1] << 8) | (uint16_t)d[2]);
    uint16_t vel_raw = (uint16_t)(((uint16_t)d[3] << 4) | ((uint16_t)d[4] >> 4));
    uint16_t tau_raw = (uint16_t)((((uint16_t)d[4] & 0x0Fu) << 8) | (uint16_t)d[5]);

    double q = dequantize_bits((uint32_t)pos_raw, rx->ro->p_min, rx->ro->p_max, 16u);
    double v = dequantize_bits((uint32_t)vel_raw, rx->ro->v_min, rx->ro->v_max, 12u);
    double tau = dequantize_bits((uint32_t)tau_raw, rx->ro->t_min, rx->ro->t_max, 12u);

    int8_t temp_c = 0;
    uint32_t err = 0u;
    if (in_frame->len >= 7u) {
        temp_c = (int8_t)d[6];
    }
    if (in_frame->len >= 8u) {
        err = (uint32_t)d[7];
    }
    uint32_t fault = mit_map_fault(err);

    memset(out_state, 0, sizeof(*out_state));
    out_state->stamp_mono_ns = in_frame->stamp_mono_ns;
    out_state->q_mech = q;
    out_state->dq_mech = v;
    out_state->ddq_mech = 0.0;
    out_state->tau_mech = tau;
    out_state->status_word = (uint32_t)motor_id;
    out_state->mode_actual = CORD_ACT_MODE_MIT;
    out_state->fault_code = fault;
    out_state->vendor_error = err;
    out_state->motor_temp_c = (float)temp_c;
    out_state->driver_temp_c = 0.0f;
    out_state->bus_voltage_v = 0.0f;
    out_state->phase_current_a = 0.0f;
    out_state->flags = 0u;

    rx->last_motor_id = (uint32_t)motor_id;
    rx->last_error = err;
    rx->last_fault_code = fault;
    rx->last_mode_actual = CORD_ACT_MODE_MIT;
    rx->frames_decoded += 1u;
    *out_rx_flags = CORD_RX_F_COMMIT;
    return CORD_OK;
}

static int32_t mit_rx_actual_mode(const void* rx_ctx, uint32_t* out_mode) {
    if (rx_ctx == NULL || out_mode == NULL) {
        return CORD_ERR_INVAL;
    }
    const cord_mit_can_rx_ctx_t* rx = (const cord_mit_can_rx_ctx_t*)rx_ctx;
    *out_mode = rx->last_mode_actual;
    return CORD_OK;
}

static int cmd_fields_finite(const cord_hal_mech_cmd_t* cmd) {
    if (!finite_d(cmd->q_des) || !finite_d(cmd->dq_des) || !finite_d(cmd->tau_ff) || !finite_d(cmd->kp) ||
        !finite_d(cmd->kd) || !finite_d(cmd->torque_limit)) {
        return 0;
    }
    return 1;
}

static int32_t mit_tx_encode(void* tx_ctx, const cord_hal_mech_cmd_t* cmd, cord_hal_frame_t* out_frames,
                             uint32_t max_frames, uint32_t* out_count, uint32_t* out_actual_sent_mode) {
    if (tx_ctx == NULL || cmd == NULL || out_frames == NULL || out_count == NULL ||
        out_actual_sent_mode == NULL) {
        return CORD_ERR_INVAL;
    }
    *out_count = 0u;
    *out_actual_sent_mode = CORD_ACT_MODE_DISABLE;
    if (max_frames < 1u) {
        return CORD_ERR_RANGE;
    }
    cord_mit_can_tx_ctx_t* tx = (cord_mit_can_tx_ctx_t*)tx_ctx;
    if (tx->ro == NULL) {
        return CORD_ERR_INVAL;
    }
    const cord_mit_can_ro_t* ro = tx->ro;
    cord_hal_frame_t f;
    memset(&f, 0, sizeof(f));

    if (cmd->mode == CORD_ACT_MODE_DISABLE) {
        fill_magic_frame(&f, ro->can_id, CORD_MIT_CAN_CMD_DISABLE);
        tx->last_mode = CORD_ACT_MODE_DISABLE;
        out_frames[0] = f;
        *out_count = 1u;
        *out_actual_sent_mode = CORD_ACT_MODE_DISABLE;
        return CORD_OK;
    }

    if (cmd->mode != CORD_ACT_MODE_MIT && cmd->mode != CORD_ACT_MODE_CST && cmd->mode != CORD_ACT_MODE_HOLD) {
        fill_magic_frame(&f, ro->can_id, CORD_MIT_CAN_CMD_DISABLE);
        tx->last_mode = CORD_ACT_MODE_DISABLE;
        out_frames[0] = f;
        *out_count = 1u;
        *out_actual_sent_mode = CORD_ACT_MODE_DISABLE;
        return CORD_ERR_UNSUPPORTED;
    }

    if (!cmd_fields_finite(cmd)) {
        fill_magic_frame(&f, ro->can_id, CORD_MIT_CAN_CMD_DISABLE);
        tx->last_mode = CORD_ACT_MODE_DISABLE;
        out_frames[0] = f;
        *out_count = 1u;
        *out_actual_sent_mode = CORD_ACT_MODE_DISABLE;
        return CORD_ERR_INVAL;
    }

    double p_si = cmd->q_des;
    double v_si = 0.0;
    double kp_si = 0.0;
    double kd_si = 0.0;
    double t_si = 0.0;
    if (cmd->mode == CORD_ACT_MODE_MIT) {
        v_si = cmd->dq_des;
        kp_si = cmd->kp;
        kd_si = cmd->kd;
        t_si = cmd->tau_ff;
    } else if (cmd->mode == CORD_ACT_MODE_HOLD) {
        /* 保持：速度为 0，位置为目标锚点；优先采用显式命令增益，否则沿用最近 MIT 或配置 hold_kp/hold_kd 防失撑。 */
        v_si = 0.0;
        kp_si = (cmd->kp > 0.0) ? cmd->kp : ((tx->last_kp > 0.0) ? tx->last_kp : ro->hold_kp);
        kd_si = (cmd->kd > 0.0) ? cmd->kd : ((tx->last_kd > 0.0) ? tx->last_kd : ro->hold_kd);
        t_si = cmd->tau_ff;
    } else {
        /* CST：纯力矩，位置槽保留目标位置，增益清零。 */
        v_si = 0.0;
        kp_si = 0.0;
        kd_si = 0.0;
        t_si = cmd->tau_ff;
    }

    uint32_t p_raw = quantize_bits(p_si, ro->p_min, ro->p_max, 16u);
    uint32_t v_raw = quantize_bits(v_si, ro->v_min, ro->v_max, 12u);
    uint32_t kp_raw = quantize_bits(kp_si, ro->kp_min, ro->kp_max, 12u);
    uint32_t kd_raw = quantize_bits(kd_si, ro->kd_min, ro->kd_max, 12u);
    uint32_t t_raw = quantize_bits(t_si, ro->t_min, ro->t_max, 12u);

    f.id = ro->can_id;
    f.len = MIT_CAN_MAGIC_LEN;
    pack_mit_command(f.data, p_raw, v_raw, kp_raw, kd_raw, t_raw);

    if (cmd->mode == CORD_ACT_MODE_MIT) {
        if (cmd->kp > 0.0) {
            tx->last_kp = cmd->kp;
        }
        if (cmd->kd > 0.0) {
            tx->last_kd = cmd->kd;
        }
    }
    tx->last_p = p_si;
    tx->last_mode = CORD_ACT_MODE_MIT;
    tx->frames_encoded += 1u;

    out_frames[0] = f;
    *out_count = 1u;
    /* MIT-CAN 线上唯一定长控制帧即 MIT 阻抗帧，MIT/CST/HOLD 均复用该协议帧型。 */
    *out_actual_sent_mode = CORD_ACT_MODE_MIT;
    return CORD_OK;
}

static int32_t mit_tx_init_step(void* tx_ctx, const cord_hal_rx_hint_t* rx_hint, uint64_t now_ns,
                                cord_hal_frame_t* out_frames, uint32_t max_frames, uint32_t* out_count,
                                uint32_t* out_should_send) {
    (void)rx_hint;
    if (tx_ctx == NULL || out_frames == NULL || out_count == NULL || out_should_send == NULL) {
        return CORD_ERR_INVAL;
    }
    *out_count = 0u;
    *out_should_send = 0u;
    if (max_frames < 1u) {
        return CORD_ERR_RANGE;
    }
    cord_mit_can_tx_ctx_t* tx = (cord_mit_can_tx_ctx_t*)tx_ctx;
    if (tx->ro == NULL) {
        return CORD_ERR_INVAL;
    }
    cord_hal_frame_t f;
    fill_magic_frame(&f, tx->ro->can_id, CORD_MIT_CAN_CMD_ENABLE);
    f.stamp_mono_ns = now_ns;
    out_frames[0] = f;
    *out_count = 1u;
    *out_should_send = 1u;
    return CORD_OK;
}

static int32_t mit_tx_safe_disable(void* tx_ctx, const cord_hal_rx_hint_t* rx_hint, uint32_t reason,
                                   cord_hal_frame_t* out_frames, uint32_t max_frames, uint32_t* out_count,
                                   uint32_t* out_should_send, uint32_t* out_actual_sent_mode) {
    (void)rx_hint;
    (void)reason;
    if (tx_ctx == NULL || out_frames == NULL || out_count == NULL || out_should_send == NULL ||
        out_actual_sent_mode == NULL) {
        return CORD_ERR_INVAL;
    }
    *out_count = 0u;
    *out_should_send = 0u;
    *out_actual_sent_mode = CORD_ACT_MODE_DISABLE;
    if (max_frames < 1u) {
        return CORD_ERR_RANGE;
    }
    cord_mit_can_tx_ctx_t* tx = (cord_mit_can_tx_ctx_t*)tx_ctx;
    if (tx->ro == NULL) {
        return CORD_ERR_INVAL;
    }
    cord_hal_frame_t f;
    fill_magic_frame(&f, tx->ro->can_id, CORD_MIT_CAN_CMD_DISABLE);
    tx->last_mode = CORD_ACT_MODE_DISABLE;
    out_frames[0] = f;
    *out_count = 1u;
    *out_should_send = 1u;
    *out_actual_sent_mode = CORD_ACT_MODE_DISABLE;
    return CORD_OK;
}

static int32_t mit_tx_fault_clear_step(void* tx_ctx, const cord_hal_rx_hint_t* rx_hint, uint32_t req_seq,
                                       uint64_t now_ns, cord_hal_frame_t* out_frames, uint32_t max_frames,
                                       uint32_t* out_count, uint32_t* out_should_send) {
    (void)rx_hint;
    (void)req_seq;
    if (tx_ctx == NULL || out_frames == NULL || out_count == NULL || out_should_send == NULL) {
        return CORD_ERR_INVAL;
    }
    *out_count = 0u;
    *out_should_send = 0u;
    if (max_frames < 1u) {
        return CORD_ERR_RANGE;
    }
    cord_mit_can_tx_ctx_t* tx = (cord_mit_can_tx_ctx_t*)tx_ctx;
    if (tx->ro == NULL) {
        return CORD_ERR_INVAL;
    }
    cord_hal_frame_t f;
    fill_magic_frame(&f, tx->ro->can_id, CORD_MIT_CAN_CMD_CLEAR_FAULT);
    f.stamp_mono_ns = now_ns;
    out_frames[0] = f;
    *out_count = 1u;
    *out_should_send = 1u;
    return CORD_OK;
}

/* ------------------------------ 导出函数表 ------------------------------ */

const cord_hal_drv_base_ops_t cord_drv_mit_can_base_ops_vtable = {CORD_HAL_ABI_VERSION,
                                                                  (uint32_t)sizeof(cord_hal_drv_base_ops_t),
                                                                  mit_create_pair,
                                                                  mit_bind_pdo,
                                                                  mit_destroy_pair,
                                                                  mit_get_caps,
                                                                  mit_lookup_vendor_error,
                                                                  NULL,
                                                                  NULL};

const cord_hal_actuator_ops_t cord_drv_mit_can_actuator_ops_vtable = {
    CORD_HAL_ABI_VERSION, (uint32_t)sizeof(cord_hal_actuator_ops_t),
    mit_rx_decode,        mit_rx_actual_mode,
    mit_tx_encode,        mit_tx_init_step,
    mit_tx_safe_disable,  mit_tx_fault_clear_step};

const cord_hal_drv_base_ops_t* cord_drv_mit_can_base_ops(void) { return &cord_drv_mit_can_base_ops_vtable; }

const cord_hal_actuator_ops_t* cord_drv_mit_can_actuator_ops(void) {
    return &cord_drv_mit_can_actuator_ops_vtable;
}
