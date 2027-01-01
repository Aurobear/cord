/**
 * @file cia402_actuator.c
 * @brief CiA-402 标准伺服执行器协议驱动纯 C11 实现。
 */

#include "cia402_actuator.h"

#include <math.h>
#include <string.h>

/* ------------------------------ 协议常量 ------------------------------ */

#define CIA402_CW_DISABLE_VOLTAGE 0x0000u
#define CIA402_CW_SHUTDOWN 0x0006u
#define CIA402_CW_SWITCH_ON 0x0007u
#define CIA402_CW_ENABLE_OP 0x000Fu
#define CIA402_CW_FAULT_RESET 0x0080u

#define CIA402_SW_STATUS_MASK 0x006Fu
#define CIA402_SW_FAULT_BIT 0x0008u

#define CIA402_MODE_CODE_CSP 8u
#define CIA402_MODE_CODE_CSV 9u
#define CIA402_MODE_CODE_CST 10u

#define CIA402_SEV_INFO 1u
#define CIA402_SEV_WARNING 2u
#define CIA402_SEV_ERROR 3u
#define CIA402_SEV_FATAL 4u

enum cia402_state {
    CIA402_ST_NOT_READY = 0,
    CIA402_ST_SWITCH_ON_DISABLED = 1,
    CIA402_ST_READY_TO_SWITCH_ON = 2,
    CIA402_ST_SWITCHED_ON = 3,
    CIA402_ST_OPERATION_ENABLED = 4,
    CIA402_ST_QUICK_STOP_ACTIVE = 5,
    CIA402_ST_FAULT_REACTION = 6,
    CIA402_ST_FAULT = 7
};

/* ------------------------------ 默认布局 ------------------------------ */

static const cord_cia402_rxpdo_layout_t k_default_rxpdo = {
    24u, /* frame_bytes */
    0u,  /* control_word_off */
    2u,  /* mode_of_op_off */
    4u,  /* target_pos_off */
    8u,  /* target_vel_off */
    12u  /* target_torque_off */
};

static const cord_cia402_txpdo_layout_t k_default_txpdo = {
    24u, /* frame_bytes */
    0u,  /* status_word_off */
    2u,  /* mode_display_off */
    4u,  /* error_code_off */
    8u,  /* actual_pos_off */
    12u, /* actual_vel_off */
    16u, /* actual_torque_off */
    18u, /* dc_bus_mv_off */
    20u  /* temp_off */
};

/* ------------------------------ 内部上下文 ------------------------------ */

typedef struct cord_cia402_ro_s {
    uint32_t struct_size;
    uint32_t device_id;
    uint16_t node_id;
    uint16_t reserved0;
    double counts_per_rad;
    double vel_counts_per_rad_s;
    double rated_torque_nm;
    uint32_t default_enable_mode;
    uint32_t supports_csp;
    uint32_t supports_csv;
    uint32_t supports_cst;
    uint32_t default_offline_timeout_ms;
    uint32_t default_enable_grace_ms;
    uint32_t native_modes_mask;
    uint32_t supported_modes_mask;
} cord_cia402_ro_t;

typedef struct cord_cia402_rx_ctx_s {
    const cord_cia402_ro_t* ro;
    cord_cia402_txpdo_layout_t layout;
    uint32_t last_status_word;
    uint32_t last_mode_actual;
    uint32_t last_fault_code;
    uint32_t last_vendor_error;
    uint32_t last_state_enum;
    uint32_t frames_decoded;
} cord_cia402_rx_ctx_t;

typedef struct cord_cia402_tx_ctx_s {
    const cord_cia402_ro_t* ro;
    cord_cia402_rxpdo_layout_t layout;
    uint32_t init_step;
    uint32_t last_mode_code;
    uint32_t last_actual_mode;
    uint32_t last_control_word;
    double last_target_pos;
    uint32_t fault_clear_phase;
    uint32_t last_req_seq;
    uint32_t req_seen;
} cord_cia402_tx_ctx_t;

typedef struct cord_cia402_slot_s {
    uint32_t in_use;
    cord_cia402_ro_t ro;
    CORD_ALIGNAS(64) cord_cia402_rx_ctx_t rx;
    CORD_ALIGNAS(64) cord_cia402_tx_ctx_t tx;
} cord_cia402_slot_t;

static cord_cia402_slot_t g_cia402_pool[CORD_ACTUATOR_MAX_INSTANCES];

/* ------------------------------ 通用工具 ------------------------------ */

static int finite_d(double v) { return isfinite(v) ? 1 : 0; }

static int32_t quantize_i32(double v) {
    if (!finite_d(v)) {
        return 0;
    }
    if (v >= 2147483647.0) {
        return INT32_MAX;
    }
    if (v <= -2147483648.0) {
        return INT32_MIN;
    }
    double rounded = (v >= 0.0) ? (v + 0.5) : (v - 0.5);
    if (rounded >= 2147483647.0) {
        return INT32_MAX;
    }
    if (rounded <= -2147483648.0) {
        return INT32_MIN;
    }
    return (int32_t)rounded;
}

static int16_t quantize_i16(double v) {
    if (!finite_d(v)) {
        return 0;
    }
    if (v >= 32767.0) {
        return INT16_MAX;
    }
    if (v <= -32768.0) {
        return INT16_MIN;
    }
    double rounded = (v >= 0.0) ? (v + 0.5) : (v - 0.5);
    if (rounded >= 32767.0) {
        return INT16_MAX;
    }
    if (rounded <= -32768.0) {
        return INT16_MIN;
    }
    return (int16_t)rounded;
}

static uint16_t rd_u16_le(const uint8_t* p) {
    return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8));
}

static uint32_t rd_u32_le(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int32_t rd_i32_le(const uint8_t* p) {
    uint32_t u = rd_u32_le(p);
    int32_t v = 0;
    memcpy(&v, &u, sizeof(v));
    return v;
}

static int16_t rd_i16_le(const uint8_t* p) {
    uint16_t u = rd_u16_le(p);
    int16_t v = 0;
    memcpy(&v, &u, sizeof(v));
    return v;
}

static void wr_u16_le(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void wr_u32_le(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void wr_i32_le(uint8_t* p, int32_t v) {
    uint32_t u = 0;
    memcpy(&u, &v, sizeof(u));
    wr_u32_le(p, u);
}

static void wr_i16_le(uint8_t* p, int16_t v) {
    uint16_t u = 0;
    memcpy(&u, &v, sizeof(u));
    wr_u16_le(p, u);
}

static uint32_t mode_bit(uint32_t mode) { return (mode <= 5u) ? (1u << mode) : 0u; }

static uint32_t cia402_mode_code(uint32_t mode) {
    switch (mode) {
    case CORD_ACT_MODE_CSP:
        return CIA402_MODE_CODE_CSP;
    case CORD_ACT_MODE_CSV:
        return CIA402_MODE_CODE_CSV;
    case CORD_ACT_MODE_CST:
    case CORD_ACT_MODE_MIT:
        return CIA402_MODE_CODE_CST;
    case CORD_ACT_MODE_HOLD:
        return CIA402_MODE_CODE_CSP;
    default:
        return CIA402_MODE_CODE_CSP;
    }
}

static uint32_t cia402_mode_from_code(int8_t code) {
    if (code == (int8_t)CIA402_MODE_CODE_CSP) {
        return CORD_ACT_MODE_CSP;
    }
    if (code == (int8_t)CIA402_MODE_CODE_CSV) {
        return CORD_ACT_MODE_CSV;
    }
    if (code == (int8_t)CIA402_MODE_CODE_CST) {
        return CORD_ACT_MODE_CST;
    }
    return CORD_ACT_MODE_DISABLE;
}

static enum cia402_state cia402_eval_state(uint16_t sw) {
    if ((sw & (uint16_t)CIA402_SW_FAULT_BIT) != 0u) {
        if ((sw & 0x004Fu) == 0x000Fu) {
            return CIA402_ST_FAULT_REACTION;
        }
        return CIA402_ST_FAULT;
    }
    if ((sw & 0x004Fu) == 0x0040u) {
        return CIA402_ST_SWITCH_ON_DISABLED;
    }
    if ((sw & 0x006Fu) == 0x0027u) {
        return CIA402_ST_OPERATION_ENABLED;
    }
    if ((sw & 0x006Fu) == 0x0023u) {
        return CIA402_ST_SWITCHED_ON;
    }
    if ((sw & 0x006Fu) == 0x0021u) {
        return CIA402_ST_READY_TO_SWITCH_ON;
    }
    if ((sw & 0x006Fu) == 0x0007u) {
        return CIA402_ST_QUICK_STOP_ACTIVE;
    }
    return CIA402_ST_NOT_READY;
}

static int layout_fits(uint32_t off, uint32_t field_bytes, uint32_t frame_bytes) {
    return (off <= frame_bytes) && (field_bytes <= (frame_bytes - off)) ? 1 : 0;
}

static int rxpdo_layout_valid(const cord_cia402_rxpdo_layout_t* l) {
    if (l->frame_bytes == 0u || l->frame_bytes > 64u) {
        return 0;
    }
    if (!layout_fits(l->control_word_off, 2u, l->frame_bytes)) {
        return 0;
    }
    if (!layout_fits(l->mode_of_op_off, 1u, l->frame_bytes)) {
        return 0;
    }
    if (!layout_fits(l->target_pos_off, 4u, l->frame_bytes)) {
        return 0;
    }
    if (!layout_fits(l->target_vel_off, 4u, l->frame_bytes)) {
        return 0;
    }
    if (!layout_fits(l->target_torque_off, 2u, l->frame_bytes)) {
        return 0;
    }
    return 1;
}

static int txpdo_layout_valid(const cord_cia402_txpdo_layout_t* l) {
    if (l->frame_bytes == 0u || l->frame_bytes > 64u) {
        return 0;
    }
    if (!layout_fits(l->status_word_off, 2u, l->frame_bytes)) {
        return 0;
    }
    if (!layout_fits(l->mode_display_off, 1u, l->frame_bytes)) {
        return 0;
    }
    if (!layout_fits(l->error_code_off, 2u, l->frame_bytes)) {
        return 0;
    }
    if (!layout_fits(l->actual_pos_off, 4u, l->frame_bytes)) {
        return 0;
    }
    if (!layout_fits(l->actual_vel_off, 4u, l->frame_bytes)) {
        return 0;
    }
    if (!layout_fits(l->actual_torque_off, 2u, l->frame_bytes)) {
        return 0;
    }
    if (!layout_fits(l->dc_bus_mv_off, 2u, l->frame_bytes)) {
        return 0;
    }
    if (!layout_fits(l->temp_off, 2u, l->frame_bytes)) {
        return 0;
    }
    return 1;
}

/* ------------------------------ 错误码映射 ------------------------------ */

typedef struct cia402_err_entry_s {
    uint32_t code;
    uint32_t fault_code;
    uint32_t severity;
    const char* text;
} cia402_err_entry_t;

static const cia402_err_entry_t k_cia402_err_table[] = {
    {0x2310u, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 continuous overcurrent"},
    {0x2320u, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 motor overcurrent"},
    {0x3210u, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 DC bus overvoltage"},
    {0x3220u, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 DC bus undervoltage"},
    {0x4110u, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 device overtemperature"},
    {0x4210u, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 excess temperature"},
    {0x5110u, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 internal hardware fault"},
    {0x5441u, CORD_FAULT_SAFETY_HW_ESTOP, CIA402_SEV_FATAL, "CiA-402 emergency stop / STO"},
    {0x6010u, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 software reset"},
    {0x7300u, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 encoder / position sensor"},
    {0x7305u, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 encoder data fault"},
    {0x8110u, CORD_FAULT_DRV_OFFLINE, CIA402_SEV_ERROR, "CiA-402 CAN overrun"},
    {0x8120u, CORD_FAULT_DRV_OFFLINE, CIA402_SEV_ERROR, "CiA-402 communication error passive"},
    {0x8130u, CORD_FAULT_DRV_OFFLINE, CIA402_SEV_ERROR, "CiA-402 communication timeout"},
    {0x8131u, CORD_FAULT_DRV_OFFLINE, CIA402_SEV_ERROR, "CiA-402 heartbeat / life guard lost"},
    {0x8140u, CORD_FAULT_DRV_OFFLINE, CIA402_SEV_ERROR, "CiA-402 bus off"},
    {0x8611u, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 following error"},
    {0x8612u, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 reference limit"},
    {0x9000u, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 external fault"},
};

typedef struct cia402_range_entry_s {
    uint32_t lo;
    uint32_t hi;
    uint32_t fault_code;
    uint32_t severity;
    const char* text;
} cia402_range_entry_t;

static const cia402_range_entry_t k_cia402_range_table[] = {
    {0x2000u, 0x2FFFu, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 current category fault"},
    {0x3000u, 0x3FFFu, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 voltage category fault"},
    {0x4000u, 0x4FFFu, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 temperature category fault"},
    {0x5000u, 0x5FFFu, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 device hardware fault"},
    {0x6000u, 0x6FFFu, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 device software fault"},
    {0x7000u, 0x7FFFu, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 encoder / sensor fault"},
    {0x8100u, 0x81FFu, CORD_FAULT_DRV_OFFLINE, CIA402_SEV_ERROR, "CiA-402 communication fault"},
    {0x8600u, 0x86FFu, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 motion monitoring fault"},
    {0xFF00u, 0xFFFFu, CORD_FAULT_SAFETY_AXIS_TRIP, CIA402_SEV_ERROR, "CiA-402 vendor-specific fault"},
};

static int cia402_lookup_raw(uint32_t raw, uint32_t* out_fault, uint32_t* out_sev, const char** out_text) {
    const size_t exact_count = sizeof(k_cia402_err_table) / sizeof(k_cia402_err_table[0]);
    for (size_t i = 0; i < exact_count; ++i) {
        if (k_cia402_err_table[i].code == raw) {
            *out_fault = k_cia402_err_table[i].fault_code;
            *out_sev = k_cia402_err_table[i].severity;
            *out_text = k_cia402_err_table[i].text;
            return 1;
        }
    }
    const size_t range_count = sizeof(k_cia402_range_table) / sizeof(k_cia402_range_table[0]);
    for (size_t i = 0; i < range_count; ++i) {
        if (raw >= k_cia402_range_table[i].lo && raw <= k_cia402_range_table[i].hi) {
            *out_fault = k_cia402_range_table[i].fault_code;
            *out_sev = k_cia402_range_table[i].severity;
            *out_text = k_cia402_range_table[i].text;
            return 1;
        }
    }
    return 0;
}

static uint32_t cia402_map_fault_code(uint32_t raw) {
    uint32_t fault = CORD_FAULT_NONE;
    uint32_t sev = CIA402_SEV_ERROR;
    const char* text = NULL;
    if (raw == 0u) {
        return CORD_FAULT_NONE;
    }
    if (cia402_lookup_raw(raw, &fault, &sev, &text)) {
        (void)sev;
        (void)text;
        return fault;
    }
    return CORD_FAULT_DRV_VENDOR_UNMAPPED;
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
        for (uint32_t n = 0u; n < 8u; ++n) {
            uint32_t shift = 28u - (n * 4u);
            uint32_t nib = (raw >> shift) & 0x0Fu;
            if ((i + 1u) < cap) {
                dst[i] = k_hex[(size_t)nib];
                ++i;
            }
        }
    }
    dst[i] = '\0';
}

/* ------------------------------ 生命周期与绑定 ------------------------------ */

void cord_cia402_cfg_defaults(cord_cia402_cfg_t* cfg) {
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->struct_size = (uint32_t)sizeof(*cfg);
    cfg->device_id = 0u;
    cfg->node_id = 1u;
    cfg->counts_per_rad = 1048576.0;
    cfg->vel_counts_per_rad_s = 1048576.0;
    cfg->rated_torque_nm = 10.0;
    cfg->default_enable_mode = CORD_ACT_MODE_CSP;
    cfg->supports_csp = 1u;
    cfg->supports_csv = 1u;
    cfg->supports_cst = 1u;
    cfg->default_offline_timeout_ms = 50u;
    cfg->default_enable_grace_ms = 200u;
    cfg->rxpdo = k_default_rxpdo;
    cfg->txpdo = k_default_txpdo;
}

static int32_t cia402_create_pair(const void* cfg_in, void** out_rx, void** out_tx, const void** out_ro) {
    if (cfg_in == NULL || out_rx == NULL || out_tx == NULL || out_ro == NULL) {
        return CORD_ERR_INVAL;
    }
    const cord_cia402_cfg_t* cfg = (const cord_cia402_cfg_t*)cfg_in;
    if (cfg->struct_size != 0u && cfg->struct_size != (uint32_t)sizeof(*cfg)) {
        return CORD_ERR_INVAL;
    }
    if (!finite_d(cfg->counts_per_rad) || !(cfg->counts_per_rad > 0.0)) {
        return CORD_ERR_INVAL;
    }
    if (!finite_d(cfg->vel_counts_per_rad_s) || !(cfg->vel_counts_per_rad_s > 0.0)) {
        return CORD_ERR_INVAL;
    }
    if (!finite_d(cfg->rated_torque_nm) || !(cfg->rated_torque_nm > 0.0)) {
        return CORD_ERR_INVAL;
    }

    uint32_t def_mode = cfg->default_enable_mode;
    if (def_mode == 0u) {
        def_mode = CORD_ACT_MODE_CSP;
    }
    if (def_mode != CORD_ACT_MODE_CSP && def_mode != CORD_ACT_MODE_CSV && def_mode != CORD_ACT_MODE_CST) {
        return CORD_ERR_INVAL;
    }

    uint32_t sup_csp = (cfg->supports_csp != 0u) ? 1u : 0u;
    uint32_t sup_csv = (cfg->supports_csv != 0u) ? 1u : 0u;
    uint32_t sup_cst = (cfg->supports_cst != 0u) ? 1u : 0u;
    if (sup_csp == 0u && sup_csv == 0u && sup_cst == 0u) {
        sup_csp = 1u;
        sup_csv = 1u;
        sup_cst = 1u;
    }
    if ((def_mode == CORD_ACT_MODE_CSP && sup_csp == 0u) ||
        (def_mode == CORD_ACT_MODE_CSV && sup_csv == 0u) ||
        (def_mode == CORD_ACT_MODE_CST && sup_cst == 0u)) {
        return CORD_ERR_INVAL;
    }

    cord_cia402_rxpdo_layout_t rx_layout = (cfg->rxpdo.frame_bytes == 0u) ? k_default_rxpdo : cfg->rxpdo;
    cord_cia402_txpdo_layout_t tx_layout = (cfg->txpdo.frame_bytes == 0u) ? k_default_txpdo : cfg->txpdo;
    if (!rxpdo_layout_valid(&rx_layout) || !txpdo_layout_valid(&tx_layout)) {
        return CORD_ERR_INVAL;
    }

    cord_cia402_slot_t* slot = NULL;
    for (uint32_t i = 0u; i < CORD_ACTUATOR_MAX_INSTANCES; ++i) {
        uint32_t expected = 0u;
        if (__atomic_compare_exchange_n(&g_cia402_pool[i].in_use, &expected, 1u, 0, __ATOMIC_ACQ_REL,
                                        __ATOMIC_ACQUIRE)) {
            slot = &g_cia402_pool[i];
            break;
        }
    }
    if (slot == NULL) {
        return CORD_ERR_POOL_EXHAUSTED;
    }

    memset(&slot->ro, 0, sizeof(slot->ro));
    memset(&slot->rx, 0, sizeof(slot->rx));
    memset(&slot->tx, 0, sizeof(slot->tx));

    cord_cia402_ro_t* ro = &slot->ro;
    ro->struct_size = (uint32_t)sizeof(*ro);
    ro->device_id = cfg->device_id;
    ro->node_id = cfg->node_id;
    ro->reserved0 = 0u;
    ro->counts_per_rad = cfg->counts_per_rad;
    ro->vel_counts_per_rad_s = cfg->vel_counts_per_rad_s;
    ro->rated_torque_nm = cfg->rated_torque_nm;
    ro->default_enable_mode = def_mode;
    ro->supports_csp = sup_csp;
    ro->supports_csv = sup_csv;
    ro->supports_cst = sup_cst;
    ro->default_offline_timeout_ms =
        (cfg->default_offline_timeout_ms != 0u) ? cfg->default_offline_timeout_ms : 50u;
    ro->default_enable_grace_ms = (cfg->default_enable_grace_ms != 0u) ? cfg->default_enable_grace_ms : 200u;

    uint32_t native = mode_bit(CORD_ACT_MODE_DISABLE) | mode_bit(CORD_ACT_MODE_HOLD);
    if (sup_csp != 0u) {
        native |= mode_bit(CORD_ACT_MODE_CSP);
    }
    if (sup_csv != 0u) {
        native |= mode_bit(CORD_ACT_MODE_CSV);
    }
    if (sup_cst != 0u) {
        native |= mode_bit(CORD_ACT_MODE_CST);
    }
    ro->native_modes_mask = native;
    ro->supported_modes_mask = (sup_cst != 0u) ? (native | mode_bit(CORD_ACT_MODE_MIT)) : native;

    slot->rx.ro = ro;
    slot->rx.layout = tx_layout;
    slot->rx.last_mode_actual = CORD_ACT_MODE_DISABLE;

    slot->tx.ro = ro;
    slot->tx.layout = rx_layout;
    slot->tx.init_step = 0u;
    slot->tx.last_mode_code = cia402_mode_code(def_mode);
    slot->tx.last_actual_mode = def_mode;
    slot->tx.last_control_word = CIA402_CW_DISABLE_VOLTAGE;
    slot->tx.last_target_pos = 0.0;
    slot->tx.fault_clear_phase = 0u;

    *out_rx = (void*)&slot->rx;
    *out_tx = (void*)&slot->tx;
    *out_ro = (const void*)ro;
    return CORD_OK;
}

static void cia402_destroy_pair(void* rx_ctx, void* tx_ctx, const void* ro_shared) {
    (void)ro_shared;
    if (rx_ctx == NULL || tx_ctx == NULL) {
        return;
    }
    for (uint32_t i = 0u; i < CORD_ACTUATOR_MAX_INSTANCES; ++i) {
        cord_cia402_slot_t* slot = &g_cia402_pool[i];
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

static int32_t cia402_bind_pdo(void* rx_ctx, void* tx_ctx, const cord_hal_pdo_map_t* map) {
    if (rx_ctx == NULL || tx_ctx == NULL) {
        return CORD_ERR_INVAL;
    }
    cord_cia402_rx_ctx_t* rx = (cord_cia402_rx_ctx_t*)rx_ctx;
    cord_cia402_tx_ctx_t* tx = (cord_cia402_tx_ctx_t*)tx_ctx;
    if (rx->ro == NULL || tx->ro == NULL) {
        return CORD_ERR_INVAL;
    }
    if (map == NULL) {
        return CORD_OK;
    }
    if (map->struct_size != (uint32_t)sizeof(cord_hal_pdo_map_t)) {
        return CORD_ERR_INVAL;
    }
    if (map->entry_count == 0u) {
        return CORD_OK;
    }
    if (map->entries == NULL) {
        return CORD_ERR_INVAL;
    }
    const cord_cia402_pdo_entry_t* entries = (const cord_cia402_pdo_entry_t*)map->entries;

    /* 识别本从站条目：若 map 中存在多从站，仅绑定匹配 node_id 或首选从站，避免多从站串台。 */
    int has_node_match = 0;
    uint16_t first_slave = entries[0].slave_position;
    int multi_slave = 0;
    for (uint32_t i = 0u; i < map->entry_count; ++i) {
        if (entries[i].slave_position != first_slave) {
            multi_slave = 1;
        }
        if (entries[i].slave_position == rx->ro->node_id) {
            has_node_match = 1;
        }
    }
    const uint16_t target_slave = has_node_match ? rx->ro->node_id : first_slave;
    if (multi_slave && !has_node_match) {
        return CORD_ERR_NOENT;
    }

    /* 暂存到局部副本，校验全部通过后再原子提交，防止中途报错留下半更新脏布局。 */
    cord_cia402_txpdo_layout_t next_rx = rx->layout;
    cord_cia402_rxpdo_layout_t next_tx = tx->layout;
    uint32_t rx_base = map->domain_offset;
    uint32_t tx_base = map->domain_offset;
    int have_rx_base = 0;
    int have_tx_base = 0;
    if (map->domain_offset == 0u) {
        for (uint32_t i = 0u; i < map->entry_count; ++i) {
            const cord_cia402_pdo_entry_t* e = &entries[i];
            if (e->slave_position != target_slave) {
                continue;
            }
            if (e->is_tx_pdo != 0u) {
                if (!have_rx_base || e->byte_offset < rx_base) {
                    rx_base = e->byte_offset;
                    have_rx_base = 1;
                }
            } else {
                if (!have_tx_base || e->byte_offset < tx_base) {
                    tx_base = e->byte_offset;
                    have_tx_base = 1;
                }
            }
        }
        /* 仅当该从站最小偏移 >= frame_bytes（明确位于多从站大 domain 切片）时扣减基偏移；
         * 否则基准保持 0，确保单帧内越界偏移（如 22+4 > 24）仍被严格拒绝。 */
        if (!have_rx_base || rx_base < next_rx.frame_bytes) {
            rx_base = 0u;
        }
        if (!have_tx_base || tx_base < next_tx.frame_bytes) {
            tx_base = 0u;
        }
    }

    for (uint32_t i = 0u; i < map->entry_count; ++i) {
        const cord_cia402_pdo_entry_t* e = &entries[i];
        if (e->slave_position != target_slave) {
            continue;
        }
        const uint32_t base = (e->is_tx_pdo != 0u) ? rx_base : tx_base;
        if (e->byte_offset < base) {
            return CORD_ERR_RANGE;
        }
        uint32_t off = e->byte_offset - base;
        if (e->is_tx_pdo != 0u) {
            switch (e->entry_index) {
            case 0x6041u:
                if (!layout_fits(off, 2u, next_rx.frame_bytes)) {
                    return CORD_ERR_RANGE;
                }
                next_rx.status_word_off = off;
                break;
            case 0x6061u:
                if (!layout_fits(off, 1u, next_rx.frame_bytes)) {
                    return CORD_ERR_RANGE;
                }
                next_rx.mode_display_off = off;
                break;
            case 0x603Fu:
                if (!layout_fits(off, 2u, next_rx.frame_bytes)) {
                    return CORD_ERR_RANGE;
                }
                next_rx.error_code_off = off;
                break;
            case 0x6064u:
                if (!layout_fits(off, 4u, next_rx.frame_bytes)) {
                    return CORD_ERR_RANGE;
                }
                next_rx.actual_pos_off = off;
                break;
            case 0x606Cu:
                if (!layout_fits(off, 4u, next_rx.frame_bytes)) {
                    return CORD_ERR_RANGE;
                }
                next_rx.actual_vel_off = off;
                break;
            case 0x6077u:
                if (!layout_fits(off, 2u, next_rx.frame_bytes)) {
                    return CORD_ERR_RANGE;
                }
                next_rx.actual_torque_off = off;
                break;
            case 0x6079u: {
                uint32_t width = (e->bit_len == 32u) ? 4u : 2u;
                if (!layout_fits(off, width, next_rx.frame_bytes)) {
                    return CORD_ERR_RANGE;
                }
                next_rx.dc_bus_mv_off = off;
                break;
            }
            default:
                break;
            }
        } else {
            switch (e->entry_index) {
            case 0x6040u:
                if (!layout_fits(off, 2u, next_tx.frame_bytes)) {
                    return CORD_ERR_RANGE;
                }
                next_tx.control_word_off = off;
                break;
            case 0x6060u:
                if (!layout_fits(off, 1u, next_tx.frame_bytes)) {
                    return CORD_ERR_RANGE;
                }
                next_tx.mode_of_op_off = off;
                break;
            case 0x607Au:
                if (!layout_fits(off, 4u, next_tx.frame_bytes)) {
                    return CORD_ERR_RANGE;
                }
                next_tx.target_pos_off = off;
                break;
            case 0x60FFu:
                if (!layout_fits(off, 4u, next_tx.frame_bytes)) {
                    return CORD_ERR_RANGE;
                }
                next_tx.target_vel_off = off;
                break;
            case 0x6071u:
                if (!layout_fits(off, 2u, next_tx.frame_bytes)) {
                    return CORD_ERR_RANGE;
                }
                next_tx.target_torque_off = off;
                break;
            default:
                break;
            }
        }
    }
    rx->layout = next_rx;
    tx->layout = next_tx;
    return CORD_OK;
}

/* ------------------------------ 能力与错误查询 ------------------------------ */

static int32_t cia402_get_caps(const void* ro_in, cord_hal_drv_caps_t* out_caps) {
    if (ro_in == NULL || out_caps == NULL) {
        return CORD_ERR_INVAL;
    }
    const cord_cia402_ro_t* ro = (const cord_cia402_ro_t*)ro_in;
    memset(out_caps, 0, sizeof(*out_caps));
    out_caps->struct_size = (uint32_t)sizeof(*out_caps);
    out_caps->cap_flags = CORD_HAL_DRV_CAP_ENABLE_CONFIRM | CORD_HAL_DRV_CAP_MODE_READBACK |
                          CORD_HAL_DRV_CAP_ASYNC_FAULT_CLEAR | CORD_HAL_DRV_CAP_INIT_SEQUENCE;
    if (ro->supports_cst != 0u) {
        out_caps->cap_flags |= CORD_HAL_DRV_CAP_SW_MIT_FALLBACK;
    }
    out_caps->native_modes_mask = ro->native_modes_mask;
    out_caps->supported_modes_mask = ro->supported_modes_mask;
    memset(out_caps->supported_ff_mask, 0, sizeof(out_caps->supported_ff_mask));
    if (ro->supports_csp != 0u) {
        out_caps->supported_ff_mask[CORD_ACT_MODE_CSP] = 3u; /* pos + vel FF */
    }
    if (ro->supports_csv != 0u) {
        out_caps->supported_ff_mask[CORD_ACT_MODE_CSV] = 2u; /* vel FF */
    }
    if (ro->supports_cst != 0u) {
        out_caps->supported_ff_mask[CORD_ACT_MODE_CST] = 4u; /* torque FF */
        out_caps->supported_ff_mask[CORD_ACT_MODE_MIT] = 4u; /* SW MIT -> CST torque */
    }
    out_caps->default_offline_timeout_ms = ro->default_offline_timeout_ms;
    out_caps->default_enable_grace_ms = ro->default_enable_grace_ms;
    return CORD_OK;
}

static int32_t cia402_lookup_vendor_error(const void* ro_in, uint32_t raw_code,
                                          cord_hal_vendor_err_t* out_info) {
    (void)ro_in;
    if (out_info == NULL) {
        return CORD_ERR_INVAL;
    }
    memset(out_info, 0, sizeof(*out_info));
    out_info->raw_code = raw_code;
    if (raw_code == 0u) {
        out_info->fault_code = CORD_FAULT_NONE;
        out_info->severity = CIA402_SEV_INFO;
        copy_text(out_info->text, sizeof(out_info->text), "CiA-402 no error");
        return CORD_OK;
    }
    uint32_t fault = CORD_FAULT_NONE;
    uint32_t sev = CIA402_SEV_ERROR;
    const char* text = NULL;
    if (cia402_lookup_raw(raw_code, &fault, &sev, &text)) {
        out_info->fault_code = fault;
        out_info->severity = sev;
        copy_text(out_info->text, sizeof(out_info->text), text);
        return CORD_OK;
    }
    out_info->fault_code = CORD_FAULT_DRV_VENDOR_UNMAPPED;
    out_info->severity = CIA402_SEV_ERROR;
    format_unmapped(out_info->text, sizeof(out_info->text), "CiA-402 unmapped", raw_code);
    return CORD_OK;
}

/* ------------------------------ RX 解码 ------------------------------ */

static int32_t cia402_rx_decode(void* rx_ctx, const cord_hal_frame_t* in_frame,
                                cord_hal_mech_state_t* out_state, uint32_t* out_rx_flags) {
    if (rx_ctx == NULL || in_frame == NULL || out_state == NULL || out_rx_flags == NULL) {
        return CORD_ERR_INVAL;
    }
    cord_cia402_rx_ctx_t* rx = (cord_cia402_rx_ctx_t*)rx_ctx;
    if (rx->ro == NULL) {
        return CORD_ERR_INVAL;
    }
    *out_rx_flags = 0u;
    if (in_frame->len < rx->layout.frame_bytes) {
        return CORD_ERR_RANGE;
    }
    const uint8_t* d = in_frame->data;
    const cord_cia402_txpdo_layout_t* l = &rx->layout;
    uint16_t status_word = rd_u16_le(&d[l->status_word_off]);
    int8_t mode_display = (int8_t)d[l->mode_display_off];
    uint16_t error_code = rd_u16_le(&d[l->error_code_off]);
    int32_t pos_raw = rd_i32_le(&d[l->actual_pos_off]);
    int32_t vel_raw = rd_i32_le(&d[l->actual_vel_off]);
    int16_t torque_raw = rd_i16_le(&d[l->actual_torque_off]);
    uint16_t dc_bus_mv =
        (l->dc_bus_mv_off != UINT32_MAX && layout_fits(l->dc_bus_mv_off, 2u, l->frame_bytes))
            ? rd_u16_le(&d[l->dc_bus_mv_off])
            : 0u;
    int16_t temp_0p1c =
        (l->temp_off != UINT32_MAX && layout_fits(l->temp_off, 2u, l->frame_bytes))
            ? rd_i16_le(&d[l->temp_off])
            : 0;

    enum cia402_state st = cia402_eval_state(status_word);
    uint32_t actual_mode = cia402_mode_from_code(mode_display);

    uint32_t fault = CORD_FAULT_NONE;
    if (error_code != 0u) {
        fault = cia402_map_fault_code((uint32_t)error_code);
    } else if (st == CIA402_ST_FAULT || st == CIA402_ST_FAULT_REACTION) {
        fault = CORD_FAULT_SAFETY_AXIS_TRIP;
    }

    memset(out_state, 0, sizeof(*out_state));
    out_state->stamp_mono_ns = in_frame->stamp_mono_ns;
    out_state->q_mech = (double)pos_raw / rx->ro->counts_per_rad;
    out_state->dq_mech = (double)vel_raw / rx->ro->vel_counts_per_rad_s;
    out_state->ddq_mech = 0.0;
    out_state->tau_mech = ((double)torque_raw * rx->ro->rated_torque_nm) / 1000.0;
    out_state->status_word = (uint32_t)status_word;
    out_state->mode_actual = actual_mode;
    out_state->fault_code = fault;
    out_state->vendor_error = (uint32_t)error_code;
    out_state->motor_temp_c = (float)((double)temp_0p1c * 0.1);
    out_state->driver_temp_c = 0.0f;
    out_state->bus_voltage_v = (float)((double)dc_bus_mv * 0.001);
    out_state->phase_current_a = 0.0f;
    out_state->flags = 0u;

    rx->last_status_word = (uint32_t)status_word;
    rx->last_mode_actual = actual_mode;
    rx->last_fault_code = fault;
    rx->last_vendor_error = (uint32_t)error_code;
    rx->last_state_enum = (uint32_t)st;
    rx->frames_decoded += 1u;
    *out_rx_flags = CORD_RX_F_COMMIT;
    return CORD_OK;
}

static int32_t cia402_rx_actual_mode(const void* rx_ctx, uint32_t* out_mode) {
    if (rx_ctx == NULL || out_mode == NULL) {
        return CORD_ERR_INVAL;
    }
    const cord_cia402_rx_ctx_t* rx = (const cord_cia402_rx_ctx_t*)rx_ctx;
    *out_mode = rx->last_mode_actual;
    return CORD_OK;
}

/* ------------------------------ TX 打包辅助 ------------------------------ */

static void fill_rx_frame(const cord_cia402_tx_ctx_t* tx, cord_hal_frame_t* f, uint32_t cw,
                          uint32_t mode_code, double pos_si, double vel_si, double tau_nm) {
    const cord_cia402_rxpdo_layout_t* l = &tx->layout;
    const cord_cia402_ro_t* ro = tx->ro;
    uint8_t* d = f->data;
    memset(f, 0, sizeof(*f));
    f->id = (uint32_t)ro->node_id;
    f->len = l->frame_bytes;

    double pos_counts = pos_si * ro->counts_per_rad;
    double vel_counts = vel_si * ro->vel_counts_per_rad_s;
    double tau_permille = tau_nm * (1000.0 / ro->rated_torque_nm);

    wr_u16_le(&d[l->control_word_off], (uint16_t)(cw & 0xFFFFu));
    d[l->mode_of_op_off] = (uint8_t)(mode_code & 0xFFu);
    wr_i32_le(&d[l->target_pos_off], quantize_i32(pos_counts));
    wr_i32_le(&d[l->target_vel_off], quantize_i32(vel_counts));
    wr_i16_le(&d[l->target_torque_off], quantize_i16(tau_permille));
}

static int cmd_fields_finite(const cord_hal_mech_cmd_t* cmd) {
    if (!finite_d(cmd->q_des) || !finite_d(cmd->dq_des) || !finite_d(cmd->tau_ff) || !finite_d(cmd->kp) ||
        !finite_d(cmd->kd) || !finite_d(cmd->torque_limit)) {
        return 0;
    }
    return 1;
}

static int32_t emit_single(cord_hal_frame_t* out_frames, uint32_t* out_count, const cord_hal_frame_t* frame) {
    out_frames[0] = *frame;
    *out_count = 1u;
    return CORD_OK;
}

static void set_tx_disable(cord_cia402_tx_ctx_t* tx, cord_hal_frame_t* f) {
    fill_rx_frame(tx, f, CIA402_CW_DISABLE_VOLTAGE, tx->last_mode_code, tx->last_target_pos, 0.0, 0.0);
    tx->init_step = 0u;
    tx->last_control_word = CIA402_CW_DISABLE_VOLTAGE;
}

/* ------------------------------ TX 编码 ------------------------------ */

static int32_t cia402_tx_encode(void* tx_ctx, const cord_hal_mech_cmd_t* cmd, cord_hal_frame_t* out_frames,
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
    cord_cia402_tx_ctx_t* tx = (cord_cia402_tx_ctx_t*)tx_ctx;
    if (tx->ro == NULL) {
        return CORD_ERR_INVAL;
    }
    const cord_cia402_ro_t* ro = tx->ro;
    cord_hal_frame_t f;
    memset(&f, 0, sizeof(f));

    if (cmd->mode == CORD_ACT_MODE_DISABLE) {
        set_tx_disable(tx, &f);
        tx->init_step = 0u;
        tx->last_control_word = CIA402_CW_DISABLE_VOLTAGE;
        tx->last_actual_mode = CORD_ACT_MODE_DISABLE;
        *out_actual_sent_mode = CORD_ACT_MODE_DISABLE;
        (void)emit_single(out_frames, out_count, &f);
        return CORD_OK;
    }

    if (cmd->mode != CORD_ACT_MODE_CSP && cmd->mode != CORD_ACT_MODE_CSV && cmd->mode != CORD_ACT_MODE_CST &&
        cmd->mode != CORD_ACT_MODE_HOLD && cmd->mode != CORD_ACT_MODE_MIT) {
        set_tx_disable(tx, &f);
        tx->init_step = 0u;
        (void)emit_single(out_frames, out_count, &f);
        *out_actual_sent_mode = CORD_ACT_MODE_DISABLE;
        tx->last_actual_mode = CORD_ACT_MODE_DISABLE;
        return CORD_ERR_INVAL;
    }

    if (!cmd_fields_finite(cmd)) {
        set_tx_disable(tx, &f);
        tx->init_step = 0u;
        (void)emit_single(out_frames, out_count, &f);
        *out_actual_sent_mode = CORD_ACT_MODE_DISABLE;
        tx->last_actual_mode = CORD_ACT_MODE_DISABLE;
        tx->last_control_word = CIA402_CW_DISABLE_VOLTAGE;
        return CORD_ERR_INVAL;
    }

    uint32_t mode_code = tx->last_mode_code;
    uint32_t actual = CORD_ACT_MODE_DISABLE;
    double pos_si = cmd->q_des;
    double vel_si = 0.0;
    double tau_nm = 0.0;

    switch (cmd->mode) {
    case CORD_ACT_MODE_HOLD:
        if (ro->supports_csp == 0u) {
            set_tx_disable(tx, &f);
            (void)emit_single(out_frames, out_count, &f);
            *out_actual_sent_mode = CORD_ACT_MODE_DISABLE;
            tx->last_actual_mode = CORD_ACT_MODE_DISABLE;
            return CORD_ERR_UNSUPPORTED;
        }
        mode_code = CIA402_MODE_CODE_CSP;
        actual = CORD_ACT_MODE_CSP;
        vel_si = 0.0;
        tau_nm = 0.0;
        break;
    case CORD_ACT_MODE_CSP:
        if (ro->supports_csp == 0u) {
            set_tx_disable(tx, &f);
            (void)emit_single(out_frames, out_count, &f);
            *out_actual_sent_mode = CORD_ACT_MODE_DISABLE;
            tx->last_actual_mode = CORD_ACT_MODE_DISABLE;
            return CORD_ERR_UNSUPPORTED;
        }
        mode_code = CIA402_MODE_CODE_CSP;
        actual = CORD_ACT_MODE_CSP;
        vel_si = cmd->dq_des;
        tau_nm = cmd->tau_ff;
        break;
    case CORD_ACT_MODE_CSV:
        if (ro->supports_csv == 0u) {
            set_tx_disable(tx, &f);
            (void)emit_single(out_frames, out_count, &f);
            *out_actual_sent_mode = CORD_ACT_MODE_DISABLE;
            tx->last_actual_mode = CORD_ACT_MODE_DISABLE;
            return CORD_ERR_UNSUPPORTED;
        }
        mode_code = CIA402_MODE_CODE_CSV;
        actual = CORD_ACT_MODE_CSV;
        vel_si = cmd->dq_des;
        tau_nm = cmd->tau_ff;
        break;
    case CORD_ACT_MODE_CST:
    case CORD_ACT_MODE_MIT:
    default:
        if (ro->supports_cst == 0u) {
            set_tx_disable(tx, &f);
            (void)emit_single(out_frames, out_count, &f);
            *out_actual_sent_mode = CORD_ACT_MODE_DISABLE;
            tx->last_actual_mode = CORD_ACT_MODE_DISABLE;
            return CORD_ERR_UNSUPPORTED;
        }
        /* MIT 无原生 CiA-402 模式：软件 MIT 退化到 CST 力矩通道执行。 */
        mode_code = CIA402_MODE_CODE_CST;
        actual = CORD_ACT_MODE_CST;
        vel_si = 0.0;
        tau_nm = cmd->tau_ff;
        break;
    }

    fill_rx_frame(tx, &f, CIA402_CW_ENABLE_OP, mode_code, pos_si, vel_si, tau_nm);
    tx->last_mode_code = mode_code;
    tx->last_actual_mode = actual;
    tx->last_control_word = CIA402_CW_ENABLE_OP;
    tx->last_target_pos = pos_si;
    *out_actual_sent_mode = actual;
    (void)emit_single(out_frames, out_count, &f);
    return CORD_OK;
}

/* ------------------------------ 初始化/失能/清错 ------------------------------ */

static int32_t cia402_tx_init_step(void* tx_ctx, const cord_hal_rx_hint_t* rx_hint, uint64_t now_ns,
                                   cord_hal_frame_t* out_frames, uint32_t max_frames, uint32_t* out_count,
                                   uint32_t* out_should_send) {
    if (tx_ctx == NULL || out_frames == NULL || out_count == NULL || out_should_send == NULL) {
        return CORD_ERR_INVAL;
    }
    *out_count = 0u;
    *out_should_send = 0u;
    if (max_frames < 1u) {
        return CORD_ERR_RANGE;
    }
    cord_cia402_tx_ctx_t* tx = (cord_cia402_tx_ctx_t*)tx_ctx;
    if (tx->ro == NULL) {
        return CORD_ERR_INVAL;
    }

    int fault_present = 0;
    if (rx_hint != NULL) {
        if (finite_d(rx_hint->mech_pos)) {
            tx->last_target_pos = rx_hint->mech_pos;
        }
        if (rx_hint->fault_code != 0u || (rx_hint->status_word & CIA402_SW_FAULT_BIT) != 0u) {
            fault_present = 1;
        }
    }

    uint32_t cw = CIA402_CW_DISABLE_VOLTAGE;
    uint32_t mode_code = tx->last_mode_code;
    if (fault_present != 0) {
        /* FAULT 态禁止隐式清错：仅维持失能电压，清错走显式 tx_fault_clear_step。 */
        tx->init_step = 0u;
        cw = CIA402_CW_DISABLE_VOLTAGE;
        mode_code = tx->last_mode_code;
    } else if (rx_hint != NULL && (rx_hint->stamp_mono_ns != 0u || rx_hint->status_word != 0u)) {
        enum cia402_state st = cia402_eval_state((uint16_t)(rx_hint->status_word & 0xFFFFu));
        if (st == CIA402_ST_OPERATION_ENABLED || st == CIA402_ST_SWITCHED_ON) {
            cw = CIA402_CW_ENABLE_OP;
            tx->init_step = 3u;
        } else if (st == CIA402_ST_READY_TO_SWITCH_ON) {
            cw = CIA402_CW_SWITCH_ON;
            tx->init_step = 2u;
        } else {
            cw = CIA402_CW_SHUTDOWN;
            tx->init_step = 1u;
        }
        mode_code = tx->last_mode_code;
    } else {
        if (tx->init_step == 0u) {
            cw = CIA402_CW_SHUTDOWN;
            tx->init_step = 1u;
        } else if (tx->init_step == 1u) {
            cw = CIA402_CW_SWITCH_ON;
            tx->init_step = 2u;
        } else {
            cw = CIA402_CW_ENABLE_OP;
            tx->init_step = 3u;
        }
        mode_code = tx->last_mode_code;
    }

    cord_hal_frame_t f;
    fill_rx_frame(tx, &f, cw, mode_code, tx->last_target_pos, 0.0, 0.0);
    f.stamp_mono_ns = now_ns;
    tx->last_control_word = cw;
    if (fault_present != 0) {
        tx->last_actual_mode = CORD_ACT_MODE_DISABLE;
    }
    out_frames[0] = f;
    *out_count = 1u;
    *out_should_send = 1u;
    return CORD_OK;
}

static int32_t cia402_tx_safe_disable(void* tx_ctx, const cord_hal_rx_hint_t* rx_hint, uint32_t reason,
                                      cord_hal_frame_t* out_frames, uint32_t max_frames, uint32_t* out_count,
                                      uint32_t* out_should_send, uint32_t* out_actual_sent_mode) {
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
    cord_cia402_tx_ctx_t* tx = (cord_cia402_tx_ctx_t*)tx_ctx;
    if (tx->ro == NULL) {
        return CORD_ERR_INVAL;
    }

    double pos_si = tx->last_target_pos;
    if (rx_hint != NULL && finite_d(rx_hint->mech_pos)) {
        pos_si = rx_hint->mech_pos;
    }
    uint32_t mode_code = tx->last_mode_code;
    if (mode_code != CIA402_MODE_CODE_CSP && mode_code != CIA402_MODE_CODE_CSV &&
        mode_code != CIA402_MODE_CODE_CST) {
        mode_code = cia402_mode_code(tx->ro->default_enable_mode);
    }

    cord_hal_frame_t f;
    fill_rx_frame(tx, &f, CIA402_CW_DISABLE_VOLTAGE, mode_code, pos_si, 0.0, 0.0);
    tx->init_step = 0u;
    tx->last_mode_code = mode_code;
    tx->last_control_word = CIA402_CW_DISABLE_VOLTAGE;
    tx->last_actual_mode = CORD_ACT_MODE_DISABLE;
    tx->last_target_pos = pos_si;
    out_frames[0] = f;
    *out_count = 1u;
    *out_should_send = 1u;
    *out_actual_sent_mode = CORD_ACT_MODE_DISABLE;
    return CORD_OK;
}

static int32_t cia402_tx_fault_clear_step(void* tx_ctx, const cord_hal_rx_hint_t* rx_hint, uint32_t req_seq,
                                          uint64_t now_ns, cord_hal_frame_t* out_frames, uint32_t max_frames,
                                          uint32_t* out_count, uint32_t* out_should_send) {
    if (tx_ctx == NULL || out_frames == NULL || out_count == NULL || out_should_send == NULL) {
        return CORD_ERR_INVAL;
    }
    *out_count = 0u;
    *out_should_send = 0u;
    if (max_frames < 1u) {
        return CORD_ERR_RANGE;
    }
    cord_cia402_tx_ctx_t* tx = (cord_cia402_tx_ctx_t*)tx_ctx;
    if (tx->ro == NULL) {
        return CORD_ERR_INVAL;
    }

    if (tx->req_seen != 0u && tx->last_req_seq != req_seq) {
        tx->fault_clear_phase = 0u;
    }
    tx->req_seen = 1u;
    tx->last_req_seq = req_seq;

    int fault_present = 1;
    if (rx_hint != NULL) {
        if (finite_d(rx_hint->mech_pos)) {
            tx->last_target_pos = rx_hint->mech_pos;
        }
        fault_present =
            (rx_hint->fault_code != 0u || (rx_hint->status_word & CIA402_SW_FAULT_BIT) != 0u) ? 1 : 0;
    }

    if (tx->fault_clear_phase == 0u) {
        if (fault_present == 0) {
            /* 无故障码：一帧不发，立即返回成功。 */
            return CORD_OK;
        }
        cord_hal_frame_t f;
        fill_rx_frame(tx, &f, CIA402_CW_FAULT_RESET, tx->last_mode_code, tx->last_target_pos, 0.0, 0.0);
        f.stamp_mono_ns = now_ns;
        tx->fault_clear_phase = 1u;
        tx->last_control_word = CIA402_CW_FAULT_RESET;
        out_frames[0] = f;
        *out_count = 1u;
        *out_should_send = 1u;
        return CORD_OK;
    }

    /* 第二拍拉低 bit7，构成 0->1->0 真实上升沿。 */
    cord_hal_frame_t f;
    fill_rx_frame(tx, &f, CIA402_CW_DISABLE_VOLTAGE, tx->last_mode_code, tx->last_target_pos, 0.0, 0.0);
    f.stamp_mono_ns = now_ns;
    tx->fault_clear_phase = 0u;
    tx->last_control_word = CIA402_CW_DISABLE_VOLTAGE;
    out_frames[0] = f;
    *out_count = 1u;
    *out_should_send = 1u;
    return CORD_OK;
}

/* ------------------------------ 导出函数表 ------------------------------ */

const cord_hal_drv_base_ops_t cord_drv_cia402_base_ops_vtable = {CORD_HAL_ABI_VERSION,
                                                                 (uint32_t)sizeof(cord_hal_drv_base_ops_t),
                                                                 cia402_create_pair,
                                                                 cia402_bind_pdo,
                                                                 cia402_destroy_pair,
                                                                 cia402_get_caps,
                                                                 cia402_lookup_vendor_error,
                                                                 NULL,
                                                                 NULL};

const cord_hal_actuator_ops_t cord_drv_cia402_actuator_ops_vtable = {
    CORD_HAL_ABI_VERSION,   (uint32_t)sizeof(cord_hal_actuator_ops_t),
    cia402_rx_decode,       cia402_rx_actual_mode,
    cia402_tx_encode,       cia402_tx_init_step,
    cia402_tx_safe_disable, cia402_tx_fault_clear_step};

const cord_hal_drv_base_ops_t* cord_drv_cia402_base_ops(void) { return &cord_drv_cia402_base_ops_vtable; }

const cord_hal_actuator_ops_t* cord_drv_cia402_actuator_ops(void) {
    return &cord_drv_cia402_actuator_ops_vtable;
}
