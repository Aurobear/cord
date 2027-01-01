/**
 * @file cia402_codec.c
 * @brief 纯 C11 CiA-402 (IEC 61800-7-201) 状态字译码、控制字步进与模式映射实现。
 */

#include "common/cia402_codec.h"

#include <stddef.h>

cord_cia402_state_t cord_cia402_decode_status(uint16_t status_word) {
    /* 先按 0x004F 掩码识别不含 Quick-Stop 位的 4 种基础态（含 FAULT） */
    const uint16_t m4f = (uint16_t)(status_word & 0x004Fu);
    if (m4f == 0x0000u) {
        return CORD_CIA402_STATE_NOT_READY;
    }
    if (m4f == 0x0040u) {
        return CORD_CIA402_STATE_SWITCH_ON_DISABLED;
    }
    if (m4f == 0x000Fu) {
        return CORD_CIA402_STATE_FAULT_REACTION_ACTIVE;
    }
    if (m4f == 0x0008u) {
        return CORD_CIA402_STATE_FAULT;
    }

    /* 其余态需结合 bit5 (Quick Stop, 0x006F 掩码) 判定 */
    const uint16_t m6f = (uint16_t)(status_word & 0x006Fu);
    if (m6f == 0x0021u) {
        return CORD_CIA402_STATE_READY_TO_SWITCH_ON;
    }
    if (m6f == 0x0023u) {
        return CORD_CIA402_STATE_SWITCHED_ON;
    }
    if (m6f == 0x0027u) {
        return CORD_CIA402_STATE_OP_ENABLED;
    }
    if (m6f == 0x0007u) {
        return CORD_CIA402_STATE_QUICK_STOP_ACTIVE;
    }

    /* 保留未定义组合按最保守的 NOT_READY 处理 */
    return CORD_CIA402_STATE_NOT_READY;
}

uint16_t cord_cia402_next_enable_cw(uint16_t status_word) {
    switch (cord_cia402_decode_status(status_word)) {
    case CORD_CIA402_STATE_SWITCH_ON_DISABLED:
        return CORD_CIA402_CW_SHUTDOWN;
    case CORD_CIA402_STATE_READY_TO_SWITCH_ON:
        return CORD_CIA402_CW_SWITCH_ON;
    case CORD_CIA402_STATE_SWITCHED_ON:
    case CORD_CIA402_STATE_OP_ENABLED:
    case CORD_CIA402_STATE_QUICK_STOP_ACTIVE:
        return CORD_CIA402_CW_ENABLE_OP;
    case CORD_CIA402_STATE_NOT_READY:
    case CORD_CIA402_STATE_FAULT_REACTION_ACTIVE:
    case CORD_CIA402_STATE_FAULT:
    default:
        /* 故障态绝不自动清障，必须由显式 fault_clear 路径触发上升沿 */
        return CORD_CIA402_CW_DISABLE_VOLTAGE;
    }
}

uint16_t cord_cia402_safe_disable_cw(uint16_t status_word, uint32_t prefer_quick_stop) {
    if (prefer_quick_stop != 0u && cord_cia402_decode_status(status_word) == CORD_CIA402_STATE_OP_ENABLED) {
        return CORD_CIA402_CW_QUICK_STOP;
    }
    return CORD_CIA402_CW_DISABLE_VOLTAGE;
}

uint16_t cord_cia402_fault_reset_cw(uint32_t rising_edge) {
    return (rising_edge != 0u) ? CORD_CIA402_CW_FAULT_RESET_BIT : CORD_CIA402_CW_DISABLE_VOLTAGE;
}

int32_t cord_cia402_mode_from_cord(uint32_t cord_mode, int8_t* out_opmode) {
    if (out_opmode == NULL) {
        return CORD_ERR_INVAL;
    }
    switch (cord_mode) {
    case CORD_ACT_MODE_DISABLE:
        *out_opmode = (int8_t)CORD_CIA402_OPMODE_NONE;
        return CORD_OK;
    case CORD_ACT_MODE_CSP:
        *out_opmode = (int8_t)CORD_CIA402_OPMODE_CSP;
        return CORD_OK;
    case CORD_ACT_MODE_CSV:
        *out_opmode = (int8_t)CORD_CIA402_OPMODE_CSV;
        return CORD_OK;
    case CORD_ACT_MODE_CST:
        *out_opmode = (int8_t)CORD_CIA402_OPMODE_CST;
        return CORD_OK;
    default:
        return CORD_ERR_UNSUPPORTED;
    }
}

uint32_t cord_cia402_mode_to_cord(int8_t opmode) {
    switch (opmode) {
    case CORD_CIA402_OPMODE_CSP:
        return CORD_ACT_MODE_CSP;
    case CORD_CIA402_OPMODE_CSV:
        return CORD_ACT_MODE_CSV;
    case CORD_CIA402_OPMODE_CST:
        return CORD_ACT_MODE_CST;
    case CORD_CIA402_OPMODE_NONE:
    default:
        return CORD_ACT_MODE_DISABLE;
    }
}
