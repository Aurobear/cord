/**
 * @file cia402_codec.h
 * @brief 纯 C11 CiA-402 (IEC 61800-7-201) 状态字译码、控制字步进与模式映射公共基库。
 *
 * 唯一职责：提供无状态、零堆分配、零 POSIX 依赖的 CiA-402 协议位域编解码原语，
 * 供执行器与灵巧手等伺服协议驱动复用。
 */

#ifndef CORD_DRV_COMMON_CIA402_CODEC_H
#define CORD_DRV_COMMON_CIA402_CODEC_H

#include "cord/error.h"
#include "cord/shm_layout.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* CiA-402 6040h 控制字标准命令值 */
#define CORD_CIA402_CW_DISABLE_VOLTAGE 0x0000u
#define CORD_CIA402_CW_QUICK_STOP 0x0002u
#define CORD_CIA402_CW_SHUTDOWN 0x0006u
#define CORD_CIA402_CW_SWITCH_ON 0x0007u
#define CORD_CIA402_CW_ENABLE_OP 0x000Fu
#define CORD_CIA402_CW_FAULT_RESET_BIT 0x0080u

/* CiA-402 6041h 状态字常用位 */
#define CORD_CIA402_SW_READY_TO_SWITCH_ON (1u << 0)
#define CORD_CIA402_SW_SWITCHED_ON (1u << 1)
#define CORD_CIA402_SW_OP_ENABLED (1u << 2)
#define CORD_CIA402_SW_FAULT (1u << 3)
#define CORD_CIA402_SW_VOLTAGE_ENABLED (1u << 4)
#define CORD_CIA402_SW_QUICK_STOP (1u << 5)
#define CORD_CIA402_SW_SWITCH_ON_DISABLED (1u << 6)
#define CORD_CIA402_SW_WARNING (1u << 7)

/* CiA-402 6060h/6061h 模式编码 */
#define CORD_CIA402_OPMODE_NONE 0
#define CORD_CIA402_OPMODE_CSP 8
#define CORD_CIA402_OPMODE_CSV 9
#define CORD_CIA402_OPMODE_CST 10

typedef enum cord_cia402_state_e {
    CORD_CIA402_STATE_NOT_READY = 0,
    CORD_CIA402_STATE_SWITCH_ON_DISABLED = 1,
    CORD_CIA402_STATE_READY_TO_SWITCH_ON = 2,
    CORD_CIA402_STATE_SWITCHED_ON = 3,
    CORD_CIA402_STATE_OP_ENABLED = 4,
    CORD_CIA402_STATE_QUICK_STOP_ACTIVE = 5,
    CORD_CIA402_STATE_FAULT_REACTION_ACTIVE = 6,
    CORD_CIA402_STATE_FAULT = 7,
} cord_cia402_state_t;

/* 从 6041h 状态字译出 CiA-402 PDS 状态机当前状态。 */
cord_cia402_state_t cord_cia402_decode_status(uint16_t status_word);

/* 根据当前状态字计算向 OPERATION_ENABLED 推进的下一步控制字；已处于 FAULT 时返 SHUTDOWN 抑或需显式清障。 */
uint16_t cord_cia402_next_enable_cw(uint16_t status_word);

/* 根据当前状态字计算安全失能控制字（prefer_quick_stop != 0 且当前在 OP_ENABLED 时发 QUICK_STOP）。 */
uint16_t cord_cia402_safe_disable_cw(uint16_t status_word, uint32_t prefer_quick_stop);

/* 计算清障脉冲控制字（rising_edge != 0 置 bit7，否则清 bit7 以便产生上升沿）。 */
uint16_t cord_cia402_fault_reset_cw(uint32_t rising_edge);

/* CORD_ACT_MODE_* 与 CiA-402 6060h/6061h 模式双向映射。 */
int32_t cord_cia402_mode_from_cord(uint32_t cord_mode, int8_t* out_opmode);
uint32_t cord_cia402_mode_to_cord(int8_t opmode);

#ifdef __cplusplus
}
#endif

#endif /* CORD_DRV_COMMON_CIA402_CODEC_H */
