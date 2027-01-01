/**
 * @file serial_hand.h
 * @brief 平台无关纯 C11 通用串口 6–16 轴灵巧手协议驱动（实现 cord_hal_hand_ops_t 与 device_core 接入）。
 *
 * 纯核心红线：零 POSIX/Linux 头、零堆分配、固定静态实例池、rx_ctx/tx_ctx/ro_shared 硬隔离，
 * 单帧最大 44B（<= cord_hal_frame_t 64B 容量），确保 16 轴下仍可单帧收发无分片风险。
 */

#ifndef CORD_DRV_SERIAL_HAND_H
#define CORD_DRV_SERIAL_HAND_H

#include "cord/error.h"
#include "cord/hal/device.h"
#include "cord/hal/driver.h"
#include "cord/pod/hand.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_SERIAL_HAND_COMPATIBLE "generic,serial-hand"
#define CORD_SERIAL_HAND_SYNC0 0xACu
#define CORD_SERIAL_HAND_SYNC1 0x48u
#define CORD_SERIAL_HAND_MIN_DOF 6u
#define CORD_SERIAL_HAND_MAX_DOF 16u
#define CORD_SERIAL_HAND_MAX_INSTANCES 8u

/* 报文类型 */
#define CORD_SERIAL_HAND_MSG_STATE_POS 0x01u    /* 12 + 2*dof 字节 (<= 44B) */
#define CORD_SERIAL_HAND_MSG_STATE_FORCE 0x02u  /* 8 + 2*dof 字节  (<= 40B) */
#define CORD_SERIAL_HAND_MSG_CMD_POS 0x10u      /* 10 + 2*dof 字节 (<= 42B) */
#define CORD_SERIAL_HAND_MSG_SAFE_DISABLE 0x1Fu /* 8B 固定失能安全帧 */

/* 状态帧标志位 */
#define CORD_SERIAL_HAND_PKT_F_VALID (1u << 0)
#define CORD_SERIAL_HAND_PKT_F_FAULT (1u << 1)

/* 厂商错误码 */
#define CORD_SERIAL_HAND_ERR_STALL 0x01u
#define CORD_SERIAL_HAND_ERR_OVER_TEMP 0x02u
#define CORD_SERIAL_HAND_ERR_UNDER_VOLT 0x03u

typedef struct cord_serial_hand_cfg_s {
    uint32_t struct_size;
    uint32_t hand_id;
    uint32_t hal_session_id;
    uint32_t dof_count; /* 必须位于 [6, 16]，默认 6 */
    uint32_t default_offline_timeout_ms;
    float q_min_rad; /* 默认 0.0f */
    float q_max_rad; /* 默认 3.1415926f */
    uint32_t reserved[4];
} cord_serial_hand_cfg_t;

void cord_serial_hand_cfg_defaults(cord_serial_hand_cfg_t* cfg);

/* 确定性组帧辅助（用于单测构造灵巧手状态报文，与 rx_decode 同源）。 */
int32_t cord_serial_hand_encode_pos_state(const cord_hand_state_t* st, uint8_t pkt_flags, uint8_t* out_buf,
                                          uint32_t out_cap, uint32_t* out_len);
int32_t cord_serial_hand_encode_force_state(const cord_hand_state_t* st, uint8_t* out_buf, uint32_t out_cap,
                                            uint32_t* out_len);

const cord_hal_drv_base_ops_t* cord_drv_serial_hand_base_ops(void);
const cord_hal_hand_ops_t* cord_drv_serial_hand_ops(void);
const cord_hal_driver_desc_t* cord_drv_serial_hand_desc(void);

#ifdef __cplusplus
}
#endif

#endif /* CORD_DRV_SERIAL_HAND_H */
