/**
 * @file serial_ft.h
 * @brief 平台无关纯 C11 通用串口六维力传感器协议驱动（实现 cord_hal_ft_ops_t 与 device_core 接入）。
 *
 * 纯核心红线：零 POSIX/Linux 头、零堆分配、固定静态实例池、rx_ctx/tx_ctx/ro_shared 硬隔离。
 */

#ifndef CORD_DRV_SERIAL_FT_H
#define CORD_DRV_SERIAL_FT_H

#include "cord/error.h"
#include "cord/hal/device.h"
#include "cord/hal/driver.h"
#include "cord/pod/ft_sensor.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_SERIAL_FT_COMPATIBLE "generic,serial-ft6"
#define CORD_SERIAL_FT_FRAME_BYTES 36u
#define CORD_SERIAL_FT_SYNC0 0xABu
#define CORD_SERIAL_FT_SYNC1 0x54u
#define CORD_SERIAL_FT_MAX_INSTANCES 16u

/* 帧内状态字节位定义 */
#define CORD_SERIAL_FT_PKT_F_VALID (1u << 0)
#define CORD_SERIAL_FT_PKT_F_CALIBRATED (1u << 1)
#define CORD_SERIAL_FT_PKT_F_OVERLOAD (1u << 2)
#define CORD_SERIAL_FT_PKT_F_FAULT (1u << 3)

/* 标准厂商故障码（lookup_vendor_error 查表） */
#define CORD_SERIAL_FT_ERR_OVERLOAD 0x01u
#define CORD_SERIAL_FT_ERR_BRIDGE_OPEN 0x02u
#define CORD_SERIAL_FT_ERR_OVER_TEMP 0x03u

typedef struct cord_serial_ft_cfg_s {
    uint32_t struct_size;
    uint32_t sensor_id;
    uint32_t hal_session_id;
    uint32_t default_offline_timeout_ms;
    double max_force_n;   /* 力幅值软上限 (N)，默认 2000.0 */
    double max_torque_nm; /* 力矩幅值软上限 (N*m)，默认 200.0 */
    uint32_t reserved[4];
} cord_serial_ft_cfg_t;

void cord_serial_ft_cfg_defaults(cord_serial_ft_cfg_t* cfg);

/* 确定性组帧辅助（用于单测构造 36B 串口六维力报文，与 rx_decode 同源）。 */
int32_t cord_serial_ft_encode_frame(const cord_ft_sensor_t* ft, uint8_t pkt_flags, uint8_t vendor_err,
                                    uint8_t out_frame[CORD_SERIAL_FT_FRAME_BYTES]);

const cord_hal_drv_base_ops_t* cord_drv_serial_ft_base_ops(void);
const cord_hal_ft_ops_t* cord_drv_serial_ft_ops(void);
const cord_hal_driver_desc_t* cord_drv_serial_ft_desc(void);

#ifdef __cplusplus
}
#endif

#endif /* CORD_DRV_SERIAL_FT_H */
