/**
 * @file serial_imu.h
 * @brief 平台无关纯 C11 通用串口 IMU 协议驱动（实现 cord_hal_imu_ops_t 与 device_core 接入）。
 *
 * 纯核心红线：零 POSIX/Linux 头、零堆分配、固定静态实例池、rx_ctx/tx_ctx/ro_shared 硬隔离。
 */

#ifndef CORD_DRV_SERIAL_IMU_H
#define CORD_DRV_SERIAL_IMU_H

#include "cord/error.h"
#include "cord/hal/device.h"
#include "cord/hal/driver.h"
#include "cord/pod/imu.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_SERIAL_IMU_COMPATIBLE "generic,serial-imu"
#define CORD_SERIAL_IMU_FRAME_BYTES 48u
#define CORD_SERIAL_IMU_SYNC0 0xAAu
#define CORD_SERIAL_IMU_SYNC1 0x55u
#define CORD_SERIAL_IMU_MSG_STATE 0x01u
#define CORD_SERIAL_IMU_MAX_INSTANCES 16u

/* 帧内状态字节位定义 */
#define CORD_SERIAL_IMU_PKT_F_VALID (1u << 0)
#define CORD_SERIAL_IMU_PKT_F_CALIBRATED (1u << 1)
#define CORD_SERIAL_IMU_PKT_F_FAULT (1u << 2)

typedef struct cord_serial_imu_cfg_s {
    uint32_t struct_size;
    uint32_t sensor_id;
    uint32_t hal_session_id;
    uint32_t default_offline_timeout_ms;
    double quat_norm_tol; /* 允许的 |norm^2 - 1| 容差，默认 0.25 */
    uint32_t reserved[4];
} cord_serial_imu_cfg_t;

void cord_serial_imu_cfg_defaults(cord_serial_imu_cfg_t* cfg);

/* 确定性组帧辅助（用于闭环/单测构造标准 48B 串口 IMU 报文，与 rx_decode 同源）。 */
int32_t cord_serial_imu_encode_frame(const cord_imu_t* imu, uint8_t pkt_flags,
                                     uint8_t out_frame[CORD_SERIAL_IMU_FRAME_BYTES]);

const cord_hal_drv_base_ops_t* cord_drv_serial_imu_base_ops(void);
const cord_hal_imu_ops_t* cord_drv_serial_imu_ops(void);
const cord_hal_driver_desc_t* cord_drv_serial_imu_desc(void);

#ifdef __cplusplus
}
#endif

#endif /* CORD_DRV_SERIAL_IMU_H */
