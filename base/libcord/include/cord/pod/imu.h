/**
 * @file pod/imu.h
 * @brief 实时 IMU 状态 POD（精确 128B）与通用传感器状态标志位。
 */

#ifndef CORD_POD_IMU_H
#define CORD_POD_IMU_H

#include <stdint.h>

#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

/* IMU / FT / Power / Battery / IO 公共状态标志位 */
#define CORD_SENSOR_F_ONLINE           (1u << 0)
#define CORD_SENSOR_F_VALID            (1u << 1)
#define CORD_SENSOR_F_STALE            (1u << 2)
#define CORD_SENSOR_F_FAULT            (1u << 3)
#define CORD_SENSOR_F_CALIBRATED       (1u << 4)
#define CORD_SENSOR_F_REMOVABLE_ABSENT (1u << 5)

typedef struct cord_imu_s {
    uint64_t stamp_mono_ns;
    double   quat[4];  /* [w, x, y, z] */
    double   gyro[3];  /* rad/s */
    double   accel[3]; /* m/s^2 */
    uint32_t update_seq;
    uint32_t hal_session_id;
    uint32_t sensor_id;
    uint32_t status_flags;
    uint32_t fault_code;
    float    temp_c;
    float    mag[3];
    uint32_t reserved;
} cord_imu_t;

CORD_STATIC_ASSERT(sizeof(cord_imu_t) == 128u, "cord_imu_t must be 128B");

#ifdef __cplusplus
}
#endif

#endif /* CORD_POD_IMU_H */
