/**
 * @file pod/ft_sensor.h
 * @brief 六维力传感器状态 POD（精确 128B）。
 */

#ifndef CORD_POD_FT_SENSOR_H
#define CORD_POD_FT_SENSOR_H

#include <stdint.h>

#include "cord/pod/imu.h"
#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct cord_ft_sensor_s {
    uint64_t stamp_mono_ns;
    double   force[3];  /* N */
    double   torque[3]; /* N*m */
    uint64_t hw_stamp_ns;
    uint32_t update_seq;
    uint32_t hal_session_id;
    uint32_t sensor_id;
    uint32_t status_flags;
    uint32_t fault_code;
    float    temp_c;
    float    raw_bridge[6];
    uint32_t reserved[4];
} cord_ft_sensor_t;

CORD_STATIC_ASSERT(sizeof(cord_ft_sensor_t) == 128u, "cord_ft_sensor_t must be 128B");

#ifdef __cplusplus
}
#endif

#endif /* CORD_POD_FT_SENSOR_H */
