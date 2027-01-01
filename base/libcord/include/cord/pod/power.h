/**
 * @file pod/power.h
 * @brief 本体电源分配板状态 POD（精确 256B）。
 */

#ifndef CORD_POD_POWER_H
#define CORD_POD_POWER_H

#include <stdint.h>

#include "cord/pod/imu.h"
#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct cord_power_state_s {
    uint64_t stamp_mono_ns;
    float    bus_v;
    float    bus_i;
    float    bus_w;
    uint32_t update_seq;
    uint32_t hal_session_id;
    uint32_t board_id;
    uint32_t status_flags;
    uint32_t fault_code;
    uint32_t rail_enable_mask;
    uint32_t rail_known_mask;
    uint32_t rail_fault_mask;
    uint32_t estop_source_mask;
    uint16_t rail_count;
    uint16_t temp_count;
    uint16_t fan_rpm_0;
    uint16_t fan_rpm_1;
    float    rail_v[8];
    float    rail_i[8];
    float    temp_c[8];
    uint32_t reserved[24];
} cord_power_state_t;

CORD_STATIC_ASSERT(sizeof(cord_power_state_t) == 256u, "cord_power_state_t must be 256B");

#ifdef __cplusplus
}
#endif

#endif /* CORD_POD_POWER_H */
