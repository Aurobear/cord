/**
 * @file pod/battery.h
 * @brief 单块电池包 BMS 状态 POD（精确 128B）。
 */

#ifndef CORD_POD_BATTERY_H
#define CORD_POD_BATTERY_H

#include <stdint.h>

#include "cord/pod/imu.h"
#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct cord_battery_state_s {
    uint64_t stamp_mono_ns;
    float    pack_v;
    float    pack_i;
    float    pack_w;
    float    soc_pct;
    float    soh_pct;
    float    rem_wh;
    float    full_wh;
    float    cell_min_v;
    float    cell_max_v;
    float    temp_min_c;
    float    temp_max_c;
    float    mos_temp_c;
    uint32_t update_seq;
    uint32_t hal_session_id;
    uint32_t battery_id;
    uint32_t presence_state;
    uint32_t status_flags;
    uint32_t fault_code;
    uint32_t cycle_count;
    uint32_t cell_count;
    uint32_t bms_uptime_s;
    uint32_t rx_age_us;
    uint32_t reserved[8];
} cord_battery_state_t;

CORD_STATIC_ASSERT(sizeof(cord_battery_state_t) == 128u, "cord_battery_state_t must be 128B");

#ifdef __cplusplus
}
#endif

#endif /* CORD_POD_BATTERY_H */
