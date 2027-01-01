/**
 * @file cord/hald/backend.h
 * @brief MasterLoop 唯一硬件后端接缝、实发回执与 cord_clock_t 锁步接口（归属 services/hald）。
 */

#ifndef CORD_HALD_BACKEND_H
#define CORD_HALD_BACKEND_H

#include <stdint.h>

#include "cord/error.h"
#include "cord/hal/bus.h"
#include "cord/hal/driver.h"
#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 可注入单调与节拍时钟（真机 CLOCK_MONOTONIC / 仿真与单测假时钟） */
typedef struct cord_clock_s {
    uint32_t abi_version;
    uint32_t struct_size;
    void*    ctx;
    uint64_t (*now_mono_ns)(void* ctx);
    int32_t (*wait_next_tick)(void* ctx, uint64_t target_ns, int64_t pll_delta_ns,
                              uint64_t* out_actual_ns);
} cord_clock_t;

/* 单轴实发回执（32B，供 Step 1/3/9 位置保护门控与失能确认） */
typedef struct cord_hal_tx_receipt_s {
    uint64_t local_rx_mono_ns;
    uint32_t actual_sent_mode;
    uint32_t tx_disable_seq;
    uint32_t rx_seq;
    uint32_t online;
    uint32_t has_rx;
    uint32_t reserved;
} cord_hal_tx_receipt_t;

CORD_STATIC_ASSERT(sizeof(cord_hal_tx_receipt_t) == 32u, "cord_hal_tx_receipt_t must be 32B");

/* 后端物理读输出切片视图（48B on 64-bit） */
typedef struct cord_hal_si_frame_s {
    cord_hal_mech_state_t* actuators;
    cord_imu_t*            imus;
    cord_ft_sensor_t*      ft_sensors;
    cord_hand_state_t*     hands;
    uint32_t               actuator_count;
    uint32_t               imu_count;
    uint32_t               ft_count;
    uint32_t               hand_count;
} cord_hal_si_frame_t;

#if UINTPTR_MAX == 0xFFFFFFFFFFFFFFFFULL
CORD_STATIC_ASSERT(sizeof(cord_hal_si_frame_t) == 48u, "cord_hal_si_frame_t must be 48B");
#endif

/* 后端物理写输入切片视图（24B on 64-bit） */
typedef struct cord_hal_si_cmd_s {
    const cord_hal_mech_cmd_t* actuators;
    const cord_hand_cmd_t*     hands;
    uint32_t                   actuator_count;
    uint32_t                   hand_count;
} cord_hal_si_cmd_t;

#if UINTPTR_MAX == 0xFFFFFFFFFFFFFFFFULL
CORD_STATIC_ASSERT(sizeof(cord_hal_si_cmd_t) == 24u, "cord_hal_si_cmd_t must be 24B");
#endif

/* 完整 RT 硬件后端接缝（MasterLoop 唯一硬件依赖，覆盖 Real/Mock/SimBridge） */
typedef struct cord_hal_backend_ops_s {
    uint32_t abi_version;
    uint32_t struct_size;
    int32_t (*create)(const void* cfg, void** out_ctx);
    void (*destroy)(void* ctx);
    int32_t (*start)(void* ctx);
    void (*stop)(void* ctx);
    int32_t (*read_all)(void* ctx, cord_hal_si_frame_t* out_frame,
                        cord_hal_bus_rx_meta_t* out_bus_meta, uint32_t bus_count);
    int32_t (*write_all)(void* ctx, const cord_hal_si_cmd_t* cmd, int64_t* out_pll_delta_ns);
    int32_t (*get_tx_receipts)(const void* ctx, cord_hal_tx_receipt_t* out_receipts,
                               uint32_t count);
    int32_t (*read_safety_din)(const void* ctx, cord_hal_safety_din_t* out_din);
    int32_t (*get_bus_diag)(const void* ctx, cord_hal_bus_diag_t* out_diags, uint32_t bus_count);
    int32_t (*quiesce_tx)(void* ctx, uint32_t bus_idx);
} cord_hal_backend_ops_t;

#ifdef __cplusplus
}
#endif

#endif /* CORD_HALD_BACKEND_H */
