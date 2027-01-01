/**
 * @file cord/hal/driver.h
 * @brief 有状态设备协议驱动纯 C11 插件 ABI（HAL 第 2 层，仅向下依赖 cord/hal/bus.h）。
 *
 * 唯一职责：冻结平台无关纯核心（hal/core/）与设备驱动插件间的双上下文隔离、能力位、
 * compatible 匹配表与五类设备子表契约；严禁包含 POSIX/Linux 头、STL、异常、bool 或裸 _Atomic。
 */

#ifndef CORD_HAL_DRIVER_H
#define CORD_HAL_DRIVER_H

#include <stddef.h>
#include <stdint.h>

#include "cord/error.h"
#include "cord/hal/bus.h"
#include "cord/pod/ft_sensor.h"
#include "cord/pod/hand.h"
#include "cord/pod/imu.h"
#include "cord/pod/io_bank.h"
#include "cord/pod/power.h"
#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 设备类别 (device_class) */
#define CORD_HAL_DEV_CLASS_ACTUATOR 1u
#define CORD_HAL_DEV_CLASS_IMU      2u
#define CORD_HAL_DEV_CLASS_FT       3u
#define CORD_HAL_DEV_CLASS_HAND     4u
#define CORD_HAL_DEV_CLASS_PERIPH   5u

/* 关节类型 (joint_type) */
#define CORD_JOINT_TYPE_REVOLUTE   0u
#define CORD_JOINT_TYPE_PRISMATIC  1u
#define CORD_JOINT_TYPE_CONTINUOUS 2u

/* 多帧接收状态位图 */
#define CORD_RX_F_INCOMPLETE (1u << 0)
#define CORD_RX_F_COMMIT     (1u << 1)

/* 驱动能力位 (cord_hal_drv_caps_t.cap_flags) */
#define CORD_HAL_DRV_CAP_POLL_ON_DISABLE       (1u << 0)
#define CORD_HAL_DRV_CAP_ENABLE_CONFIRM        (1u << 1)
#define CORD_HAL_DRV_CAP_MODE_READBACK         (1u << 2)
#define CORD_HAL_DRV_CAP_DRIVER_TORQUE_LIMIT   (1u << 3)
#define CORD_HAL_DRV_CAP_ASYNC_FAULT_CLEAR     (1u << 4)
#define CORD_HAL_DRV_CAP_FAULT_CLEAR_ON_ENABLE (1u << 5)
#define CORD_HAL_DRV_CAP_SW_MIT_FALLBACK       (1u << 6)
#define CORD_HAL_DRV_CAP_INIT_SEQUENCE         (1u << 7)
#define CORD_HAL_DRV_CAP_NATIVE_ACCEL          (1u << 8)
#define CORD_HAL_DRV_CAP_HAS_PARAMS            (1u << 9)
#define CORD_HAL_DRV_CAP_SAFETY_DIN            (1u << 10)

/* 驱动能力声明（64B） */
typedef struct cord_hal_drv_caps_s {
    uint32_t struct_size;
    uint32_t cap_flags;
    uint32_t native_modes_mask;
    uint32_t supported_modes_mask;
    uint32_t supported_ff_mask[6];
    uint32_t default_offline_timeout_ms;
    uint32_t default_enable_grace_ms;
    uint32_t reserved[4];
} cord_hal_drv_caps_t;

CORD_STATIC_ASSERT(sizeof(cord_hal_drv_caps_t) == 64u, "cord_hal_drv_caps_t must be 64B");

/* TX 编码所需只读值拷贝反馈提示（48B，维护 rx_ctx/tx_ctx 硬隔离） */
typedef struct cord_hal_rx_hint_s {
    double   mech_pos;
    double   mech_vel;
    uint32_t status_word;
    uint32_t fault_code;
    uint32_t vendor_error;
    uint32_t actual_mode;
    uint32_t flags;
    uint32_t _pad0;
    uint64_t stamp_mono_ns;
} cord_hal_rx_hint_t;

CORD_STATIC_ASSERT(sizeof(cord_hal_rx_hint_t) == 48u, "cord_hal_rx_hint_t must be 48B");

/* 执行器机械原域 SI 状态（80B，不含 sign/zero_offset） */
typedef struct cord_hal_mech_state_s {
    uint64_t stamp_mono_ns;
    double   q_mech;
    double   dq_mech;
    double   ddq_mech;
    double   tau_mech;
    uint32_t status_word;
    uint32_t mode_actual;
    uint32_t fault_code;
    uint32_t vendor_error;
    float    motor_temp_c;
    float    driver_temp_c;
    float    bus_voltage_v;
    float    phase_current_a;
    uint32_t flags;
    uint32_t reserved;
} cord_hal_mech_state_t;

CORD_STATIC_ASSERT(sizeof(cord_hal_mech_state_t) == 80u, "cord_hal_mech_state_t must be 80B");

/* 执行器机械原域 SI 指令（64B） */
typedef struct cord_hal_mech_cmd_s {
    double   q_des;
    double   dq_des;
    double   tau_ff;
    double   kp;
    double   kd;
    double   torque_limit;
    uint32_t mode;
    uint32_t cmd_flags;
    uint32_t reserved[2];
} cord_hal_mech_cmd_t;

CORD_STATIC_ASSERT(sizeof(cord_hal_mech_cmd_t) == 64u, "cord_hal_mech_cmd_t must be 64B");

/* 非 RT 厂商错误码静态查表输出（64B） */
typedef struct cord_hal_vendor_err_s {
    uint32_t raw_code;
    uint32_t fault_code;
    uint32_t severity;
    uint32_t reserved;
    char     text[48];
} cord_hal_vendor_err_t;

CORD_STATIC_ASSERT(sizeof(cord_hal_vendor_err_t) == 64u, "cord_hal_vendor_err_t must be 64B");

/* 硬件急停/STO 离散输入（32B） */
typedef struct cord_hal_safety_din_s {
    uint64_t stamp_mono_ns;
    uint32_t hw_estop_asserted;
    uint32_t sto_active;
    uint32_t din_valid_mask;
    uint32_t din_raw_bits;
    uint32_t reserved[2];
} cord_hal_safety_din_t;

CORD_STATIC_ASSERT(sizeof(cord_hal_safety_din_t) == 32u, "cord_hal_safety_din_t must be 32B");

/* 公共驱动基表（严格单向，零 Bus->Driver 回调） */
typedef struct cord_hal_drv_base_ops_s {
    uint32_t abi_version;
    uint32_t struct_size;
    int32_t (*create_pair)(const void* cfg, void** out_rx_ctx, void** out_tx_ctx,
                           const void** out_ro_shared);
    int32_t (*bind_pdo)(void* rx_ctx, void* tx_ctx, const cord_hal_pdo_map_t* map);
    void (*destroy_pair)(void* rx_ctx, void* tx_ctx, const void* ro_shared);
    int32_t (*get_caps)(const void* ro_shared, cord_hal_drv_caps_t* out_caps);
    int32_t (*lookup_vendor_error)(const void* ro_shared, uint32_t raw_code,
                                   cord_hal_vendor_err_t* out_info);
    int32_t (*tx_encode_param_req)(void* tx_ctx, const void* req, cord_hal_frame_t* out_frame);
    int32_t (*rx_decode_param_resp)(void* rx_ctx, const cord_hal_frame_t* in_frame, void* out_resp);
} cord_hal_drv_base_ops_t;

/* 执行器类驱动子表（软件 MIT 唯一归属 SafetyCage Step 8，驱动不暴露 sw_mit_eval） */
typedef struct cord_hal_actuator_ops_s {
    uint32_t abi_version;
    uint32_t struct_size;
    int32_t (*rx_decode)(void* rx_ctx, const cord_hal_frame_t* in_frame,
                         cord_hal_mech_state_t* out_state, uint32_t* out_rx_flags);
    int32_t (*rx_actual_mode)(const void* rx_ctx, uint32_t* out_mode);
    int32_t (*tx_encode)(void* tx_ctx, const cord_hal_mech_cmd_t* cmd, cord_hal_frame_t* out_frames,
                         uint32_t max_frames, uint32_t* out_count, uint32_t* out_actual_sent_mode);
    int32_t (*tx_init_step)(void* tx_ctx, const cord_hal_rx_hint_t* rx_hint, uint64_t now_ns,
                            cord_hal_frame_t* out_frames, uint32_t max_frames, uint32_t* out_count,
                            uint32_t* out_should_send);
    int32_t (*tx_safe_disable)(void* tx_ctx, const cord_hal_rx_hint_t* rx_hint, uint32_t reason,
                               cord_hal_frame_t* out_frames, uint32_t max_frames,
                               uint32_t* out_count, uint32_t* out_should_send,
                               uint32_t* out_actual_sent_mode);
    int32_t (*tx_fault_clear_step)(void* tx_ctx, const cord_hal_rx_hint_t* rx_hint,
                                   uint32_t req_seq, uint64_t now_ns, cord_hal_frame_t* out_frames,
                                   uint32_t max_frames, uint32_t* out_count,
                                   uint32_t* out_should_send);
} cord_hal_actuator_ops_t;

typedef struct cord_hal_imu_ops_s {
    uint32_t abi_version;
    uint32_t struct_size;
    int32_t (*rx_decode)(void* rx_ctx, const cord_hal_frame_t* in_frame, cord_imu_t* out_imu,
                         uint32_t* out_rx_flags);
} cord_hal_imu_ops_t;

typedef struct cord_hal_ft_ops_s {
    uint32_t abi_version;
    uint32_t struct_size;
    int32_t (*rx_decode)(void* rx_ctx, const cord_hal_frame_t* in_frame, cord_ft_sensor_t* out_ft,
                         uint32_t* out_rx_flags);
} cord_hal_ft_ops_t;

typedef struct cord_hal_hand_ops_s {
    uint32_t abi_version;
    uint32_t struct_size;
    int32_t (*rx_decode)(void* rx_ctx, const cord_hal_frame_t* in_frame,
                         cord_hand_state_t* out_hand, uint32_t* out_rx_flags);
    int32_t (*tx_encode)(void* tx_ctx, const cord_hand_cmd_t* cmd, cord_hal_frame_t* out_frames,
                         uint32_t max_frames, uint32_t* out_count);
    int32_t (*tx_safe_disable)(void* tx_ctx, const cord_hal_rx_hint_t* rx_hint,
                               cord_hal_frame_t* out_frames, uint32_t max_frames,
                               uint32_t* out_count, uint32_t* out_should_send);
} cord_hal_hand_ops_t;

typedef struct cord_hal_periph_ops_s {
    uint32_t abi_version;
    uint32_t struct_size;
    int32_t (*rx_decode)(void* rx_ctx, const cord_hal_frame_t* in_frame, void* out_periph,
                         uint32_t out_cap_bytes, uint32_t* out_rx_flags);
    int32_t (*tx_encode)(void* tx_ctx, const void* cmd, uint32_t cmd_bytes,
                         cord_hal_frame_t* out_frames, uint32_t max_frames, uint32_t* out_count);
    int32_t (*read_safety_din)(const void* rx_ctx, cord_hal_safety_din_t* out_din);
} cord_hal_periph_ops_t;

/* 对标 Linux of_device_id：同协议驱动按 compatible 区分多型号默认参数表（{NULL, NULL} 结尾） */
typedef struct cord_hal_match_id_s {
    const char* compatible;
    const void* driver_data;
} cord_hal_match_id_t;

/* 对标 Linux device_driver：驱动元信息、总线约束、compatible 匹配表与五类子表指针 */
typedef struct cord_hal_driver_desc_s {
    uint32_t                       abi_version;
    uint32_t                       struct_size;
    uint32_t                       device_class;
    uint32_t                       supported_bus_kinds_mask;
    const char*                    name;
    const cord_hal_match_id_t*     match_table;
    const cord_hal_drv_base_ops_t* base_ops;
    const cord_hal_actuator_ops_t* actuator_ops;
    const cord_hal_imu_ops_t*      imu_ops;
    const cord_hal_ft_ops_t*       ft_ops;
    const cord_hal_hand_ops_t*     hand_ops;
    const cord_hal_periph_ops_t*   periph_ops;
} cord_hal_driver_desc_t;

#if UINTPTR_MAX == 0xFFFFFFFFFFFFFFFFULL
CORD_STATIC_ASSERT(sizeof(cord_hal_match_id_t) == 16u, "cord_hal_match_id_t must be 16B");
CORD_STATIC_ASSERT(sizeof(cord_hal_driver_desc_t) == 80u, "cord_hal_driver_desc_t must be 80B");
#endif

#ifdef __cplusplus
}
#endif

#endif /* CORD_HAL_DRIVER_H */
