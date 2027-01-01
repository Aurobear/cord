/**
 * @file cia402_actuator.h
 * @brief 平台无关纯 C11 CiA-402 (IEC 61800-7-201 / DS-301) 标准伺服执行器协议驱动。
 *
 * 纯核心红线：零 POSIX/Linux 头、零堆分配、零隐式全局可变运行时状态；
 * 实例来自固定容量静态槽位池（CORD_ACTUATOR_MAX_INSTANCES = 64），
 * rx_ctx 与 tx_ctx 为独立结构体，ro_shared 为初始化后只读配置。
 */

#ifndef CORD_CIA402_ACTUATOR_H
#define CORD_CIA402_ACTUATOR_H

#include "cord/error.h"
#include "cord/hal/driver.h"
#include "cord/shm_layout.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_CIA402_COMPATIBLE "generic,cia402-servo"

#ifndef CORD_ACTUATOR_MAX_INSTANCES
#define CORD_ACTUATOR_MAX_INSTANCES 64u
#endif

/* 标准 TxPDO 反馈布局（默认 24B，小端，字段偏移均为字节偏移） */
typedef struct cord_cia402_txpdo_layout_s {
    uint32_t frame_bytes;       /* 默认 24 */
    uint32_t status_word_off;   /* 0x6041 u16，默认 0 */
    uint32_t mode_display_off;  /* 0x6061 i8，默认 2 */
    uint32_t error_code_off;    /* 0x603F u16，默认 4 */
    uint32_t actual_pos_off;    /* 0x6064 i32，默认 8 */
    uint32_t actual_vel_off;    /* 0x606C i32，默认 12 */
    uint32_t actual_torque_off; /* 0x6077 i16 (0.1% 额定)，默认 16 */
    uint32_t dc_bus_mv_off;     /* u16 mV，默认 18 */
    uint32_t temp_off;          /* i16 0.1degC，默认 20 */
} cord_cia402_txpdo_layout_t;

/* 标准 RxPDO 指令布局（默认 24B，小端） */
typedef struct cord_cia402_rxpdo_layout_s {
    uint32_t frame_bytes;       /* 默认 24 */
    uint32_t control_word_off;  /* 0x6040 u16，默认 0 */
    uint32_t mode_of_op_off;    /* 0x6060 i8，默认 2 */
    uint32_t target_pos_off;    /* 0x607A i32，默认 4 */
    uint32_t target_vel_off;    /* 0x60FF i32，默认 8 */
    uint32_t target_torque_off; /* 0x6071 i16 (0.1% 额定)，默认 12 */
} cord_cia402_rxpdo_layout_t;

/* 与总线 PDO 映射表项二进制兼容的绑定描述（16B） */
typedef struct cord_cia402_pdo_entry_s {
    uint16_t slave_position;
    uint16_t entry_index;
    uint8_t entry_subindex;
    uint8_t bit_len;
    uint8_t bit_position;
    uint8_t is_tx_pdo; /* 1 = 驱动->主站 TxPDO(输入)，0 = 主站->驱动 RxPDO(输出) */
    uint32_t byte_offset;
} cord_cia402_pdo_entry_t;

CORD_STATIC_ASSERT(sizeof(cord_cia402_pdo_entry_t) == 12u,
                   "cord_cia402_pdo_entry_t must be 12B for bus PDO map injection");

/* 配置结构：零初始化后可由 cord_cia402_cfg_defaults() 补齐全默认值 */
typedef struct cord_cia402_cfg_s {
    uint32_t struct_size;
    uint32_t device_id;
    uint32_t default_enable_mode; /* CORD_ACT_MODE_CSP/CSV/CST，默认 CSP */
    uint32_t supports_csp;
    uint32_t supports_csv;
    uint32_t supports_cst;
    uint32_t default_offline_timeout_ms;
    uint32_t default_enable_grace_ms;
    double counts_per_rad;       /* 位置反馈/指令 counts per rad，必须 > 0 */
    double vel_counts_per_rad_s; /* 速度 counts per (rad/s)，必须 > 0 */
    double rated_torque_nm;      /* 额定力矩 Nm，必须 > 0 */
    uint16_t node_id;
    uint16_t reserved0;
    cord_cia402_rxpdo_layout_t rxpdo;
    cord_cia402_txpdo_layout_t txpdo;
    uint32_t reserved[4];
} cord_cia402_cfg_t;

/* 填充标准 24B PDO 布局默认值（调用方随后覆盖分辨率/力矩/节点等机器参数）。 */
void cord_cia402_cfg_defaults(cord_cia402_cfg_t* cfg);

const cord_hal_drv_base_ops_t* cord_drv_cia402_base_ops(void);
const cord_hal_actuator_ops_t* cord_drv_cia402_actuator_ops(void);

#ifdef __cplusplus
}
#endif

#endif /* CORD_CIA402_ACTUATOR_H */
