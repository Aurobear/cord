/**
 * @file power_bms_io.h
 * @brief 平台无关纯 C11 本体外设（电源板 / BMS / 通用 IO Bank）Modbus-RTU 协议驱动。
 *
 * 唯一职责：实现 cord_hal_periph_ops_t 与 cord_hal_driver_desc_t（支持三种 compatible
 * 通过 device_core 统一撮合），零 POSIX/Linux 头、零堆分配，供 cord-periphd 与单测复用。
 */

#ifndef CORD_DRV_POWER_BMS_IO_H
#define CORD_DRV_POWER_BMS_IO_H

#include "cord/error.h"
#include "cord/hal/device.h"
#include "cord/hal/driver.h"
#include "cord/pod/battery.h"
#include "cord/pod/io_bank.h"
#include "cord/pod/power.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_PERIPH_COMPAT_POWER "generic,power-board"
#define CORD_PERIPH_COMPAT_BMS "generic,bms-modbus"
#define CORD_PERIPH_COMPAT_IO_BANK "generic,io-bank"

#define CORD_PERIPH_MAX_INSTANCES 16u

/* 外设子类型（与 device_core match_table driver_data 对齐） */
#define CORD_PERIPH_KIND_POWER 1u
#define CORD_PERIPH_KIND_BMS 2u
#define CORD_PERIPH_KIND_IO_BANK 3u

/* 电源板状态寄存器位定义（reg2） */
#define CORD_POWER_REG_F_ONLINE (1u << 0)
#define CORD_POWER_REG_F_VALID (1u << 1)
#define CORD_POWER_REG_F_FAULT (1u << 2)
#define CORD_POWER_REG_F_HW_ESTOP (1u << 3)
#define CORD_POWER_REG_F_STO_ACTIVE (1u << 4)

/* BMS 状态寄存器低字节位定义（reg13[7:0]） */
#define CORD_BMS_REG_F_ONLINE (1u << 0)
#define CORD_BMS_REG_F_VALID (1u << 1)
#define CORD_BMS_REG_F_FAULT (1u << 2)
#define CORD_BMS_REG_F_REMOVABLE_ABSENT (1u << 3)

/* 外设寄存器地图常量（全部单帧 <= 64B） */
#define CORD_PERIPH_POWER_POLL_START_REG 0x0000u
#define CORD_PERIPH_POWER_POLL_REG_COUNT 16u
#define CORD_PERIPH_POWER_RAIL_MASK_REG 0x0101u

#define CORD_PERIPH_BMS_POLL_START_REG 0x0000u
#define CORD_PERIPH_BMS_POLL_REG_COUNT 14u

#define CORD_PERIPH_IO_POLL_START_REG 0x0000u
#define CORD_PERIPH_IO_POLL_REG_COUNT 12u
#define CORD_PERIPH_IO_WRITE_START_REG 0x0200u
#define CORD_PERIPH_IO_WRITE_REG_COUNT 4u

/* tx_encode 控制命令类型 */
#define CORD_PERIPH_TX_OP_POLL 0u
#define CORD_PERIPH_TX_OP_SET_RAIL_MASK 1u
#define CORD_PERIPH_TX_OP_SET_IO_BANK 2u

typedef struct cord_periph_cfg_s {
    uint32_t struct_size;
    uint32_t kind; /* CORD_PERIPH_KIND_{POWER,BMS,IO_BANK} */
    uint32_t device_id;
    uint32_t hal_session_id;
    uint8_t slave_addr; /* Modbus 从站地址 1..247 */
    uint8_t has_safety_din;
    uint16_t rail_count;
    uint16_t digital_count;
    uint16_t analog_count;
    uint32_t default_offline_timeout_ms;
    uint32_t reserved[4];
} cord_periph_cfg_t;

typedef struct cord_periph_tx_cmd_s {
    uint32_t struct_size;
    uint32_t op; /* CORD_PERIPH_TX_OP_* */
    uint32_t rail_enable_mask;
    uint32_t reserved;
    cord_io_bank_t io_cmd;
} cord_periph_tx_cmd_t;

void cord_periph_cfg_defaults(cord_periph_cfg_t* cfg, uint32_t kind);

/* 确定性从站响应组帧辅助（用于单测与 PTY 仿真从站，与 rx_decode 同源）。 */
int32_t cord_periph_build_power_resp(uint8_t slave_addr, const cord_power_state_t* st, uint32_t hw_estop,
                                     uint32_t sto_active, uint16_t vendor_err, uint8_t* out_buf,
                                     uint32_t out_cap, uint32_t* out_len);
int32_t cord_periph_build_bms_resp(uint8_t slave_addr, const cord_battery_state_t* st, uint8_t vendor_err,
                                   uint8_t* out_buf, uint32_t out_cap, uint32_t* out_len);
int32_t cord_periph_build_io_resp(uint8_t slave_addr, const cord_io_bank_t* st, uint8_t* out_buf,
                                  uint32_t out_cap, uint32_t* out_len);

const cord_hal_drv_base_ops_t* cord_drv_periph_base_ops(void);
const cord_hal_periph_ops_t* cord_drv_periph_ops(void);
const cord_hal_driver_desc_t* cord_drv_periph_desc(void);

#ifdef __cplusplus
}
#endif

#endif /* CORD_DRV_POWER_BMS_IO_H */
