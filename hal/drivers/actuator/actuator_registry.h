/**
 * @file actuator_registry.h
 * @brief 纯 C11 执行器协议驱动静态注册表（按 compatible 查找，零堆分配/零动态初始化）。
 */

#ifndef CORD_ACTUATOR_REGISTRY_H
#define CORD_ACTUATOR_REGISTRY_H

#include "cord/hal/device.h"
#include "cord/hal/driver.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct cord_hal_actuator_driver_desc_s {
    const char* compatible;
    const cord_hal_drv_base_ops_t* base_ops;
    const cord_hal_actuator_ops_t* actuator_ops;
} cord_hal_actuator_driver_desc_t;

typedef cord_hal_actuator_driver_desc_t cord_actuator_driver_desc_t;

/* 类 Linux LDM 标准驱动描述符（含 match_table + supported_bus_kinds_mask） */
const cord_hal_driver_desc_t* cord_drv_cia402_driver_desc(void);
const cord_hal_driver_desc_t* cord_drv_mit_can_driver_desc(void);

/* 批量注册全部内置执行器驱动到全系统唯一 DeviceCore 账本 */
int32_t cord_actuator_register_all(cord_hal_device_core_t* core);

/* 按 compatible 精确匹配；NULL 或未知串返回 NULL。 */
const cord_hal_actuator_driver_desc_t* cord_actuator_registry_find(const char* compatible);

/* 静态表条目数（当前为 CiA-402 与 MIT-CAN 两条）。 */
uint32_t cord_actuator_registry_count(void);

/* 按下标只读访问静态表；越界返回 NULL。 */
const cord_hal_actuator_driver_desc_t* cord_actuator_registry_at(uint32_t index);

#ifdef __cplusplus
}
#endif

#endif /* CORD_ACTUATOR_REGISTRY_H */
