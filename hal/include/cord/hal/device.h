/**
 * @file cord/hal/device.h
 * @brief 类 Linux 设备驱动模型的 L1 纯 C11 通用设备实例、统一撮合与静态拓扑核心（HAL 第 3 层）。
 *
 * 唯一职责：冻结全系统唯一的运行时设备对象（cord_hal_device_t）与统一生命周期管理
 * （init / bind / probe / bind_pdo / start / stop / destroy / health），以及 BusType +
 * DriverDesc 撮合账本与静态拓扑排序，供 cord-hald、cord-periphd 与 cord-rtos 同源复用。
 */

#ifndef CORD_HAL_DEVICE_H
#define CORD_HAL_DEVICE_H

#include <stddef.h>
#include <stdint.h>

#include "cord/error.h"
#include "cord/hal/bus.h"
#include "cord/hal/driver.h"
#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 静态注册表与设备名固定容量（零堆分配，适用于 Linux 与 RTOS） */
#define CORD_HAL_MAX_BUS_TYPES  16u
#define CORD_HAL_MAX_DRIVERS    64u
#define CORD_HAL_MAX_TOPO_NODES 128u
#define CORD_HAL_DEV_NAME_MAX   64u

/* 通用设备实例生命周期状态机 */
#define CORD_HAL_DEV_STATE_UNINIT  0u
#define CORD_HAL_DEV_STATE_BOUND   1u
#define CORD_HAL_DEV_STATE_PROBED  2u
#define CORD_HAL_DEV_STATE_ONLINE  3u
#define CORD_HAL_DEV_STATE_STALE   4u
#define CORD_HAL_DEV_STATE_FAULT   5u
#define CORD_HAL_DEV_STATE_STOPPED 6u

/* 对标待匹配 device 描述（由 RDT 静态配置填充，支持 driver_override） */
typedef struct cord_hal_dev_spec_s {
    uint32_t    bus_kind;
    uint32_t    device_class;
    const char* name;
    const char* compatible;
    const char* driver_override;
} cord_hal_dev_spec_t;

/* 统一 match() 输出：命中的驱动描述符与该型号对应的只读 driver_data */
typedef struct cord_hal_match_result_s {
    const cord_hal_driver_desc_t* driver;
    const cord_hal_match_id_t*    match_id;
    const void*                   driver_data;
} cord_hal_match_result_t;

/* 静态依赖边（对标静态版 fw_devlink：supplier 必须先于 consumer 启动，后于 consumer 停止） */
typedef struct cord_hal_dep_edge_s {
    uint32_t supplier;
    uint32_t consumer;
} cord_hal_dep_edge_t;

/* 全系统唯一撮合账本（无全局可变单例，调用方按需置于栈或 Runtime 成员中） */
typedef struct cord_hal_device_core_s {
    uint32_t                        bus_count;
    uint32_t                        driver_count;
    const cord_hal_bus_type_desc_t* buses[CORD_HAL_MAX_BUS_TYPES];
    const cord_hal_driver_desc_t*   drivers[CORD_HAL_MAX_DRIVERS];
} cord_hal_device_core_t;

/*
 * 通用运行时设备实例（纯 C11 零 POSIX / 零堆，384B on 64-bit / 328B on 32-bit，零隐式填充）。
 * 统一承载 cord-hald、cord-periphd 与 cord-rtos 的驱动绑定、双上下文与健康遥测。
 */
typedef struct cord_hal_device_s {
    uint32_t abi_version;
    uint32_t struct_size;
    uint32_t device_index;
    uint32_t bus_index;
    uint32_t bus_kind;
    uint32_t device_class;
    uint32_t class_slot;
    uint32_t state;
    char     name[CORD_HAL_DEV_NAME_MAX];
    char     compatible[CORD_HAL_DEV_NAME_MAX];

    /* 14 个指针（64 位下 112B、32 位下 56B，均天然 8 字节对齐） */
    const cord_hal_bus_type_desc_t* bus_type;
    void*                           bus_ctx;
    const cord_hal_driver_desc_t*   driver;
    const void*                     driver_data;
    const cord_hal_drv_base_ops_t*  base_ops;
    const cord_hal_actuator_ops_t*  actuator_ops;
    const cord_hal_imu_ops_t*       imu_ops;
    const cord_hal_ft_ops_t*        ft_ops;
    const cord_hal_hand_ops_t*      hand_ops;
    const cord_hal_periph_ops_t*    periph_ops;
    void*                           rx_ctx;
    void*                           tx_ctx;
    const void*                     ro_shared;
    void*                           user_data;

    cord_hal_drv_caps_t caps;
    uint64_t            last_rx_mono_ns;
    uint32_t            caps_valid;
    uint32_t            has_rx;
    uint32_t            rx_seq;
    uint32_t            tx_seq;
    uint32_t            consecutive_timeouts;
    uint32_t            error_count;
    uint32_t            offline_timeout_ms;
    int32_t             last_error;
    uint32_t            reserved[2];
} cord_hal_device_t;

#if UINTPTR_MAX == 0xFFFFFFFFFFFFFFFFULL
CORD_STATIC_ASSERT(sizeof(cord_hal_dev_spec_t) == 32u, "cord_hal_dev_spec_t must be 32B");
CORD_STATIC_ASSERT(sizeof(cord_hal_match_result_t) == 24u, "cord_hal_match_result_t must be 24B");
CORD_STATIC_ASSERT(sizeof(cord_hal_device_t) == 384u, "cord_hal_device_t must be 384B");
#endif
CORD_STATIC_ASSERT(sizeof(cord_hal_dep_edge_t) == 8u, "cord_hal_dep_edge_t must be 8B");

/* ---------- 注册表与撮合核心 API ---------- */

void cord_hal_device_core_init(cord_hal_device_core_t* core);

int32_t cord_hal_register_bus_type(cord_hal_device_core_t* core,
                                   const cord_hal_bus_type_desc_t* desc);

const cord_hal_bus_type_desc_t* cord_hal_find_bus_type(const cord_hal_device_core_t* core,
                                                       uint32_t bus_kind);

const cord_hal_bus_type_desc_t* cord_hal_find_bus_type_by_name(const cord_hal_device_core_t* core,
                                                               const char* name);

int32_t cord_hal_register_driver(cord_hal_device_core_t* core,
                                 const cord_hal_driver_desc_t* desc);

const cord_hal_driver_desc_t* cord_hal_find_driver_by_name(const cord_hal_device_core_t* core,
                                                           const char* name);

/* 四道闸统一匹配：① driver_override ② device_class ③ supported_bus_kinds_mask ④ match_table */
int32_t cord_hal_device_match(const cord_hal_device_core_t* core,
                              const cord_hal_dev_spec_t* spec,
                              cord_hal_match_result_t* out_match);

/* Kahn 静态拓扑排序（启动按 out_order[0..n-1] 正序，停止/回滚按逆序；成环返 CORD_ERR_INVAL） */
int32_t cord_hal_topo_sort(uint32_t node_count,
                           const cord_hal_dep_edge_t* edges,
                           uint32_t edge_count,
                           uint32_t* out_order);

/* ---------- 通用设备实例生命周期 API（供 hald / periphd / rtos 统一复用） ---------- */

int32_t cord_hal_device_init(cord_hal_device_t* dev,
                             const cord_hal_dev_spec_t* spec,
                             uint32_t device_index,
                             uint32_t bus_index,
                             uint32_t class_slot);

int32_t cord_hal_device_bind_driver(cord_hal_device_t* dev,
                                    const cord_hal_driver_desc_t* driver,
                                    const void* driver_data);

/* 直接绑定自定义插件函数表（兼容运行时外部注入，不要求静态 driver_desc） */
int32_t cord_hal_device_bind_ops(cord_hal_device_t* dev,
                                 const cord_hal_drv_base_ops_t* base_ops,
                                 const void* class_ops,
                                 const void* driver_data);

int32_t cord_hal_device_match_and_bind(const cord_hal_device_core_t* core,
                                       cord_hal_device_t* dev,
                                       const cord_hal_dev_spec_t* spec);

int32_t cord_hal_device_attach_bus(cord_hal_device_t* dev,
                                   const cord_hal_bus_type_desc_t* bus_type,
                                   void* bus_ctx);

int32_t cord_hal_device_probe(cord_hal_device_t* dev, const void* drv_cfg);

int32_t cord_hal_device_bind_pdo(cord_hal_device_t* dev, const cord_hal_pdo_map_t* pdo_map);

int32_t cord_hal_device_start(cord_hal_device_t* dev);

int32_t cord_hal_device_stop(cord_hal_device_t* dev);

void cord_hal_device_destroy(cord_hal_device_t* dev);

/* ---------- 运行时健康与遥测辅助（纯内存更新，无锁无 syscall） ---------- */

void cord_hal_device_note_rx(cord_hal_device_t* dev, uint64_t now_mono_ns);

void cord_hal_device_note_tx(cord_hal_device_t* dev);

void cord_hal_device_note_timeout(cord_hal_device_t* dev);

void cord_hal_device_note_error(cord_hal_device_t* dev, int32_t err_code, uint32_t is_fault);

/* 检查设备是否在线未超时（timeout_ms==0 时采用 dev->offline_timeout_ms；超时置 STALE 返 0） */
uint32_t cord_hal_device_check_fresh(cord_hal_device_t* dev,
                                     uint64_t now_mono_ns,
                                     uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* CORD_HAL_DEVICE_H */
