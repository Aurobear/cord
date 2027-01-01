/**
 * @file cord/hal/bus.h
 * @brief 物理总线帧载体、PDO 映射表与总线插件纯 C11 ABI（HAL 第 1 层，零上游依赖）。
 *
 * 唯一职责：冻结物理总线种类、帧/PDO/诊断 POD 与总线操作表契约；
 * 严禁反向包含 driver.h、device.h 或任何 POSIX/Linux 头文件。
 */

#ifndef CORD_HAL_BUS_H
#define CORD_HAL_BUS_H

#include <stdint.h>

#include "cord/error.h"
#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_HAL_ABI_VERSION CORD_ABI_VERSION
#define CORD_PLUGIN_EXPORT   CORD_ABI_EXPORT

/* 标准化物理总线类型枚举（用于 cord_hal_frame_t.bus_kind 与强匹配约束） */
#define CORD_HAL_BUS_KIND_NONE     0u
#define CORD_HAL_BUS_KIND_ETHERCAT 1u
#define CORD_HAL_BUS_KIND_CAN      2u
#define CORD_HAL_BUS_KIND_CANFD    3u
#define CORD_HAL_BUS_KIND_SERIAL   4u
#define CORD_HAL_BUS_KIND_MOCK     5u

/* 物理总线类型位掩码（驱动声明自己允许挂接的物理总线集合） */
#define CORD_HAL_BUS_KIND_BIT_ETHERCAT (1u << 1)
#define CORD_HAL_BUS_KIND_BIT_CAN      (1u << 2)
#define CORD_HAL_BUS_KIND_BIT_CANFD    (1u << 3)
#define CORD_HAL_BUS_KIND_BIT_SERIAL   (1u << 4)
#define CORD_HAL_BUS_KIND_BIT_MOCK     (1u << 5)

/* 总线并发模型 */
#define CORD_HAL_BUS_SYNC_MASTER       1u
#define CORD_HAL_BUS_ASYNC_DUAL        2u
#define CORD_HAL_BUS_ASYNC_HALF_DUPLEX 3u

/* 标准化总线健康 5 态 */
#define CORD_HAL_BUS_STATE_ERROR_ACTIVE 0u
#define CORD_HAL_BUS_STATE_WARNING      1u
#define CORD_HAL_BUS_STATE_PASSIVE      2u
#define CORD_HAL_BUS_STATE_BUS_OFF      3u
#define CORD_HAL_BUS_STATE_STOPPED      4u

/* 总线能力位 */
#define CORD_HAL_BUS_CAP_HW_WATCHDOG (1u << 0)
#define CORD_HAL_BUS_CAP_DC_PLL      (1u << 1)
#define CORD_HAL_BUS_CAP_ASYNC_TXN   (1u << 2)

static inline uint32_t cord_hal_bus_kind_to_bit(uint32_t bus_kind) {
    if (bus_kind == CORD_HAL_BUS_KIND_NONE || bus_kind > 31u) {
        return 0u;
    }
    return 1u << bus_kind;
}

/* 统一总线帧载体（96B，兼容 CAN/CAN-FD 64B/串口/EtherCAT PDO 切片） */
typedef struct cord_hal_frame_s {
    uint64_t stamp_mono_ns;
    uint32_t id;
    uint32_t flags;
    uint32_t len;
    uint32_t bus_kind;
    uint8_t  data[64];
    uint32_t reserved[2];
} cord_hal_frame_t;

CORD_STATIC_ASSERT(sizeof(cord_hal_frame_t) == 96u, "cord_hal_frame_t must be 96B");

/* 装配器注入的 PDO 偏移表（64 位下 40B，32 位下 36B，双字宽均零隐式填充） */
typedef struct cord_hal_pdo_map_s {
    uint32_t    struct_size;
    uint32_t    entry_count;
    uint32_t    domain_offset;
    uint32_t    _pad0;
    const void* entries;
    uint32_t    reserved[4];
} cord_hal_pdo_map_t;

#if UINTPTR_MAX == 0xFFFFFFFFFFFFFFFFULL
CORD_STATIC_ASSERT(sizeof(cord_hal_pdo_map_t) == 40u, "cord_hal_pdo_map_t must be 40B");
#endif

/* 单拍总线同步元数据（48B） */
typedef struct cord_hal_bus_rx_meta_s {
    uint64_t stamp_mono_ns;
    int64_t  dc_offset_ns;
    uint32_t wkc_actual;
    uint32_t wkc_expected;
    uint32_t slaves_responding;
    uint32_t al_states;
    uint32_t bus_heartbeat;
    uint32_t flags;
    uint32_t reserved[2];
} cord_hal_bus_rx_meta_t;

CORD_STATIC_ASSERT(sizeof(cord_hal_bus_rx_meta_t) == 48u, "cord_hal_bus_rx_meta_t must be 48B");

/* 总线健康诊断快照（64B） */
typedef struct cord_hal_bus_diag_s {
    uint32_t struct_size;
    uint32_t bus_state;
    uint32_t bus_heartbeat;
    uint32_t cap_flags;
    uint64_t tx_frames;
    uint64_t rx_frames;
    uint64_t tx_errors;
    uint64_t rx_errors;
    uint32_t dropped_frames;
    uint32_t hw_watchdog_verified;
    uint32_t reserved[2];
} cord_hal_bus_diag_t;

CORD_STATIC_ASSERT(sizeof(cord_hal_bus_diag_t) == 64u, "cord_hal_bus_diag_t must be 64B");

/* 物理总线函数表（零对驱动反向回调，可选钩子为 NULL 等价 CORD_ERR_UNSUPPORTED） */
typedef struct cord_hal_bus_ops_s {
    uint32_t abi_version;
    uint32_t struct_size;
    int32_t (*create)(const void* cfg, void** out_bus);
    void (*destroy)(void* bus);
    int32_t (*attach)(void* bus, const void* bind_cfg);
    int32_t (*configure)(void* bus, cord_hal_pdo_map_t* out_pdo_map);
    int32_t (*start)(void* bus);
    int32_t (*quiesce_tx)(void* bus);
    void (*stop)(void* bus);
    int32_t (*cycle_rx)(void* bus, cord_hal_bus_rx_meta_t* out_meta);
    int32_t (*cycle_tx)(void* bus, int64_t* out_pll_delta_ns);
    int32_t (*submit_req)(void* bus, const void* req, uint32_t* out_req_id);
    int32_t (*poll_req)(void* bus, uint32_t req_id, void* out_resp);
    int32_t (*get_diag)(const void* bus, cord_hal_bus_diag_t* out_diag);
    int32_t (*collect_startup_diag)(const void* bus, char* out_buf, uint32_t buf_cap);
} cord_hal_bus_ops_t;

/* 对标 Linux bus_type：按物理连接方式登记总线族与操作表（32B on 64-bit） */
typedef struct cord_hal_bus_type_desc_s {
    uint32_t                  abi_version;
    uint32_t                  struct_size;
    uint32_t                  bus_kind;
    uint32_t                  _pad0;
    const char*               name;
    const cord_hal_bus_ops_t* ops;
} cord_hal_bus_type_desc_t;

#if UINTPTR_MAX == 0xFFFFFFFFFFFFFFFFULL
CORD_STATIC_ASSERT(sizeof(cord_hal_bus_type_desc_t) == 32u,
                   "cord_hal_bus_type_desc_t must be 32B");
#endif

#ifdef __cplusplus
}
#endif

#endif /* CORD_HAL_BUS_H */
