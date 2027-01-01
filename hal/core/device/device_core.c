/**
 * @file device_core.c
 * @brief L1 纯 C11 统一设备驱动撮合、静态拓扑排序与通用设备生命周期实现（零 POSIX / 零堆分配）。
 */

#include "cord/hal/device.h"

#include <string.h>

static int str_non_empty(const char* s) {
    return (s != NULL && s[0] != '\0') ? 1 : 0;
}

static void copy_cstr_bounded(char* dst, size_t cap, const char* src) {
    if (dst == NULL || cap == 0u) {
        return;
    }
    if (src == NULL) {
        dst[0] = '\0';
        return;
    }
    {
        size_t i = 0u;
        while (i + 1u < cap && src[i] != '\0') {
            dst[i] = src[i];
            ++i;
        }
        dst[i] = '\0';
    }
}

static int base_ops_valid(const cord_hal_drv_base_ops_t* base_ops) {
    return base_ops != NULL && base_ops->abi_version == CORD_HAL_ABI_VERSION &&
           base_ops->struct_size == (uint32_t)sizeof(*base_ops);
}

static int class_ops_valid(uint32_t device_class, const void* class_ops) {
    if (class_ops == NULL) {
        return 0;
    }
    switch (device_class) {
    case CORD_HAL_DEV_CLASS_ACTUATOR: {
        const cord_hal_actuator_ops_t* ops = (const cord_hal_actuator_ops_t*)class_ops;
        return ops->abi_version == CORD_HAL_ABI_VERSION &&
               ops->struct_size == (uint32_t)sizeof(*ops);
    }
    case CORD_HAL_DEV_CLASS_IMU: {
        const cord_hal_imu_ops_t* ops = (const cord_hal_imu_ops_t*)class_ops;
        return ops->abi_version == CORD_HAL_ABI_VERSION &&
               ops->struct_size == (uint32_t)sizeof(*ops);
    }
    case CORD_HAL_DEV_CLASS_FT: {
        const cord_hal_ft_ops_t* ops = (const cord_hal_ft_ops_t*)class_ops;
        return ops->abi_version == CORD_HAL_ABI_VERSION &&
               ops->struct_size == (uint32_t)sizeof(*ops);
    }
    case CORD_HAL_DEV_CLASS_HAND: {
        const cord_hal_hand_ops_t* ops = (const cord_hal_hand_ops_t*)class_ops;
        return ops->abi_version == CORD_HAL_ABI_VERSION &&
               ops->struct_size == (uint32_t)sizeof(*ops);
    }
    case CORD_HAL_DEV_CLASS_PERIPH: {
        const cord_hal_periph_ops_t* ops = (const cord_hal_periph_ops_t*)class_ops;
        return ops->abi_version == CORD_HAL_ABI_VERSION &&
               ops->struct_size == (uint32_t)sizeof(*ops);
    }
    default:
        return 0;
    }
}

static int driver_has_class_ops(const cord_hal_driver_desc_t* desc) {
    if (!base_ops_valid(desc->base_ops)) {
        return 0;
    }
    switch (desc->device_class) {
    case CORD_HAL_DEV_CLASS_ACTUATOR:
        return class_ops_valid(desc->device_class, desc->actuator_ops);
    case CORD_HAL_DEV_CLASS_IMU:
        return class_ops_valid(desc->device_class, desc->imu_ops);
    case CORD_HAL_DEV_CLASS_FT:
        return class_ops_valid(desc->device_class, desc->ft_ops);
    case CORD_HAL_DEV_CLASS_HAND:
        return class_ops_valid(desc->device_class, desc->hand_ops);
    case CORD_HAL_DEV_CLASS_PERIPH:
        return class_ops_valid(desc->device_class, desc->periph_ops);
    default:
        return 0;
    }
}

static const cord_hal_match_id_t* find_match_entry(const cord_hal_match_id_t* table,
                                                   const char* compatible) {
    if (table == NULL || !str_non_empty(compatible)) {
        return NULL;
    }
    for (size_t i = 0u; table[i].compatible != NULL; ++i) {
        if (strcmp(table[i].compatible, compatible) == 0) {
            return &table[i];
        }
    }
    return NULL;
}

static int device_hdr_valid(const cord_hal_device_t* dev) {
    return dev != NULL && dev->abi_version == CORD_HAL_ABI_VERSION &&
           dev->struct_size == (uint32_t)sizeof(*dev);
}

/* ---------- 注册表与撮合核心 ---------- */

void cord_hal_device_core_init(cord_hal_device_core_t* core) {
    if (core == NULL) {
        return;
    }
    memset(core, 0, sizeof(*core));
}

int32_t cord_hal_register_bus_type(cord_hal_device_core_t* core,
                                   const cord_hal_bus_type_desc_t* desc) {
    if (core == NULL || desc == NULL || !str_non_empty(desc->name) || desc->ops == NULL) {
        return CORD_ERR_INVAL;
    }
    if (desc->abi_version != CORD_HAL_ABI_VERSION ||
        desc->struct_size != (uint32_t)sizeof(*desc) ||
        desc->ops->abi_version != CORD_HAL_ABI_VERSION ||
        desc->ops->struct_size != (uint32_t)sizeof(*desc->ops)) {
        return CORD_ERR_ABI_MISMATCH;
    }
    if (cord_hal_bus_kind_to_bit(desc->bus_kind) == 0u) {
        return CORD_ERR_INVAL;
    }
    for (uint32_t i = 0u; i < core->bus_count; ++i) {
        if (core->buses[i]->bus_kind == desc->bus_kind ||
            strcmp(core->buses[i]->name, desc->name) == 0) {
            return CORD_ERR_BUSY;
        }
    }
    if (core->bus_count >= CORD_HAL_MAX_BUS_TYPES) {
        return CORD_ERR_RANGE;
    }
    core->buses[core->bus_count++] = desc;
    return CORD_OK;
}

const cord_hal_bus_type_desc_t* cord_hal_find_bus_type(const cord_hal_device_core_t* core,
                                                       uint32_t bus_kind) {
    if (core == NULL || bus_kind == CORD_HAL_BUS_KIND_NONE) {
        return NULL;
    }
    for (uint32_t i = 0u; i < core->bus_count; ++i) {
        if (core->buses[i]->bus_kind == bus_kind) {
            return core->buses[i];
        }
    }
    return NULL;
}

const cord_hal_bus_type_desc_t* cord_hal_find_bus_type_by_name(const cord_hal_device_core_t* core,
                                                               const char* name) {
    if (core == NULL || !str_non_empty(name)) {
        return NULL;
    }
    for (uint32_t i = 0u; i < core->bus_count; ++i) {
        if (strcmp(core->buses[i]->name, name) == 0) {
            return core->buses[i];
        }
    }
    return NULL;
}

int32_t cord_hal_register_driver(cord_hal_device_core_t* core,
                                 const cord_hal_driver_desc_t* desc) {
    if (core == NULL || desc == NULL || !str_non_empty(desc->name) || desc->base_ops == NULL ||
        desc->match_table == NULL || desc->match_table[0].compatible == NULL) {
        return CORD_ERR_INVAL;
    }
    if (desc->abi_version != CORD_HAL_ABI_VERSION ||
        desc->struct_size != (uint32_t)sizeof(*desc) ||
        desc->base_ops->abi_version != CORD_HAL_ABI_VERSION ||
        desc->base_ops->struct_size != (uint32_t)sizeof(*desc->base_ops)) {
        return CORD_ERR_ABI_MISMATCH;
    }
    if (desc->supported_bus_kinds_mask == 0u || !driver_has_class_ops(desc)) {
        return CORD_ERR_INVAL;
    }
    for (uint32_t i = 0u; i < core->driver_count; ++i) {
        if (strcmp(core->drivers[i]->name, desc->name) == 0) {
            return CORD_ERR_BUSY;
        }
    }
    if (core->driver_count >= CORD_HAL_MAX_DRIVERS) {
        return CORD_ERR_RANGE;
    }
    core->drivers[core->driver_count++] = desc;
    return CORD_OK;
}

const cord_hal_driver_desc_t* cord_hal_find_driver_by_name(const cord_hal_device_core_t* core,
                                                           const char* name) {
    if (core == NULL || !str_non_empty(name)) {
        return NULL;
    }
    for (uint32_t i = 0u; i < core->driver_count; ++i) {
        if (strcmp(core->drivers[i]->name, name) == 0) {
            return core->drivers[i];
        }
    }
    return NULL;
}

int32_t cord_hal_device_match(const cord_hal_device_core_t* core,
                              const cord_hal_dev_spec_t* spec,
                              cord_hal_match_result_t* out_match) {
    uint32_t bus_bit;

    if (core == NULL || spec == NULL || out_match == NULL) {
        return CORD_ERR_INVAL;
    }
    memset(out_match, 0, sizeof(*out_match));

    bus_bit = cord_hal_bus_kind_to_bit(spec->bus_kind);
    if (bus_bit == 0u || spec->device_class == 0u) {
        return CORD_ERR_INVAL;
    }

    /* 闸 1：若显式指定 driver_override，仅绑定该驱动，同时仍强检设备类与总线掩码 */
    if (str_non_empty(spec->driver_override)) {
        const cord_hal_driver_desc_t* drv =
            cord_hal_find_driver_by_name(core, spec->driver_override);
        if (drv == NULL) {
            return CORD_ERR_NOENT;
        }
        if (drv->device_class != spec->device_class ||
            (drv->supported_bus_kinds_mask & bus_bit) == 0u) {
            return CORD_ERR_INVAL;
        }
        {
            const cord_hal_match_id_t* entry =
                find_match_entry(drv->match_table, spec->compatible);
            out_match->driver = drv;
            out_match->match_id = entry;
            out_match->driver_data = (entry != NULL) ? entry->driver_data : NULL;
        }
        return CORD_OK;
    }

    if (!str_non_empty(spec->compatible)) {
        return CORD_ERR_INVAL;
    }

    /* 闸 2~4：按注册序扫描驱动表，若命中 compatible 但总线或类不符，记录错配以给出明确诊断 */
    {
        int32_t mismatch_rc = CORD_ERR_NOENT;
        for (uint32_t i = 0u; i < core->driver_count; ++i) {
            const cord_hal_driver_desc_t* drv = core->drivers[i];
            const cord_hal_match_id_t* entry =
                find_match_entry(drv->match_table, spec->compatible);
            if (entry == NULL) {
                continue;
            }
            if (drv->device_class != spec->device_class ||
                (drv->supported_bus_kinds_mask & bus_bit) == 0u) {
                mismatch_rc = CORD_ERR_INVAL;
                continue;
            }
            out_match->driver = drv;
            out_match->match_id = entry;
            out_match->driver_data = entry->driver_data;
            return CORD_OK;
        }
        return mismatch_rc;
    }
}

int32_t cord_hal_topo_sort(uint32_t node_count,
                           const cord_hal_dep_edge_t* edges,
                           uint32_t edge_count,
                           uint32_t* out_order) {
    uint32_t indegree[CORD_HAL_MAX_TOPO_NODES];
    uint8_t  emitted[CORD_HAL_MAX_TOPO_NODES];
    uint32_t written = 0u;

    if (node_count > CORD_HAL_MAX_TOPO_NODES) {
        return CORD_ERR_RANGE;
    }
    if (node_count == 0u) {
        return (edge_count == 0u) ? CORD_OK : CORD_ERR_INVAL;
    }
    if (out_order == NULL || (edge_count > 0u && edges == NULL)) {
        return CORD_ERR_INVAL;
    }

    memset(indegree, 0, sizeof(indegree));
    memset(emitted, 0, sizeof(emitted));

    for (uint32_t e = 0u; e < edge_count; ++e) {
        uint32_t sup = edges[e].supplier;
        uint32_t con = edges[e].consumer;
        if (sup >= node_count || con >= node_count || sup == con) {
            return CORD_ERR_INVAL;
        }
        indegree[con] += 1u;
    }

    /* 确定性 Kahn 排序：每轮选取编号最小且入度为 0 的节点，保证跨平台结果完全一致 */
    while (written < node_count) {
        uint32_t picked = CORD_HAL_MAX_TOPO_NODES;
        for (uint32_t i = 0u; i < node_count; ++i) {
            if (emitted[i] == 0u && indegree[i] == 0u) {
                picked = i;
                break;
            }
        }
        if (picked == CORD_HAL_MAX_TOPO_NODES) {
            return CORD_ERR_INVAL; /* 存在环路 */
        }
        emitted[picked] = 1u;
        out_order[written++] = picked;
        for (uint32_t e = 0u; e < edge_count; ++e) {
            if (edges[e].supplier == picked) {
                indegree[edges[e].consumer] -= 1u;
            }
        }
    }
    return CORD_OK;
}

/* ---------- 通用设备实例生命周期实现 ---------- */

int32_t cord_hal_device_init(cord_hal_device_t* dev,
                             const cord_hal_dev_spec_t* spec,
                             uint32_t device_index,
                             uint32_t bus_index,
                             uint32_t class_slot) {
    if (dev == NULL || spec == NULL) {
        return CORD_ERR_INVAL;
    }
    if (spec->device_class < CORD_HAL_DEV_CLASS_ACTUATOR ||
        spec->device_class > CORD_HAL_DEV_CLASS_PERIPH) {
        return CORD_ERR_INVAL;
    }
    if (cord_hal_bus_kind_to_bit(spec->bus_kind) == 0u) {
        return CORD_ERR_INVAL;
    }
    memset(dev, 0, sizeof(*dev));
    dev->abi_version = CORD_HAL_ABI_VERSION;
    dev->struct_size = (uint32_t)sizeof(*dev);
    dev->device_index = device_index;
    dev->bus_index = bus_index;
    dev->bus_kind = spec->bus_kind;
    dev->device_class = spec->device_class;
    dev->class_slot = class_slot;
    dev->state = CORD_HAL_DEV_STATE_UNINIT;
    copy_cstr_bounded(dev->name, sizeof(dev->name), spec->name);
    copy_cstr_bounded(dev->compatible, sizeof(dev->compatible), spec->compatible);
    return CORD_OK;
}

int32_t cord_hal_device_bind_driver(cord_hal_device_t* dev,
                                    const cord_hal_driver_desc_t* driver,
                                    const void* driver_data) {
    uint32_t bus_bit;

    if (!device_hdr_valid(dev) || driver == NULL) {
        return CORD_ERR_INVAL;
    }
    if (dev->state != CORD_HAL_DEV_STATE_UNINIT && dev->state != CORD_HAL_DEV_STATE_BOUND) {
        return CORD_ERR_BUSY;
    }
    if (driver->abi_version != CORD_HAL_ABI_VERSION ||
        driver->struct_size != (uint32_t)sizeof(*driver)) {
        return CORD_ERR_ABI_MISMATCH;
    }
    if (!driver_has_class_ops(driver)) {
        return CORD_ERR_ABI_MISMATCH;
    }
    bus_bit = cord_hal_bus_kind_to_bit(dev->bus_kind);
    if (driver->device_class != dev->device_class ||
        (driver->supported_bus_kinds_mask & bus_bit) == 0u) {
        return CORD_ERR_INVAL;
    }

    dev->driver = driver;
    dev->driver_data = driver_data;
    dev->base_ops = driver->base_ops;
    dev->actuator_ops = driver->actuator_ops;
    dev->imu_ops = driver->imu_ops;
    dev->ft_ops = driver->ft_ops;
    dev->hand_ops = driver->hand_ops;
    dev->periph_ops = driver->periph_ops;
    dev->state = CORD_HAL_DEV_STATE_BOUND;
    return CORD_OK;
}

int32_t cord_hal_device_bind_ops(cord_hal_device_t* dev,
                                 const cord_hal_drv_base_ops_t* base_ops,
                                 const void* class_ops,
                                 const void* driver_data) {
    if (!device_hdr_valid(dev) || base_ops == NULL) {
        return CORD_ERR_INVAL;
    }
    if (dev->state != CORD_HAL_DEV_STATE_UNINIT && dev->state != CORD_HAL_DEV_STATE_BOUND) {
        return CORD_ERR_BUSY;
    }
    if (!base_ops_valid(base_ops)) {
        return CORD_ERR_ABI_MISMATCH;
    }
    /* 允许外设设备在仅做基础控制时可选传入 class_ops；其余设备类必须校验对应子表 ABI */
    if (class_ops != NULL && !class_ops_valid(dev->device_class, class_ops)) {
        return CORD_ERR_ABI_MISMATCH;
    }
    if (class_ops == NULL && dev->device_class != CORD_HAL_DEV_CLASS_PERIPH) {
        return CORD_ERR_INVAL;
    }

    dev->driver = NULL;
    dev->driver_data = driver_data;
    dev->base_ops = base_ops;
    dev->actuator_ops = NULL;
    dev->imu_ops = NULL;
    dev->ft_ops = NULL;
    dev->hand_ops = NULL;
    dev->periph_ops = NULL;
    switch (dev->device_class) {
    case CORD_HAL_DEV_CLASS_ACTUATOR:
        dev->actuator_ops = (const cord_hal_actuator_ops_t*)class_ops;
        break;
    case CORD_HAL_DEV_CLASS_IMU:
        dev->imu_ops = (const cord_hal_imu_ops_t*)class_ops;
        break;
    case CORD_HAL_DEV_CLASS_FT:
        dev->ft_ops = (const cord_hal_ft_ops_t*)class_ops;
        break;
    case CORD_HAL_DEV_CLASS_HAND:
        dev->hand_ops = (const cord_hal_hand_ops_t*)class_ops;
        break;
    case CORD_HAL_DEV_CLASS_PERIPH:
        dev->periph_ops = (const cord_hal_periph_ops_t*)class_ops;
        break;
    default:
        return CORD_ERR_INVAL;
    }
    dev->state = CORD_HAL_DEV_STATE_BOUND;
    return CORD_OK;
}

int32_t cord_hal_device_match_and_bind(const cord_hal_device_core_t* core,
                                       cord_hal_device_t* dev,
                                       const cord_hal_dev_spec_t* spec) {
    cord_hal_match_result_t match;
    int32_t                 rc;

    if (core == NULL || !device_hdr_valid(dev) || spec == NULL) {
        return CORD_ERR_INVAL;
    }
    rc = cord_hal_device_match(core, spec, &match);
    if (rc != CORD_OK) {
        return rc;
    }
    return cord_hal_device_bind_driver(dev, match.driver, match.driver_data);
}

int32_t cord_hal_device_attach_bus(cord_hal_device_t* dev,
                                   const cord_hal_bus_type_desc_t* bus_type,
                                   void* bus_ctx) {
    if (!device_hdr_valid(dev)) {
        return CORD_ERR_INVAL;
    }
    if (bus_type != NULL) {
        if (bus_type->abi_version != CORD_HAL_ABI_VERSION ||
            bus_type->struct_size != (uint32_t)sizeof(*bus_type)) {
            return CORD_ERR_ABI_MISMATCH;
        }
        if (bus_type->bus_kind != dev->bus_kind) {
            return CORD_ERR_INVAL;
        }
    }
    dev->bus_type = bus_type;
    dev->bus_ctx = bus_ctx;
    return CORD_OK;
}

int32_t cord_hal_device_probe(cord_hal_device_t* dev, const void* drv_cfg) {
    void*       rx_ctx = NULL;
    void*       tx_ctx = NULL;
    const void* ro_shared = NULL;
    int32_t     rc;

    if (!device_hdr_valid(dev)) {
        return CORD_ERR_INVAL;
    }
    if (dev->state != CORD_HAL_DEV_STATE_BOUND || dev->base_ops == NULL ||
        dev->base_ops->create_pair == NULL || dev->base_ops->destroy_pair == NULL) {
        return CORD_ERR_INVAL;
    }

    rc = dev->base_ops->create_pair(drv_cfg, &rx_ctx, &tx_ctx, &ro_shared);
    if (rc != CORD_OK) {
        dev->last_error = rc;
        dev->error_count += 1u;
        return rc;
    }

    dev->rx_ctx = rx_ctx;
    dev->tx_ctx = tx_ctx;
    dev->ro_shared = ro_shared;
    memset(&dev->caps, 0, sizeof(dev->caps));
    dev->caps_valid = 0u;
    if (dev->base_ops->get_caps != NULL) {
        cord_hal_drv_caps_t caps;
        memset(&caps, 0, sizeof(caps));
        if (dev->base_ops->get_caps(ro_shared, &caps) == CORD_OK) {
            dev->caps = caps;
            dev->caps_valid = 1u;
            if (dev->offline_timeout_ms == 0u && caps.default_offline_timeout_ms > 0u) {
                dev->offline_timeout_ms = caps.default_offline_timeout_ms;
            }
        }
    }
    dev->state = CORD_HAL_DEV_STATE_PROBED;
    return CORD_OK;
}

int32_t cord_hal_device_bind_pdo(cord_hal_device_t* dev, const cord_hal_pdo_map_t* pdo_map) {
    int32_t rc;

    if (!device_hdr_valid(dev) || pdo_map == NULL) {
        return CORD_ERR_INVAL;
    }
    if (pdo_map->struct_size != (uint32_t)sizeof(*pdo_map)) {
        return CORD_ERR_ABI_MISMATCH;
    }
    if ((dev->state != CORD_HAL_DEV_STATE_PROBED && dev->state != CORD_HAL_DEV_STATE_STOPPED) ||
        dev->base_ops == NULL) {
        return CORD_ERR_INVAL;
    }
    if (dev->base_ops->bind_pdo == NULL) {
        return CORD_OK;
    }
    rc = dev->base_ops->bind_pdo(dev->rx_ctx, dev->tx_ctx, pdo_map);
    if (rc != CORD_OK) {
        dev->last_error = rc;
        dev->error_count += 1u;
    }
    return rc;
}

int32_t cord_hal_device_start(cord_hal_device_t* dev) {
    if (!device_hdr_valid(dev)) {
        return CORD_ERR_INVAL;
    }
    if (dev->state != CORD_HAL_DEV_STATE_PROBED && dev->state != CORD_HAL_DEV_STATE_STOPPED &&
        dev->state != CORD_HAL_DEV_STATE_ONLINE) {
        return CORD_ERR_INVAL;
    }
    dev->consecutive_timeouts = 0u;
    dev->state = CORD_HAL_DEV_STATE_ONLINE;
    return CORD_OK;
}

int32_t cord_hal_device_stop(cord_hal_device_t* dev) {
    if (!device_hdr_valid(dev)) {
        return CORD_ERR_INVAL;
    }
    dev->has_rx = 0u;
    dev->last_rx_mono_ns = 0u;
    dev->consecutive_timeouts = 0u;
    if (dev->state < CORD_HAL_DEV_STATE_PROBED) {
        return CORD_OK;
    }
    dev->state = CORD_HAL_DEV_STATE_STOPPED;
    return CORD_OK;
}

void cord_hal_device_destroy(cord_hal_device_t* dev) {
    if (!device_hdr_valid(dev)) {
        return;
    }
    if (dev->base_ops != NULL && dev->base_ops->destroy_pair != NULL &&
        (dev->rx_ctx != NULL || dev->tx_ctx != NULL || dev->ro_shared != NULL)) {
        dev->base_ops->destroy_pair(dev->rx_ctx, dev->tx_ctx, dev->ro_shared);
    }
    dev->bus_type = NULL;
    dev->bus_ctx = NULL;
    dev->driver = NULL;
    dev->driver_data = NULL;
    dev->base_ops = NULL;
    dev->actuator_ops = NULL;
    dev->imu_ops = NULL;
    dev->ft_ops = NULL;
    dev->hand_ops = NULL;
    dev->periph_ops = NULL;
    dev->rx_ctx = NULL;
    dev->tx_ctx = NULL;
    dev->ro_shared = NULL;
    memset(&dev->caps, 0, sizeof(dev->caps));
    dev->last_rx_mono_ns = 0u;
    dev->caps_valid = 0u;
    dev->has_rx = 0u;
    dev->consecutive_timeouts = 0u;
    dev->offline_timeout_ms = 0u;
    dev->state = CORD_HAL_DEV_STATE_UNINIT;
}

void cord_hal_device_note_rx(cord_hal_device_t* dev, uint64_t now_mono_ns) {
    if (!device_hdr_valid(dev)) {
        return;
    }
    dev->last_rx_mono_ns = now_mono_ns;
    dev->has_rx = 1u;
    dev->rx_seq += 1u;
    dev->consecutive_timeouts = 0u;
    if (dev->state == CORD_HAL_DEV_STATE_PROBED || dev->state == CORD_HAL_DEV_STATE_STALE) {
        dev->state = CORD_HAL_DEV_STATE_ONLINE;
    }
}

void cord_hal_device_note_tx(cord_hal_device_t* dev) {
    if (!device_hdr_valid(dev)) {
        return;
    }
    dev->tx_seq += 1u;
}

void cord_hal_device_note_timeout(cord_hal_device_t* dev) {
    if (!device_hdr_valid(dev)) {
        return;
    }
    dev->consecutive_timeouts += 1u;
    dev->error_count += 1u;
    dev->last_error = CORD_ERR_TIMEOUT;
    if (dev->state == CORD_HAL_DEV_STATE_ONLINE || dev->state == CORD_HAL_DEV_STATE_PROBED) {
        dev->state = CORD_HAL_DEV_STATE_STALE;
    }
}

void cord_hal_device_note_error(cord_hal_device_t* dev, int32_t err_code, uint32_t is_fault) {
    if (!device_hdr_valid(dev)) {
        return;
    }
    dev->error_count += 1u;
    dev->last_error = err_code;
    if (is_fault != 0u && dev->state >= CORD_HAL_DEV_STATE_PROBED &&
        dev->state != CORD_HAL_DEV_STATE_STOPPED) {
        dev->state = CORD_HAL_DEV_STATE_FAULT;
    }
}

uint32_t cord_hal_device_check_fresh(cord_hal_device_t* dev,
                                     uint64_t now_mono_ns,
                                     uint32_t timeout_ms) {
    uint32_t effective_ms;
    uint64_t timeout_ns;
    uint64_t age_ns;

    if (!device_hdr_valid(dev) || dev->state != CORD_HAL_DEV_STATE_ONLINE || dev->has_rx == 0u) {
        return 0u;
    }
    effective_ms = (timeout_ms != 0u) ? timeout_ms : dev->offline_timeout_ms;
    if (effective_ms == 0u) {
        return 1u;
    }
    if (now_mono_ns < dev->last_rx_mono_ns) {
        dev->state = CORD_HAL_DEV_STATE_STALE;
        return 0u;
    }
    timeout_ns = (uint64_t)effective_ms * 1000000ULL;
    age_ns = now_mono_ns - dev->last_rx_mono_ns;
    if (age_ns <= timeout_ns) {
        return 1u;
    }
    if (dev->state == CORD_HAL_DEV_STATE_ONLINE) {
        dev->state = CORD_HAL_DEV_STATE_STALE;
    }
    return 0u;
}
