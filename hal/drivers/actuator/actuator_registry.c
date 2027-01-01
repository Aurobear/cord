/**
 * @file actuator_registry.c
 * @brief 执行器协议驱动静态注册表实现。
 */

#include "actuator_registry.h"

#include "cia402_actuator.h"
#include "mit_can_actuator.h"

extern const cord_hal_drv_base_ops_t cord_drv_cia402_base_ops_vtable;
extern const cord_hal_actuator_ops_t cord_drv_cia402_actuator_ops_vtable;
extern const cord_hal_drv_base_ops_t cord_drv_mit_can_base_ops_vtable;
extern const cord_hal_actuator_ops_t cord_drv_mit_can_actuator_ops_vtable;

static const cord_hal_match_id_t k_cia402_match_table[] = {
    {CORD_CIA402_COMPATIBLE, NULL},
    {NULL, NULL},
};

static const cord_hal_match_id_t k_mit_can_match_table[] = {
    {CORD_MIT_CAN_COMPATIBLE, NULL},
    {NULL, NULL},
};

static const cord_hal_driver_desc_t k_cia402_driver_desc = {
    CORD_HAL_ABI_VERSION,
    (uint32_t)sizeof(cord_hal_driver_desc_t),
    CORD_HAL_DEV_CLASS_ACTUATOR,
    CORD_HAL_BUS_KIND_BIT_ETHERCAT | CORD_HAL_BUS_KIND_BIT_CAN | CORD_HAL_BUS_KIND_BIT_CANFD,
    "cia402_actuator",
    k_cia402_match_table,
    &cord_drv_cia402_base_ops_vtable,
    &cord_drv_cia402_actuator_ops_vtable,
    NULL,
    NULL,
    NULL,
    NULL,
};

static const cord_hal_driver_desc_t k_mit_can_driver_desc = {
    CORD_HAL_ABI_VERSION,
    (uint32_t)sizeof(cord_hal_driver_desc_t),
    CORD_HAL_DEV_CLASS_ACTUATOR,
    CORD_HAL_BUS_KIND_BIT_CAN | CORD_HAL_BUS_KIND_BIT_CANFD,
    "mit_can_actuator",
    k_mit_can_match_table,
    &cord_drv_mit_can_base_ops_vtable,
    &cord_drv_mit_can_actuator_ops_vtable,
    NULL,
    NULL,
    NULL,
    NULL,
};

const cord_hal_driver_desc_t* cord_drv_cia402_driver_desc(void) {
    return &k_cia402_driver_desc;
}

const cord_hal_driver_desc_t* cord_drv_mit_can_driver_desc(void) {
    return &k_mit_can_driver_desc;
}

int32_t cord_actuator_register_all(cord_hal_device_core_t* core) {
    int32_t rc;
    if (core == NULL) {
        return CORD_ERR_INVAL;
    }
    rc = cord_hal_register_driver(core, &k_cia402_driver_desc);
    if (rc != CORD_OK && rc != CORD_ERR_BUSY) {
        return rc;
    }
    rc = cord_hal_register_driver(core, &k_mit_can_driver_desc);
    if (rc != CORD_OK && rc != CORD_ERR_BUSY) {
        return rc;
    }
    return CORD_OK;
}

static const cord_hal_actuator_driver_desc_t k_actuator_registry[] = {
    {
        CORD_CIA402_COMPATIBLE,
        &cord_drv_cia402_base_ops_vtable,
        &cord_drv_cia402_actuator_ops_vtable,
    },
    {
        CORD_MIT_CAN_COMPATIBLE,
        &cord_drv_mit_can_base_ops_vtable,
        &cord_drv_mit_can_actuator_ops_vtable,
    },
};

static int ascii_streq(const char* a, const char* b) {
    if (a == NULL || b == NULL) {
        return 0;
    }
    size_t i = 0u;
    while (a[i] != '\0' && b[i] != '\0') {
        if (a[i] != b[i]) {
            return 0;
        }
        ++i;
    }
    return (a[i] == '\0' && b[i] == '\0') ? 1 : 0;
}

uint32_t cord_actuator_registry_count(void) {
    return (uint32_t)(sizeof(k_actuator_registry) / sizeof(k_actuator_registry[0]));
}

const cord_hal_actuator_driver_desc_t* cord_actuator_registry_at(uint32_t index) {
    if (index >= cord_actuator_registry_count()) {
        return NULL;
    }
    return &k_actuator_registry[index];
}

const cord_hal_actuator_driver_desc_t* cord_actuator_registry_find(const char* compatible) {
    if (compatible == NULL) {
        return NULL;
    }
    const uint32_t count = cord_actuator_registry_count();
    for (uint32_t i = 0u; i < count; ++i) {
        if (ascii_streq(compatible, k_actuator_registry[i].compatible) != 0) {
            return &k_actuator_registry[i];
        }
    }
    return NULL;
}
