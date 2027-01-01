/**
 * @file serial_ft.c
 * @brief 平台无关纯 C11 通用串口六维力传感器协议驱动实现（流重组 + CRC16 + 过载判定）。
 */

#include "ft/serial_ft.h"

#include "common/byte_order.h"
#include "common/modbus_rtu.h"

#include <stddef.h>
#include <string.h>

#define FT_RX_RING_CAP 128u

typedef struct ft_ro_shared_s {
    uint32_t sensor_id;
    uint32_t hal_session_id;
    uint32_t default_offline_timeout_ms;
    double max_force_n;
    double max_torque_nm;
} ft_ro_shared_t;

typedef struct ft_rx_ctx_s {
    const ft_ro_shared_t* ro;
    uint32_t update_seq;
    uint32_t buf_len;
    uint8_t buf[FT_RX_RING_CAP];
} ft_rx_ctx_t;

typedef struct ft_tx_ctx_s {
    const ft_ro_shared_t* ro;
} ft_tx_ctx_t;

typedef struct ft_slot_s {
    uint32_t in_use;
    ft_ro_shared_t ro;
    CORD_ALIGNAS(64) ft_rx_ctx_t rx;
    CORD_ALIGNAS(64) ft_tx_ctx_t tx;
} ft_slot_t;

static ft_slot_t g_ft_slots[CORD_SERIAL_FT_MAX_INSTANCES];

static uint32_t f64_fits_f32(double v) {
    return (cord_f64_is_finite(v) != 0u && v >= -3.4e38 && v <= 3.4e38) ? 1u : 0u;
}

static double abs_f64(double x) { return (x < 0.0) ? -x : x; }

static void shift_ft_buf(ft_rx_ctx_t* rx, uint32_t drop_bytes) {
    if (drop_bytes >= rx->buf_len) {
        rx->buf_len = 0u;
        return;
    }
    const uint32_t remain = rx->buf_len - drop_bytes;
    memmove(&rx->buf[0], &rx->buf[drop_bytes], remain);
    rx->buf_len = remain;
}

static uint32_t find_ft_sync(const uint8_t* buf, uint32_t len) {
    for (uint32_t i = 0u; i + 1u < len; ++i) {
        if (buf[i] == CORD_SERIAL_FT_SYNC0 && buf[i + 1u] == CORD_SERIAL_FT_SYNC1) {
            return i;
        }
    }
    return len;
}

void cord_serial_ft_cfg_defaults(cord_serial_ft_cfg_t* cfg) {
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->struct_size = (uint32_t)sizeof(*cfg);
    cfg->default_offline_timeout_ms = 50u;
    cfg->max_force_n = 2000.0;
    cfg->max_torque_nm = 200.0;
}

int32_t cord_serial_ft_encode_frame(const cord_ft_sensor_t* ft, uint8_t pkt_flags, uint8_t vendor_err,
                                    uint8_t out_frame[CORD_SERIAL_FT_FRAME_BYTES]) {
    if (ft == NULL || out_frame == NULL) {
        return CORD_ERR_INVAL;
    }
    out_frame[0] = CORD_SERIAL_FT_SYNC0;
    out_frame[1] = CORD_SERIAL_FT_SYNC1;
    out_frame[2] = pkt_flags;
    out_frame[3] = vendor_err;

    for (uint32_t i = 0u; i < 3u; ++i) {
        if (f64_fits_f32(ft->force[i]) == 0u || f64_fits_f32(ft->torque[i]) == 0u) {
            return CORD_ERR_RANGE;
        }
        cord_wr_f32_le(&out_frame[4u + (i * 4u)], (float)ft->force[i]);
        cord_wr_f32_le(&out_frame[16u + (i * 4u)], (float)ft->torque[i]);
    }
    const uint32_t hw_us = (uint32_t)((ft->hw_stamp_ns / 1000ull) & 0xFFFFFFFFull);
    cord_wr_u32_le(&out_frame[28], hw_us);

    const float temp_c = (cord_f32_is_finite(ft->temp_c) != 0u) ? ft->temp_c : 0.0f;
    float scaled_temp = temp_c * 100.0f;
    if (scaled_temp > 32767.0f) {
        scaled_temp = 32767.0f;
    } else if (scaled_temp < -32768.0f) {
        scaled_temp = -32768.0f;
    }
    cord_wr_i16_le(&out_frame[32], (int16_t)scaled_temp);

    const uint16_t crc = cord_modbus_crc16(out_frame, CORD_SERIAL_FT_FRAME_BYTES - 2u);
    cord_wr_u16_le(&out_frame[34], crc);
    return CORD_OK;
}

static int32_t ft_create_pair(const void* cfg_ptr, void** out_rx_ctx, void** out_tx_ctx,
                              const void** out_ro_shared) {
    if (out_rx_ctx == NULL || out_tx_ctx == NULL || out_ro_shared == NULL) {
        return CORD_ERR_INVAL;
    }

    cord_serial_ft_cfg_t cfg;
    cord_serial_ft_cfg_defaults(&cfg);
    if (cfg_ptr != NULL) {
        const cord_serial_ft_cfg_t* in = (const cord_serial_ft_cfg_t*)cfg_ptr;
        if (in->struct_size != sizeof(cord_serial_ft_cfg_t)) {
            return CORD_ERR_INVAL;
        }
        cfg = *in;
        if (cfg.default_offline_timeout_ms == 0u) {
            cfg.default_offline_timeout_ms = 50u;
        }
        if (cord_f64_is_finite(cfg.max_force_n) == 0u || cfg.max_force_n <= 0.0 ||
            cord_f64_is_finite(cfg.max_torque_nm) == 0u || cfg.max_torque_nm <= 0.0) {
            return CORD_ERR_RANGE;
        }
    }

    for (uint32_t i = 0u; i < CORD_SERIAL_FT_MAX_INSTANCES; ++i) {
        if (__atomic_exchange_n(&g_ft_slots[i].in_use, 1u, __ATOMIC_ACQ_REL) == 0u) {
            ft_slot_t* s = &g_ft_slots[i];
            memset(&s->ro, 0, sizeof(s->ro));
            memset(&s->rx, 0, sizeof(s->rx));
            memset(&s->tx, 0, sizeof(s->tx));
            s->ro.sensor_id = cfg.sensor_id;
            s->ro.hal_session_id = cfg.hal_session_id;
            s->ro.default_offline_timeout_ms = cfg.default_offline_timeout_ms;
            s->ro.max_force_n = cfg.max_force_n;
            s->ro.max_torque_nm = cfg.max_torque_nm;
            s->rx.ro = &s->ro;
            s->tx.ro = &s->ro;

            *out_rx_ctx = &s->rx;
            *out_tx_ctx = &s->tx;
            *out_ro_shared = &s->ro;
            return CORD_OK;
        }
    }
    return CORD_ERR_NOMEM;
}

static void ft_destroy_pair(void* rx_ctx, void* tx_ctx, const void* ro_shared) {
    for (uint32_t i = 0u; i < CORD_SERIAL_FT_MAX_INSTANCES; ++i) {
        ft_slot_t* s = &g_ft_slots[i];
        if (__atomic_load_n(&s->in_use, __ATOMIC_ACQUIRE) != 0u && rx_ctx == &s->rx && tx_ctx == &s->tx &&
            ro_shared == &s->ro) {
            memset(&s->ro, 0, sizeof(s->ro));
            memset(&s->rx, 0, sizeof(s->rx));
            memset(&s->tx, 0, sizeof(s->tx));
            __atomic_store_n(&s->in_use, 0u, __ATOMIC_RELEASE);
            return;
        }
    }
}

static int32_t ft_get_caps(const void* ro_shared, cord_hal_drv_caps_t* out_caps) {
    if (ro_shared == NULL || out_caps == NULL) {
        return CORD_ERR_INVAL;
    }
    const ft_ro_shared_t* ro = (const ft_ro_shared_t*)ro_shared;
    memset(out_caps, 0, sizeof(*out_caps));
    out_caps->struct_size = (uint32_t)sizeof(*out_caps);
    out_caps->default_offline_timeout_ms = ro->default_offline_timeout_ms;
    return CORD_OK;
}

static int32_t ft_lookup_vendor_error(const void* ro_shared, uint32_t raw_code,
                                      cord_hal_vendor_err_t* out_info) {
    (void)ro_shared;
    if (out_info == NULL) {
        return CORD_ERR_INVAL;
    }
    memset(out_info, 0, sizeof(*out_info));
    out_info->raw_code = raw_code;
    switch (raw_code) {
    case 0u:
        out_info->fault_code = CORD_FAULT_NONE;
        out_info->severity = 0u;
        memcpy(out_info->text, "ok", 3u);
        return CORD_OK;
    case CORD_SERIAL_FT_ERR_OVERLOAD:
        out_info->fault_code = CORD_FAULT_SAFETY_AXIS_TRIP;
        out_info->severity = 3u;
        memcpy(out_info->text, "ft_overload", 12u);
        return CORD_OK;
    case CORD_SERIAL_FT_ERR_BRIDGE_OPEN:
        out_info->fault_code = CORD_FAULT_DRV_OFFLINE;
        out_info->severity = 3u;
        memcpy(out_info->text, "ft_bridge_open", 15u);
        return CORD_OK;
    case CORD_SERIAL_FT_ERR_OVER_TEMP:
        out_info->fault_code = CORD_FAULT_DRV_VENDOR_UNMAPPED;
        out_info->severity = 2u;
        memcpy(out_info->text, "ft_over_temp", 13u);
        return CORD_OK;
    default:
        out_info->fault_code = CORD_FAULT_DRV_VENDOR_UNMAPPED;
        out_info->severity = 3u;
        memcpy(out_info->text, "ft_vendor_unmapped", 19u);
        return CORD_OK;
    }
}

static int32_t ft_rx_decode(void* rx_ctx, const cord_hal_frame_t* in_frame, cord_ft_sensor_t* out_ft,
                            uint32_t* out_rx_flags) {
    if (rx_ctx == NULL || in_frame == NULL || out_ft == NULL || out_rx_flags == NULL) {
        return CORD_ERR_INVAL;
    }
    if (in_frame->len > sizeof(in_frame->data)) {
        return CORD_ERR_INVAL;
    }

    ft_rx_ctx_t* rx = (ft_rx_ctx_t*)rx_ctx;
    *out_rx_flags = 0u;

    if (in_frame->len > 0u) {
        if (rx->buf_len + in_frame->len > FT_RX_RING_CAP) {
            const uint32_t drop = (rx->buf_len + in_frame->len) - FT_RX_RING_CAP;
            shift_ft_buf(rx, drop);
        }
        memcpy(&rx->buf[rx->buf_len], in_frame->data, in_frame->len);
        rx->buf_len += in_frame->len;
    }

    uint32_t saw_corrupt = 0u;
    while (rx->buf_len >= 2u) {
        const uint32_t sync_off = find_ft_sync(rx->buf, rx->buf_len);
        if (sync_off == rx->buf_len) {
            if (rx->buf[rx->buf_len - 1u] == CORD_SERIAL_FT_SYNC0) {
                rx->buf[0] = CORD_SERIAL_FT_SYNC0;
                rx->buf_len = 1u;
            } else {
                rx->buf_len = 0u;
            }
            *out_rx_flags = CORD_RX_F_INCOMPLETE;
            return (saw_corrupt != 0u) ? CORD_ERR_CORRUPT : CORD_OK;
        }
        if (sync_off > 0u) {
            shift_ft_buf(rx, sync_off);
        }
        if (rx->buf_len < CORD_SERIAL_FT_FRAME_BYTES) {
            *out_rx_flags = CORD_RX_F_INCOMPLETE;
            return (saw_corrupt != 0u) ? CORD_ERR_CORRUPT : CORD_OK;
        }

        const uint8_t* pkt = rx->buf;
        if (cord_modbus_verify_crc(pkt, CORD_SERIAL_FT_FRAME_BYTES) == 0u) {
            saw_corrupt = 1u;
            shift_ft_buf(rx, 2u);
            continue;
        }

        float ff[3];
        float tf[3];
        uint32_t range_exceeded = 0u;
        uint32_t bad_float = 0u;
        for (uint32_t i = 0u; i < 3u; ++i) {
            ff[i] = cord_rd_f32_le(&pkt[4u + (i * 4u)]);
            tf[i] = cord_rd_f32_le(&pkt[16u + (i * 4u)]);
            if (cord_f32_is_finite(ff[i]) == 0u || cord_f32_is_finite(tf[i]) == 0u) {
                bad_float = 1u;
                break;
            }
            if (abs_f64((double)ff[i]) > rx->ro->max_force_n ||
                abs_f64((double)tf[i]) > rx->ro->max_torque_nm) {
                range_exceeded = 1u;
            }
        }
        if (bad_float != 0u) {
            saw_corrupt = 1u;
            shift_ft_buf(rx, CORD_SERIAL_FT_FRAME_BYTES);
            continue;
        }

        const uint8_t pkt_flags = pkt[2];
        const uint8_t vendor_err = pkt[3];
        const uint32_t hw_stamp_us = cord_rd_u32_le(&pkt[28]);
        const int16_t temp_raw = cord_rd_i16_le(&pkt[32]);

        memset(out_ft, 0, sizeof(*out_ft));
        out_ft->stamp_mono_ns = in_frame->stamp_mono_ns;
        out_ft->hw_stamp_ns = (uint64_t)hw_stamp_us * 1000ull;
        for (uint32_t i = 0u; i < 3u; ++i) {
            out_ft->force[i] = (double)ff[i];
            out_ft->torque[i] = (double)tf[i];
        }
        rx->update_seq += 1u;
        out_ft->update_seq = rx->update_seq;
        out_ft->hal_session_id = rx->ro->hal_session_id;
        out_ft->sensor_id = rx->ro->sensor_id;
        out_ft->temp_c = (float)temp_raw * 0.01f;

        uint32_t st_flags = CORD_SENSOR_F_ONLINE;
        if ((pkt_flags & CORD_SERIAL_FT_PKT_F_VALID) != 0u) {
            st_flags |= CORD_SENSOR_F_VALID;
        }
        if ((pkt_flags & CORD_SERIAL_FT_PKT_F_CALIBRATED) != 0u) {
            st_flags |= CORD_SENSOR_F_CALIBRATED;
        }

        const uint32_t has_overload =
            ((pkt_flags & CORD_SERIAL_FT_PKT_F_OVERLOAD) != 0u || range_exceeded != 0u) ? 1u : 0u;
        const uint32_t has_fault =
            ((pkt_flags & CORD_SERIAL_FT_PKT_F_FAULT) != 0u || vendor_err != 0u || has_overload != 0u) ? 1u
                                                                                                       : 0u;

        if (has_fault != 0u) {
            st_flags |= CORD_SENSOR_F_FAULT;
            if (vendor_err != 0u) {
                cord_hal_vendor_err_t info;
                (void)ft_lookup_vendor_error(rx->ro, vendor_err, &info);
                out_ft->fault_code = info.fault_code;
            } else if (has_overload != 0u) {
                out_ft->fault_code = CORD_FAULT_SAFETY_AXIS_TRIP;
            } else {
                out_ft->fault_code = CORD_FAULT_DRV_VENDOR_UNMAPPED;
            }
        } else {
            out_ft->fault_code = CORD_FAULT_NONE;
        }
        out_ft->status_flags = st_flags;

        shift_ft_buf(rx, CORD_SERIAL_FT_FRAME_BYTES);
        *out_rx_flags = CORD_RX_F_COMMIT;
        return CORD_OK;
    }

    *out_rx_flags = CORD_RX_F_INCOMPLETE;
    return (saw_corrupt != 0u) ? CORD_ERR_CORRUPT : CORD_OK;
}

static const cord_hal_drv_base_ops_t k_serial_ft_base_ops = {
    .abi_version = CORD_HAL_ABI_VERSION,
    .struct_size = (uint32_t)sizeof(cord_hal_drv_base_ops_t),
    .create_pair = ft_create_pair,
    .bind_pdo = NULL,
    .destroy_pair = ft_destroy_pair,
    .get_caps = ft_get_caps,
    .lookup_vendor_error = ft_lookup_vendor_error,
    .tx_encode_param_req = NULL,
    .rx_decode_param_resp = NULL,
};

static const cord_hal_ft_ops_t k_serial_ft_ops = {
    .abi_version = CORD_HAL_ABI_VERSION,
    .struct_size = (uint32_t)sizeof(cord_hal_ft_ops_t),
    .rx_decode = ft_rx_decode,
};

static const cord_hal_match_id_t k_serial_ft_match_table[] = {
    {CORD_SERIAL_FT_COMPATIBLE, NULL},
    {NULL, NULL},
};

static const cord_hal_driver_desc_t k_serial_ft_desc = {
    .abi_version = CORD_HAL_ABI_VERSION,
    .struct_size = (uint32_t)sizeof(cord_hal_driver_desc_t),
    .device_class = CORD_HAL_DEV_CLASS_FT,
    .supported_bus_kinds_mask = CORD_HAL_BUS_KIND_BIT_SERIAL | CORD_HAL_BUS_KIND_BIT_MOCK,
    .name = "serial_ft",
    .match_table = k_serial_ft_match_table,
    .base_ops = &k_serial_ft_base_ops,
    .actuator_ops = NULL,
    .imu_ops = NULL,
    .ft_ops = &k_serial_ft_ops,
    .hand_ops = NULL,
    .periph_ops = NULL,
};

const cord_hal_drv_base_ops_t* cord_drv_serial_ft_base_ops(void) { return &k_serial_ft_base_ops; }

const cord_hal_ft_ops_t* cord_drv_serial_ft_ops(void) { return &k_serial_ft_ops; }

const cord_hal_driver_desc_t* cord_drv_serial_ft_desc(void) { return &k_serial_ft_desc; }
