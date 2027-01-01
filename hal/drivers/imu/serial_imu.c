/**
 * @file serial_imu.c
 * @brief 平台无关纯 C11 通用串口 IMU 协议驱动实现（流重组 + CRC16 + 四元数有限性校验）。
 */

#include "imu/serial_imu.h"

#include "common/byte_order.h"
#include "common/modbus_rtu.h"

#include <stddef.h>
#include <string.h>

#define IMU_RX_RING_CAP 128u

typedef struct imu_ro_shared_s {
    uint32_t sensor_id;
    uint32_t hal_session_id;
    uint32_t default_offline_timeout_ms;
    double quat_norm_tol;
} imu_ro_shared_t;

typedef struct imu_rx_ctx_s {
    const imu_ro_shared_t* ro;
    uint32_t update_seq;
    uint32_t buf_len;
    uint8_t buf[IMU_RX_RING_CAP];
} imu_rx_ctx_t;

typedef struct imu_tx_ctx_s {
    const imu_ro_shared_t* ro;
} imu_tx_ctx_t;

typedef struct imu_slot_s {
    uint32_t in_use;
    imu_ro_shared_t ro;
    CORD_ALIGNAS(64) imu_rx_ctx_t rx;
    CORD_ALIGNAS(64) imu_tx_ctx_t tx;
} imu_slot_t;

static imu_slot_t g_imu_slots[CORD_SERIAL_IMU_MAX_INSTANCES];

static uint32_t f64_fits_f32(double v) {
    return (cord_f64_is_finite(v) != 0u && v >= -3.4e38 && v <= 3.4e38) ? 1u : 0u;
}

static void shift_rx_buf(imu_rx_ctx_t* rx, uint32_t drop_bytes) {
    if (drop_bytes >= rx->buf_len) {
        rx->buf_len = 0u;
        return;
    }
    const uint32_t remain = rx->buf_len - drop_bytes;
    memmove(&rx->buf[0], &rx->buf[drop_bytes], remain);
    rx->buf_len = remain;
}

static uint32_t find_sync_offset(const uint8_t* buf, uint32_t len) {
    for (uint32_t i = 0u; i + 1u < len; ++i) {
        if (buf[i] == CORD_SERIAL_IMU_SYNC0 && buf[i + 1u] == CORD_SERIAL_IMU_SYNC1) {
            return i;
        }
    }
    return len;
}

void cord_serial_imu_cfg_defaults(cord_serial_imu_cfg_t* cfg) {
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->struct_size = (uint32_t)sizeof(*cfg);
    cfg->default_offline_timeout_ms = 50u;
    cfg->quat_norm_tol = 0.25;
}

int32_t cord_serial_imu_encode_frame(const cord_imu_t* imu, uint8_t pkt_flags,
                                     uint8_t out_frame[CORD_SERIAL_IMU_FRAME_BYTES]) {
    if (imu == NULL || out_frame == NULL) {
        return CORD_ERR_INVAL;
    }
    out_frame[0] = CORD_SERIAL_IMU_SYNC0;
    out_frame[1] = CORD_SERIAL_IMU_SYNC1;
    out_frame[2] = CORD_SERIAL_IMU_MSG_STATE;
    out_frame[3] = pkt_flags;

    for (uint32_t i = 0u; i < 4u; ++i) {
        if (f64_fits_f32(imu->quat[i]) == 0u) {
            return CORD_ERR_RANGE;
        }
        cord_wr_f32_le(&out_frame[4u + (i * 4u)], (float)imu->quat[i]);
    }
    for (uint32_t i = 0u; i < 3u; ++i) {
        if (f64_fits_f32(imu->gyro[i]) == 0u || f64_fits_f32(imu->accel[i]) == 0u) {
            return CORD_ERR_RANGE;
        }
        cord_wr_f32_le(&out_frame[20u + (i * 4u)], (float)imu->gyro[i]);
        cord_wr_f32_le(&out_frame[32u + (i * 4u)], (float)imu->accel[i]);
    }

    const float temp_c = (cord_f32_is_finite(imu->temp_c) != 0u) ? imu->temp_c : 0.0f;
    float scaled_temp = temp_c * 100.0f;
    if (scaled_temp > 32767.0f) {
        scaled_temp = 32767.0f;
    } else if (scaled_temp < -32768.0f) {
        scaled_temp = -32768.0f;
    }
    cord_wr_i16_le(&out_frame[44], (int16_t)scaled_temp);

    const uint16_t crc = cord_modbus_crc16(out_frame, CORD_SERIAL_IMU_FRAME_BYTES - 2u);
    cord_wr_u16_le(&out_frame[46], crc);
    return CORD_OK;
}

static int32_t imu_create_pair(const void* cfg_ptr, void** out_rx_ctx, void** out_tx_ctx,
                               const void** out_ro_shared) {
    if (out_rx_ctx == NULL || out_tx_ctx == NULL || out_ro_shared == NULL) {
        return CORD_ERR_INVAL;
    }

    cord_serial_imu_cfg_t cfg;
    cord_serial_imu_cfg_defaults(&cfg);
    if (cfg_ptr != NULL) {
        const cord_serial_imu_cfg_t* in = (const cord_serial_imu_cfg_t*)cfg_ptr;
        if (in->struct_size != sizeof(cord_serial_imu_cfg_t)) {
            return CORD_ERR_INVAL;
        }
        cfg = *in;
        if (cfg.default_offline_timeout_ms == 0u) {
            cfg.default_offline_timeout_ms = 50u;
        }
        if (cord_f64_is_finite(cfg.quat_norm_tol) == 0u || cfg.quat_norm_tol <= 0.0 ||
            cfg.quat_norm_tol > 1.0) {
            return CORD_ERR_RANGE;
        }
    }

    for (uint32_t i = 0u; i < CORD_SERIAL_IMU_MAX_INSTANCES; ++i) {
        if (__atomic_exchange_n(&g_imu_slots[i].in_use, 1u, __ATOMIC_ACQ_REL) == 0u) {
            imu_slot_t* s = &g_imu_slots[i];
            memset(&s->ro, 0, sizeof(s->ro));
            memset(&s->rx, 0, sizeof(s->rx));
            memset(&s->tx, 0, sizeof(s->tx));
            s->ro.sensor_id = cfg.sensor_id;
            s->ro.hal_session_id = cfg.hal_session_id;
            s->ro.default_offline_timeout_ms = cfg.default_offline_timeout_ms;
            s->ro.quat_norm_tol = cfg.quat_norm_tol;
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

static void imu_destroy_pair(void* rx_ctx, void* tx_ctx, const void* ro_shared) {
    for (uint32_t i = 0u; i < CORD_SERIAL_IMU_MAX_INSTANCES; ++i) {
        imu_slot_t* s = &g_imu_slots[i];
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

static int32_t imu_get_caps(const void* ro_shared, cord_hal_drv_caps_t* out_caps) {
    if (ro_shared == NULL || out_caps == NULL) {
        return CORD_ERR_INVAL;
    }
    const imu_ro_shared_t* ro = (const imu_ro_shared_t*)ro_shared;
    memset(out_caps, 0, sizeof(*out_caps));
    out_caps->struct_size = (uint32_t)sizeof(*out_caps);
    out_caps->default_offline_timeout_ms = ro->default_offline_timeout_ms;
    return CORD_OK;
}

static int32_t imu_lookup_vendor_error(const void* ro_shared, uint32_t raw_code,
                                       cord_hal_vendor_err_t* out_info) {
    (void)ro_shared;
    if (out_info == NULL) {
        return CORD_ERR_INVAL;
    }
    memset(out_info, 0, sizeof(*out_info));
    out_info->raw_code = raw_code;
    if (raw_code == 0u) {
        out_info->fault_code = CORD_FAULT_NONE;
        out_info->severity = 0u;
        memcpy(out_info->text, "ok", 3u);
        return CORD_OK;
    }
    out_info->fault_code = CORD_FAULT_DRV_VENDOR_UNMAPPED;
    out_info->severity = 3u;
    memcpy(out_info->text, "imu_vendor_fault", 17u);
    return CORD_OK;
}

static int32_t imu_rx_decode(void* rx_ctx, const cord_hal_frame_t* in_frame, cord_imu_t* out_imu,
                             uint32_t* out_rx_flags) {
    if (rx_ctx == NULL || in_frame == NULL || out_imu == NULL || out_rx_flags == NULL) {
        return CORD_ERR_INVAL;
    }
    if (in_frame->len > sizeof(in_frame->data)) {
        return CORD_ERR_INVAL;
    }

    imu_rx_ctx_t* rx = (imu_rx_ctx_t*)rx_ctx;
    *out_rx_flags = 0u;

    /* 支持 len==0 排空缓冲内粘包残留；满载时只丢弃最老溢出字节，保护尾部已对齐半帧 */
    if (in_frame->len > 0u) {
        if (rx->buf_len + in_frame->len > IMU_RX_RING_CAP) {
            const uint32_t drop = (rx->buf_len + in_frame->len) - IMU_RX_RING_CAP;
            shift_rx_buf(rx, drop);
        }
        memcpy(&rx->buf[rx->buf_len], in_frame->data, in_frame->len);
        rx->buf_len += in_frame->len;
    }

    uint32_t saw_corrupt = 0u;
    while (rx->buf_len >= 2u) {
        const uint32_t sync_off = find_sync_offset(rx->buf, rx->buf_len);
        if (sync_off == rx->buf_len) {
            /* 保留末字节，防止 0xAA 恰好跨分包边界 */
            if (rx->buf[rx->buf_len - 1u] == CORD_SERIAL_IMU_SYNC0) {
                rx->buf[0] = CORD_SERIAL_IMU_SYNC0;
                rx->buf_len = 1u;
            } else {
                rx->buf_len = 0u;
            }
            *out_rx_flags = CORD_RX_F_INCOMPLETE;
            return (saw_corrupt != 0u) ? CORD_ERR_CORRUPT : CORD_OK;
        }
        if (sync_off > 0u) {
            shift_rx_buf(rx, sync_off);
        }
        if (rx->buf_len < CORD_SERIAL_IMU_FRAME_BYTES) {
            *out_rx_flags = CORD_RX_F_INCOMPLETE;
            return (saw_corrupt != 0u) ? CORD_ERR_CORRUPT : CORD_OK;
        }

        const uint8_t* pkt = rx->buf;
        if (pkt[2] != CORD_SERIAL_IMU_MSG_STATE ||
            cord_modbus_verify_crc(pkt, CORD_SERIAL_IMU_FRAME_BYTES) == 0u) {
            /* 伪帧头或 CRC 损坏：滑过同步字节继续扫描同缓冲内后续合法帧 */
            saw_corrupt = 1u;
            shift_rx_buf(rx, 2u);
            continue;
        }

        float qf[4];
        float gf[3];
        float af[3];
        uint32_t bad_float = 0u;
        for (uint32_t i = 0u; i < 4u; ++i) {
            qf[i] = cord_rd_f32_le(&pkt[4u + (i * 4u)]);
            if (cord_f32_is_finite(qf[i]) == 0u) {
                bad_float = 1u;
                break;
            }
        }
        for (uint32_t i = 0u; bad_float == 0u && i < 3u; ++i) {
            gf[i] = cord_rd_f32_le(&pkt[20u + (i * 4u)]);
            af[i] = cord_rd_f32_le(&pkt[32u + (i * 4u)]);
            if (cord_f32_is_finite(gf[i]) == 0u || cord_f32_is_finite(af[i]) == 0u) {
                bad_float = 1u;
                break;
            }
        }
        if (bad_float != 0u) {
            saw_corrupt = 1u;
            shift_rx_buf(rx, CORD_SERIAL_IMU_FRAME_BYTES);
            continue;
        }

        const double norm2 = ((double)qf[0] * (double)qf[0]) + ((double)qf[1] * (double)qf[1]) +
                             ((double)qf[2] * (double)qf[2]) + ((double)qf[3] * (double)qf[3]);
        const double diff = (norm2 >= 1.0) ? (norm2 - 1.0) : (1.0 - norm2);
        if (cord_f64_is_finite(norm2) == 0u || diff > rx->ro->quat_norm_tol) {
            saw_corrupt = 1u;
            shift_rx_buf(rx, CORD_SERIAL_IMU_FRAME_BYTES);
            continue;
        }

        const uint8_t pkt_flags = pkt[3];
        const int16_t temp_raw = cord_rd_i16_le(&pkt[44]);

        memset(out_imu, 0, sizeof(*out_imu));
        out_imu->stamp_mono_ns = in_frame->stamp_mono_ns;
        for (uint32_t i = 0u; i < 4u; ++i) {
            out_imu->quat[i] = (double)qf[i];
        }
        for (uint32_t i = 0u; i < 3u; ++i) {
            out_imu->gyro[i] = (double)gf[i];
            out_imu->accel[i] = (double)af[i];
        }
        rx->update_seq += 1u;
        out_imu->update_seq = rx->update_seq;
        out_imu->hal_session_id = rx->ro->hal_session_id;
        out_imu->sensor_id = rx->ro->sensor_id;
        out_imu->temp_c = (float)temp_raw * 0.01f;

        uint32_t st_flags = CORD_SENSOR_F_ONLINE;
        if ((pkt_flags & CORD_SERIAL_IMU_PKT_F_VALID) != 0u) {
            st_flags |= CORD_SENSOR_F_VALID;
        }
        if ((pkt_flags & CORD_SERIAL_IMU_PKT_F_CALIBRATED) != 0u) {
            st_flags |= CORD_SENSOR_F_CALIBRATED;
        }
        if ((pkt_flags & CORD_SERIAL_IMU_PKT_F_FAULT) != 0u) {
            st_flags |= CORD_SENSOR_F_FAULT;
            out_imu->fault_code = CORD_FAULT_DRV_VENDOR_UNMAPPED;
        } else {
            out_imu->fault_code = CORD_FAULT_NONE;
        }
        out_imu->status_flags = st_flags;

        shift_rx_buf(rx, CORD_SERIAL_IMU_FRAME_BYTES);
        *out_rx_flags = CORD_RX_F_COMMIT;
        return CORD_OK;
    }

    *out_rx_flags = CORD_RX_F_INCOMPLETE;
    return (saw_corrupt != 0u) ? CORD_ERR_CORRUPT : CORD_OK;
}

static const cord_hal_drv_base_ops_t k_serial_imu_base_ops = {
    .abi_version = CORD_HAL_ABI_VERSION,
    .struct_size = (uint32_t)sizeof(cord_hal_drv_base_ops_t),
    .create_pair = imu_create_pair,
    .bind_pdo = NULL,
    .destroy_pair = imu_destroy_pair,
    .get_caps = imu_get_caps,
    .lookup_vendor_error = imu_lookup_vendor_error,
    .tx_encode_param_req = NULL,
    .rx_decode_param_resp = NULL,
};

static const cord_hal_imu_ops_t k_serial_imu_ops = {
    .abi_version = CORD_HAL_ABI_VERSION,
    .struct_size = (uint32_t)sizeof(cord_hal_imu_ops_t),
    .rx_decode = imu_rx_decode,
};

static const cord_hal_match_id_t k_serial_imu_match_table[] = {
    {CORD_SERIAL_IMU_COMPATIBLE, NULL},
    {NULL, NULL},
};

static const cord_hal_driver_desc_t k_serial_imu_desc = {
    .abi_version = CORD_HAL_ABI_VERSION,
    .struct_size = (uint32_t)sizeof(cord_hal_driver_desc_t),
    .device_class = CORD_HAL_DEV_CLASS_IMU,
    .supported_bus_kinds_mask = CORD_HAL_BUS_KIND_BIT_SERIAL | CORD_HAL_BUS_KIND_BIT_MOCK,
    .name = "serial_imu",
    .match_table = k_serial_imu_match_table,
    .base_ops = &k_serial_imu_base_ops,
    .actuator_ops = NULL,
    .imu_ops = &k_serial_imu_ops,
    .ft_ops = NULL,
    .hand_ops = NULL,
    .periph_ops = NULL,
};

const cord_hal_drv_base_ops_t* cord_drv_serial_imu_base_ops(void) { return &k_serial_imu_base_ops; }

const cord_hal_imu_ops_t* cord_drv_serial_imu_ops(void) { return &k_serial_imu_ops; }

const cord_hal_driver_desc_t* cord_drv_serial_imu_desc(void) { return &k_serial_imu_desc; }
