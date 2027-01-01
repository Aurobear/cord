/**
 * @file serial_hand.c
 * @brief 平台无关纯 C11 通用串口 6–16 轴灵巧手协议驱动实现。
 */

#include "hand/serial_hand.h"

#include "common/byte_order.h"
#include "common/modbus_rtu.h"
#include "cord/pod/imu.h"

#include <stddef.h>
#include <string.h>

#define HAND_RX_RING_CAP 128u

typedef struct hand_ro_shared_s {
    uint32_t hand_id;
    uint32_t hal_session_id;
    uint32_t dof_count;
    uint32_t default_offline_timeout_ms;
    float q_min_rad;
    float q_max_rad;
} hand_ro_shared_t;

typedef struct hand_rx_ctx_s {
    const hand_ro_shared_t* ro;
    uint32_t update_seq;
    float last_q[CORD_SERIAL_HAND_MAX_DOF];
    float last_force[CORD_SERIAL_HAND_MAX_DOF];
    uint64_t last_pos_stamp_ns;
    uint32_t has_prev_pos;
    uint32_t buf_len;
    uint8_t buf[HAND_RX_RING_CAP];
} hand_rx_ctx_t;

typedef struct hand_tx_ctx_s {
    const hand_ro_shared_t* ro;
    uint32_t tx_seq;
} hand_tx_ctx_t;

typedef struct hand_slot_s {
    uint32_t in_use;
    hand_ro_shared_t ro;
    CORD_ALIGNAS(64) hand_rx_ctx_t rx;
    CORD_ALIGNAS(64) hand_tx_ctx_t tx;
} hand_slot_t;

static hand_slot_t g_hand_slots[CORD_SERIAL_HAND_MAX_INSTANCES];

static int16_t clamp_i16_from_f32(float v) {
    if (cord_f32_is_finite(v) == 0u) {
        return 0;
    }
    if (v >= 32767.0f) {
        return 32767;
    }
    if (v <= -32768.0f) {
        return -32768;
    }
    return (int16_t)v;
}

static void shift_hand_buf(hand_rx_ctx_t* rx, uint32_t drop_bytes) {
    if (drop_bytes >= rx->buf_len) {
        rx->buf_len = 0u;
        return;
    }
    const uint32_t remain = rx->buf_len - drop_bytes;
    memmove(&rx->buf[0], &rx->buf[drop_bytes], remain);
    rx->buf_len = remain;
}

static uint32_t find_hand_sync(const uint8_t* buf, uint32_t len) {
    for (uint32_t i = 0u; i + 1u < len; ++i) {
        if (buf[i] == CORD_SERIAL_HAND_SYNC0 && buf[i + 1u] == CORD_SERIAL_HAND_SYNC1) {
            return i;
        }
    }
    return len;
}

void cord_serial_hand_cfg_defaults(cord_serial_hand_cfg_t* cfg) {
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->struct_size = (uint32_t)sizeof(*cfg);
    cfg->dof_count = CORD_SERIAL_HAND_MIN_DOF;
    cfg->default_offline_timeout_ms = 100u;
    cfg->q_min_rad = 0.0f;
    cfg->q_max_rad = 3.1415926f;
}

int32_t cord_serial_hand_encode_pos_state(const cord_hand_state_t* st, uint8_t pkt_flags, uint8_t* out_buf,
                                          uint32_t out_cap, uint32_t* out_len) {
    if (st == NULL || out_buf == NULL || out_len == NULL) {
        return CORD_ERR_INVAL;
    }
    if (st->dof_count < CORD_SERIAL_HAND_MIN_DOF || st->dof_count > CORD_SERIAL_HAND_MAX_DOF) {
        return CORD_ERR_RANGE;
    }
    const uint32_t total = 12u + (st->dof_count * 2u);
    if (out_cap < total) {
        return CORD_ERR_NOMEM;
    }

    out_buf[0] = CORD_SERIAL_HAND_SYNC0;
    out_buf[1] = CORD_SERIAL_HAND_SYNC1;
    out_buf[2] = CORD_SERIAL_HAND_MSG_STATE_POS;
    out_buf[3] = (uint8_t)st->dof_count;
    out_buf[4] = pkt_flags;
    out_buf[5] = (uint8_t)(st->vendor_error & 0xFFu);

    const float bv = (cord_f32_is_finite(st->bus_voltage_v) != 0u && st->bus_voltage_v >= 0.0f)
                         ? (st->bus_voltage_v * 1000.0f)
                         : 0.0f;
    const uint16_t bus_mv = (bv >= 65535.0f) ? 65535u : (uint16_t)bv;
    cord_wr_u16_le(&out_buf[6], bus_mv);

    const float tc = (cord_f32_is_finite(st->max_temp_c) != 0u) ? (st->max_temp_c * 10.0f) : 0.0f;
    cord_wr_i16_le(&out_buf[8], clamp_i16_from_f32(tc));

    for (uint32_t i = 0u; i < st->dof_count; ++i) {
        if (cord_f32_is_finite(st->q[i]) == 0u) {
            return CORD_ERR_RANGE;
        }
        cord_wr_i16_le(&out_buf[10u + (i * 2u)], clamp_i16_from_f32(st->q[i] * 1000.0f));
    }

    const uint16_t crc = cord_modbus_crc16(out_buf, total - 2u);
    cord_wr_u16_le(&out_buf[total - 2u], crc);
    *out_len = total;
    return CORD_OK;
}

int32_t cord_serial_hand_encode_force_state(const cord_hand_state_t* st, uint8_t* out_buf, uint32_t out_cap,
                                            uint32_t* out_len) {
    if (st == NULL || out_buf == NULL || out_len == NULL) {
        return CORD_ERR_INVAL;
    }
    if (st->dof_count < CORD_SERIAL_HAND_MIN_DOF || st->dof_count > CORD_SERIAL_HAND_MAX_DOF) {
        return CORD_ERR_RANGE;
    }
    const uint32_t total = 8u + (st->dof_count * 2u);
    if (out_cap < total) {
        return CORD_ERR_NOMEM;
    }

    out_buf[0] = CORD_SERIAL_HAND_SYNC0;
    out_buf[1] = CORD_SERIAL_HAND_SYNC1;
    out_buf[2] = CORD_SERIAL_HAND_MSG_STATE_FORCE;
    out_buf[3] = (uint8_t)st->dof_count;
    out_buf[4] = 0u;
    out_buf[5] = 0u;

    for (uint32_t i = 0u; i < st->dof_count; ++i) {
        if (cord_f32_is_finite(st->force[i]) == 0u) {
            return CORD_ERR_RANGE;
        }
        cord_wr_i16_le(&out_buf[6u + (i * 2u)], clamp_i16_from_f32(st->force[i] * 100.0f));
    }

    const uint16_t crc = cord_modbus_crc16(out_buf, total - 2u);
    cord_wr_u16_le(&out_buf[total - 2u], crc);
    *out_len = total;
    return CORD_OK;
}

static int32_t hand_create_pair(const void* cfg_ptr, void** out_rx_ctx, void** out_tx_ctx,
                                const void** out_ro_shared) {
    if (out_rx_ctx == NULL || out_tx_ctx == NULL || out_ro_shared == NULL) {
        return CORD_ERR_INVAL;
    }

    cord_serial_hand_cfg_t cfg;
    cord_serial_hand_cfg_defaults(&cfg);
    if (cfg_ptr != NULL) {
        const cord_serial_hand_cfg_t* in = (const cord_serial_hand_cfg_t*)cfg_ptr;
        if (in->struct_size != sizeof(cord_serial_hand_cfg_t)) {
            return CORD_ERR_INVAL;
        }
        cfg = *in;
        if (cfg.default_offline_timeout_ms == 0u) {
            cfg.default_offline_timeout_ms = 100u;
        }
    }

    if (cfg.dof_count < CORD_SERIAL_HAND_MIN_DOF || cfg.dof_count > CORD_SERIAL_HAND_MAX_DOF) {
        return CORD_ERR_RANGE;
    }
    if (cord_f32_is_finite(cfg.q_min_rad) == 0u || cord_f32_is_finite(cfg.q_max_rad) == 0u ||
        !(cfg.q_min_rad < cfg.q_max_rad)) {
        return CORD_ERR_RANGE;
    }

    for (uint32_t i = 0u; i < CORD_SERIAL_HAND_MAX_INSTANCES; ++i) {
        if (__atomic_exchange_n(&g_hand_slots[i].in_use, 1u, __ATOMIC_ACQ_REL) == 0u) {
            hand_slot_t* s = &g_hand_slots[i];
            memset(&s->ro, 0, sizeof(s->ro));
            memset(&s->rx, 0, sizeof(s->rx));
            memset(&s->tx, 0, sizeof(s->tx));
            s->ro.hand_id = cfg.hand_id;
            s->ro.hal_session_id = cfg.hal_session_id;
            s->ro.dof_count = cfg.dof_count;
            s->ro.default_offline_timeout_ms = cfg.default_offline_timeout_ms;
            s->ro.q_min_rad = cfg.q_min_rad;
            s->ro.q_max_rad = cfg.q_max_rad;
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

static void hand_destroy_pair(void* rx_ctx, void* tx_ctx, const void* ro_shared) {
    for (uint32_t i = 0u; i < CORD_SERIAL_HAND_MAX_INSTANCES; ++i) {
        hand_slot_t* s = &g_hand_slots[i];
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

static int32_t hand_get_caps(const void* ro_shared, cord_hal_drv_caps_t* out_caps) {
    if (ro_shared == NULL || out_caps == NULL) {
        return CORD_ERR_INVAL;
    }
    const hand_ro_shared_t* ro = (const hand_ro_shared_t*)ro_shared;
    memset(out_caps, 0, sizeof(*out_caps));
    out_caps->struct_size = (uint32_t)sizeof(*out_caps);
    out_caps->default_offline_timeout_ms = ro->default_offline_timeout_ms;
    return CORD_OK;
}

static int32_t hand_lookup_vendor_error(const void* ro_shared, uint32_t raw_code,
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
    case CORD_SERIAL_HAND_ERR_STALL:
        out_info->fault_code = CORD_FAULT_SAFETY_AXIS_TRIP;
        out_info->severity = 2u;
        memcpy(out_info->text, "hand_stall", 11u);
        return CORD_OK;
    case CORD_SERIAL_HAND_ERR_OVER_TEMP:
        out_info->fault_code = CORD_FAULT_DRV_VENDOR_UNMAPPED;
        out_info->severity = 3u;
        memcpy(out_info->text, "hand_over_temp", 15u);
        return CORD_OK;
    case CORD_SERIAL_HAND_ERR_UNDER_VOLT:
        out_info->fault_code = CORD_FAULT_DRV_OFFLINE;
        out_info->severity = 3u;
        memcpy(out_info->text, "hand_under_voltage", 19u);
        return CORD_OK;
    default:
        out_info->fault_code = CORD_FAULT_DRV_VENDOR_UNMAPPED;
        out_info->severity = 3u;
        memcpy(out_info->text, "hand_vendor_unmapped", 21u);
        return CORD_OK;
    }
}

static int32_t hand_rx_decode(void* rx_ctx, const cord_hal_frame_t* in_frame, cord_hand_state_t* out_hand,
                              uint32_t* out_rx_flags) {
    if (rx_ctx == NULL || in_frame == NULL || out_hand == NULL || out_rx_flags == NULL) {
        return CORD_ERR_INVAL;
    }
    if (in_frame->len > sizeof(in_frame->data)) {
        return CORD_ERR_INVAL;
    }

    hand_rx_ctx_t* rx = (hand_rx_ctx_t*)rx_ctx;
    *out_rx_flags = 0u;

    if (in_frame->len > 0u) {
        if (rx->buf_len + in_frame->len > HAND_RX_RING_CAP) {
            const uint32_t drop = (rx->buf_len + in_frame->len) - HAND_RX_RING_CAP;
            shift_hand_buf(rx, drop);
        }
        memcpy(&rx->buf[rx->buf_len], in_frame->data, in_frame->len);
        rx->buf_len += in_frame->len;
    }

    uint32_t saw_corrupt = 0u;
    while (rx->buf_len >= 4u) {
        const uint32_t sync_off = find_hand_sync(rx->buf, rx->buf_len);
        if (sync_off == rx->buf_len) {
            if (rx->buf[rx->buf_len - 1u] == CORD_SERIAL_HAND_SYNC0) {
                rx->buf[0] = CORD_SERIAL_HAND_SYNC0;
                rx->buf_len = 1u;
            } else {
                rx->buf_len = 0u;
            }
            *out_rx_flags = CORD_RX_F_INCOMPLETE;
            return (saw_corrupt != 0u) ? CORD_ERR_CORRUPT : CORD_OK;
        }
        if (sync_off > 0u) {
            shift_hand_buf(rx, sync_off);
        }
        if (rx->buf_len < 4u) {
            *out_rx_flags = CORD_RX_F_INCOMPLETE;
            return (saw_corrupt != 0u) ? CORD_ERR_CORRUPT : CORD_OK;
        }

        const uint8_t msg_type = rx->buf[2];
        const uint8_t pkt_dof = rx->buf[3];
        if (pkt_dof != rx->ro->dof_count) {
            saw_corrupt = 1u;
            shift_hand_buf(rx, 2u);
            continue;
        }

        uint32_t frame_len = 0u;
        if (msg_type == CORD_SERIAL_HAND_MSG_STATE_POS) {
            frame_len = 12u + ((uint32_t)pkt_dof * 2u);
        } else if (msg_type == CORD_SERIAL_HAND_MSG_STATE_FORCE) {
            frame_len = 8u + ((uint32_t)pkt_dof * 2u);
        } else {
            saw_corrupt = 1u;
            shift_hand_buf(rx, 2u);
            continue;
        }

        if (rx->buf_len < frame_len) {
            *out_rx_flags = CORD_RX_F_INCOMPLETE;
            return (saw_corrupt != 0u) ? CORD_ERR_CORRUPT : CORD_OK;
        }
        if (cord_modbus_verify_crc(rx->buf, frame_len) == 0u) {
            saw_corrupt = 1u;
            shift_hand_buf(rx, 2u);
            continue;
        }

        if (msg_type == CORD_SERIAL_HAND_MSG_STATE_FORCE) {
            for (uint32_t i = 0u; i < pkt_dof; ++i) {
                const int16_t f_raw = cord_rd_i16_le(&rx->buf[6u + (i * 2u)]);
                rx->last_force[i] = (float)f_raw * 0.01f;
            }
            /* 解完力遥测后立即继续循环，避免粘包 [FORCE+POS] 延迟滞留与缓冲溢出 */
            shift_hand_buf(rx, frame_len);
            continue;
        }

        /* MSG_STATE_POS 提交完整灵巧手状态快照 */
        const uint8_t pkt_flags = rx->buf[4];
        const uint8_t vendor_err = rx->buf[5];
        const uint16_t bus_mv = cord_rd_u16_le(&rx->buf[6]);
        const int16_t temp_01c = cord_rd_i16_le(&rx->buf[8]);

        memset(out_hand, 0, sizeof(*out_hand));
        out_hand->stamp_mono_ns = in_frame->stamp_mono_ns;
        rx->update_seq += 1u;
        out_hand->update_seq = rx->update_seq;
        out_hand->hal_session_id = rx->ro->hal_session_id;
        out_hand->hand_id = rx->ro->hand_id;
        out_hand->dof_count = rx->ro->dof_count;
        out_hand->bus_voltage_v = (float)bus_mv * 0.001f;
        out_hand->max_temp_c = (float)temp_01c * 0.1f;
        out_hand->vendor_error = vendor_err;

        const double dt_s = (rx->has_prev_pos != 0u && in_frame->stamp_mono_ns > rx->last_pos_stamp_ns)
                                ? ((double)(in_frame->stamp_mono_ns - rx->last_pos_stamp_ns) * 1e-9)
                                : 0.0;

        for (uint32_t i = 0u; i < rx->ro->dof_count; ++i) {
            const int16_t q_mrad = cord_rd_i16_le(&rx->buf[10u + (i * 2u)]);
            const float q_rad = (float)q_mrad * 0.001f;
            out_hand->q[i] = q_rad;
            if (dt_s > 1e-5) {
                out_hand->dq[i] = (float)(((double)q_rad - (double)rx->last_q[i]) / dt_s);
            } else {
                out_hand->dq[i] = 0.0f;
            }
            rx->last_q[i] = q_rad;
            out_hand->force[i] = rx->last_force[i];
        }
        rx->last_pos_stamp_ns = in_frame->stamp_mono_ns;
        rx->has_prev_pos = 1u;

        uint32_t st_flags = CORD_SENSOR_F_ONLINE;
        if ((pkt_flags & CORD_SERIAL_HAND_PKT_F_VALID) != 0u) {
            st_flags |= CORD_SENSOR_F_VALID;
        }
        if ((pkt_flags & CORD_SERIAL_HAND_PKT_F_FAULT) != 0u || vendor_err != 0u) {
            st_flags |= CORD_SENSOR_F_FAULT;
            cord_hal_vendor_err_t info;
            (void)hand_lookup_vendor_error(rx->ro, vendor_err, &info);
            out_hand->fault_code = (vendor_err != 0u) ? info.fault_code : CORD_FAULT_DRV_VENDOR_UNMAPPED;
        } else {
            out_hand->fault_code = CORD_FAULT_NONE;
        }
        out_hand->status_flags = st_flags;

        shift_hand_buf(rx, frame_len);
        *out_rx_flags = CORD_RX_F_COMMIT;
        return CORD_OK;
    }

    *out_rx_flags = CORD_RX_F_INCOMPLETE;
    return (saw_corrupt != 0u) ? CORD_ERR_CORRUPT : CORD_OK;
}

static int32_t hand_tx_encode(void* tx_ctx, const cord_hand_cmd_t* cmd, cord_hal_frame_t* out_frames,
                              uint32_t max_frames, uint32_t* out_count) {
    if (out_count != NULL) {
        *out_count = 0u;
    }
    if (tx_ctx == NULL || cmd == NULL || out_frames == NULL || out_count == NULL) {
        return CORD_ERR_INVAL;
    }
    if (max_frames == 0u) {
        return CORD_ERR_NOMEM;
    }

    hand_tx_ctx_t* tx = (hand_tx_ctx_t*)tx_ctx;
    const uint32_t dof = tx->ro->dof_count;
    if (cmd->dof_count != 0u && cmd->dof_count != dof) {
        return CORD_ERR_RANGE;
    }

    cord_hal_frame_t* f = &out_frames[0];
    memset(f, 0, sizeof(*f));
    const uint32_t total = 10u + (dof * 2u);
    f->id = tx->ro->hand_id;
    f->bus_kind = CORD_HAL_BUS_KIND_SERIAL;
    f->len = total;

    f->data[0] = CORD_SERIAL_HAND_SYNC0;
    f->data[1] = CORD_SERIAL_HAND_SYNC1;
    f->data[2] = CORD_SERIAL_HAND_MSG_CMD_POS;
    f->data[3] = (uint8_t)dof;
    f->data[4] = (uint8_t)(cmd->mode & 0xFFu);
    f->data[5] = (uint8_t)(cmd->gesture_id & 0xFFu);
    cord_wr_u16_le(&f->data[6], (uint16_t)(cmd->active_mask & 0xFFFFu));

    for (uint32_t i = 0u; i < dof; ++i) {
        const float q = cmd->q_des[i];
        if (cord_f32_is_finite(q) == 0u) {
            return CORD_ERR_RANGE;
        }
        float clamped = q;
        if (clamped < tx->ro->q_min_rad) {
            clamped = tx->ro->q_min_rad;
        } else if (clamped > tx->ro->q_max_rad) {
            clamped = tx->ro->q_max_rad;
        }
        cord_wr_i16_le(&f->data[8u + (i * 2u)], clamp_i16_from_f32(clamped * 1000.0f));
    }

    const uint16_t crc = cord_modbus_crc16(f->data, total - 2u);
    cord_wr_u16_le(&f->data[total - 2u], crc);
    tx->tx_seq += 1u;
    *out_count = 1u;
    return CORD_OK;
}

static int32_t hand_tx_safe_disable(void* tx_ctx, const cord_hal_rx_hint_t* rx_hint,
                                    cord_hal_frame_t* out_frames, uint32_t max_frames, uint32_t* out_count,
                                    uint32_t* out_should_send) {
    (void)rx_hint;
    if (out_count != NULL) {
        *out_count = 0u;
    }
    if (out_should_send != NULL) {
        *out_should_send = 0u;
    }
    if (tx_ctx == NULL || out_frames == NULL || out_count == NULL || out_should_send == NULL) {
        return CORD_ERR_INVAL;
    }
    if (max_frames == 0u) {
        return CORD_ERR_NOMEM;
    }

    hand_tx_ctx_t* tx = (hand_tx_ctx_t*)tx_ctx;
    cord_hal_frame_t* f = &out_frames[0];
    memset(f, 0, sizeof(*f));
    f->id = tx->ro->hand_id;
    f->bus_kind = CORD_HAL_BUS_KIND_SERIAL;
    f->len = 8u;

    f->data[0] = CORD_SERIAL_HAND_SYNC0;
    f->data[1] = CORD_SERIAL_HAND_SYNC1;
    f->data[2] = CORD_SERIAL_HAND_MSG_SAFE_DISABLE;
    f->data[3] = (uint8_t)tx->ro->dof_count;
    f->data[4] = 0u;
    f->data[5] = 0u;
    const uint16_t crc = cord_modbus_crc16(f->data, 6u);
    cord_wr_u16_le(&f->data[6], crc);

    tx->tx_seq += 1u;
    *out_count = 1u;
    *out_should_send = 1u;
    return CORD_OK;
}

static const cord_hal_drv_base_ops_t k_serial_hand_base_ops = {
    .abi_version = CORD_HAL_ABI_VERSION,
    .struct_size = (uint32_t)sizeof(cord_hal_drv_base_ops_t),
    .create_pair = hand_create_pair,
    .bind_pdo = NULL,
    .destroy_pair = hand_destroy_pair,
    .get_caps = hand_get_caps,
    .lookup_vendor_error = hand_lookup_vendor_error,
    .tx_encode_param_req = NULL,
    .rx_decode_param_resp = NULL,
};

static const cord_hal_hand_ops_t k_serial_hand_ops = {
    .abi_version = CORD_HAL_ABI_VERSION,
    .struct_size = (uint32_t)sizeof(cord_hal_hand_ops_t),
    .rx_decode = hand_rx_decode,
    .tx_encode = hand_tx_encode,
    .tx_safe_disable = hand_tx_safe_disable,
};

static const cord_hal_match_id_t k_serial_hand_match_table[] = {
    {CORD_SERIAL_HAND_COMPATIBLE, NULL},
    {NULL, NULL},
};

static const cord_hal_driver_desc_t k_serial_hand_desc = {
    .abi_version = CORD_HAL_ABI_VERSION,
    .struct_size = (uint32_t)sizeof(cord_hal_driver_desc_t),
    .device_class = CORD_HAL_DEV_CLASS_HAND,
    .supported_bus_kinds_mask = CORD_HAL_BUS_KIND_BIT_SERIAL | CORD_HAL_BUS_KIND_BIT_MOCK,
    .name = "serial_hand",
    .match_table = k_serial_hand_match_table,
    .base_ops = &k_serial_hand_base_ops,
    .actuator_ops = NULL,
    .imu_ops = NULL,
    .ft_ops = NULL,
    .hand_ops = &k_serial_hand_ops,
    .periph_ops = NULL,
};

const cord_hal_drv_base_ops_t* cord_drv_serial_hand_base_ops(void) { return &k_serial_hand_base_ops; }

const cord_hal_hand_ops_t* cord_drv_serial_hand_ops(void) { return &k_serial_hand_ops; }

const cord_hal_driver_desc_t* cord_drv_serial_hand_desc(void) { return &k_serial_hand_desc; }
