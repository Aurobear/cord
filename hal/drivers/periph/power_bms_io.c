/**
 * @file power_bms_io.c
 * @brief 平台无关纯 C11 本体外设（电源板 / BMS / 通用 IO Bank）Modbus-RTU 协议驱动实现。
 */

#include "periph/power_bms_io.h"

#include "common/byte_order.h"
#include "common/modbus_rtu.h"

#include <stddef.h>
#include <string.h>

typedef struct periph_ro_shared_s {
    uint32_t kind;
    uint32_t device_id;
    uint32_t hal_session_id;
    uint8_t slave_addr;
    uint8_t has_safety_din;
    uint16_t rail_count;
    uint16_t digital_count;
    uint16_t analog_count;
    uint32_t default_offline_timeout_ms;
} periph_ro_shared_t;

typedef struct periph_rx_ctx_s {
    const periph_ro_shared_t* ro;
    uint32_t update_seq;
    cord_hal_safety_din_t last_safety_din;
} periph_rx_ctx_t;

typedef struct periph_tx_ctx_s {
    const periph_ro_shared_t* ro;
    uint32_t tx_seq;
} periph_tx_ctx_t;

typedef struct periph_slot_s {
    uint32_t in_use;
    periph_ro_shared_t ro;
    CORD_ALIGNAS(64) periph_rx_ctx_t rx;
    CORD_ALIGNAS(64) periph_tx_ctx_t tx;
} periph_slot_t;

static periph_slot_t g_periph_slots[CORD_PERIPH_MAX_INSTANCES];

static const uint32_t k_kind_power = CORD_PERIPH_KIND_POWER;
static const uint32_t k_kind_bms = CORD_PERIPH_KIND_BMS;
static const uint32_t k_kind_io_bank = CORD_PERIPH_KIND_IO_BANK;

static uint16_t clamp_u16_scaled(float v, float scale) {
    if (cord_f32_is_finite(v) == 0u || v <= 0.0f) {
        return 0u;
    }
    const float s = v * scale;
    if (s >= 65535.0f) {
        return 65535u;
    }
    return (uint16_t)s;
}

static uint16_t clamp_i16_bits_scaled(float v, float scale) {
    int16_t i16 = 0;
    if (cord_f32_is_finite(v) != 0u) {
        const float s = v * scale;
        if (s >= 32767.0f) {
            i16 = 32767;
        } else if (s <= -32768.0f) {
            i16 = -32768;
        } else {
            i16 = (int16_t)s;
        }
    }
    uint16_t u16 = 0u;
    memcpy(&u16, &i16, sizeof(u16));
    return u16;
}

static int16_t u16_to_i16(uint16_t u) {
    int16_t v = 0;
    memcpy(&v, &u, sizeof(v));
    return v;
}

static int32_t build_read_resp_frame(uint8_t slave_addr, uint8_t func_code, const uint16_t* regs,
                                     uint16_t reg_count, uint8_t* out_buf, uint32_t out_cap,
                                     uint32_t* out_len) {
    if (regs == NULL || out_buf == NULL || out_len == NULL || slave_addr < 1u || slave_addr > 247u ||
        reg_count == 0u || reg_count > CORD_MODBUS_MAX_REG_COUNT) {
        return CORD_ERR_INVAL;
    }
    const uint32_t byte_count = (uint32_t)reg_count * 2u;
    const uint32_t total = 5u + byte_count;
    if (total > CORD_MODBUS_MAX_FRAME_BYTES) {
        return CORD_ERR_RANGE;
    }
    if (out_cap < total) {
        return CORD_ERR_NOMEM;
    }

    out_buf[0] = slave_addr;
    out_buf[1] = func_code;
    out_buf[2] = (uint8_t)byte_count;
    for (uint16_t i = 0u; i < reg_count; ++i) {
        cord_wr_u16_be(&out_buf[3u + ((uint32_t)i * 2u)], regs[i]);
    }
    const uint16_t crc = cord_modbus_crc16(out_buf, total - 2u);
    cord_wr_u16_le(&out_buf[total - 2u], crc);
    *out_len = total;
    return CORD_OK;
}

void cord_periph_cfg_defaults(cord_periph_cfg_t* cfg, uint32_t kind) {
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->struct_size = (uint32_t)sizeof(*cfg);
    cfg->kind = kind;
    cfg->default_offline_timeout_ms = 500u;
    if (kind == CORD_PERIPH_KIND_POWER) {
        cfg->slave_addr = 1u;
        cfg->has_safety_din = 1u;
        cfg->rail_count = 4u;
    } else if (kind == CORD_PERIPH_KIND_BMS) {
        cfg->slave_addr = 2u;
    } else if (kind == CORD_PERIPH_KIND_IO_BANK) {
        cfg->slave_addr = 4u;
        cfg->digital_count = 16u;
        cfg->analog_count = 8u;
    }
}

int32_t cord_periph_build_power_resp(uint8_t slave_addr, const cord_power_state_t* st, uint32_t hw_estop,
                                     uint32_t sto_active, uint16_t vendor_err, uint8_t* out_buf,
                                     uint32_t out_cap, uint32_t* out_len) {
    if (st == NULL) {
        return CORD_ERR_INVAL;
    }
    uint16_t regs[CORD_PERIPH_POWER_POLL_REG_COUNT];
    memset(regs, 0, sizeof(regs));

    uint16_t pflags = 0u;
    if ((st->status_flags & CORD_SENSOR_F_ONLINE) != 0u) {
        pflags = (uint16_t)(pflags | CORD_POWER_REG_F_ONLINE);
    }
    if ((st->status_flags & CORD_SENSOR_F_VALID) != 0u) {
        pflags = (uint16_t)(pflags | CORD_POWER_REG_F_VALID);
    }
    if ((st->status_flags & CORD_SENSOR_F_FAULT) != 0u) {
        pflags = (uint16_t)(pflags | CORD_POWER_REG_F_FAULT);
    }
    if (hw_estop != 0u) {
        pflags = (uint16_t)(pflags | CORD_POWER_REG_F_HW_ESTOP);
    }
    if (sto_active != 0u) {
        pflags = (uint16_t)(pflags | CORD_POWER_REG_F_STO_ACTIVE);
    }

    regs[0] = clamp_u16_scaled(st->bus_v, 100.0f);
    regs[1] = clamp_i16_bits_scaled(st->bus_i, 100.0f);
    regs[2] = pflags;
    regs[3] = (uint16_t)(st->rail_enable_mask & 0xFFFFu);
    regs[4] = (uint16_t)(st->rail_known_mask & 0xFFFFu);
    regs[5] = (uint16_t)(st->rail_fault_mask & 0xFFFFu);
    regs[6] = (uint16_t)(st->estop_source_mask & 0xFFFFu);
    regs[7] = st->fan_rpm_0;
    regs[8] = st->fan_rpm_1;
    for (uint32_t i = 0u; i < 4u; ++i) {
        regs[9u + i] = clamp_u16_scaled(st->rail_v[i], 100.0f);
    }
    regs[13] = clamp_i16_bits_scaled(st->temp_c[0], 10.0f);
    regs[14] = clamp_i16_bits_scaled(st->temp_c[1], 10.0f);
    regs[15] = vendor_err;

    return build_read_resp_frame(slave_addr, CORD_MODBUS_FC_READ_HOLDING, regs,
                                 CORD_PERIPH_POWER_POLL_REG_COUNT, out_buf, out_cap, out_len);
}

int32_t cord_periph_build_bms_resp(uint8_t slave_addr, const cord_battery_state_t* st, uint8_t vendor_err,
                                   uint8_t* out_buf, uint32_t out_cap, uint32_t* out_len) {
    if (st == NULL) {
        return CORD_ERR_INVAL;
    }
    uint16_t regs[CORD_PERIPH_BMS_POLL_REG_COUNT];
    memset(regs, 0, sizeof(regs));

    uint8_t bflags = 0u;
    if ((st->status_flags & CORD_SENSOR_F_ONLINE) != 0u) {
        bflags = (uint8_t)(bflags | CORD_BMS_REG_F_ONLINE);
    }
    if ((st->status_flags & CORD_SENSOR_F_VALID) != 0u) {
        bflags = (uint8_t)(bflags | CORD_BMS_REG_F_VALID);
    }
    if ((st->status_flags & CORD_SENSOR_F_FAULT) != 0u) {
        bflags = (uint8_t)(bflags | CORD_BMS_REG_F_FAULT);
    }
    if ((st->status_flags & CORD_SENSOR_F_REMOVABLE_ABSENT) != 0u || st->presence_state == 0u) {
        bflags = (uint8_t)(bflags | CORD_BMS_REG_F_REMOVABLE_ABSENT);
    }

    regs[0] = clamp_u16_scaled(st->pack_v, 100.0f);
    regs[1] = clamp_i16_bits_scaled(st->pack_i, 100.0f);
    regs[2] = clamp_u16_scaled(st->soc_pct, 10.0f);
    regs[3] = clamp_u16_scaled(st->soh_pct, 10.0f);
    regs[4] = clamp_u16_scaled(st->rem_wh, 10.0f);
    regs[5] = clamp_u16_scaled(st->full_wh, 10.0f);
    regs[6] = clamp_u16_scaled(st->cell_min_v, 1000.0f);
    regs[7] = clamp_u16_scaled(st->cell_max_v, 1000.0f);
    regs[8] = clamp_i16_bits_scaled(st->temp_min_c, 10.0f);
    regs[9] = clamp_i16_bits_scaled(st->temp_max_c, 10.0f);
    regs[10] = clamp_i16_bits_scaled(st->mos_temp_c, 10.0f);
    regs[11] = (uint16_t)(st->cycle_count & 0xFFFFu);
    regs[12] = (uint16_t)(st->cell_count & 0xFFFFu);
    regs[13] = (uint16_t)(((uint16_t)vendor_err << 8) | (uint16_t)bflags);

    return build_read_resp_frame(slave_addr, CORD_MODBUS_FC_READ_INPUT, regs, CORD_PERIPH_BMS_POLL_REG_COUNT,
                                 out_buf, out_cap, out_len);
}

int32_t cord_periph_build_io_resp(uint8_t slave_addr, const cord_io_bank_t* st, uint8_t* out_buf,
                                  uint32_t out_cap, uint32_t* out_len) {
    if (st == NULL) {
        return CORD_ERR_INVAL;
    }
    uint16_t regs[CORD_PERIPH_IO_POLL_REG_COUNT];
    memset(regs, 0, sizeof(regs));

    regs[0] = (uint16_t)(st->digital_bits & 0xFFFFu);
    regs[1] = (uint16_t)((st->digital_bits >> 16) & 0xFFFFu);
    regs[2] = (uint16_t)(st->digital_valid_mask & 0xFFFFu);
    regs[3] = (uint16_t)((st->digital_valid_mask >> 16) & 0xFFFFu);
    for (uint32_t i = 0u; i < 8u; ++i) {
        regs[4u + i] = clamp_i16_bits_scaled(st->analog[i], 1000.0f);
    }

    return build_read_resp_frame(slave_addr, CORD_MODBUS_FC_READ_INPUT, regs, CORD_PERIPH_IO_POLL_REG_COUNT,
                                 out_buf, out_cap, out_len);
}

static int32_t periph_create_pair(const void* cfg_ptr, void** out_rx_ctx, void** out_tx_ctx,
                                  const void** out_ro_shared) {
    if (cfg_ptr == NULL || out_rx_ctx == NULL || out_tx_ctx == NULL || out_ro_shared == NULL) {
        return CORD_ERR_INVAL;
    }
    const cord_periph_cfg_t* in = (const cord_periph_cfg_t*)cfg_ptr;
    if (in->struct_size != sizeof(cord_periph_cfg_t)) {
        return CORD_ERR_INVAL;
    }
    if (in->kind != CORD_PERIPH_KIND_POWER && in->kind != CORD_PERIPH_KIND_BMS &&
        in->kind != CORD_PERIPH_KIND_IO_BANK) {
        return CORD_ERR_UNSUPPORTED;
    }
    if (in->slave_addr < 1u || in->slave_addr > 247u) {
        return CORD_ERR_RANGE;
    }

    for (uint32_t i = 0u; i < CORD_PERIPH_MAX_INSTANCES; ++i) {
        if (__atomic_exchange_n(&g_periph_slots[i].in_use, 1u, __ATOMIC_ACQ_REL) == 0u) {
            periph_slot_t* s = &g_periph_slots[i];
            memset(&s->ro, 0, sizeof(s->ro));
            memset(&s->rx, 0, sizeof(s->rx));
            memset(&s->tx, 0, sizeof(s->tx));
            s->ro.kind = in->kind;
            s->ro.device_id = in->device_id;
            s->ro.hal_session_id = in->hal_session_id;
            s->ro.slave_addr = in->slave_addr;
            s->ro.has_safety_din = in->has_safety_din;
            s->ro.rail_count = (in->rail_count > 8u) ? 8u : in->rail_count;
            s->ro.digital_count = (in->digital_count > 32u) ? 32u : in->digital_count;
            s->ro.analog_count = (in->analog_count > 8u) ? 8u : in->analog_count;
            s->ro.default_offline_timeout_ms =
                (in->default_offline_timeout_ms != 0u) ? in->default_offline_timeout_ms : 500u;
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

static void periph_destroy_pair(void* rx_ctx, void* tx_ctx, const void* ro_shared) {
    for (uint32_t i = 0u; i < CORD_PERIPH_MAX_INSTANCES; ++i) {
        periph_slot_t* s = &g_periph_slots[i];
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

static int32_t periph_get_caps(const void* ro_shared, cord_hal_drv_caps_t* out_caps) {
    if (ro_shared == NULL || out_caps == NULL) {
        return CORD_ERR_INVAL;
    }
    const periph_ro_shared_t* ro = (const periph_ro_shared_t*)ro_shared;
    memset(out_caps, 0, sizeof(*out_caps));
    out_caps->struct_size = (uint32_t)sizeof(*out_caps);
    if (ro->has_safety_din != 0u) {
        out_caps->cap_flags |= CORD_HAL_DRV_CAP_SAFETY_DIN;
    }
    out_caps->default_offline_timeout_ms = ro->default_offline_timeout_ms;
    return CORD_OK;
}

static int32_t periph_lookup_vendor_error(const void* ro_shared, uint32_t raw_code,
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
    case 1u:
        out_info->fault_code = CORD_FAULT_DRV_VENDOR_UNMAPPED;
        out_info->severity = 3u;
        memcpy(out_info->text, "periph_over_voltage", 20u);
        return CORD_OK;
    case 2u:
        out_info->fault_code = CORD_FAULT_DRV_VENDOR_UNMAPPED;
        out_info->severity = 3u;
        memcpy(out_info->text, "periph_under_voltage", 21u);
        return CORD_OK;
    case 3u:
        out_info->fault_code = CORD_FAULT_DRV_VENDOR_UNMAPPED;
        out_info->severity = 3u;
        memcpy(out_info->text, "periph_over_current", 20u);
        return CORD_OK;
    case 4u:
        out_info->fault_code = CORD_FAULT_DRV_VENDOR_UNMAPPED;
        out_info->severity = 2u;
        memcpy(out_info->text, "periph_over_temp", 17u);
        return CORD_OK;
    case 5u:
        out_info->fault_code = CORD_FAULT_SAFETY_HW_ESTOP;
        out_info->severity = 4u;
        memcpy(out_info->text, "periph_estop_asserted", 22u);
        return CORD_OK;
    default:
        out_info->fault_code = CORD_FAULT_DRV_VENDOR_UNMAPPED;
        out_info->severity = 3u;
        memcpy(out_info->text, "periph_vendor_unmapped", 23u);
        return CORD_OK;
    }
}

static int32_t periph_tx_encode(void* tx_ctx, const void* cmd_ptr, uint32_t cmd_bytes,
                                cord_hal_frame_t* out_frames, uint32_t max_frames, uint32_t* out_count) {
    if (out_count != NULL) {
        *out_count = 0u;
    }
    if (tx_ctx == NULL || out_frames == NULL || out_count == NULL) {
        return CORD_ERR_INVAL;
    }
    if (max_frames == 0u) {
        return CORD_ERR_NOMEM;
    }

    periph_tx_ctx_t* tx = (periph_tx_ctx_t*)tx_ctx;
    const periph_ro_shared_t* ro = tx->ro;
    uint32_t op = CORD_PERIPH_TX_OP_POLL;
    const cord_periph_tx_cmd_t* cmd = NULL;

    if (cmd_ptr != NULL) {
        if (cmd_bytes != sizeof(cord_periph_tx_cmd_t)) {
            return CORD_ERR_INVAL;
        }
        cmd = (const cord_periph_tx_cmd_t*)cmd_ptr;
        if (cmd->struct_size != sizeof(cord_periph_tx_cmd_t)) {
            return CORD_ERR_INVAL;
        }
        op = cmd->op;
    }

    cord_hal_frame_t* f = &out_frames[0];
    memset(f, 0, sizeof(*f));
    f->id = ro->slave_addr;
    f->bus_kind = CORD_HAL_BUS_KIND_SERIAL;

    int32_t rc = CORD_ERR_UNSUPPORTED;
    uint32_t frame_len = 0u;

    if (op == CORD_PERIPH_TX_OP_POLL) {
        if (ro->kind == CORD_PERIPH_KIND_POWER) {
            rc = cord_modbus_build_read_regs(
                ro->slave_addr, CORD_MODBUS_FC_READ_HOLDING, CORD_PERIPH_POWER_POLL_START_REG,
                CORD_PERIPH_POWER_POLL_REG_COUNT, f->data, (uint32_t)sizeof(f->data), &frame_len);
        } else if (ro->kind == CORD_PERIPH_KIND_BMS) {
            rc = cord_modbus_build_read_regs(ro->slave_addr, CORD_MODBUS_FC_READ_INPUT,
                                             CORD_PERIPH_BMS_POLL_START_REG, CORD_PERIPH_BMS_POLL_REG_COUNT,
                                             f->data, (uint32_t)sizeof(f->data), &frame_len);
        } else if (ro->kind == CORD_PERIPH_KIND_IO_BANK) {
            rc = cord_modbus_build_read_regs(ro->slave_addr, CORD_MODBUS_FC_READ_INPUT,
                                             CORD_PERIPH_IO_POLL_START_REG, CORD_PERIPH_IO_POLL_REG_COUNT,
                                             f->data, (uint32_t)sizeof(f->data), &frame_len);
        }
    } else if (op == CORD_PERIPH_TX_OP_SET_RAIL_MASK) {
        if (ro->kind != CORD_PERIPH_KIND_POWER || cmd == NULL) {
            return CORD_ERR_UNSUPPORTED;
        }
        rc = cord_modbus_build_write_single(ro->slave_addr, CORD_PERIPH_POWER_RAIL_MASK_REG,
                                            (uint16_t)(cmd->rail_enable_mask & 0xFFFFu), f->data,
                                            (uint32_t)sizeof(f->data), &frame_len);
    } else if (op == CORD_PERIPH_TX_OP_SET_IO_BANK) {
        if (ro->kind != CORD_PERIPH_KIND_IO_BANK || cmd == NULL) {
            return CORD_ERR_UNSUPPORTED;
        }
        uint16_t regs[CORD_PERIPH_IO_WRITE_REG_COUNT];
        regs[0] = (uint16_t)(cmd->io_cmd.digital_bits & 0xFFFFu);
        regs[1] = (uint16_t)((cmd->io_cmd.digital_bits >> 16) & 0xFFFFu);
        regs[2] = (uint16_t)(cmd->io_cmd.digital_valid_mask & 0xFFFFu);
        regs[3] = (uint16_t)((cmd->io_cmd.digital_valid_mask >> 16) & 0xFFFFu);
        rc = cord_modbus_build_write_multiple(ro->slave_addr, CORD_PERIPH_IO_WRITE_START_REG, regs,
                                              CORD_PERIPH_IO_WRITE_REG_COUNT, f->data,
                                              (uint32_t)sizeof(f->data), &frame_len);
    }

    if (rc != CORD_OK) {
        return rc;
    }
    f->len = frame_len;
    tx->tx_seq += 1u;
    *out_count = 1u;
    return CORD_OK;
}

static int32_t decode_power_resp(periph_rx_ctx_t* rx, const cord_hal_frame_t* in_frame,
                                 const cord_modbus_resp_t* resp, void* out_periph, uint32_t out_cap_bytes,
                                 uint32_t* out_rx_flags) {
    if (out_cap_bytes < sizeof(cord_power_state_t)) {
        return CORD_ERR_NOMEM;
    }
    cord_power_state_t* st = (cord_power_state_t*)out_periph;

    if (resp->is_exception != 0u) {
        memset(st, 0, sizeof(*st));
        st->stamp_mono_ns = in_frame->stamp_mono_ns;
        rx->update_seq += 1u;
        st->update_seq = rx->update_seq;
        st->hal_session_id = rx->ro->hal_session_id;
        st->board_id = rx->ro->device_id;
        st->status_flags = CORD_SENSOR_F_ONLINE | CORD_SENSOR_F_FAULT;
        st->fault_code = CORD_FAULT_DRV_VENDOR_UNMAPPED;
        *out_rx_flags = CORD_RX_F_COMMIT;
        return CORD_OK;
    }

    if (resp->func_code == CORD_MODBUS_FC_WRITE_SINGLE) {
        if (resp->reg_addr != CORD_PERIPH_POWER_RAIL_MASK_REG) {
            return CORD_ERR_CORRUPT;
        }
        *out_rx_flags = 0u;
        return CORD_OK;
    }
    if (resp->func_code != CORD_MODBUS_FC_READ_HOLDING ||
        resp->reg_count != CORD_PERIPH_POWER_POLL_REG_COUNT) {
        return CORD_ERR_CORRUPT;
    }

    memset(st, 0, sizeof(*st));
    st->stamp_mono_ns = in_frame->stamp_mono_ns;
    st->bus_v = (float)resp->regs[0] * 0.01f;
    st->bus_i = (float)u16_to_i16(resp->regs[1]) * 0.01f;
    st->bus_w = st->bus_v * st->bus_i;

    const uint16_t pflags = resp->regs[2];
    const uint16_t vendor_err = resp->regs[15];

    rx->update_seq += 1u;
    st->update_seq = rx->update_seq;
    st->hal_session_id = rx->ro->hal_session_id;
    st->board_id = rx->ro->device_id;
    st->rail_enable_mask = resp->regs[3];
    st->rail_known_mask = resp->regs[4];
    st->rail_fault_mask = resp->regs[5];
    st->estop_source_mask = resp->regs[6];
    st->rail_count = rx->ro->rail_count;
    st->temp_count = 2u;
    st->fan_rpm_0 = resp->regs[7];
    st->fan_rpm_1 = resp->regs[8];
    for (uint32_t i = 0u; i < 4u; ++i) {
        st->rail_v[i] = (float)resp->regs[9u + i] * 0.01f;
    }
    st->temp_c[0] = (float)u16_to_i16(resp->regs[13]) * 0.1f;
    st->temp_c[1] = (float)u16_to_i16(resp->regs[14]) * 0.1f;

    uint32_t sf = 0u;
    if ((pflags & CORD_POWER_REG_F_ONLINE) != 0u) {
        sf |= CORD_SENSOR_F_ONLINE;
    }
    if ((pflags & CORD_POWER_REG_F_VALID) != 0u) {
        sf |= CORD_SENSOR_F_VALID;
    }
    if ((pflags & CORD_POWER_REG_F_FAULT) != 0u || vendor_err != 0u) {
        sf |= CORD_SENSOR_F_FAULT;
        cord_hal_vendor_err_t info;
        (void)periph_lookup_vendor_error(rx->ro, vendor_err, &info);
        st->fault_code = (vendor_err != 0u) ? info.fault_code : CORD_FAULT_DRV_VENDOR_UNMAPPED;
    } else {
        st->fault_code = CORD_FAULT_NONE;
    }
    st->status_flags = sf;

    if (rx->ro->has_safety_din != 0u) {
        rx->last_safety_din.stamp_mono_ns = in_frame->stamp_mono_ns;
        rx->last_safety_din.hw_estop_asserted = ((pflags & CORD_POWER_REG_F_HW_ESTOP) != 0u) ? 1u : 0u;
        rx->last_safety_din.sto_active = ((pflags & CORD_POWER_REG_F_STO_ACTIVE) != 0u) ? 1u : 0u;
        rx->last_safety_din.din_valid_mask = 0x3u;
        rx->last_safety_din.din_raw_bits =
            (rx->last_safety_din.hw_estop_asserted) | (rx->last_safety_din.sto_active << 1);
    }

    *out_rx_flags = CORD_RX_F_COMMIT;
    return CORD_OK;
}

static int32_t decode_bms_resp(periph_rx_ctx_t* rx, const cord_hal_frame_t* in_frame,
                               const cord_modbus_resp_t* resp, void* out_periph, uint32_t out_cap_bytes,
                               uint32_t* out_rx_flags) {
    if (out_cap_bytes < sizeof(cord_battery_state_t)) {
        return CORD_ERR_NOMEM;
    }
    cord_battery_state_t* st = (cord_battery_state_t*)out_periph;

    if (resp->is_exception != 0u) {
        memset(st, 0, sizeof(*st));
        st->stamp_mono_ns = in_frame->stamp_mono_ns;
        rx->update_seq += 1u;
        st->update_seq = rx->update_seq;
        st->hal_session_id = rx->ro->hal_session_id;
        st->battery_id = rx->ro->device_id;
        st->status_flags = CORD_SENSOR_F_ONLINE | CORD_SENSOR_F_FAULT;
        st->fault_code = CORD_FAULT_DRV_VENDOR_UNMAPPED;
        *out_rx_flags = CORD_RX_F_COMMIT;
        return CORD_OK;
    }
    if (resp->func_code != CORD_MODBUS_FC_READ_INPUT || resp->reg_count != CORD_PERIPH_BMS_POLL_REG_COUNT) {
        return CORD_ERR_CORRUPT;
    }

    memset(st, 0, sizeof(*st));
    st->stamp_mono_ns = in_frame->stamp_mono_ns;
    st->pack_v = (float)resp->regs[0] * 0.01f;
    st->pack_i = (float)u16_to_i16(resp->regs[1]) * 0.01f;
    st->pack_w = st->pack_v * st->pack_i;
    st->soc_pct = (float)resp->regs[2] * 0.1f;
    st->soh_pct = (float)resp->regs[3] * 0.1f;
    st->rem_wh = (float)resp->regs[4] * 0.1f;
    st->full_wh = (float)resp->regs[5] * 0.1f;
    st->cell_min_v = (float)resp->regs[6] * 0.001f;
    st->cell_max_v = (float)resp->regs[7] * 0.001f;
    st->temp_min_c = (float)u16_to_i16(resp->regs[8]) * 0.1f;
    st->temp_max_c = (float)u16_to_i16(resp->regs[9]) * 0.1f;
    st->mos_temp_c = (float)u16_to_i16(resp->regs[10]) * 0.1f;

    rx->update_seq += 1u;
    st->update_seq = rx->update_seq;
    st->hal_session_id = rx->ro->hal_session_id;
    st->battery_id = rx->ro->device_id;
    st->cycle_count = resp->regs[11];
    st->cell_count = resp->regs[12];

    const uint8_t bflags = (uint8_t)(resp->regs[13] & 0xFFu);
    const uint8_t vendor_err = (uint8_t)((resp->regs[13] >> 8) & 0xFFu);

    uint32_t sf = 0u;
    if ((bflags & CORD_BMS_REG_F_ONLINE) != 0u) {
        sf |= CORD_SENSOR_F_ONLINE;
    }
    if ((bflags & CORD_BMS_REG_F_VALID) != 0u) {
        sf |= CORD_SENSOR_F_VALID;
    }
    if ((bflags & CORD_BMS_REG_F_REMOVABLE_ABSENT) != 0u) {
        sf |= CORD_SENSOR_F_REMOVABLE_ABSENT;
        st->presence_state = 0u;
    } else {
        st->presence_state = 1u;
    }
    if ((bflags & CORD_BMS_REG_F_FAULT) != 0u || vendor_err != 0u) {
        sf |= CORD_SENSOR_F_FAULT;
        cord_hal_vendor_err_t info;
        (void)periph_lookup_vendor_error(rx->ro, vendor_err, &info);
        st->fault_code = (vendor_err != 0u) ? info.fault_code : CORD_FAULT_DRV_VENDOR_UNMAPPED;
    } else {
        st->fault_code = CORD_FAULT_NONE;
    }
    st->status_flags = sf;

    *out_rx_flags = CORD_RX_F_COMMIT;
    return CORD_OK;
}

static int32_t decode_io_resp(periph_rx_ctx_t* rx, const cord_hal_frame_t* in_frame,
                              const cord_modbus_resp_t* resp, void* out_periph, uint32_t out_cap_bytes,
                              uint32_t* out_rx_flags) {
    if (out_cap_bytes < sizeof(cord_io_bank_t)) {
        return CORD_ERR_NOMEM;
    }
    cord_io_bank_t* st = (cord_io_bank_t*)out_periph;

    if (resp->is_exception != 0u) {
        memset(st, 0, sizeof(*st));
        st->stamp_mono_ns = in_frame->stamp_mono_ns;
        rx->update_seq += 1u;
        st->update_seq = rx->update_seq;
        st->hal_session_id = rx->ro->hal_session_id;
        st->bank_id = rx->ro->device_id;
        st->status_flags = CORD_SENSOR_F_ONLINE | CORD_SENSOR_F_FAULT;
        st->fault_code = CORD_FAULT_DRV_VENDOR_UNMAPPED;
        *out_rx_flags = CORD_RX_F_COMMIT;
        return CORD_OK;
    }
    if (resp->func_code == CORD_MODBUS_FC_WRITE_MULTIPLE) {
        *out_rx_flags = 0u;
        return CORD_OK;
    }
    if (resp->func_code != CORD_MODBUS_FC_READ_INPUT || resp->reg_count != CORD_PERIPH_IO_POLL_REG_COUNT) {
        return CORD_ERR_CORRUPT;
    }

    memset(st, 0, sizeof(*st));
    st->stamp_mono_ns = in_frame->stamp_mono_ns;
    st->digital_bits = (uint64_t)resp->regs[0] | ((uint64_t)resp->regs[1] << 16);
    st->digital_valid_mask = (uint64_t)resp->regs[2] | ((uint64_t)resp->regs[3] << 16);
    rx->update_seq += 1u;
    st->update_seq = rx->update_seq;
    st->hal_session_id = rx->ro->hal_session_id;
    st->bank_id = rx->ro->device_id;
    st->status_flags = CORD_SENSOR_F_ONLINE | CORD_SENSOR_F_VALID;
    st->fault_code = CORD_FAULT_NONE;
    st->digital_count = rx->ro->digital_count;
    st->analog_count = rx->ro->analog_count;
    for (uint32_t i = 0u; i < 8u; ++i) {
        st->analog[i] = (float)u16_to_i16(resp->regs[4u + i]) * 0.001f;
    }

    *out_rx_flags = CORD_RX_F_COMMIT;
    return CORD_OK;
}

static int32_t periph_rx_decode(void* rx_ctx, const cord_hal_frame_t* in_frame, void* out_periph,
                                uint32_t out_cap_bytes, uint32_t* out_rx_flags) {
    if (rx_ctx == NULL || in_frame == NULL || out_periph == NULL || out_rx_flags == NULL) {
        return CORD_ERR_INVAL;
    }
    if (in_frame->len > sizeof(in_frame->data)) {
        return CORD_ERR_INVAL;
    }

    periph_rx_ctx_t* rx = (periph_rx_ctx_t*)rx_ctx;
    *out_rx_flags = 0u;

    cord_modbus_resp_t resp;
    const int32_t rc = cord_modbus_parse_resp(in_frame->data, in_frame->len, rx->ro->slave_addr, &resp);
    if (rc != CORD_OK) {
        return rc;
    }

    if (rx->ro->kind == CORD_PERIPH_KIND_POWER) {
        return decode_power_resp(rx, in_frame, &resp, out_periph, out_cap_bytes, out_rx_flags);
    }
    if (rx->ro->kind == CORD_PERIPH_KIND_BMS) {
        return decode_bms_resp(rx, in_frame, &resp, out_periph, out_cap_bytes, out_rx_flags);
    }
    if (rx->ro->kind == CORD_PERIPH_KIND_IO_BANK) {
        return decode_io_resp(rx, in_frame, &resp, out_periph, out_cap_bytes, out_rx_flags);
    }
    return CORD_ERR_UNSUPPORTED;
}

static int32_t periph_read_safety_din(const void* rx_ctx, cord_hal_safety_din_t* out_din) {
    if (rx_ctx == NULL || out_din == NULL) {
        return CORD_ERR_INVAL;
    }
    const periph_rx_ctx_t* rx = (const periph_rx_ctx_t*)rx_ctx;
    if (rx->ro->has_safety_din == 0u) {
        return CORD_ERR_UNSUPPORTED;
    }
    *out_din = rx->last_safety_din;
    return CORD_OK;
}

static const cord_hal_drv_base_ops_t k_periph_base_ops = {
    .abi_version = CORD_HAL_ABI_VERSION,
    .struct_size = (uint32_t)sizeof(cord_hal_drv_base_ops_t),
    .create_pair = periph_create_pair,
    .bind_pdo = NULL,
    .destroy_pair = periph_destroy_pair,
    .get_caps = periph_get_caps,
    .lookup_vendor_error = periph_lookup_vendor_error,
    .tx_encode_param_req = NULL,
    .rx_decode_param_resp = NULL,
};

static const cord_hal_periph_ops_t k_periph_ops = {
    .abi_version = CORD_HAL_ABI_VERSION,
    .struct_size = (uint32_t)sizeof(cord_hal_periph_ops_t),
    .rx_decode = periph_rx_decode,
    .tx_encode = periph_tx_encode,
    .read_safety_din = periph_read_safety_din,
};

static const cord_hal_match_id_t k_periph_match_table[] = {
    {CORD_PERIPH_COMPAT_POWER, &k_kind_power},
    {CORD_PERIPH_COMPAT_BMS, &k_kind_bms},
    {CORD_PERIPH_COMPAT_IO_BANK, &k_kind_io_bank},
    {NULL, NULL},
};

static const cord_hal_driver_desc_t k_periph_desc = {
    .abi_version = CORD_HAL_ABI_VERSION,
    .struct_size = (uint32_t)sizeof(cord_hal_driver_desc_t),
    .device_class = CORD_HAL_DEV_CLASS_PERIPH,
    .supported_bus_kinds_mask = CORD_HAL_BUS_KIND_BIT_SERIAL | CORD_HAL_BUS_KIND_BIT_MOCK,
    .name = "power_bms_io",
    .match_table = k_periph_match_table,
    .base_ops = &k_periph_base_ops,
    .actuator_ops = NULL,
    .imu_ops = NULL,
    .ft_ops = NULL,
    .hand_ops = NULL,
    .periph_ops = &k_periph_ops,
};

const cord_hal_drv_base_ops_t* cord_drv_periph_base_ops(void) { return &k_periph_base_ops; }

const cord_hal_periph_ops_t* cord_drv_periph_ops(void) { return &k_periph_ops; }

const cord_hal_driver_desc_t* cord_drv_periph_desc(void) { return &k_periph_desc; }
