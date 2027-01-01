/**
 * @file modbus_rtu.c
 * @brief 纯 C11 Modbus-RTU CRC-16 与标准功能码（0x03/0x04/0x06/0x10）帧编解码实现。
 */

#include "common/modbus_rtu.h"

#include "common/byte_order.h"

#include <string.h>

static uint32_t valid_slave_addr(uint8_t slave_addr) {
    return (slave_addr >= 1u && slave_addr <= 247u) ? 1u : 0u;
}

uint16_t cord_modbus_crc16(const uint8_t* data, uint32_t len) {
    if (data == NULL && len > 0u) {
        return 0u;
    }
    uint16_t crc = 0xFFFFu;
    for (uint32_t i = 0u; i < len; ++i) {
        crc = (uint16_t)(crc ^ (uint16_t)data[i]);
        for (uint32_t b = 0u; b < 8u; ++b) {
            if ((crc & 0x0001u) != 0u) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            } else {
                crc = (uint16_t)(crc >> 1);
            }
        }
    }
    return crc;
}

uint32_t cord_modbus_verify_crc(const uint8_t* frame, uint32_t len) {
    if (frame == NULL || len < 4u) {
        return 0u;
    }
    const uint16_t expected = cord_modbus_crc16(frame, len - 2u);
    const uint16_t actual = cord_rd_u16_le(&frame[len - 2u]);
    return (expected == actual) ? 1u : 0u;
}

int32_t cord_modbus_build_read_regs(uint8_t slave_addr, uint8_t func_code, uint16_t start_reg,
                                    uint16_t reg_count, uint8_t* out_buf, uint32_t out_cap,
                                    uint32_t* out_len) {
    if (out_buf == NULL || out_len == NULL) {
        return CORD_ERR_INVAL;
    }
    if (valid_slave_addr(slave_addr) == 0u) {
        return CORD_ERR_INVAL;
    }
    if (func_code != CORD_MODBUS_FC_READ_HOLDING && func_code != CORD_MODBUS_FC_READ_INPUT) {
        return CORD_ERR_UNSUPPORTED;
    }
    if (reg_count == 0u || reg_count > CORD_MODBUS_MAX_REG_COUNT) {
        return CORD_ERR_RANGE;
    }
    if (out_cap < 8u) {
        return CORD_ERR_NOMEM;
    }

    out_buf[0] = slave_addr;
    out_buf[1] = func_code;
    cord_wr_u16_be(&out_buf[2], start_reg);
    cord_wr_u16_be(&out_buf[4], reg_count);
    const uint16_t crc = cord_modbus_crc16(out_buf, 6u);
    cord_wr_u16_le(&out_buf[6], crc);
    *out_len = 8u;
    return CORD_OK;
}

int32_t cord_modbus_build_write_single(uint8_t slave_addr, uint16_t reg_addr, uint16_t reg_val,
                                       uint8_t* out_buf, uint32_t out_cap, uint32_t* out_len) {
    if (out_buf == NULL || out_len == NULL) {
        return CORD_ERR_INVAL;
    }
    if (valid_slave_addr(slave_addr) == 0u) {
        return CORD_ERR_INVAL;
    }
    if (out_cap < 8u) {
        return CORD_ERR_NOMEM;
    }

    out_buf[0] = slave_addr;
    out_buf[1] = CORD_MODBUS_FC_WRITE_SINGLE;
    cord_wr_u16_be(&out_buf[2], reg_addr);
    cord_wr_u16_be(&out_buf[4], reg_val);
    const uint16_t crc = cord_modbus_crc16(out_buf, 6u);
    cord_wr_u16_le(&out_buf[6], crc);
    *out_len = 8u;
    return CORD_OK;
}

int32_t cord_modbus_build_write_multiple(uint8_t slave_addr, uint16_t start_reg, const uint16_t* regs,
                                         uint16_t reg_count, uint8_t* out_buf, uint32_t out_cap,
                                         uint32_t* out_len) {
    if (regs == NULL || out_buf == NULL || out_len == NULL) {
        return CORD_ERR_INVAL;
    }
    if (valid_slave_addr(slave_addr) == 0u) {
        return CORD_ERR_INVAL;
    }
    if (reg_count == 0u || reg_count > CORD_MODBUS_MAX_REG_COUNT) {
        return CORD_ERR_RANGE;
    }

    const uint32_t payload_bytes = (uint32_t)reg_count * 2u;
    const uint32_t total_len = 9u + payload_bytes;
    if (total_len > CORD_MODBUS_MAX_FRAME_BYTES) {
        return CORD_ERR_RANGE;
    }
    if (out_cap < total_len) {
        return CORD_ERR_NOMEM;
    }

    out_buf[0] = slave_addr;
    out_buf[1] = CORD_MODBUS_FC_WRITE_MULTIPLE;
    cord_wr_u16_be(&out_buf[2], start_reg);
    cord_wr_u16_be(&out_buf[4], reg_count);
    out_buf[6] = (uint8_t)payload_bytes;
    for (uint16_t i = 0u; i < reg_count; ++i) {
        cord_wr_u16_be(&out_buf[7u + ((uint32_t)i * 2u)], regs[i]);
    }
    const uint16_t crc = cord_modbus_crc16(out_buf, 7u + payload_bytes);
    cord_wr_u16_le(&out_buf[7u + payload_bytes], crc);
    *out_len = total_len;
    return CORD_OK;
}

int32_t cord_modbus_parse_resp(const uint8_t* frame, uint32_t len, uint8_t expected_slave,
                               cord_modbus_resp_t* out_resp) {
    if (frame == NULL || out_resp == NULL) {
        return CORD_ERR_INVAL;
    }
    memset(out_resp, 0, sizeof(*out_resp));

    if (len < 5u || len > CORD_MODBUS_MAX_FRAME_BYTES) {
        return CORD_ERR_CORRUPT;
    }
    if (cord_modbus_verify_crc(frame, len) == 0u) {
        return CORD_ERR_CORRUPT;
    }

    const uint8_t slave = frame[0];
    if (valid_slave_addr(slave) == 0u) {
        return CORD_ERR_CORRUPT;
    }
    if (expected_slave != 0u && slave != expected_slave) {
        return CORD_ERR_INVAL;
    }

    const uint8_t fc = frame[1];
    out_resp->slave_addr = slave;

    /* Modbus 异常帧固定 5B：[addr, fc|0x80, exc_code, crc_lo, crc_hi] */
    if ((fc & CORD_MODBUS_FC_EXCEPTION_MASK) != 0u) {
        if (len != 5u) {
            return CORD_ERR_CORRUPT;
        }
        out_resp->func_code = (uint8_t)(fc & (uint8_t)(~CORD_MODBUS_FC_EXCEPTION_MASK));
        out_resp->is_exception = 1u;
        out_resp->exception_code = frame[2];
        return CORD_OK;
    }

    out_resp->func_code = fc;
    if (fc == CORD_MODBUS_FC_READ_HOLDING || fc == CORD_MODBUS_FC_READ_INPUT) {
        const uint8_t byte_count = frame[2];
        if (byte_count == 0u || (byte_count & 1u) != 0u) {
            return CORD_ERR_CORRUPT;
        }
        const uint32_t expected_len = 5u + (uint32_t)byte_count;
        if (len != expected_len) {
            return CORD_ERR_CORRUPT;
        }
        const uint16_t reg_count = (uint16_t)(byte_count / 2u);
        if (reg_count > CORD_MODBUS_MAX_REG_COUNT) {
            return CORD_ERR_RANGE;
        }
        out_resp->reg_count = reg_count;
        for (uint16_t i = 0u; i < reg_count; ++i) {
            out_resp->regs[i] = cord_rd_u16_be(&frame[3u + ((uint32_t)i * 2u)]);
        }
        return CORD_OK;
    }

    if (fc == CORD_MODBUS_FC_WRITE_SINGLE) {
        if (len != 8u) {
            return CORD_ERR_CORRUPT;
        }
        out_resp->reg_addr = cord_rd_u16_be(&frame[2]);
        out_resp->reg_count = 1u;
        out_resp->regs[0] = cord_rd_u16_be(&frame[4]);
        return CORD_OK;
    }

    if (fc == CORD_MODBUS_FC_WRITE_MULTIPLE) {
        if (len != 8u) {
            return CORD_ERR_CORRUPT;
        }
        out_resp->reg_addr = cord_rd_u16_be(&frame[2]);
        out_resp->reg_count = cord_rd_u16_be(&frame[4]);
        return CORD_OK;
    }

    return CORD_ERR_UNSUPPORTED;
}
