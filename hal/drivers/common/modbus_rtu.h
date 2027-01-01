/**
 * @file modbus_rtu.h
 * @brief 纯 C11 Modbus-RTU CRC-16 与标准功能码（0x03/0x04/0x06/0x10）帧编解码基库。
 *
 * 唯一职责：提供零堆分配、边界严检的 Modbus-RTU 组帧与解帧函数，
 * 供电源板、BMS、通用 IO Bank 及串口灵巧手等外设驱动复用。
 */

#ifndef CORD_DRV_COMMON_MODBUS_RTU_H
#define CORD_DRV_COMMON_MODBUS_RTU_H

#include "cord/error.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_MODBUS_FC_READ_HOLDING 0x03u
#define CORD_MODBUS_FC_READ_INPUT 0x04u
#define CORD_MODBUS_FC_WRITE_SINGLE 0x06u
#define CORD_MODBUS_FC_WRITE_MULTIPLE 0x10u
#define CORD_MODBUS_FC_EXCEPTION_MASK 0x80u

#define CORD_MODBUS_MAX_FRAME_BYTES 64u
#define CORD_MODBUS_MAX_REG_COUNT 28u

typedef struct cord_modbus_resp_s {
    uint8_t slave_addr;
    uint8_t func_code;
    uint8_t is_exception;
    uint8_t exception_code;
    uint16_t reg_addr;  /* 0x06/0x10 写响应的起始寄存器地址 */
    uint16_t reg_count; /* 0x03/0x04 解出的寄存器数，或 0x10 写入数量 */
    uint16_t regs[CORD_MODBUS_MAX_REG_COUNT];
} cord_modbus_resp_t;

/* 计算 Modbus-RTU CRC-16 (poly 0xA001, init 0xFFFF)。 */
uint16_t cord_modbus_crc16(const uint8_t* data, uint32_t len);

/* 校验带 2B 小端 CRC-16 尾部的完整帧（合法返 1，非法返 0）。 */
uint32_t cord_modbus_verify_crc(const uint8_t* frame, uint32_t len);

/* 构造 0x03 读保持寄存器 / 0x04 读输入寄存器请求帧（8B）。 */
int32_t cord_modbus_build_read_regs(uint8_t slave_addr, uint8_t func_code, uint16_t start_reg,
                                    uint16_t reg_count, uint8_t* out_buf, uint32_t out_cap,
                                    uint32_t* out_len);

/* 构造 0x06 写单寄存器请求帧（8B）。 */
int32_t cord_modbus_build_write_single(uint8_t slave_addr, uint16_t reg_addr, uint16_t reg_val,
                                       uint8_t* out_buf, uint32_t out_cap, uint32_t* out_len);

/* 构造 0x10 写多寄存器请求帧（9 + 2*reg_count 字节，不超过 64B）。 */
int32_t cord_modbus_build_write_multiple(uint8_t slave_addr, uint16_t start_reg, const uint16_t* regs,
                                         uint16_t reg_count, uint8_t* out_buf, uint32_t out_cap,
                                         uint32_t* out_len);

/* 解析 Modbus-RTU 从站响应帧（校验地址、长度与 CRC-16；异常响应填充 is_exception=1 并返 CORD_OK）。 */
int32_t cord_modbus_parse_resp(const uint8_t* frame, uint32_t len, uint8_t expected_slave,
                               cord_modbus_resp_t* out_resp);

#ifdef __cplusplus
}
#endif

#endif /* CORD_DRV_COMMON_MODBUS_RTU_H */
