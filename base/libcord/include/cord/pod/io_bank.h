/**
 * @file pod/io_bank.h
 * @brief 通用数字/模拟 IO 组 POD（精确 128B，承载继电器/气泵/灯带/风扇/非力控夹爪）。
 */

#ifndef CORD_POD_IO_BANK_H
#define CORD_POD_IO_BANK_H

#include <stdint.h>

#include "cord/pod/imu.h"
#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct cord_io_bank_s {
    uint64_t stamp_mono_ns;
    uint64_t digital_bits;
    uint64_t digital_valid_mask;
    uint32_t update_seq;
    uint32_t hal_session_id;
    uint32_t bank_id;
    uint32_t status_flags;
    uint32_t fault_code;
    uint16_t digital_count;
    uint16_t analog_count;
    float    analog[16];
    uint32_t reserved[4];
} cord_io_bank_t;

CORD_STATIC_ASSERT(sizeof(cord_io_bank_t) == 128u, "cord_io_bank_t must be 128B");

#ifdef __cplusplus
}
#endif

#endif /* CORD_POD_IO_BANK_H */
