/**
 * @file byte_order.h
 * @brief 纯 C11 字节序安全编解码与 IEEE-754 有限值判定辅助（零 POSIX / 零堆分配）。
 *
 * 唯一职责：为 os/core/drivers/ 各协议解析器提供严格无未定义行为的大小端读写
 * （通过 memcpy 规避未对齐访问与严格别名违例）及不依赖 libm 的 NaN/Inf 判定。
 */

#ifndef CORD_DRV_COMMON_BYTE_ORDER_H
#define CORD_DRV_COMMON_BYTE_ORDER_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

static inline uint16_t cord_rd_u16_le(const uint8_t* p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline int16_t cord_rd_i16_le(const uint8_t* p) {
    const uint16_t u = cord_rd_u16_le(p);
    int16_t v = 0;
    memcpy(&v, &u, sizeof(v));
    return v;
}

static inline uint32_t cord_rd_u32_le(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline int32_t cord_rd_i32_le(const uint8_t* p) {
    const uint32_t u = cord_rd_u32_le(p);
    int32_t v = 0;
    memcpy(&v, &u, sizeof(v));
    return v;
}

static inline float cord_rd_f32_le(const uint8_t* p) {
    const uint32_t u = cord_rd_u32_le(p);
    float v = 0.0f;
    memcpy(&v, &u, sizeof(v));
    return v;
}

static inline uint16_t cord_rd_u16_be(const uint8_t* p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static inline int16_t cord_rd_i16_be(const uint8_t* p) {
    const uint16_t u = cord_rd_u16_be(p);
    int16_t v = 0;
    memcpy(&v, &u, sizeof(v));
    return v;
}

static inline uint32_t cord_rd_u32_be(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static inline int32_t cord_rd_i32_be(const uint8_t* p) {
    const uint32_t u = cord_rd_u32_be(p);
    int32_t v = 0;
    memcpy(&v, &u, sizeof(v));
    return v;
}

static inline float cord_rd_f32_be(const uint8_t* p) {
    const uint32_t u = cord_rd_u32_be(p);
    float v = 0.0f;
    memcpy(&v, &u, sizeof(v));
    return v;
}

static inline void cord_wr_u16_le(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static inline void cord_wr_i16_le(uint8_t* p, int16_t v) {
    uint16_t u = 0u;
    memcpy(&u, &v, sizeof(u));
    cord_wr_u16_le(p, u);
}

static inline void cord_wr_u32_le(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static inline void cord_wr_i32_le(uint8_t* p, int32_t v) {
    uint32_t u = 0u;
    memcpy(&u, &v, sizeof(u));
    cord_wr_u32_le(p, u);
}

static inline void cord_wr_f32_le(uint8_t* p, float v) {
    uint32_t u = 0u;
    memcpy(&u, &v, sizeof(u));
    cord_wr_u32_le(p, u);
}

static inline void cord_wr_u16_be(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)((v >> 8) & 0xFFu);
    p[1] = (uint8_t)(v & 0xFFu);
}

static inline void cord_wr_i16_be(uint8_t* p, int16_t v) {
    uint16_t u = 0u;
    memcpy(&u, &v, sizeof(u));
    cord_wr_u16_be(p, u);
}

static inline void cord_wr_u32_be(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)((v >> 24) & 0xFFu);
    p[1] = (uint8_t)((v >> 16) & 0xFFu);
    p[2] = (uint8_t)((v >> 8) & 0xFFu);
    p[3] = (uint8_t)(v & 0xFFu);
}

static inline void cord_wr_f32_be(uint8_t* p, float v) {
    uint32_t u = 0u;
    memcpy(&u, &v, sizeof(u));
    cord_wr_u32_be(p, u);
}

/* 按 IEEE-754 指数位判有限值（不依赖 libm，避免 NaN 静默穿透比较分支） */
static inline uint32_t cord_f32_is_finite(float v) {
    uint32_t bits = 0u;
    memcpy(&bits, &v, sizeof(bits));
    return ((bits & 0x7F800000u) != 0x7F800000u) ? 1u : 0u;
}

static inline uint32_t cord_f64_is_finite(double v) {
    uint64_t bits = 0u;
    memcpy(&bits, &v, sizeof(bits));
    return ((bits & 0x7FF0000000000000ull) != 0x7FF0000000000000ull) ? 1u : 0u;
}

#ifdef __cplusplus
}
#endif

#endif /* CORD_DRV_COMMON_BYTE_ORDER_H */
