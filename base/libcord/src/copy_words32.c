/**
 * @file copy_words32.c
 * @brief 32 位对齐字搬运实现（用于 PDI / 共享内存负载确定性拷贝）。
 *
 * 唯一职责：以 32 位普通原子加载/存储搬运 4B 对齐主干，尾部 1..3 字节
 * 逐字节搬运；绝不越界读写用户缓冲，也绝不在 -O2 下降级成普通 memcpy。
 */

#include "cord/barrier.h"

#include <stddef.h>
#include <stdint.h>

void copy_words32(void* dst, const void* src, uint32_t bytes);

static inline uint8_t load_u8(const uint8_t* ptr) { return __atomic_load_n(ptr, __ATOMIC_RELAXED); }

static inline void store_u8(uint8_t* ptr, uint8_t val) { __atomic_store_n(ptr, val, __ATOMIC_RELAXED); }

static inline uint32_t load_u32(const uint32_t* ptr) { return __atomic_load_n(ptr, __ATOMIC_RELAXED); }

static inline void store_u32(uint32_t* ptr, uint32_t val) { __atomic_store_n(ptr, val, __ATOMIC_RELAXED); }

void copy_words32(void* dst, const void* src, uint32_t bytes) {
    uint8_t* dst_bytes;
    const uint8_t* src_bytes;
    uint32_t off = 0u;

    if (bytes == 0u) {
        return;
    }
    if (dst == NULL || src == NULL) {
        return;
    }

    dst_bytes = (uint8_t*)dst;
    src_bytes = (const uint8_t*)src;

    /* 仅当源/目标相对 4B 对齐偏移一致时，先用前缀字节对齐到 32 位字边界 */
    if ((((uintptr_t)dst) & 3u) == (((uintptr_t)src) & 3u)) {
        while ((off < bytes) && ((((uintptr_t)(dst_bytes + off)) & 3u) != 0u)) {
            store_u8(dst_bytes + off, load_u8(src_bytes + off));
            off++;
        }
        if (off < bytes) {
            uint32_t words = (bytes - off) >> 2;
            if (words > 0u) {
                uint32_t* dw = (uint32_t*)(void*)(dst_bytes + off);
                const uint32_t* sw = (const uint32_t*)(const void*)(src_bytes + off);
                uint32_t i;
                for (i = 0u; i < words; ++i) {
                    store_u32(dw + i, load_u32(sw + i));
                }
                off += words * 4u;
            }
        }
    }

    /* 尾部 1..3 字节以及未对齐边界均逐字节搬运，零越界 */
    while (off < bytes) {
        store_u8(dst_bytes + off, load_u8(src_bytes + off));
        off++;
    }
}
