/**
 * @file test_copy32_barrier.c
 * @brief copy_words32 逐字节精确性/零越界写与三端屏障宏单测。
 */

#include "cord/barrier.h"
#include "internal.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* copy_words32 由 internal.h 声明，测试链接时并入 copy_words32.o 真实实现 */

#define CORD_TEST_CHECK(cond)                                                                 \
    do {                                                                                      \
        if (!(cond)) {                                                                        \
            fprintf(stderr, "CORD_TEST_CHECK FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            fflush(stderr);                                                                   \
            exit(1);                                                                          \
        }                                                                                     \
    } while (0)

#define TEST_BUF_BYTES 1280u
#define TEST_BASE_OFF 40u

static uint8_t g_src_raw[TEST_BUF_BYTES];
static uint8_t g_dst_raw[TEST_BUF_BYTES];

static void test_copy_one(uint32_t bytes, uint32_t soff, uint32_t doff) {
    uint32_t i;
    uint8_t* src = &g_src_raw[TEST_BASE_OFF + soff];
    uint8_t* dst = &g_dst_raw[TEST_BASE_OFF + doff];

    memset(g_src_raw, 0x5A, sizeof(g_src_raw));
    memset(g_dst_raw, 0xA5, sizeof(g_dst_raw));
    for (i = 0u; i < bytes; ++i) {
        src[i] = (uint8_t)((i * 37u + 11u + soff * 3u) & 0xFFu);
    }

    copy_words32(dst, src, bytes);

    /* 目标前后哨兵字节必须保持 0xA5（零越界写） */
    for (i = 0u; i < TEST_BASE_OFF + doff; ++i) {
        CORD_TEST_CHECK(g_dst_raw[i] == 0xA5u);
    }
    for (i = 0u; i < bytes; ++i) {
        CORD_TEST_CHECK(dst[i] == (uint8_t)((i * 37u + 11u + soff * 3u) & 0xFFu));
    }
    for (i = TEST_BASE_OFF + doff + bytes; i < TEST_BUF_BYTES; ++i) {
        CORD_TEST_CHECK(g_dst_raw[i] == 0xA5u);
    }
    /* 源缓冲不被改写 */
    for (i = 0u; i < bytes; ++i) {
        CORD_TEST_CHECK(src[i] == (uint8_t)((i * 37u + 11u + soff * 3u) & 0xFFu));
    }
    for (i = 0u; i < TEST_BASE_OFF + soff; ++i) {
        CORD_TEST_CHECK(g_src_raw[i] == 0x5Au);
    }
    for (i = TEST_BASE_OFF + soff + bytes; i < TEST_BUF_BYTES; ++i) {
        CORD_TEST_CHECK(g_src_raw[i] == 0x5Au);
    }
}

int main(void) {
    static const uint32_t sizes[] = {0u, 1u, 2u, 3u, 4u, 7u, 63u, 64u, 128u, 1027u};
    size_t si;
    uint32_t soff;
    uint32_t doff;
    uint32_t v32;
    uint64_t v64;

    for (si = 0u; si < sizeof(sizes) / sizeof(sizes[0]); ++si) {
        for (soff = 0u; soff < 4u; ++soff) {
            for (doff = 0u; doff < 4u; ++doff) {
                test_copy_one(sizes[si], soff, doff);
            }
        }
    }

    /* 三端屏障宏可正常调用，32/64 位 load/store 往返正确 */
    cord_barrier_local_load();
    cord_barrier_local_store();
    cord_barrier_local_full();
    cord_barrier_ic_load();
    cord_barrier_ic_store();
    cord_barrier_ic_full();
    cord_compiler_barrier();
    cord_cpu_relax();

    v32 = 0u;
    cord_store_u32(&v32, 0x12345678u);
    cord_barrier_local_store();
    cord_barrier_ic_load();
    CORD_TEST_CHECK(cord_load_u32(&v32) == 0x12345678u);

    v64 = 0ULL;
    cord_store_u64(&v64, 0x0123456789ABCDEFULL);
    cord_barrier_local_full();
    cord_barrier_ic_full();
    CORD_TEST_CHECK(cord_load_u64(&v64) == 0x0123456789ABCDEFULL);

    printf("test_copy32_barrier: PASS\n");
    return 0;
}
