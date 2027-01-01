/**
 * @file test_snapshot_tear.c
 * @brief SNAPSHOT_RING 并发撕裂、单调性、套圈掉帧统计与 futex wait 单测。
 */

#include "cord/channel.h"

#include <ftw.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define CORD_TEST_CHECK(cond)                                                       \
    do {                                                                            \
        if (!(cond)) {                                                              \
            fprintf(stderr, "CHECK FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            exit(1);                                                                \
        }                                                                           \
    } while (0)

#define TEAR_PAYLOAD_WORDS 16u
#define TEAR_PAYLOAD_BYTES 64u
#define TEAR_RING_DEPTH 16u
#define TEAR_FRAMES 60000

#define TEST_PATH_MAX_BYTES 256u

static char g_runtime_dir[TEST_PATH_MAX_BYTES];

static void setup_runtime(const char* tag) {
    int n = snprintf(g_runtime_dir, sizeof(g_runtime_dir), "/tmp/cord_test_%s_%ld", tag, (long)getpid());
    CORD_TEST_CHECK(n > 0 && (size_t)n < sizeof(g_runtime_dir));
    CORD_TEST_CHECK(setenv("CORD_RUNTIME_DIR", g_runtime_dir, 1) == 0);
    CORD_TEST_CHECK(setenv("CORD_ALLOW_NON_TMPFS", "1", 1) == 0);
}

static int cleanup_cb(const char* fpath, const struct stat* sb, int typeflag, struct FTW* ftwbuf) {
    (void)sb;
    (void)typeflag;
    (void)ftwbuf;
    (void)remove(fpath);
    return 0;
}

static void cleanup_runtime(void) {
    if (g_runtime_dir[0] != '\0') {
        (void)nftw(g_runtime_dir, cleanup_cb, 16, FTW_DEPTH | FTW_PHYS);
        g_runtime_dir[0] = '\0';
    }
}

static uint32_t pattern_word(uint32_t frame_seq, uint32_t word_idx) {
    return (0xA5A50000u ^ frame_seq) + (word_idx * 0x00010001u);
}

static void fill_pattern(uint32_t* buf, uint32_t frame_seq) {
    uint32_t i;
    for (i = 0u; i < TEAR_PAYLOAD_WORDS; ++i) {
        buf[i] = pattern_word(frame_seq, i);
    }
}

static int check_pattern(const uint32_t* buf, uint32_t frame_seq) {
    uint32_t i;
    for (i = 0u; i < TEAR_PAYLOAD_WORDS; ++i) {
        if (buf[i] != pattern_word(frame_seq, i)) {
            return 0;
        }
    }
    return 1;
}

typedef struct tear_ctx_s {
    cord_chan_t* writer_handle;
    cord_chan_t* latest_handle;
    cord_chan_t* next_handle;
    int total_frames;
    atomic_int writer_done;
    atomic_int writer_err;
    atomic_int reader_err;
    atomic_int latest_ok;
    atomic_int next_ok;
    atomic_int next_busy;
    uint32_t last_latest_seq;
    uint32_t last_next_seq;
} tear_ctx_t;

static void* writer_thread(void* arg) {
    tear_ctx_t* ctx = (tear_ctx_t*)arg;
    uint32_t payload[TEAR_PAYLOAD_WORDS];
    cord_frame_meta_t meta = CORD_FRAME_META_INIT;
    int i;

    meta.write_mono_ns = 0u;
    meta.frame_flags = 0x5u;
    for (i = 1; i <= ctx->total_frames; ++i) {
        int32_t rc;
        fill_pattern(payload, (uint32_t)i);
        rc = cord_chan_write(ctx->writer_handle, payload, TEAR_PAYLOAD_BYTES, &meta);
        if (rc != CORD_OK) {
            atomic_store(&ctx->writer_err, 1);
            break;
        }
        if ((i & 0xFF) == 0) {
            (void)sched_yield();
        }
    }
    atomic_store(&ctx->writer_done, 1);
    return NULL;
}

static void* latest_thread(void* arg) {
    tear_ctx_t* ctx = (tear_ctx_t*)arg;
    uint32_t payload[TEAR_PAYLOAD_WORDS];
    uint32_t prev_seq = 0u;

    for (;;) {
        cord_frame_meta_t meta;
        int32_t rc;
        memset(&meta, 0, sizeof(meta));
        rc = cord_chan_read_latest(ctx->latest_handle, payload, TEAR_PAYLOAD_BYTES, &meta);
        if (rc == CORD_OK) {
            if (meta.payload_bytes != TEAR_PAYLOAD_BYTES || meta.frame_seq == 0u ||
                check_pattern(payload, meta.frame_seq) == 0) {
                atomic_store(&ctx->reader_err, 1);
                break;
            }
            if (meta.frame_seq < prev_seq) {
                atomic_store(&ctx->reader_err, 2);
                break;
            }
            prev_seq = meta.frame_seq;
            (void)atomic_fetch_add(&ctx->latest_ok, 1);
        } else if (rc == CORD_ERR_AGAIN) {
            /* 尚未写出首帧 */
            (void)sched_yield();
        } else if (rc != CORD_ERR_BUSY) {
            atomic_store(&ctx->reader_err, 3);
            break;
        }
        if (atomic_load(&ctx->writer_err) != 0) {
            break;
        }
        if (atomic_load(&ctx->writer_done) != 0 && prev_seq == (uint32_t)ctx->total_frames) {
            break;
        }
    }
    ctx->last_latest_seq = prev_seq;
    return NULL;
}

static void* next_thread(void* arg) {
    tear_ctx_t* ctx = (tear_ctx_t*)arg;
    uint32_t payload[TEAR_PAYLOAD_WORDS];
    cord_cursor_t cur = CORD_CURSOR_INIT;
    uint32_t prev_seq = 0u;
    int have_prev = 0;

    for (;;) {
        cord_frame_meta_t meta;
        uint32_t missed = 0u;
        int32_t rc;
        memset(&meta, 0, sizeof(meta));
        rc = cord_chan_read_next(ctx->next_handle, &cur, payload, TEAR_PAYLOAD_BYTES, &meta, &missed);
        if (rc == CORD_OK) {
            if (meta.payload_bytes != TEAR_PAYLOAD_BYTES || meta.frame_seq == 0u ||
                check_pattern(payload, meta.frame_seq) == 0) {
                atomic_store(&ctx->reader_err, 4);
                break;
            }
            if (have_prev != 0) {
                if (meta.frame_seq <= prev_seq) {
                    atomic_store(&ctx->reader_err, 5);
                    break;
                }
                if (missed != (meta.frame_seq - prev_seq - 1u)) {
                    atomic_store(&ctx->reader_err, 6);
                    break;
                }
            } else if (missed != 0u) {
                atomic_store(&ctx->reader_err, 7);
                break;
            }
            prev_seq = meta.frame_seq;
            have_prev = 1;
            (void)atomic_fetch_add(&ctx->next_ok, 1);
            if (atomic_load(&ctx->writer_err) != 0) {
                break;
            }
            continue;
        }
        if (atomic_load(&ctx->writer_err) != 0) {
            break;
        }
        if (rc == CORD_ERR_AGAIN) {
            if (atomic_load(&ctx->writer_done) != 0) {
                break;
            }
            (void)sched_yield();
            continue;
        }
        if (rc == CORD_ERR_BUSY) {
            (void)atomic_fetch_add(&ctx->next_busy, 1);
            if (atomic_load(&ctx->next_busy) > 200000) {
                atomic_store(&ctx->reader_err, 8);
                break;
            }
            (void)sched_yield();
            continue;
        }
        atomic_store(&ctx->reader_err, 9);
        break;
    }
    ctx->last_next_seq = prev_seq;
    return NULL;
}

typedef struct wait_ctx_s {
    cord_chan_t* handle;
    uint32_t last_seq;
    uint32_t timeout_ms;
    atomic_int ready;
    int32_t rc;
} wait_ctx_t;

static void* wait_thread(void* arg) {
    wait_ctx_t* wctx = (wait_ctx_t*)arg;
    atomic_store(&wctx->ready, 1);
    wctx->rc = cord_chan_wait(wctx->handle, wctx->last_seq, wctx->timeout_ms);
    return NULL;
}

static void test_concurrent_tear(void) {
    static const char* const name = "cord/actuator/lower/state";
    cord_chan_opts_t opts = CORD_CHAN_OPTS_INIT;
    cord_chan_t hw;
    cord_chan_t hr_latest;
    cord_chan_t hr_next;
    tear_ctx_t ctx;
    pthread_t th_writer;
    pthread_t th_latest;
    pthread_t th_next;

    opts.flags = CORD_CHAN_F_HAS_FUTEX;
    opts.slot_stride_bytes = TEAR_PAYLOAD_BYTES;
    opts.slot_count = 1u;
    opts.ring_depth = TEAR_RING_DEPTH;
    memset(&hw, 0, sizeof(hw));
    CORD_TEST_CHECK(cord_chan_create(&hw, name, &opts) == CORD_OK);
    memset(&hr_latest, 0, sizeof(hr_latest));
    CORD_TEST_CHECK(cord_chan_open(&hr_latest, name, NULL) == CORD_OK);
    memset(&hr_next, 0, sizeof(hr_next));
    CORD_TEST_CHECK(cord_chan_open(&hr_next, name, NULL) == CORD_OK);

    memset(&ctx, 0, sizeof(ctx));
    ctx.writer_handle = &hw;
    ctx.latest_handle = &hr_latest;
    ctx.next_handle = &hr_next;
    ctx.total_frames = TEAR_FRAMES;
    atomic_init(&ctx.writer_done, 0);
    atomic_init(&ctx.writer_err, 0);
    atomic_init(&ctx.reader_err, 0);
    atomic_init(&ctx.latest_ok, 0);
    atomic_init(&ctx.next_ok, 0);
    atomic_init(&ctx.next_busy, 0);

    CORD_TEST_CHECK(pthread_create(&th_latest, NULL, latest_thread, &ctx) == 0);
    CORD_TEST_CHECK(pthread_create(&th_next, NULL, next_thread, &ctx) == 0);
    CORD_TEST_CHECK(pthread_create(&th_writer, NULL, writer_thread, &ctx) == 0);
    CORD_TEST_CHECK(pthread_join(th_writer, NULL) == 0);
    CORD_TEST_CHECK(pthread_join(th_latest, NULL) == 0);
    CORD_TEST_CHECK(pthread_join(th_next, NULL) == 0);

    CORD_TEST_CHECK(atomic_load(&ctx.writer_err) == 0);
    CORD_TEST_CHECK(atomic_load(&ctx.reader_err) == 0);
    CORD_TEST_CHECK(atomic_load(&ctx.latest_ok) > 0);
    CORD_TEST_CHECK(atomic_load(&ctx.next_ok) > 0);
    CORD_TEST_CHECK(ctx.last_latest_seq == (uint32_t)TEAR_FRAMES);
    CORD_TEST_CHECK(ctx.last_next_seq == (uint32_t)TEAR_FRAMES);

    cord_chan_close(&hr_next);
    cord_chan_close(&hr_latest);
    cord_chan_close(&hw);
}

static void test_rt_wait_unsupported(void) {
    static const char* const name = "cord/sensor/imu/rt";
    cord_chan_opts_t opts = CORD_CHAN_OPTS_INIT;
    cord_chan_t hrt;

    opts.flags = CORD_CHAN_F_RT_NO_SYSCALL;
    opts.slot_stride_bytes = 32u;
    opts.slot_count = 1u;
    opts.ring_depth = 4u;
    memset(&hrt, 0, sizeof(hrt));
    CORD_TEST_CHECK(cord_chan_create(&hrt, name, &opts) == CORD_OK);
    CORD_TEST_CHECK(cord_chan_wait(&hrt, 0u, 10u) == CORD_ERR_UNSUPPORTED);
    cord_chan_close(&hrt);
}

static void test_wait_session_changed(void) {
    static const char* const name = "cord/sensor/imu/wake2";
    cord_chan_opts_t opts = CORD_CHAN_OPTS_INIT;
    cord_chan_t hw;
    cord_chan_t hw_new;
    cord_chan_t hr;
    wait_ctx_t wctx;
    pthread_t th_wait;

    opts.flags = CORD_CHAN_F_HAS_FUTEX;
    opts.slot_stride_bytes = 32u;
    opts.slot_count = 1u;
    opts.ring_depth = 4u;
    memset(&hw, 0, sizeof(hw));
    CORD_TEST_CHECK(cord_chan_create(&hw, name, &opts) == CORD_OK);
    memset(&hr, 0, sizeof(hr));
    CORD_TEST_CHECK(cord_chan_open(&hr, name, NULL) == CORD_OK);

    memset(&wctx, 0, sizeof(wctx));
    wctx.handle = &hr;
    wctx.last_seq = 0u;
    wctx.timeout_ms = 1000u;
    atomic_init(&wctx.ready, 0);
    CORD_TEST_CHECK(pthread_create(&th_wait, NULL, wait_thread, &wctx) == 0);
    while (atomic_load(&wctx.ready) == 0) {
        (void)sched_yield();
    }
    {
        struct timespec ts;
        ts.tv_sec = 0;
        ts.tv_nsec = 20000000L;
        (void)nanosleep(&ts, NULL);
    }
    /* 释放旧写锁后由新写者重建同名通道：旧页 superseded + 唤醒旧等待者 */
    cord_chan_close(&hw);
    memset(&hw_new, 0, sizeof(hw_new));
    CORD_TEST_CHECK(cord_chan_create(&hw_new, name, &opts) == CORD_OK);
    CORD_TEST_CHECK(pthread_join(th_wait, NULL) == 0);
    CORD_TEST_CHECK(wctx.rc == CORD_ERR_SESSION_CHANGED);
    {
        uint32_t buf[8];
        cord_frame_meta_t meta;
        CORD_TEST_CHECK(cord_chan_read_latest(&hr, buf, 32u, &meta) == CORD_ERR_SESSION_CHANGED);
    }
    cord_chan_close(&hr);
    cord_chan_close(&hw_new);
}

static void test_futex_wait_ok(void) {
    static const char* const name = "cord/sensor/imu/wait";
    cord_chan_opts_t opts = CORD_CHAN_OPTS_INIT;
    cord_chan_t hw;
    cord_chan_t hr;
    wait_ctx_t wctx;
    pthread_t th_wait;
    uint32_t payload[8];
    int i;
    int32_t rc;

    for (i = 0; i < 8; ++i) {
        payload[i] = (uint32_t)i + 1u;
    }
    opts.flags = CORD_CHAN_F_HAS_FUTEX;
    opts.slot_stride_bytes = 32u;
    opts.slot_count = 1u;
    opts.ring_depth = 4u;
    memset(&hw, 0, sizeof(hw));
    CORD_TEST_CHECK(cord_chan_create(&hw, name, &opts) == CORD_OK);
    memset(&hr, 0, sizeof(hr));
    CORD_TEST_CHECK(cord_chan_open(&hr, name, NULL) == CORD_OK);

    memset(&wctx, 0, sizeof(wctx));
    wctx.handle = &hr;
    wctx.last_seq = 0u;
    wctx.timeout_ms = 1000u;
    atomic_init(&wctx.ready, 0);
    CORD_TEST_CHECK(pthread_create(&th_wait, NULL, wait_thread, &wctx) == 0);
    while (atomic_load(&wctx.ready) == 0) {
        (void)sched_yield();
    }
    {
        struct timespec ts;
        ts.tv_sec = 0;
        ts.tv_nsec = 20000000L;
        (void)nanosleep(&ts, NULL);
    }
    rc = cord_chan_write(&hw, payload, 32u, NULL);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(pthread_join(th_wait, NULL) == 0);
    CORD_TEST_CHECK(wctx.rc == CORD_OK);

    /* 已推进序号应立即返回 OK，无新帧则超时 */
    CORD_TEST_CHECK(cord_chan_wait(&hr, 0u, 10u) == CORD_OK);
    CORD_TEST_CHECK(cord_chan_wait(&hr, 1u, 20u) == CORD_ERR_TIMEOUT);

    cord_chan_close(&hr);
    cord_chan_close(&hw);
}

int main(void) {
    setup_runtime("snapshot_tear");
    test_concurrent_tear();
    test_rt_wait_unsupported();
    test_futex_wait_ok();
    test_wait_session_changed();
    cleanup_runtime();
    printf("test_snapshot_tear: OK\n");
    return 0;
}
