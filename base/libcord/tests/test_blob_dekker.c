/**
 * @file test_blob_dekker.c
 * @brief BLOB_POOL 写读事务、非取模 acquire_next、跨线程 ABA、活跃租约与死读者回收单测。
 */

#include "cord/blob.h"

#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define CORD_TEST_CHECK(cond)                                                                 \
    do {                                                                                      \
        if (!(cond)) {                                                                        \
            fprintf(stderr, "CORD_TEST_CHECK FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            fflush(stderr);                                                                   \
            exit(1);                                                                          \
        }                                                                                     \
    } while (0)

static void sleep_ms(uint32_t ms) {
    struct timespec ts;
    ts.tv_sec = (time_t)(ms / 1000u);
    ts.tv_nsec = (long)((ms % 1000u) * 1000000u);
    (void)nanosleep(&ts, NULL);
}

static void test_env_init(const char* tag) {
    char dir[128];
    snprintf(dir, sizeof(dir), "/tmp/cord_test_%s_%d", tag, (int)getpid());
    setenv("CORD_RUNTIME_DIR", dir, 1);
    setenv("CORD_ALLOW_NON_TMPFS", "1", 1);
}

static void test_env_cleanup(void) {
    const char* dir = getenv("CORD_RUNTIME_DIR");
    char cmd[192];
    if (dir == NULL) {
        return;
    }
    snprintf(cmd, sizeof(cmd), "rm -rf '%s'", dir);
    int rc = system(cmd);
    (void)rc;
}

static void blob_write_frame(cord_blob_t* w, uint8_t tag, uint32_t len, uint32_t flags) {
    cord_blob_hdr_t* hdr = NULL;
    void* payload = NULL;
    uint32_t cap = 0u;
    uint8_t* p;
    uint32_t i;
    int32_t rc;

    rc = cord_blob_begin_write(w, len, &hdr, &payload, &cap);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(hdr != NULL);
    CORD_TEST_CHECK(payload != NULL);
    CORD_TEST_CHECK(cap >= len);
    p = (uint8_t*)payload;
    for (i = 0u; i < len; ++i) {
        p[i] = (uint8_t)(tag + i);
    }
    hdr->media_kind = tag;
    hdr->stamp_mono_ns = 1000ULL + (uint64_t)tag;
    rc = cord_blob_commit_write(w, len, flags);
    CORD_TEST_CHECK(rc == CORD_OK);
}

static void test_basic_scan(void) {
    cord_blob_opts_t wo = CORD_BLOB_OPTS_INIT;
    cord_blob_info_t info = CORD_BLOB_INFO_INIT;
    cord_blob_t w;
    cord_blob_t r;
    cord_blob_lease_t lease;
    cord_cursor_t cur;
    const cord_blob_hdr_t* vhdr = NULL;
    const void* vpay = NULL;
    uint32_t vbytes = 0u;
    uint8_t* pb;
    uint32_t i;
    int32_t rc;

    wo.slot_bytes = 4096u;
    wo.ring_depth = 4u;
    wo.max_readers = 4u;
    wo.lease_timeout_ms = 100u;
    rc = cord_blob_create(&w, "cord/app/blob/basic", &wo);
    CORD_TEST_CHECK(rc == CORD_OK);
    rc = cord_blob_get_info(&w, &info);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(info.ring_depth == 4u);
    CORD_TEST_CHECK(info.max_readers == 4u);
    CORD_TEST_CHECK(info.slot_bytes == 4096u);
    CORD_TEST_CHECK(strcmp(info.name, "cord/app/blob/basic") == 0);

    rc = cord_blob_open(&r, "cord/app/blob/basic", NULL);
    CORD_TEST_CHECK(rc == CORD_OK);

    /* 空池 acquire_latest 返 AGAIN */
    memset(&lease, 0, sizeof(lease));
    lease.struct_size = (uint32_t)sizeof(lease);
    rc = cord_blob_acquire_latest(&r, &lease);
    CORD_TEST_CHECK(rc == CORD_ERR_AGAIN);

    /* 写入 f1 并验证头/载荷 */
    blob_write_frame(&w, 1u, 24u, 0x55u);
    rc = cord_blob_acquire_latest(&r, &lease);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(lease.struct_size == (uint32_t)sizeof(lease));
    CORD_TEST_CHECK(lease.slot_idx == 0u);
    CORD_TEST_CHECK((lease.gen & 1u) == 0u);
    rc = cord_blob_view(&r, &lease, &vhdr, &vpay, &vbytes);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(vhdr != NULL && vpay != NULL);
    CORD_TEST_CHECK(vbytes == 24u);
    CORD_TEST_CHECK(vhdr->media_kind == 1u);
    CORD_TEST_CHECK(vhdr->frame_seq == 1u);
    CORD_TEST_CHECK(vhdr->flags == 0x55u);
    CORD_TEST_CHECK(vhdr->stamp_mono_ns == 1001ULL);
    pb = (uint8_t*)(uintptr_t)vpay;
    for (i = 0u; i < 24u; ++i) {
        CORD_TEST_CHECK(pb[i] == (uint8_t)(1u + i));
    }
    rc = cord_blob_release(&r, &lease);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(lease.struct_size == 0u);

    /* 写 f2..f4，验证非取模扫描 */
    blob_write_frame(&w, 2u, 24u, 0u);
    blob_write_frame(&w, 3u, 24u, 0u);
    blob_write_frame(&w, 4u, 24u, 0u);

    /* initialized==0 首拍取最新帧 f4 */
    memset(&cur, 0, sizeof(cur));
    {
        uint32_t missed = 0u;
        rc = cord_blob_acquire_next(&r, &cur, &lease, &missed);
        CORD_TEST_CHECK(rc == CORD_OK);
        CORD_TEST_CHECK(missed == 0u);
        CORD_TEST_CHECK(cur.initialized == 1u);
        CORD_TEST_CHECK(cur.last_seq == 4u);
        rc = cord_blob_view(&r, &lease, &vhdr, &vpay, &vbytes);
        CORD_TEST_CHECK(rc == CORD_OK && vhdr->frame_seq == 4u);
        rc = cord_blob_release(&r, &lease);
        CORD_TEST_CHECK(rc == CORD_OK);
    }
    /* 从 seq=1 起严格递增取 f2（slot 1）并保持钉住，让写者跳过该槽 */
    memset(&cur, 0, sizeof(cur));
    cur.last_seq = 1u;
    cur.initialized = 1u;
    {
        uint32_t missed = 0u;
        rc = cord_blob_acquire_next(&r, &cur, &lease, &missed);
        CORD_TEST_CHECK(rc == CORD_OK);
        CORD_TEST_CHECK(missed == 0u);
        CORD_TEST_CHECK(cur.last_seq == 2u);
        CORD_TEST_CHECK(lease.slot_idx == 1u);
    }
    /* 写 f5 -> 回收 s0(f1)；写 f6 -> 回收 s2(f3)，s1(f2) 被钉住保持 */
    blob_write_frame(&w, 5u, 24u, 0u);
    blob_write_frame(&w, 6u, 24u, 0u);
    vhdr = NULL;
    rc = cord_blob_view(&r, &lease, &vhdr, &vpay, &vbytes);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(vhdr->frame_seq == 2u);
    CORD_TEST_CHECK(vhdr->media_kind == 2u);
    rc = cord_blob_release(&r, &lease);
    CORD_TEST_CHECK(rc == CORD_OK);

    /* 槽内容：s0=f5, s1=f2(钉住), s2=f6, s3=f4；从 seq=2 起应按 seq 最小值选 s3(f4) 而非槽序 */
    {
        cord_cursor_t c3;
        uint32_t missed = 0u;
        memset(&c3, 0, sizeof(c3));
        c3.last_seq = 2u;
        c3.initialized = 1u;
        rc = cord_blob_acquire_next(&r, &c3, &lease, &missed);
        CORD_TEST_CHECK(rc == CORD_OK);
        CORD_TEST_CHECK(c3.last_seq == 4u);
        CORD_TEST_CHECK(missed == 1u); /* 缺 seq3（已被 f6 覆盖回收） */
        rc = cord_blob_view(&r, &lease, &vhdr, &vpay, &vbytes);
        CORD_TEST_CHECK(rc == CORD_OK && vhdr->frame_seq == 4u);
        rc = cord_blob_release(&r, &lease);
        CORD_TEST_CHECK(rc == CORD_OK);
    }
    {
        cord_cursor_t c3;
        uint32_t missed = 0u;
        memset(&c3, 0, sizeof(c3));
        c3.last_seq = 4u;
        c3.initialized = 1u;
        rc = cord_blob_acquire_next(&r, &c3, &lease, &missed);
        CORD_TEST_CHECK(rc == CORD_OK);
        CORD_TEST_CHECK(c3.last_seq == 5u);
        CORD_TEST_CHECK(lease.slot_idx == 0u);
        CORD_TEST_CHECK(missed == 0u);
        rc = cord_blob_release(&r, &lease);
        CORD_TEST_CHECK(rc == CORD_OK);
        c3.last_seq = 5u;
        missed = 0u;
        rc = cord_blob_acquire_next(&r, &c3, &lease, &missed);
        CORD_TEST_CHECK(rc == CORD_OK);
        CORD_TEST_CHECK(c3.last_seq == 6u);
        CORD_TEST_CHECK(lease.slot_idx == 2u);
        rc = cord_blob_release(&r, &lease);
        CORD_TEST_CHECK(rc == CORD_OK);
        c3.last_seq = 6u;
        rc = cord_blob_acquire_next(&r, &c3, &lease, &missed);
        CORD_TEST_CHECK(rc == CORD_ERR_AGAIN);
    }

    /* abort_write 与范围/重入校验 */
    {
        cord_blob_hdr_t* bh = NULL;
        void* bp = NULL;
        uint32_t bcap = 0u;
        rc = cord_blob_abort_write(&w);
        CORD_TEST_CHECK(rc == CORD_ERR_INVAL);
        rc = cord_blob_begin_write(&w, 16u, &bh, &bp, &bcap);
        CORD_TEST_CHECK(rc == CORD_OK);
        rc = cord_blob_begin_write(&w, 16u, &bh, &bp, &bcap);
        CORD_TEST_CHECK(rc == CORD_ERR_BUSY);
        rc = cord_blob_commit_write(&w, bcap + 1u, 0u);
        CORD_TEST_CHECK(rc == CORD_ERR_RANGE);
        rc = cord_blob_abort_write(&w);
        CORD_TEST_CHECK(rc == CORD_OK);
        rc = cord_blob_begin_write(&w, 4096u - 128u + 1u, &bh, &bp, &bcap);
        CORD_TEST_CHECK(rc == CORD_ERR_RANGE);
        rc = cord_blob_begin_write(&w, 16u, &bh, &bp, &bcap);
        CORD_TEST_CHECK(rc == CORD_OK);
        rc = cord_blob_abort_write(&w);
        CORD_TEST_CHECK(rc == CORD_OK);
    }
    /* 连续写入超过环深度验证无槽泄漏 */
    for (i = 0u; i < 10u; ++i) {
        blob_write_frame(&w, (uint8_t)(20u + i), 16u, 0u);
    }
    rc = cord_blob_wait(&w, 0u, 5u);
    CORD_TEST_CHECK(rc == CORD_ERR_UNSUPPORTED); /* 未启 HAS_FUTEX */

    rc = cord_blob_close(&r);
    CORD_TEST_CHECK(rc == CORD_OK);
    rc = cord_blob_close(&w);
    CORD_TEST_CHECK(rc == CORD_OK);
}

static void test_active_leases(void) {
    cord_blob_opts_t wo = CORD_BLOB_OPTS_INIT;
    cord_blob_t w;
    cord_blob_t r;
    cord_blob_lease_t lease;
    int32_t rc;

    wo.slot_bytes = 4096u;
    wo.ring_depth = 2u;
    wo.max_readers = 2u;
    wo.lease_timeout_ms = 100u;
    rc = cord_blob_create(&w, "cord/app/blob/lease", &wo);
    CORD_TEST_CHECK(rc == CORD_OK);
    rc = cord_blob_open(&r, "cord/app/blob/lease", NULL);
    CORD_TEST_CHECK(rc == CORD_OK);
    blob_write_frame(&w, 7u, 16u, 0u);
    rc = cord_blob_acquire_latest(&r, &lease);
    CORD_TEST_CHECK(rc == CORD_OK);
    rc = cord_blob_close(&r);
    CORD_TEST_CHECK(rc == CORD_ERR_ACTIVE_LEASES);
    rc = cord_blob_release(&r, &lease);
    CORD_TEST_CHECK(rc == CORD_OK);
    rc = cord_blob_close(&r);
    CORD_TEST_CHECK(rc == CORD_OK);
    rc = cord_blob_close(&w);
    CORD_TEST_CHECK(rc == CORD_OK);
}

static void test_live_lease_protection(void) {
    cord_blob_opts_t wo = CORD_BLOB_OPTS_INIT;
    cord_blob_t w;
    cord_blob_t r;
    cord_blob_lease_t lease;
    cord_blob_lease_t lease_new;
    const cord_blob_hdr_t* vhdr = NULL;
    const void* vpay = NULL;
    uint32_t vbytes = 0u;
    cord_blob_hdr_t* bh = NULL;
    void* bp = NULL;
    uint32_t bcap = 0u;
    const uint8_t* pb;
    uint32_t i;
    int32_t rc;

    wo.slot_bytes = 4096u;
    wo.ring_depth = 2u;
    wo.max_readers = 4u;
    wo.lease_timeout_ms = 100u;
    rc = cord_blob_create(&w, "cord/app/blob/livelease", &wo);
    CORD_TEST_CHECK(rc == CORD_OK);
    rc = cord_blob_open(&r, "cord/app/blob/livelease", NULL);
    CORD_TEST_CHECK(rc == CORD_OK);

    /* f1 -> s0，活读者钉住 s0 */
    blob_write_frame(&w, 1u, 32u, 0u);
    rc = cord_blob_acquire_latest(&r, &lease);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(lease.slot_idx == 0u);
    /* f2 -> s1（FREE 优先）：此时唯一的非最新槽 s0 被活读者钉住 */
    blob_write_frame(&w, 2u, 32u, 0u);

    /* 即使等待超过 lease_timeout_ms，活租约也绝不被强拆 */
    sleep_ms(150u);
    rc = cord_blob_begin_write(&w, 16u, &bh, &bp, &bcap);
    CORD_TEST_CHECK(rc == CORD_ERR_POOL_EXHAUSTED);
    rc = cord_blob_begin_write(&w, 16u, &bh, &bp, &bcap);
    CORD_TEST_CHECK(rc == CORD_ERR_POOL_EXHAUSTED);

    /* 活读者所持租约的载荷与帧头必须 100% 完好未变（零撕裂） */
    vhdr = NULL;
    vpay = NULL;
    vbytes = 0u;
    rc = cord_blob_view(&r, &lease, &vhdr, &vpay, &vbytes);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(vbytes == 32u);
    CORD_TEST_CHECK(vhdr->frame_seq == 1u);
    CORD_TEST_CHECK(vhdr->media_kind == 1u);
    pb = (const uint8_t*)vpay;
    for (i = 0u; i < 32u; ++i) {
        CORD_TEST_CHECK(pb[i] == (uint8_t)(1u + i));
    }

    /* 释放租约后写者立刻恢复可回收 */
    rc = cord_blob_release(&r, &lease);
    CORD_TEST_CHECK(rc == CORD_OK);
    blob_write_frame(&w, 3u, 32u, 0u);

    rc = cord_blob_acquire_latest(&r, &lease_new);
    CORD_TEST_CHECK(rc == CORD_OK);
    rc = cord_blob_view(&r, &lease_new, &vhdr, &vpay, &vbytes);
    CORD_TEST_CHECK(rc == CORD_OK && vhdr->frame_seq == 3u);
    rc = cord_blob_release(&r, &lease_new);
    CORD_TEST_CHECK(rc == CORD_OK);

    rc = cord_blob_close(&r);
    CORD_TEST_CHECK(rc == CORD_OK);
    rc = cord_blob_close(&w);
    CORD_TEST_CHECK(rc == CORD_OK);
}

static void test_dead_reader_sigkill(void) {
    cord_blob_opts_t wo = CORD_BLOB_OPTS_INIT;
    cord_blob_t w;
    int pfd[2];
    pid_t pid;
    char ch = 0;
    ssize_t nread;
    int status = 0;
    int32_t rc;
    cord_blob_hdr_t* bh = NULL;
    void* bp = NULL;
    uint32_t bcap = 0u;

    wo.slot_bytes = 4096u;
    wo.ring_depth = 2u;
    wo.max_readers = 4u;
    wo.lease_timeout_ms = 0u; /* 禁超时，仅靠 F_OFD_GETLK 判死 */
    rc = cord_blob_create(&w, "cord/app/blob/kill", &wo);
    CORD_TEST_CHECK(rc == CORD_OK);
    blob_write_frame(&w, 1u, 16u, 0u); /* f1 -> s0 */

    CORD_TEST_CHECK(pipe(pfd) == 0);
    pid = fork();
    CORD_TEST_CHECK(pid >= 0);
    if (pid == 0) {
        cord_blob_t rh;
        cord_blob_lease_t lease;
        nread = 0;
        (void)close(pfd[0]);
        if (cord_blob_open(&rh, "cord/app/blob/kill", NULL) != CORD_OK) {
            _exit(2);
        }
        if (cord_blob_acquire_latest(&rh, &lease) != CORD_OK) {
            _exit(3);
        }
        if (write(pfd[1], "R", 1) != 1) {
            _exit(4);
        }
        for (;;) {
            pause();
        }
    }
    (void)close(pfd[1]);
    do {
        nread = read(pfd[0], &ch, 1);
    } while (nread < 0);
    (void)close(pfd[0]);
    CORD_TEST_CHECK(nread == 1 && ch == 'R');

    CORD_TEST_CHECK(kill(pid, SIGKILL) == 0);
    CORD_TEST_CHECK(waitpid(pid, &status, 0) == pid);
    CORD_TEST_CHECK(WIFSIGNALED(status));

    /* f2 -> s1（FREE）；f3 必须立即回收死读者钉住的 s0（无需等待超时） */
    blob_write_frame(&w, 2u, 16u, 0u);
    rc = cord_blob_begin_write(&w, 16u, &bh, &bp, &bcap);
    CORD_TEST_CHECK(rc == CORD_OK);
    rc = cord_blob_commit_write(&w, 16u, 0u);
    CORD_TEST_CHECK(rc == CORD_OK);

    rc = cord_blob_close(&w);
    CORD_TEST_CHECK(rc == CORD_OK);
}

static void test_max_readers_and_opts(void) {
    cord_blob_opts_t wo = CORD_BLOB_OPTS_INIT;
    cord_blob_opts_t oo = CORD_BLOB_OPTS_INIT;
    cord_blob_t w;
    cord_blob_t r1;
    cord_blob_t r2;
    cord_blob_lease_t lease;
    cord_cursor_t cur;
    int32_t rc;

    wo.slot_bytes = 4096u;
    wo.ring_depth = 2u;
    wo.max_readers = 1u;
    wo.lease_timeout_ms = 100u;
    rc = cord_blob_create(&w, "cord/app/blob/maxr", &wo);
    CORD_TEST_CHECK(rc == CORD_OK);
    rc = cord_blob_open(&r1, "cord/app/blob/maxr", NULL);
    CORD_TEST_CHECK(rc == CORD_OK);
    /* 第 2 读者槽已满：按 ABI 返 BUSY */
    rc = cord_blob_open(&r2, "cord/app/blob/maxr", NULL);
    CORD_TEST_CHECK(rc == CORD_ERR_BUSY);

    /* 写句柄不霸占读者槽：无读者槽调用读取 API 返 PERM */
    blob_write_frame(&w, 9u, 16u, 0u);
    memset(&lease, 0, sizeof(lease));
    lease.struct_size = (uint32_t)sizeof(lease);
    rc = cord_blob_acquire_latest(&w, &lease);
    CORD_TEST_CHECK(rc == CORD_ERR_PERM);
    memset(&cur, 0, sizeof(cur));
    rc = cord_blob_acquire_next(&w, &cur, &lease, NULL);
    CORD_TEST_CHECK(rc == CORD_ERR_PERM);

    /* 唯一读者工作正常 */
    rc = cord_blob_acquire_latest(&r1, &lease);
    CORD_TEST_CHECK(rc == CORD_OK);
    rc = cord_blob_release(&r1, &lease);
    CORD_TEST_CHECK(rc == CORD_OK);
    rc = cord_blob_close(&r1);
    CORD_TEST_CHECK(rc == CORD_OK);
    rc = cord_blob_close(&w);
    CORD_TEST_CHECK(rc == CORD_OK);

    /* 小 struct_size 返 INVAL（不得越界读调用方栈） */
    wo.struct_size = 24u;
    rc = cord_blob_create(&w, "cord/app/blob/small", &wo);
    CORD_TEST_CHECK(rc == CORD_ERR_INVAL);
    oo.struct_size = 24u;
    rc = cord_blob_open(&r1, "cord/app/blob/maxr", &oo);
    CORD_TEST_CHECK(rc == CORD_ERR_INVAL);
}


/* ---------- 真实多线程并发压测：1 写 + 2 读零撕裂、零 LEASE_EVICTED ---------- */

#define STRESS_FRAMES 2000u
#define STRESS_PAYLOAD_BYTES 512u
#define STRESS_READERS 2

typedef struct blob_stress_ctx_s {
    cord_blob_t* writer;
    cord_blob_t* readers[STRESS_READERS];
    atomic_int start;
    atomic_int writer_done;
    atomic_int writer_err;
    atomic_int reader_err;
    atomic_int reader_ok;
    uint32_t frames;
} blob_stress_ctx_t;

static void stress_fill_payload(uint8_t* p, uint32_t len, uint32_t seq) {
    uint32_t i;
    for (i = 0u; i < len; ++i) {
        p[i] = (uint8_t)(((seq * 131u) + (i * 17u) + 0x5Au) & 0xFFu);
    }
}

static int stress_verify_payload(const uint8_t* p, uint32_t len, uint32_t seq) {
    uint32_t i;
    for (i = 0u; i < len; ++i) {
        if (p[i] != (uint8_t)(((seq * 131u) + (i * 17u) + 0x5Au) & 0xFFu)) {
            return 0;
        }
    }
    return 1;
}

static void* blob_stress_writer_thread(void* arg) {
    blob_stress_ctx_t* ctx = (blob_stress_ctx_t*)arg;
    uint32_t seq;
    while (atomic_load(&ctx->start) == 0) {
        (void)sched_yield();
    }
    for (seq = 1u; seq <= ctx->frames; ++seq) {
        cord_blob_hdr_t* hdr = NULL;
        void* payload = NULL;
        uint32_t cap = 0u;
        uint32_t retries = 0u;
        int32_t rc;
        for (;;) {
            rc = cord_blob_begin_write(ctx->writer, STRESS_PAYLOAD_BYTES, &hdr, &payload, &cap);
            if (rc == CORD_OK) {
                break;
            }
            if (rc == CORD_ERR_POOL_EXHAUSTED && retries < 100000u) {
                retries++;
                (void)sched_yield();
                continue;
            }
            atomic_store(&ctx->writer_err, 1);
            atomic_store(&ctx->writer_done, 1);
            return NULL;
        }
        if (hdr == NULL || payload == NULL || cap < STRESS_PAYLOAD_BYTES) {
            atomic_store(&ctx->writer_err, 1);
            atomic_store(&ctx->writer_done, 1);
            return NULL;
        }
        hdr->media_kind = 0x5Au;
        hdr->stamp_mono_ns = (uint64_t)seq;
        hdr->flags = 0u;
        stress_fill_payload((uint8_t*)payload, STRESS_PAYLOAD_BYTES, seq);
        rc = cord_blob_commit_write(ctx->writer, STRESS_PAYLOAD_BYTES, 0u);
        if (rc != CORD_OK) {
            atomic_store(&ctx->writer_err, 1);
            break;
        }
    }
    atomic_store(&ctx->writer_done, 1);
    return NULL;
}

typedef struct blob_stress_reader_arg_s {
    blob_stress_ctx_t* ctx;
    cord_blob_t* handle;
} blob_stress_reader_arg_t;

static void* blob_stress_reader_main(void* arg) {
    blob_stress_reader_arg_t* ra = (blob_stress_reader_arg_t*)arg;
    blob_stress_ctx_t* ctx = ra->ctx;
    int saw_ok = 0;
    while (atomic_load(&ctx->start) == 0) {
        (void)sched_yield();
    }
    for (;;) {
        cord_blob_lease_t lease;
        const cord_blob_hdr_t* vhdr = NULL;
        const void* vpay = NULL;
        uint32_t vbytes = 0u;
        int32_t rc;
        uint32_t tag;

        if (atomic_load(&ctx->writer_err) != 0) {
            break;
        }
        memset(&lease, 0, sizeof(lease));
        lease.struct_size = (uint32_t)sizeof(lease);
        rc = cord_blob_acquire_latest(ra->handle, &lease);
        if (rc == CORD_ERR_AGAIN) {
            if (atomic_load(&ctx->writer_done) != 0 && saw_ok != 0) {
                break;
            }
            (void)sched_yield();
            continue;
        }
        if (rc != CORD_OK) {
            atomic_store(&ctx->reader_err, 10);
            break;
        }
        rc = cord_blob_view(ra->handle, &lease, &vhdr, &vpay, &vbytes);
        if (rc != CORD_OK) {
            if (cord_blob_release(ra->handle, &lease) != CORD_OK) {
                atomic_store(&ctx->reader_err, 14);
            } else {
                atomic_store(&ctx->reader_err, 11);
            }
            break;
        }
        tag = (uint32_t)vhdr->stamp_mono_ns;
        if (vhdr == NULL || vpay == NULL || tag == 0u || vbytes != STRESS_PAYLOAD_BYTES ||
            vhdr->payload_bytes != STRESS_PAYLOAD_BYTES || vhdr->media_kind != 0x5Au ||
            stress_verify_payload((const uint8_t*)vpay, vbytes, tag) == 0) {
            if (cord_blob_release(ra->handle, &lease) != CORD_OK) {
                atomic_store(&ctx->reader_err, 15);
            } else {
                atomic_store(&ctx->reader_err, 12);
            }
            break;
        }
        rc = cord_blob_release(ra->handle, &lease);
        if (rc != CORD_OK) {
            atomic_store(&ctx->reader_err, 13);
            break;
        }
        saw_ok = 1;
        (void)atomic_fetch_add(&ctx->reader_ok, 1);
        if (atomic_load(&ctx->writer_done) != 0) {
            break;
        }
    }
    return NULL;
}

static void test_multithreaded_dekker_stress(void) {
    cord_blob_opts_t wo = CORD_BLOB_OPTS_INIT;
    cord_blob_t writer;
    cord_blob_t readers[STRESS_READERS];
    blob_stress_ctx_t ctx;
    blob_stress_reader_arg_t rargs[STRESS_READERS];
    pthread_t wth;
    pthread_t rth[STRESS_READERS];
    int i;
    int32_t rc;

    memset(&ctx, 0, sizeof(ctx));
    ctx.frames = STRESS_FRAMES;
    atomic_store(&ctx.start, 0);
    atomic_store(&ctx.writer_done, 0);
    atomic_store(&ctx.writer_err, 0);
    atomic_store(&ctx.reader_err, 0);
    atomic_store(&ctx.reader_ok, 0);

    wo.slot_bytes = 4096u;
    wo.ring_depth = 16u;
    wo.max_readers = 4u;
    wo.lease_timeout_ms = 100u;
    rc = cord_blob_create(&writer, "cord/app/blob/stress", &wo);
    CORD_TEST_CHECK(rc == CORD_OK);
    ctx.writer = &writer;
    for (i = 0; i < STRESS_READERS; ++i) {
        rc = cord_blob_open(&readers[i], "cord/app/blob/stress", NULL);
        CORD_TEST_CHECK(rc == CORD_OK);
        ctx.readers[i] = &readers[i];
        rargs[i].ctx = &ctx;
        rargs[i].handle = &readers[i];
        CORD_TEST_CHECK(pthread_create(&rth[i], NULL, blob_stress_reader_main, &rargs[i]) == 0);
    }
    CORD_TEST_CHECK(pthread_create(&wth, NULL, blob_stress_writer_thread, &ctx) == 0);
    atomic_store(&ctx.start, 1);
    CORD_TEST_CHECK(pthread_join(wth, NULL) == 0);
    for (i = 0; i < STRESS_READERS; ++i) {
        CORD_TEST_CHECK(pthread_join(rth[i], NULL) == 0);
    }
    CORD_TEST_CHECK(atomic_load(&ctx.writer_err) == 0);
    CORD_TEST_CHECK(atomic_load(&ctx.reader_err) == 0);
    CORD_TEST_CHECK(atomic_load(&ctx.reader_ok) > 0);
    for (i = 0; i < STRESS_READERS; ++i) {
        rc = cord_blob_close(&readers[i]);
        CORD_TEST_CHECK(rc == CORD_OK);
    }
    rc = cord_blob_close(&writer);
    CORD_TEST_CHECK(rc == CORD_OK);
}

int main(void) {
    test_env_init("blob");
    test_basic_scan();
    test_active_leases();
    test_live_lease_protection();
    test_multithreaded_dekker_stress();
    test_dead_reader_sigkill();
    test_max_readers_and_opts();
    test_env_cleanup();
    printf("test_blob_dekker: PASS\n");
    return 0;
}
