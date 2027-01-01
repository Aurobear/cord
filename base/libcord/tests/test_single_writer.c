/**
 * @file test_single_writer.c
 * @brief 单写者所有权、常驻通道接管与安全页分槽锁互斥/会话切换单测。
 */

#include "cord/channel.h"
#include "cord/safety.h"

#include <ftw.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define CORD_TEST_CHECK(cond)                                                       \
    do {                                                                            \
        if (!(cond)) {                                                              \
            fprintf(stderr, "CHECK FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            exit(1);                                                                \
        }                                                                           \
    } while (0)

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

static void test_normal_dual_writer(void) {
    static const char* const name = "cord/actuator/lower/cmd";
    cord_chan_opts_t opts = CORD_CHAN_OPTS_INIT;
    cord_chan_t h1;
    cord_chan_t h2;
    cord_chan_t h3;

    opts.slot_stride_bytes = 32u;
    opts.slot_count = 1u;
    opts.ring_depth = 4u;
    memset(&h1, 0, sizeof(h1));
    CORD_TEST_CHECK(cord_chan_create(&h1, name, &opts) == CORD_OK);
    memset(&h2, 0, sizeof(h2));
    CORD_TEST_CHECK(cord_chan_create(&h2, name, &opts) == CORD_ERR_BUSY);
    cord_chan_close(&h1);
    memset(&h3, 0, sizeof(h3));
    CORD_TEST_CHECK(cord_chan_create(&h3, name, &opts) == CORD_OK);
    cord_chan_close(&h3);
}

static void test_reader_owned_takeover(void) {
    static const char* const name = "cord/actuator/lower/state";
    cord_chan_opts_t copts = CORD_CHAN_OPTS_INIT;
    cord_chan_opts_t wopts = CORD_CHAN_OPTS_INIT;
    cord_chan_t hhost;
    cord_chan_t hw_a;
    cord_chan_t hw_b;
    cord_chan_t hw_b_busy;
    cord_chan_t hr;
    cord_frame_meta_t meta;
    uint32_t payload[8];
    uint32_t rx[8];

    copts.flags = CORD_CHAN_F_CREATE_READER_OWNED;
    copts.slot_stride_bytes = 32u;
    copts.slot_count = 1u;
    copts.ring_depth = 8u;
    memset(&hhost, 0, sizeof(hhost));
    CORD_TEST_CHECK(cord_chan_create(&hhost, name, &copts) == CORD_OK);

    wopts.flags = CORD_CHAN_F_OPEN_WRITER;
    memset(&hw_a, 0, sizeof(hw_a));
    CORD_TEST_CHECK(cord_chan_open(&hw_a, name, &wopts) == CORD_OK);
    memset(&hw_b_busy, 0, sizeof(hw_b_busy));
    CORD_TEST_CHECK(cord_chan_open(&hw_b_busy, name, &wopts) == CORD_ERR_BUSY);

    memset(&hr, 0, sizeof(hr));
    CORD_TEST_CHECK(cord_chan_open(&hr, name, NULL) == CORD_OK);

    payload[0] = 0xBEEF0001u;
    payload[1] = 0x11111111u;
    CORD_TEST_CHECK(cord_chan_write(&hw_a, payload, 32u, NULL) == CORD_OK);
    memset(&meta, 0, sizeof(meta));
    memset(rx, 0, sizeof(rx));
    CORD_TEST_CHECK(cord_chan_read_latest(&hr, rx, 32u, &meta) == CORD_OK);
    CORD_TEST_CHECK(meta.frame_seq == 1u);
    CORD_TEST_CHECK(meta.writer_session_id == 1u);
    CORD_TEST_CHECK(rx[0] == 0xBEEF0001u && rx[1] == 0x11111111u);
    /* 常驻宿主只读映射也可读到当前帧 */
    memset(&meta, 0, sizeof(meta));
    CORD_TEST_CHECK(cord_chan_read_latest(&hhost, rx, 32u, &meta) == CORD_OK);
    CORD_TEST_CHECK(meta.writer_session_id == 1u);

    cord_chan_close(&hw_a);
    memset(&hw_b, 0, sizeof(hw_b));
    CORD_TEST_CHECK(cord_chan_open(&hw_b, name, &wopts) == CORD_OK);
    payload[0] = 0xBEEF0002u;
    CORD_TEST_CHECK(cord_chan_write(&hw_b, payload, 32u, NULL) == CORD_OK);
    memset(&meta, 0, sizeof(meta));
    memset(rx, 0, sizeof(rx));
    CORD_TEST_CHECK(cord_chan_read_latest(&hr, rx, 32u, &meta) == CORD_OK);
    CORD_TEST_CHECK(meta.frame_seq == 2u);
    CORD_TEST_CHECK(meta.writer_session_id == 2u);
    CORD_TEST_CHECK(rx[0] == 0xBEEF0002u);

    cord_chan_close(&hw_b);
    cord_chan_close(&hr);
    cord_chan_close(&hhost);
}

static void test_safety_locks_and_sessions(void) {
    static const char* const name = "cord/sys/safety/state";
    cord_safety_opts_t gopts = CORD_SAFETY_OPTS_INIT;
    cord_safety_opts_t dopts = CORD_SAFETY_OPTS_INIT;
    cord_safety_opts_t popts = CORD_SAFETY_OPTS_INIT;
    cord_safety_t hg;
    cord_safety_t hg_bad;
    cord_safety_t hg_new;
    cord_safety_t hg_try;
    cord_safety_t hd0;
    cord_safety_t hd1;
    cord_safety_t hd0_busy;
    cord_safety_t hd2_bad;
    cord_safety_t hproxy;
    cord_safety_t hproxy_busy;
    cord_safety_t hr;
    cord_safety_t hr_new;
    cord_global_safety_t g = CORD_GLOBAL_SAFETY_INIT;
    cord_domain_safety_t d0 = CORD_DOMAIN_SAFETY_INIT;
    cord_domain_safety_t d1 = CORD_DOMAIN_SAFETY_INIT;
    cord_safety_snapshot_t snap;

    gopts.flags = CORD_SAFETY_F_WRITER_GLOBAL;
    gopts.active_domain_mask = 0x3u;
    gopts.global_critical_mask = 0x1u;
    gopts.estop_only_mask = 0u;
    memset(&hg, 0, sizeof(hg));
    CORD_TEST_CHECK(cord_safety_create(&hg, name, &gopts) == CORD_OK);
    memset(&hg_bad, 0, sizeof(hg_bad));
    CORD_TEST_CHECK(cord_safety_create(&hg_bad, name, &gopts) == CORD_ERR_BUSY);

    memset(&hr, 0, sizeof(hr));
    CORD_TEST_CHECK(cord_safety_open(&hr, name, NULL) == CORD_OK);

    dopts.flags = CORD_SAFETY_F_WRITER_DOMAIN;
    dopts.domain_id = 0u;
    memset(&hd0, 0, sizeof(hd0));
    CORD_TEST_CHECK(cord_safety_open(&hd0, name, &dopts) == CORD_OK);
    dopts.domain_id = 1u;
    memset(&hd1, 0, sizeof(hd1));
    CORD_TEST_CHECK(cord_safety_open(&hd1, name, &dopts) == CORD_OK);
    dopts.domain_id = 0u;
    memset(&hd0_busy, 0, sizeof(hd0_busy));
    CORD_TEST_CHECK(cord_safety_open(&hd0_busy, name, &dopts) == CORD_ERR_BUSY);
    dopts.domain_id = 2u;
    memset(&hd2_bad, 0, sizeof(hd2_bad));
    CORD_TEST_CHECK(cord_safety_open(&hd2_bad, name, &dopts) == CORD_ERR_INVAL);

    popts.flags = CORD_SAFETY_F_WRITER_PROXY;
    memset(&hproxy_busy, 0, sizeof(hproxy_busy));
    CORD_TEST_CHECK(cord_safety_open(&hproxy_busy, name, &popts) == CORD_ERR_BUSY);
    memset(&hg_bad, 0, sizeof(hg_bad));
    CORD_TEST_CHECK(cord_safety_open(&hg_bad, name, &gopts) == CORD_ERR_BUSY);

    g.global_session_id = 5u;
    d0.domain_session_id = 6u;
    d1.domain_session_id = 7u;
    CORD_TEST_CHECK(cord_safety_write_global(&hg, &g) == CORD_OK);
    CORD_TEST_CHECK(cord_safety_write_domain(&hg, 0u, &d0) == CORD_ERR_PERM);
    CORD_TEST_CHECK(cord_safety_write_global(&hd0, &g) == CORD_ERR_PERM);
    CORD_TEST_CHECK(cord_safety_write_domain(&hd0, 1u, &d1) == CORD_ERR_PERM);
    CORD_TEST_CHECK(cord_safety_write_domain(&hd0, 0u, &d0) == CORD_OK);
    CORD_TEST_CHECK(cord_safety_write_domain(&hd1, 1u, &d1) == CORD_OK);

    memset(&snap, 0, sizeof(snap));
    snap.struct_size = (uint32_t)sizeof(snap);
    CORD_TEST_CHECK(cord_safety_read(&hr, &snap) == CORD_OK);
    CORD_TEST_CHECK(snap.cl1_valid == 1u);
    CORD_TEST_CHECK(snap.slot_valid_mask == 0x3u);
    CORD_TEST_CHECK(snap.global.global_session_id == 5u);
    CORD_TEST_CHECK(snap.domains[0].domain_session_id == 6u);
    CORD_TEST_CHECK(snap.domains[1].domain_session_id == 7u);

    /* 关闭旧全局写者并由新写者重建：旧读/写句柄立返 SESSION_CHANGED */
    cord_safety_close(&hg);
    memset(&hg_new, 0, sizeof(hg_new));
    CORD_TEST_CHECK(cord_safety_create(&hg_new, name, &gopts) == CORD_OK);
    CORD_TEST_CHECK(cord_safety_read(&hr, &snap) == CORD_ERR_SESSION_CHANGED);
    CORD_TEST_CHECK(cord_safety_write_domain(&hd0, 0u, &d0) == CORD_ERR_SESSION_CHANGED);
    CORD_TEST_CHECK(cord_safety_write_domain(&hd1, 1u, &d1) == CORD_ERR_SESSION_CHANGED);

    cord_safety_close(&hd0);
    cord_safety_close(&hd1);
    cord_safety_close(&hr);
    cord_safety_close(&hg_new);

    /* 代理独占字节 0..12：可写全局与任意活跃域，其他写者全部互斥 */
    memset(&hproxy, 0, sizeof(hproxy));
    CORD_TEST_CHECK(cord_safety_open(&hproxy, name, &popts) == CORD_OK);
    memset(&hg_try, 0, sizeof(hg_try));
    CORD_TEST_CHECK(cord_safety_open(&hg_try, name, &gopts) == CORD_ERR_BUSY);
    dopts.domain_id = 0u;
    memset(&hd0_busy, 0, sizeof(hd0_busy));
    CORD_TEST_CHECK(cord_safety_open(&hd0_busy, name, &dopts) == CORD_ERR_BUSY);

    CORD_TEST_CHECK(cord_safety_write_global(&hproxy, &g) == CORD_OK);
    CORD_TEST_CHECK(cord_safety_write_domain(&hproxy, 0u, &d0) == CORD_OK);
    CORD_TEST_CHECK(cord_safety_write_domain(&hproxy, 1u, &d1) == CORD_OK);
    CORD_TEST_CHECK(cord_safety_write_domain(&hproxy, 2u, &d0) == CORD_ERR_INVAL);
    CORD_TEST_CHECK(cord_safety_write_domain(&hproxy, 12u, &d0) == CORD_ERR_INVAL);

    memset(&hr_new, 0, sizeof(hr_new));
    CORD_TEST_CHECK(cord_safety_open(&hr_new, name, NULL) == CORD_OK);
    memset(&snap, 0, sizeof(snap));
    snap.struct_size = (uint32_t)sizeof(snap);
    CORD_TEST_CHECK(cord_safety_read(&hr_new, &snap) == CORD_OK);
    CORD_TEST_CHECK(snap.cl1_valid == 1u);
    CORD_TEST_CHECK(snap.slot_valid_mask == 0x3u);
    CORD_TEST_CHECK(snap.global.global_session_id == 5u);
    CORD_TEST_CHECK(snap.domains[0].domain_session_id == 6u);
    CORD_TEST_CHECK(snap.domains[1].domain_session_id == 7u);

    cord_safety_close(&hr_new);
    cord_safety_close(&hproxy);
}

int main(void) {
    setup_runtime("single_writer");
    test_normal_dual_writer();
    test_reader_owned_takeover();
    test_safety_locks_and_sessions();
    cleanup_runtime();
    printf("test_single_writer: OK\n");
    return 0;
}
