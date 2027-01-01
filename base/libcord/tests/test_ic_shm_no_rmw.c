/**
 * @file test_ic_shm_no_rmw.c
 * @brief ic_shm 跨核共享区模拟：安全页与 SNAPSHOT_RING 无 RMW 读写、前 4096B 只读隔离与布局错配。
 */

#include "cord/barrier.h"
#include "cord/channel.h"
#include "cord/error.h"
#include "cord/safety.h"
#include "cord/service.h"
#include "cord/shm_layout.h"

#include <fcntl.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#ifndef CONFIG_CORD_IC_SHM
#define CONFIG_CORD_IC_SHM 0
#endif

#define CORD_TEST_CHECK(cond)                                                                 \
    do {                                                                                      \
        if (!(cond)) {                                                                        \
            fprintf(stderr, "CORD_TEST_CHECK FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            fflush(stderr);                                                                   \
            exit(1);                                                                          \
        }                                                                                     \
    } while (0)

#define IC_REGION_BYTES 0x6000u
#define IC_DIR_OFF 0x1000u
#define IC_SAFETY_OFF 0x2000u
#define IC_CHAN_OFF 0x3000u
#define IC_CHAN_SIZE 0x2000u
#define IC_SVC_OFF 0x5000u
#define IC_SVC_SIZE 0x1000u
#define IC_SVC_SCHEMA 0x13579BDF2468ACE0ULL
#define IC_SVC_NAME "cord/app/ic/svc"
#define IC_LAYOUT_HASH 0x1122334455667788ULL
#define IC_PAGE_LAYOUT 0x0A0B0C0D0E0F1011ULL
#define IC_CHAN_SCHEMA 0x5566778899AABBCCULL
#define IC_SAFETY_NAME "cord/app/ic/safety"
#define IC_CHAN_NAME "cord/app/ic/chan"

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

#if CONFIG_CORD_IC_SHM == 1

static CORD_ALIGNAS(4096) uint8_t ic_region[IC_REGION_BYTES];
static uint8_t saved_head[0x2000u];

static void ic_fill_name(char* dst, const char* src) {
    size_t n = strlen(src);
    memset(dst, 0, CORD_NAME_MAX_BYTES);
    CORD_TEST_CHECK(n < (size_t)CORD_NAME_MAX_BYTES);
    memcpy(dst, src, n + 1u);
}

static void ic_build_region(void) {
    cord_ic_dir_t* dir;
    cord_ic_dir_entry_t* ent;
    cord_safety_page_t* pg;
    cord_shm_hdr_t* hdr;

    memset(ic_region, 0, sizeof(ic_region));
    /* +0x0000..+0x003F 前置共享区头（模拟 cord-firmware ic_region_hdr 哨兵） */
    {
        uint32_t i;
        for (i = 0u; i < 16u; ++i) {
            ic_region[i] = (uint8_t)(0xC0u + (uint8_t)i);
        }
    }
    memset(&ic_region[64], 0xA5, 0x1000u - 64u);

    /* +0x1000 cord_ic_dir_t */
    dir = (cord_ic_dir_t*)(void*)(ic_region + IC_DIR_OFF);
    memset(dir, 0, sizeof(*dir));
    dir->magic = CORD_IC_DIR_MAGIC;
    dir->abi_version = CORD_ABI_VERSION;
    dir->entry_count = 2u;
    dir->region_total_bytes = IC_REGION_BYTES;
    dir->ic_layout_hash = IC_LAYOUT_HASH;
    dir->safety_page_offset_bytes = IC_SAFETY_OFF;
    dir->safety_page_bytes = CORD_SAFETY_PAGE_BYTES;
    ent = &dir->entries[0];
    ent->kind = CORD_CH_SNAPSHOT_RING;
    ent->offset_bytes = IC_CHAN_OFF;
    ent->size_bytes = IC_CHAN_SIZE;
    ent->flags = 0u;
    ent->schema_hash = IC_CHAN_SCHEMA;
    ic_fill_name(ent->name, IC_CHAN_NAME);
    ent = &dir->entries[1];
    ent->kind = CORD_CH_SVC_RING;
    ent->offset_bytes = IC_SVC_OFF;
    ent->size_bytes = IC_SVC_SIZE;
    ent->flags = 0u;
    ent->schema_hash = IC_SVC_SCHEMA;
    ic_fill_name(ent->name, IC_SVC_NAME);

    /* +0x2000 1024B 多域安全页 */
    pg = (cord_safety_page_t*)(void*)(ic_region + IC_SAFETY_OFF);
    memset(pg, 0, sizeof(*pg));
    pg->magic = CORD_SAFETY_MAGIC;
    pg->abi_version = CORD_ABI_VERSION;
    pg->page_size = CORD_SAFETY_PAGE_BYTES;
    pg->max_domains = CORD_SAFETY_MAX_DOMAINS;
    pg->active_domain_mask = 0x1u; /* 仅启用 Domain 0 */
    pg->global_critical_mask = 0x1u;
    pg->estop_only_mask = 0u;
    pg->incompat_flags = 0u;
    pg->layout_hash = IC_PAGE_LAYOUT;
    pg->ic_layout_hash = IC_LAYOUT_HASH;
    pg->shm_instance_id = 0x12345678u;
    pg->cl1_seqlock = 0u;
    pg->global_session_id = 1u;
    pg->state_revision = 0u;
    pg->superseded = 0u;
    {
        uint32_t d;
        for (d = 0u; d < CORD_SAFETY_MAX_DOMAINS; ++d) {
            pg->domains[d].domain_id = d;
        }
    }

    /* +0x3000 SNAPSHOT_RING 头：slot_stride=128, slot_count=1, ring_depth=16 */
    hdr = (cord_shm_hdr_t*)(void*)(ic_region + IC_CHAN_OFF);
    memset(hdr, 0, sizeof(*hdr));
    hdr->magic = CORD_SHM_MAGIC;
    hdr->abi_version = CORD_ABI_VERSION;
    hdr->hdr_size = CORD_SHM_HDR_BYTES;
    hdr->kind = CORD_CH_SNAPSHOT_RING;
    hdr->compat_flags = 0u;
    hdr->incompat_flags = CORD_INCOMPAT_F_IC_SHM;
    hdr->shm_instance_id = 0x0BADF00Du;
    hdr->max_readers = 0u;
    hdr->layout_hash = IC_PAGE_LAYOUT;
    hdr->schema_hash = IC_CHAN_SCHEMA;
    hdr->slot_stride_bytes = 128u;
    hdr->slot_count = 1u;
    hdr->ring_depth = 16u;
    hdr->data_offset_bytes = 192u;
    hdr->total_size_bytes = 192u + 16u * 192u; /* 3264 */
    hdr->lease_timeout_ms = 0u;
    ic_fill_name(hdr->name, IC_CHAN_NAME);
    hdr->write_seq = 0u;
    hdr->latest_idx = 0xFFFFFFFFu;
    hdr->wake_word = 0u;
    hdr->superseded = 0u;
    hdr->writer_pid = 0u;
    hdr->writer_heartbeat = 0u;
    hdr->writer_session_id = 1u;

    /* +0x5000 SVC_RING 头：max_payload=64 -> aligned=64, slot_total=256, total=2240 */
    {
        cord_shm_hdr_t* svc_hdr = (cord_shm_hdr_t*)(void*)(ic_region + IC_SVC_OFF);
        memset(svc_hdr, 0, sizeof(*svc_hdr));
        svc_hdr->magic = CORD_SHM_MAGIC;
        svc_hdr->abi_version = CORD_ABI_VERSION;
        svc_hdr->hdr_size = CORD_SHM_HDR_BYTES;
        svc_hdr->kind = CORD_CH_SVC_RING;
        svc_hdr->compat_flags = 0u;
        svc_hdr->incompat_flags = CORD_INCOMPAT_F_IC_SHM;
        svc_hdr->shm_instance_id = 0x0BEEF123u;
        svc_hdr->max_readers = 0u;
        svc_hdr->layout_hash = IC_PAGE_LAYOUT;
        svc_hdr->schema_hash = IC_SVC_SCHEMA;
        svc_hdr->slot_stride_bytes = 64u;
        svc_hdr->slot_count = CORD_SVC_SLOT_COUNT;
        svc_hdr->ring_depth = CORD_SVC_SLOT_COUNT;
        svc_hdr->data_offset_bytes = CORD_SHM_HDR_BYTES;
        svc_hdr->total_size_bytes = 192u + 8u * (128u + 2u * 64u); /* 2240 */
        svc_hdr->lease_timeout_ms = 0u;
        ic_fill_name(svc_hdr->name, IC_SVC_NAME);
        svc_hdr->write_seq = 0u;
        svc_hdr->latest_idx = 0xFFFFFFFFu;
        svc_hdr->wake_word = 0u;
        svc_hdr->superseded = 0u;
        svc_hdr->writer_pid = 0u;
        svc_hdr->writer_heartbeat = 0u;
        svc_hdr->writer_session_id = 1u;
    }

    /* 记录前 0x2000（前置 4096B 隔离区 + 4096B 跨核目录）基线用于只读隔离断言 */
    memcpy(saved_head, ic_region, sizeof(saved_head));
}

static void test_ic_region_unchanged(void) {
    /* 前 4096B（含 64B ic_region_hdr 哨兵）与目录 4096B 必须零改写 */
    CORD_TEST_CHECK(memcmp(ic_region, saved_head, 0x1000u) == 0);
    CORD_TEST_CHECK(memcmp(ic_region + IC_DIR_OFF, saved_head + IC_DIR_OFF, 0x1000u) == 0);
}

static void test_ic_safety(void) {
    cord_safety_t sw;
    cord_safety_t sr;
    cord_safety_opts_t so = CORD_SAFETY_OPTS_INIT;
    cord_safety_opts_t ro = CORD_SAFETY_OPTS_INIT;
    cord_domain_safety_t ds = CORD_DOMAIN_SAFETY_INIT;
    cord_safety_snapshot_t snap;
    int32_t rc;

    so.flags = CORD_SAFETY_F_IC_SHM | CORD_SAFETY_F_WRITER_DOMAIN;
    so.domain_id = 0u;
    so.active_domain_mask = 0x1u;
    so.global_critical_mask = 0x1u;
    so.estop_only_mask = 0u;
    so.layout_hash = IC_PAGE_LAYOUT;
    so.ic_layout_hash = IC_LAYOUT_HASH;
    so.ic_base_addr = (uint64_t)(uintptr_t)ic_region;
    so.ic_region_bytes = IC_REGION_BYTES;
    rc = cord_safety_open(&sw, IC_SAFETY_NAME, &so);
    CORD_TEST_CHECK(rc == CORD_OK);

    ds.domain_session_id = 7u;
    ds.active_epoch = 1u;
    ds.domain_fsm_state = CORD_FSM_RUN;
    ds.domain_flags = CORD_DOM_F_ONLINE;
    ds.fault_scope = CORD_FAULT_SCOPE_LOCAL;
    ds.fault_summary_bits = 0u;
    ds.heartbeat = 42u;
    ds.heartbeat_timeout_ms = 100u;
    ds.last_update_mono_ns = cord_now_mono_ns();
    ds.domain_revision = 3u;
    rc = cord_safety_write_domain(&sw, 0u, &ds);
    CORD_TEST_CHECK(rc == CORD_OK);

    ro.flags = CORD_SAFETY_F_IC_SHM;
    ro.layout_hash = IC_PAGE_LAYOUT;
    ro.ic_layout_hash = IC_LAYOUT_HASH;
    ro.ic_base_addr = (uint64_t)(uintptr_t)ic_region;
    ro.ic_region_bytes = IC_REGION_BYTES;
    rc = cord_safety_open(&sr, IC_SAFETY_NAME, &ro);
    CORD_TEST_CHECK(rc == CORD_OK);

    memset(&snap, 0, sizeof(snap));
    snap.struct_size = (uint32_t)sizeof(snap);
    rc = cord_safety_read(&sr, &snap);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK((snap.slot_valid_mask & 0x1u) != 0u);
    CORD_TEST_CHECK(snap.domains[0].domain_session_id == 7u);
    CORD_TEST_CHECK(snap.domains[0].domain_fsm_state == CORD_FSM_RUN);
    CORD_TEST_CHECK(snap.domains[0].domain_flags == CORD_DOM_F_ONLINE);
    CORD_TEST_CHECK(snap.domains[0].heartbeat == 42u);
    CORD_TEST_CHECK(snap.domains[0].domain_revision == 3u);

    cord_safety_close(&sr);
    cord_safety_close(&sw);

    /* 期望 ic_layout_hash 错配必须返 CORD_ERR_LAYOUT_MISMATCH */
    ro.ic_layout_hash = 0xDEADBEEFCAFEBABEULL;
    rc = cord_safety_open(&sr, IC_SAFETY_NAME, &ro);
    CORD_TEST_CHECK(rc == CORD_ERR_LAYOUT_MISMATCH);
}

static void test_ic_channel(void) {
    cord_chan_t cw;
    cord_chan_t cr;
    cord_chan_opts_t wo = CORD_CHAN_OPTS_INIT;
    cord_chan_opts_t ro = CORD_CHAN_OPTS_INIT;
    cord_frame_meta_t meta = CORD_FRAME_META_INIT;
    cord_frame_meta_t ometa;
    uint8_t data[128];
    uint8_t out[128];
    uint32_t i;
    int32_t rc;

    wo.flags = CORD_CHAN_F_IC_SHM | CORD_CHAN_F_OPEN_WRITER;
    wo.slot_stride_bytes = 128u;
    wo.slot_count = 1u;
    wo.ring_depth = 16u;
    wo.expected_schema_hash = IC_CHAN_SCHEMA;
    wo.layout_hash = IC_PAGE_LAYOUT;
    wo.ic_layout_hash = IC_LAYOUT_HASH;
    wo.ic_base_addr = (uint64_t)(uintptr_t)ic_region;
    wo.ic_region_bytes = IC_REGION_BYTES;
    rc = cord_chan_open(&cw, IC_CHAN_NAME, &wo);
    CORD_TEST_CHECK(rc == CORD_OK);

    for (i = 0u; i < sizeof(data); ++i) {
        data[i] = (uint8_t)(0x30u + i);
    }
    meta.frame_flags = 5u;
    meta.write_mono_ns = 123456789ULL;
    rc = cord_chan_write(&cw, data, (uint32_t)sizeof(data), &meta);
    CORD_TEST_CHECK(rc == CORD_OK);

    ro.flags = CORD_CHAN_F_IC_SHM;
    ro.slot_stride_bytes = 128u;
    ro.slot_count = 1u;
    ro.ring_depth = 16u;
    ro.expected_schema_hash = IC_CHAN_SCHEMA;
    ro.layout_hash = IC_PAGE_LAYOUT;
    ro.ic_layout_hash = IC_LAYOUT_HASH;
    ro.ic_base_addr = (uint64_t)(uintptr_t)ic_region;
    ro.ic_region_bytes = IC_REGION_BYTES;
    rc = cord_chan_open(&cr, IC_CHAN_NAME, &ro);
    CORD_TEST_CHECK(rc == CORD_OK);

    memset(out, 0, sizeof(out));
    memset(&ometa, 0, sizeof(ometa));
    rc = cord_chan_read_latest(&cr, out, (uint32_t)sizeof(out), &ometa);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(ometa.frame_seq == 1u);
    CORD_TEST_CHECK(ometa.payload_bytes == (uint32_t)sizeof(data));
    CORD_TEST_CHECK(ometa.frame_flags == 5u);
    CORD_TEST_CHECK(memcmp(out, data, sizeof(data)) == 0);

    cord_chan_close(&cr);
    cord_chan_close(&cw);
}

typedef struct ic_svc_client_s {
    cord_svc_t* c;
    uint8_t resp[32];
    uint32_t out_bytes;
    int32_t rc;
} ic_svc_client_t;

static void* ic_svc_client_thread(void* arg) {
    ic_svc_client_t* cl = (ic_svc_client_t*)arg;
    cl->out_bytes = 0u;
    cl->rc = cord_svc_call(cl->c, "ping", 4u, cl->resp, (uint32_t)sizeof(cl->resp), &cl->out_bytes, 1000u);
    return NULL;
}

static void test_ic_svc(void) {
    cord_svc_t srv;
    cord_svc_t cli;
    cord_svc_opts_t so = CORD_SVC_OPTS_INIT;
    cord_svc_token_t tok;
    uint8_t reqbuf[64];
    uint32_t rbytes = 0u;
    ic_svc_client_t cl;
    pthread_t th;
    int32_t rc;

    so.flags = CORD_SVC_F_IC_SHM;
    so.expected_schema_hash = IC_SVC_SCHEMA;
    so.layout_hash = IC_PAGE_LAYOUT;
    so.ic_layout_hash = IC_LAYOUT_HASH;
    so.ic_base_addr = (uint64_t)(uintptr_t)ic_region;
    so.ic_region_bytes = IC_REGION_BYTES;
    rc = cord_svc_open(&srv, IC_SVC_NAME, &so);
    CORD_TEST_CHECK(rc == CORD_OK);
    rc = cord_svc_open(&cli, IC_SVC_NAME, &so);
    CORD_TEST_CHECK(rc == CORD_OK);

    memset(&cl, 0, sizeof(cl));
    cl.c = &cli;
    CORD_TEST_CHECK(pthread_create(&th, NULL, ic_svc_client_thread, &cl) == 0);
    memset(&tok, 0, sizeof(tok));
    tok.struct_size = (uint32_t)sizeof(tok);
    rc = cord_svc_poll_req(&srv, &tok, reqbuf, (uint32_t)sizeof(reqbuf), &rbytes, 1000u);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(rbytes == 4u && memcmp(reqbuf, "ping", 4u) == 0);
    CORD_TEST_CHECK(tok.slot_idx >= 1u && tok.slot_idx <= 7u);
    rc = cord_svc_reply(&srv, &tok, CORD_OK, "pong", 4u);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(pthread_join(th, NULL) == 0);
    CORD_TEST_CHECK(cl.rc == CORD_OK);
    CORD_TEST_CHECK(cl.out_bytes == 4u && memcmp(cl.resp, "pong", 4u) == 0);

    cord_svc_close(&cli);
    cord_svc_close(&srv);
}

static void test_ic_regular_file_short_region(void) {
    char path[128];
    int fd;
    cord_safety_t sh;
    cord_safety_opts_t so = CORD_SAFETY_OPTS_INIT;
    int32_t rc;

    snprintf(path, sizeof(path), "/tmp/cord_test_ic_dev_%d", (int)getpid());
    (void)unlink(path);
    fd = open(path, O_RDWR | O_CREAT | O_TRUNC | O_CLOEXEC, 0600);
    CORD_TEST_CHECK(fd >= 0);
    CORD_TEST_CHECK(ftruncate(fd, 0x4000) == 0);
    (void)close(fd);
    CORD_TEST_CHECK(setenv("CORD_IC_SHM_DEV", path, 1) == 0);

    /* 普通文件 + ic_region_bytes=4096 (<0x2000) 必须立返 INVAL，绝不可短映射后读目录 SIGSEGV */
    so.flags = CORD_SAFETY_F_IC_SHM;
    so.ic_base_addr = 0ULL;
    so.ic_region_bytes = 4096u;
    rc = cord_safety_open(&sh, IC_SAFETY_NAME, &so);
    CORD_TEST_CHECK(rc == CORD_ERR_INVAL);

    (void)unsetenv("CORD_IC_SHM_DEV");
    (void)unlink(path);
}

static void test_ic_bad_region(void) {
    cord_safety_t sh;
    cord_safety_opts_t so = CORD_SAFETY_OPTS_INIT;
    int32_t rc;

    /* ic_base_addr 非零但 region 过小：必须显式 INVAL，不静默回退设备节点 */
    so.flags = CORD_SAFETY_F_IC_SHM;
    so.layout_hash = IC_PAGE_LAYOUT;
    so.ic_layout_hash = IC_LAYOUT_HASH;
    so.ic_base_addr = (uint64_t)(uintptr_t)ic_region;
    so.ic_region_bytes = 64u;
    rc = cord_safety_open(&sh, IC_SAFETY_NAME, &so);
    CORD_TEST_CHECK(rc == CORD_ERR_INVAL);
}

static void run_ic_enabled_tests(void) {
    ic_build_region();
    test_ic_safety();
    test_ic_channel();
    test_ic_svc();
    test_ic_bad_region();
    test_ic_regular_file_short_region();
    test_ic_region_unchanged();
    /* 模拟区前 64B 哨兵逐字节复核 */
    {
        uint32_t i;
        for (i = 0u; i < 16u; ++i) {
            CORD_TEST_CHECK(ic_region[i] == (uint8_t)(0xC0u + (uint8_t)i));
        }
    }
}

#else /* CONFIG_CORD_IC_SHM == 0 */

static void run_ic_disabled_tests(void) {
    cord_safety_t sh;
    cord_safety_opts_t so = CORD_SAFETY_OPTS_INIT;
    cord_chan_t ch;
    cord_chan_opts_t co = CORD_CHAN_OPTS_INIT;
    int32_t rc;

    so.flags = CORD_SAFETY_F_IC_SHM;
    so.ic_base_addr = 0x2000ULL;
    so.ic_region_bytes = 0x6000u;
    rc = cord_safety_open(&sh, IC_SAFETY_NAME, &so);
    CORD_TEST_CHECK(rc == CORD_ERR_UNSUPPORTED);

    co.flags = CORD_CHAN_F_IC_SHM;
    co.slot_stride_bytes = 128u;
    co.slot_count = 1u;
    co.ring_depth = 16u;
    co.ic_base_addr = 0x2000ULL;
    co.ic_region_bytes = 0x6000u;
    rc = cord_chan_open(&ch, IC_CHAN_NAME, &co);
    CORD_TEST_CHECK(rc == CORD_ERR_UNSUPPORTED);
}

#endif /* CONFIG_CORD_IC_SHM */

int main(void) {
    test_env_init("ic");
#if CONFIG_CORD_IC_SHM == 1
    run_ic_enabled_tests();
#else
    run_ic_disabled_tests();
#endif
    test_env_cleanup();
    printf("test_ic_shm_no_rmw: PASS\n");
    return 0;
}
