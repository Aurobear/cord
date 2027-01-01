/**
 * @file test_abi_layout.c
 * @brief libcord ABI 布局、基础校验与安全页逐槽行为单测。
 */

#include "cord/cord.h"

#include <fcntl.h>
#include <ftw.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#define CORD_TEST_CHECK(cond)                                                       \
    do {                                                                            \
        if (!(cond)) {                                                              \
            fprintf(stderr, "CHECK FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            exit(1);                                                                \
        }                                                                           \
    } while (0)

/* 全部公开结构体尺寸与对齐编译期闭锁 */
CORD_STATIC_ASSERT(sizeof(cord_shm_hdr_t) == 192u, "cord_shm_hdr_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_shm_hdr_t) == 8u, "cord_shm_hdr_t align");
CORD_STATIC_ASSERT(sizeof(cord_domain_slot_t) == 64u, "cord_domain_slot_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_domain_slot_t) == 8u, "cord_domain_slot_t align");
CORD_STATIC_ASSERT(sizeof(cord_safety_page_t) == 1024u, "cord_safety_page_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_safety_page_t) == 8u, "cord_safety_page_t align");
CORD_STATIC_ASSERT(sizeof(cord_snap_slot_hdr_t) == 64u, "cord_snap_slot_hdr_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_snap_slot_hdr_t) == 8u, "cord_snap_slot_hdr_t align");
CORD_STATIC_ASSERT(sizeof(cord_blob_slot_meta_t) == 64u, "cord_blob_slot_meta_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_blob_slot_meta_t) == 8u, "cord_blob_slot_meta_t align");
CORD_STATIC_ASSERT(sizeof(cord_blob_reader_row_t) == 320u, "cord_blob_reader_row_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_blob_reader_row_t) == 8u, "cord_blob_reader_row_t align");
CORD_STATIC_ASSERT(sizeof(cord_svc_slot_hdr_t) == 128u, "cord_svc_slot_hdr_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_svc_slot_hdr_t) == 4u, "cord_svc_slot_hdr_t align");
CORD_STATIC_ASSERT(sizeof(cord_ic_dir_entry_t) == 128u, "cord_ic_dir_entry_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_ic_dir_entry_t) == 8u, "cord_ic_dir_entry_t align");
CORD_STATIC_ASSERT(sizeof(cord_ic_dir_t) == 4096u, "cord_ic_dir_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_ic_dir_t) == 8u, "cord_ic_dir_t align");

CORD_STATIC_ASSERT(sizeof(cord_safety_t) == 256u, "cord_safety_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_safety_t) == 8u, "cord_safety_t align");
CORD_STATIC_ASSERT(sizeof(cord_safety_opts_t) == 64u, "cord_safety_opts_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_safety_opts_t) == 8u, "cord_safety_opts_t align");
CORD_STATIC_ASSERT(sizeof(cord_safety_info_t) == 64u, "cord_safety_info_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_safety_info_t) == 8u, "cord_safety_info_t align");
CORD_STATIC_ASSERT(sizeof(cord_global_safety_t) == 64u, "cord_global_safety_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_global_safety_t) == 8u, "cord_global_safety_t align");
CORD_STATIC_ASSERT(sizeof(cord_domain_safety_t) == 64u, "cord_domain_safety_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_domain_safety_t) == 8u, "cord_domain_safety_t align");
CORD_STATIC_ASSERT(sizeof(cord_safety_snapshot_t) == 896u, "cord_safety_snapshot_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_safety_snapshot_t) == 8u, "cord_safety_snapshot_t align");

CORD_STATIC_ASSERT(sizeof(cord_chan_t) == 256u, "cord_chan_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_chan_t) == 8u, "cord_chan_t align");
CORD_STATIC_ASSERT(sizeof(cord_cursor_t) == 32u, "cord_cursor_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_cursor_t) == 4u, "cord_cursor_t align");
CORD_STATIC_ASSERT(sizeof(cord_frame_meta_t) == 64u, "cord_frame_meta_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_frame_meta_t) == 8u, "cord_frame_meta_t align");
CORD_STATIC_ASSERT(sizeof(cord_chan_opts_t) == 64u, "cord_chan_opts_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_chan_opts_t) == 8u, "cord_chan_opts_t align");
CORD_STATIC_ASSERT(sizeof(cord_chan_info_t) == 128u, "cord_chan_info_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_chan_info_t) == 8u, "cord_chan_info_t align");

CORD_STATIC_ASSERT(sizeof(cord_blob_t) == 1024u, "cord_blob_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_blob_t) == 16u, "cord_blob_t align");
CORD_STATIC_ASSERT(sizeof(cord_blob_lease_t) == 64u, "cord_blob_lease_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_blob_lease_t) == 4u, "cord_blob_lease_t align");
CORD_STATIC_ASSERT(sizeof(cord_blob_opts_t) == 64u, "cord_blob_opts_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_blob_opts_t) == 8u, "cord_blob_opts_t align");
CORD_STATIC_ASSERT(sizeof(cord_blob_info_t) == 128u, "cord_blob_info_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_blob_info_t) == 8u, "cord_blob_info_t align");

CORD_STATIC_ASSERT(sizeof(cord_svc_t) == 256u, "cord_svc_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_svc_t) == 8u, "cord_svc_t align");
CORD_STATIC_ASSERT(sizeof(cord_svc_token_t) == 32u, "cord_svc_token_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_svc_token_t) == 4u, "cord_svc_token_t align");
CORD_STATIC_ASSERT(sizeof(cord_svc_opts_t) == 64u, "cord_svc_opts_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_svc_opts_t) == 8u, "cord_svc_opts_t align");
CORD_STATIC_ASSERT(sizeof(cord_svc_info_t) == 128u, "cord_svc_info_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_svc_info_t) == 8u, "cord_svc_info_t align");

CORD_STATIC_ASSERT(sizeof(cord_joint_state_t) == 128u, "cord_joint_state_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_joint_state_t) == 8u, "cord_joint_state_t align");
CORD_STATIC_ASSERT(sizeof(cord_joint_cmd_t) == 128u, "cord_joint_cmd_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_joint_cmd_t) == 8u, "cord_joint_cmd_t align");
CORD_STATIC_ASSERT(sizeof(cord_imu_t) == 128u, "cord_imu_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_imu_t) == 8u, "cord_imu_t align");
CORD_STATIC_ASSERT(sizeof(cord_ft_sensor_t) == 128u, "cord_ft_sensor_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_ft_sensor_t) == 8u, "cord_ft_sensor_t align");
CORD_STATIC_ASSERT(sizeof(cord_hand_state_t) == 256u, "cord_hand_state_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_hand_state_t) == 8u, "cord_hand_state_t align");
CORD_STATIC_ASSERT(sizeof(cord_hand_cmd_t) == 256u, "cord_hand_cmd_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_hand_cmd_t) == 8u, "cord_hand_cmd_t align");
CORD_STATIC_ASSERT(sizeof(cord_power_state_t) == 256u, "cord_power_state_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_power_state_t) == 8u, "cord_power_state_t align");
CORD_STATIC_ASSERT(sizeof(cord_battery_state_t) == 128u, "cord_battery_state_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_battery_state_t) == 8u, "cord_battery_state_t align");
CORD_STATIC_ASSERT(sizeof(cord_io_bank_t) == 128u, "cord_io_bank_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_io_bank_t) == 8u, "cord_io_bank_t align");
CORD_STATIC_ASSERT(sizeof(cord_twist_cmd_t) == 128u, "cord_twist_cmd_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_twist_cmd_t) == 8u, "cord_twist_cmd_t align");
CORD_STATIC_ASSERT(sizeof(cord_action_chunk_hdr_t) == 128u, "cord_action_chunk_hdr_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_action_chunk_hdr_t) == 8u, "cord_action_chunk_hdr_t align");
CORD_STATIC_ASSERT(sizeof(cord_blob_hdr_t) == 128u, "cord_blob_hdr_t size");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_blob_hdr_t) == 8u, "cord_blob_hdr_t align");

typedef struct ext_opts_s {
    cord_chan_opts_t base;
    uint32_t tail;
    uint32_t _pad;
} ext_opts_t;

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

static void test_version_and_errors(void) {
    static const int32_t codes[] = {
        CORD_OK,
        CORD_ERR_INVAL,
        CORD_ERR_NOMEM,
        CORD_ERR_NOENT,
        CORD_ERR_PERM,
        CORD_ERR_IO,
        CORD_ERR_UNSUPPORTED,
        CORD_ERR_RANGE,
        CORD_ERR_BUSY,
        CORD_ERR_AGAIN,
        CORD_ERR_TIMEOUT,
        CORD_ERR_SESSION_CHANGED,
        CORD_ERR_POOL_EXHAUSTED,
        CORD_ERR_LEASE_EVICTED,
        CORD_ERR_PEER_DEAD,
        CORD_ERR_ACTIVE_LEASES,
        CORD_ERR_ABI_MISMATCH,
        CORD_ERR_INCOMPAT_FLAGS,
        CORD_ERR_LAYOUT_MISMATCH,
        CORD_ERR_SCHEMA_MISMATCH,
        CORD_ERR_CORRUPT,
    };
    size_t i;
    CORD_TEST_CHECK(cord_abi_version() == CORD_ABI_VERSION);
    CORD_TEST_CHECK(cord_now_mono_ns() != 0u);
    for (i = 0u; i < (sizeof(codes) / sizeof(codes[0])); ++i) {
        CORD_TEST_CHECK(cord_err_str(codes[i]) != NULL);
    }
    CORD_TEST_CHECK(strcmp(cord_err_str(-999999), "CORD_ERR_UNKNOWN") == 0);
}

static void test_opts_and_names(void) {
    ext_opts_t ext;
    cord_chan_t hc;
    cord_chan_opts_t copts = CORD_CHAN_OPTS_INIT;
    static const char* const valid_names[] = {
        "cord/sys/safety/state",       "cord/actuator/lower/state", "cord/sensor/imu_0/raw",
        "cord/periph/io_bank_1/state", "cord/motion/arm0/cmd",      "cord/app/planner/out",
    };
    static const char* const invalid_names[] = {
        NULL,
        "",
        "cord",
        "cord/sys/safety",
        "cord/sys/safety/state/extra",
        "cord/foo/inst/ep",
        "cord/sys/0bad/ep",
        "cord/sys/Bad/ep",
        "cord/sys/inst/Bad",
        "cord/sys/inst/ep-name",
        "cord/sys/inst/ep.name",
        "cord/sys/inst/",
        "cord/actuator/abcdefghijklmnopqrst/abcdefghijklmnop",
        "cord/sys/abcdefghijklmnopqrstu/e",
        "cord/sys/a/abcdefghijklmnopq",
        "notcord/sys/inst/ep",
    };
    size_t i;

    memset(&ext, 0, sizeof(ext));
    ext.base.struct_size = (uint32_t)sizeof(ext);
    ext.base.slot_stride_bytes = 64u;
    ext.base.slot_count = 1u;
    ext.base.ring_depth = 4u;
    ext.tail = 0u;
    memset(&hc, 0, sizeof(hc));
    CORD_TEST_CHECK(cord_chan_create(&hc, "cord/app/ext_ok/data", NULL) == CORD_ERR_INVAL);
    CORD_TEST_CHECK(cord_chan_create(&hc, "cord/app/ext_ok/data", &ext.base) == CORD_OK);
    cord_chan_close(&hc);
    ext.base.flags = (1u << 30);
    CORD_TEST_CHECK(cord_chan_create(&hc, "cord/app/ext_flag/data", &ext.base) == CORD_ERR_INVAL);
    ext.base.flags = 0u;
    ext.tail = 1u;
    CORD_TEST_CHECK(cord_chan_create(&hc, "cord/app/ext_tail/data", &ext.base) == CORD_ERR_UNSUPPORTED);
    ext.tail = 0u;
    ext.base.struct_size = 4u;
    CORD_TEST_CHECK(cord_chan_create(&hc, "cord/app/ext_small/data", &ext.base) == CORD_ERR_INVAL);
    /* 畸形超大 struct_size 必须立返 INVAL，绝不越栈扫描 */
    ext.base.struct_size = 0x100000u;
    memset(&hc, 0, sizeof(hc));
    CORD_TEST_CHECK(cord_chan_create(&hc, "cord/app/ext_huge/data", &ext.base) == CORD_ERR_INVAL);
    ext.base.struct_size = (uint32_t)sizeof(ext);

    copts.slot_stride_bytes = 64u;
    copts.slot_count = 1u;
    copts.ring_depth = 4u;
    for (i = 0u; i < (sizeof(valid_names) / sizeof(valid_names[0])); ++i) {
        if (strcmp(valid_names[i], "cord/sys/safety/state") == 0) {
            continue;
        }
        memset(&hc, 0, sizeof(hc));
        CORD_TEST_CHECK(cord_chan_create(&hc, valid_names[i], &copts) == CORD_OK);
        cord_chan_close(&hc);
    }
    for (i = 0u; i < (sizeof(invalid_names) / sizeof(invalid_names[0])); ++i) {
        memset(&hc, 0, sizeof(hc));
        CORD_TEST_CHECK(cord_chan_create(&hc, invalid_names[i], &copts) == CORD_ERR_INVAL);
    }
}

static void test_safety_page(void) {
    static const char* const page_name = "cord/sys/safety/state";
    cord_safety_opts_t gopts = CORD_SAFETY_OPTS_INIT;
    cord_safety_opts_t dopts = CORD_SAFETY_OPTS_INIT;
    cord_safety_opts_t badopts;
    cord_safety_t hg;
    cord_safety_t hd0;
    cord_safety_t hr;
    cord_safety_t hg2;
    cord_safety_t hr2;
    cord_safety_t bad;
    cord_global_safety_t g = CORD_GLOBAL_SAFETY_INIT;
    cord_global_safety_t g2 = CORD_GLOBAL_SAFETY_INIT;
    cord_domain_safety_t d = CORD_DOMAIN_SAFETY_INIT;
    cord_safety_info_t info = CORD_SAFETY_INFO_INIT;
    cord_safety_snapshot_t snap;
    char shm_path[TEST_PATH_MAX_BYTES];
    int fd;
    void* map;
    cord_safety_page_t* pg;

    gopts.flags = CORD_SAFETY_F_WRITER_GLOBAL;
    gopts.active_domain_mask = 0x3u;
    gopts.global_critical_mask = 0x1u;
    gopts.estop_only_mask = 0x2u;
    gopts.layout_hash = 0x1122334455667788ull;
    gopts.ic_layout_hash = 0x99aabbccddeeff00ull;

    memset(&hg, 0, sizeof(hg));
    CORD_TEST_CHECK(cord_safety_create(&hg, page_name, &gopts) == CORD_OK);

    memset(&bad, 0, sizeof(bad));
    badopts = gopts;
    badopts.global_critical_mask = 0x8u;
    CORD_TEST_CHECK(cord_safety_create(&bad, page_name, &badopts) == CORD_ERR_INVAL);
    badopts = gopts;
    badopts.estop_only_mask = 0x1u;
    CORD_TEST_CHECK(cord_safety_create(&bad, page_name, &badopts) == CORD_ERR_INVAL);
    badopts = gopts;
    badopts.active_domain_mask = 0x10000u;
    CORD_TEST_CHECK(cord_safety_create(&bad, page_name, &badopts) == CORD_ERR_INVAL);
    badopts = gopts;
    badopts.flags = CORD_SAFETY_F_IC_SHM;
    CORD_TEST_CHECK(cord_safety_create(&bad, page_name, &badopts) == CORD_ERR_INVAL);
    badopts = gopts;
    badopts.struct_size = 8u;
    CORD_TEST_CHECK(cord_safety_create(&bad, page_name, &badopts) == CORD_ERR_INVAL);

    /* 同名第二全局写者必须失败 */
    CORD_TEST_CHECK(cord_safety_create(&bad, page_name, &gopts) == CORD_ERR_BUSY);

    memset(&hr, 0, sizeof(hr));
    CORD_TEST_CHECK(cord_safety_open(&hr, page_name, NULL) == CORD_OK);

    dopts.flags = CORD_SAFETY_F_WRITER_DOMAIN;
    dopts.domain_id = 0u;
    memset(&hd0, 0, sizeof(hd0));
    CORD_TEST_CHECK(cord_safety_open(&hd0, page_name, &dopts) == CORD_OK);

    g.global_session_id = 7u;
    g.state_revision = 3u;
    g.proxy_rx_mono_ns = 0x123456789abcdef0ull;
    CORD_TEST_CHECK(cord_safety_write_global(&hg, &g) == CORD_OK);
    CORD_TEST_CHECK(cord_safety_write_domain(&hg, 0u, &d) == CORD_ERR_PERM);
    CORD_TEST_CHECK(cord_safety_write_global(&hd0, &g) == CORD_ERR_PERM);

    d.domain_session_id = 55u;
    d.active_epoch = 2u;
    d.domain_fsm_state = CORD_FSM_RUN;
    d.domain_flags = CORD_DOM_F_ONLINE;
    d.heartbeat = 77u;
    d.heartbeat_timeout_ms = 500u;
    d.last_update_mono_ns = 123456789ull;
    d.domain_revision = 9u;
    CORD_TEST_CHECK(cord_safety_write_domain(&hd0, 0u, &d) == CORD_OK);

    memset(&info, 0, sizeof(info));
    info.struct_size = (uint32_t)sizeof(info);
    CORD_TEST_CHECK(cord_safety_get_info(&hr, &info) == CORD_OK);
    CORD_TEST_CHECK(info.abi_version == CORD_ABI_VERSION);
    CORD_TEST_CHECK(info.max_domains == CORD_SAFETY_MAX_DOMAINS);
    CORD_TEST_CHECK(info.active_domain_mask == 0x3u);
    CORD_TEST_CHECK(info.global_critical_mask == 0x1u);
    CORD_TEST_CHECK(info.estop_only_mask == 0x2u);
    CORD_TEST_CHECK(info.layout_hash == gopts.layout_hash);
    CORD_TEST_CHECK(info.ic_layout_hash == gopts.ic_layout_hash);
    CORD_TEST_CHECK(info.shm_instance_id != 0u);

    memset(&snap, 0, sizeof(snap));
    snap.struct_size = (uint32_t)sizeof(snap);
    CORD_TEST_CHECK(cord_safety_read(&hr, &snap) == CORD_OK);
    CORD_TEST_CHECK(snap.cl1_valid == 1u);
    CORD_TEST_CHECK(snap.slot_valid_mask == 0x3u);
    CORD_TEST_CHECK(snap.slot_busy_mask == 0u);
    CORD_TEST_CHECK(snap.global.global_session_id == 7u);
    CORD_TEST_CHECK(snap.global.state_revision == 3u);
    CORD_TEST_CHECK(snap.global.proxy_rx_mono_ns == 0x123456789abcdef0ull);
    CORD_TEST_CHECK(snap.domains[0].domain_session_id == 55u);
    CORD_TEST_CHECK(snap.domains[0].heartbeat == 77u);
    CORD_TEST_CHECK(snap.domains[0].last_update_mono_ns == 123456789ull);
    CORD_TEST_CHECK(snap.domains[0].domain_revision == 9u);
    CORD_TEST_CHECK((snap.domains[0].domain_flags & CORD_DOM_F_ONLINE) != 0u);
    CORD_TEST_CHECK(snap.domains[1].domain_flags == CORD_DOM_F_CMD_INHIBIT);

    /* 手工把 Slot 0 卡在奇态，快照必须 busy 槽 0 且不阻断 CL1 与槽 1 */
    CORD_TEST_CHECK(snprintf(shm_path, sizeof(shm_path), "%s/shm/sys.safety.state", g_runtime_dir) > 0);
    fd = open(shm_path, O_RDWR | O_CLOEXEC);
    CORD_TEST_CHECK(fd >= 0);
    map = mmap(NULL, CORD_SAFETY_PAGE_BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    CORD_TEST_CHECK(map != MAP_FAILED);
    pg = (cord_safety_page_t*)map;
    CORD_TEST_CHECK(cord_load_u32(&pg->magic) == CORD_SAFETY_MAGIC);
    cord_store_u32(&pg->domains[0].seqlock, 1u);
    cord_barrier_local_store();

    memset(&snap, 0, sizeof(snap));
    snap.struct_size = (uint32_t)sizeof(snap);
    CORD_TEST_CHECK(cord_safety_read(&hr, &snap) == CORD_OK);
    CORD_TEST_CHECK(snap.cl1_valid == 1u);
    CORD_TEST_CHECK((snap.slot_busy_mask & 0x1u) != 0u);
    CORD_TEST_CHECK((snap.slot_valid_mask & 0x2u) != 0u);
    CORD_TEST_CHECK(snap.global.global_session_id == 7u);

    cord_store_u32(&pg->domains[0].seqlock, 2u);
    cord_barrier_local_store();
    CORD_TEST_CHECK(munmap(map, CORD_SAFETY_PAGE_BYTES) == 0);
    CORD_TEST_CHECK(close(fd) == 0);

    /* 关闭旧全局写者并由新写者重建：旧句柄立即 SESSION_CHANGED */
    cord_safety_close(&hg);
    memset(&hg2, 0, sizeof(hg2));
    CORD_TEST_CHECK(cord_safety_create(&hg2, page_name, &gopts) == CORD_OK);
    CORD_TEST_CHECK(cord_safety_read(&hr, &snap) == CORD_ERR_SESSION_CHANGED);
    CORD_TEST_CHECK(cord_safety_write_domain(&hd0, 0u, &d) == CORD_ERR_SESSION_CHANGED);

    g2.global_session_id = 11u;
    CORD_TEST_CHECK(cord_safety_write_global(&hg2, &g2) == CORD_OK);
    memset(&hr2, 0, sizeof(hr2));
    CORD_TEST_CHECK(cord_safety_open(&hr2, page_name, NULL) == CORD_OK);
    memset(&snap, 0, sizeof(snap));
    snap.struct_size = (uint32_t)sizeof(snap);
    CORD_TEST_CHECK(cord_safety_read(&hr2, &snap) == CORD_OK);
    CORD_TEST_CHECK(snap.cl1_valid == 1u);
    CORD_TEST_CHECK(snap.global.global_session_id == 11u);
    CORD_TEST_CHECK(snap.slot_valid_mask == 0x3u);
    CORD_TEST_CHECK(snap.domains[0].domain_flags == CORD_DOM_F_CMD_INHIBIT);

    cord_safety_close(&hr2);
    cord_safety_close(&hd0);
    cord_safety_close(&hr);
    cord_safety_close(&hg2);
}

static void test_safety_budget_and_incompat(void) {
    static const char* const page_name = "cord/sys/safety/state";
    cord_safety_opts_t opts = CORD_SAFETY_OPTS_INIT;
    cord_safety_t hg;
    cord_safety_t hr;
    cord_safety_t hcheck;
    cord_safety_snapshot_t snap;
    char shm_path[TEST_PATH_MAX_BYTES];
    int fd;
    void* map;
    cord_safety_page_t* pg;
    uint32_t d;
    uint64_t t0;
    uint64_t t1;
    uint64_t elapsed;

    opts.flags = CORD_SAFETY_F_WRITER_GLOBAL;
    opts.active_domain_mask = 0xFFFu;
    opts.global_critical_mask = 0u;
    opts.estop_only_mask = 0u;
    memset(&hg, 0, sizeof(hg));
    CORD_TEST_CHECK(cord_safety_create(&hg, page_name, &opts) == CORD_OK);
    memset(&hr, 0, sizeof(hr));
    CORD_TEST_CHECK(cord_safety_open(&hr, page_name, NULL) == CORD_OK);
    {
        int n = snprintf(shm_path, sizeof(shm_path), "%s/shm/sys.safety.state", g_runtime_dir);
        CORD_TEST_CHECK(n > 0 && (size_t)n < sizeof(shm_path));
    }
    fd = open(shm_path, O_RDWR | O_CLOEXEC);
    CORD_TEST_CHECK(fd >= 0);
    map = mmap(NULL, CORD_SAFETY_PAGE_BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    CORD_TEST_CHECK(map != MAP_FAILED);
    pg = (cord_safety_page_t*)map;
    for (d = 0u; d < CORD_SAFETY_MAX_DOMAINS; ++d) {
        cord_store_u32(&pg->domains[d].seqlock, 1u);
    }
    cord_barrier_local_store();

    /* 12 域全部卡奇时必须共享同一 10us 总预算，不得退化为 130us */
    memset(&snap, 0, sizeof(snap));
    snap.struct_size = (uint32_t)sizeof(snap);
    t0 = cord_now_mono_ns();
    CORD_TEST_CHECK(cord_safety_read(&hr, &snap) == CORD_OK);
    t1 = cord_now_mono_ns();
    elapsed = t1 - t0;
    CORD_TEST_CHECK(snap.cl1_valid == 1u);
    CORD_TEST_CHECK(snap.slot_busy_mask == 0xFFFu);
    CORD_TEST_CHECK(snap.slot_valid_mask == 0u);
    CORD_TEST_CHECK(elapsed < 100000ull);

    /* 未知 incompat_flags 必须拒开，max_domains 非法必须报 CORRUPT */
    cord_store_u32(&pg->incompat_flags, CORD_INCOMPAT_F_HAS_FUTEX);
    cord_barrier_local_store();
    memset(&hcheck, 0, sizeof(hcheck));
    CORD_TEST_CHECK(cord_safety_open(&hcheck, page_name, NULL) == CORD_ERR_INCOMPAT_FLAGS);
    cord_store_u32(&pg->incompat_flags, 0u);
    cord_store_u32(&pg->max_domains, CORD_SAFETY_MAX_DOMAINS - 1u);
    cord_barrier_local_store();
    memset(&hcheck, 0, sizeof(hcheck));
    CORD_TEST_CHECK(cord_safety_open(&hcheck, page_name, NULL) == CORD_ERR_CORRUPT);
    cord_store_u32(&pg->max_domains, CORD_SAFETY_MAX_DOMAINS);
    cord_barrier_local_store();

    CORD_TEST_CHECK(munmap(map, CORD_SAFETY_PAGE_BYTES) == 0);
    CORD_TEST_CHECK(close(fd) == 0);
    cord_safety_close(&hr);
    cord_safety_close(&hg);
}

int main(void) {
    setup_runtime("abi_layout");
    test_version_and_errors();
    test_opts_and_names();
    test_safety_page();
    test_safety_budget_and_incompat();
    cleanup_runtime();
    printf("test_abi_layout: OK\n");
    return 0;
}
