/**
 * @file test_snapshot_sigkill.c
 * @brief 写者 SIGKILL 后持久锁自动回收、旧页 superseded 与重开恢复单测。
 */

#include "cord/barrier.h"
#include "cord/channel.h"
#include "cord/safety.h"

#include <fcntl.h>
#include <ftw.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/wait.h>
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

static void child_writer(int ready_fd) {
    static const char* const chan_name = "cord/actuator/lower/state";
    static const char* const safety_name = "cord/sys/safety/state";
    cord_chan_opts_t copts = CORD_CHAN_OPTS_INIT;
    cord_safety_opts_t sopts = CORD_SAFETY_OPTS_INIT;
    cord_chan_t hc;
    cord_safety_t hs;
    cord_global_safety_t g = CORD_GLOBAL_SAFETY_INIT;
    uint32_t payload[8];
    char byte = 'R';
    int i;
    ssize_t n;

    copts.slot_stride_bytes = 64u;
    copts.slot_count = 1u;
    copts.ring_depth = 8u;
    memset(&hc, 0, sizeof(hc));
    if (cord_chan_create(&hc, chan_name, &copts) != CORD_OK) {
        _exit(2);
    }
    for (i = 0; i < 8; ++i) {
        payload[i] = 0x12340000u + (uint32_t)i;
    }
    for (i = 1; i <= 5; ++i) {
        payload[0] = 0xC0DE0000u + (uint32_t)i;
        if (cord_chan_write(&hc, payload, 32u, NULL) != CORD_OK) {
            _exit(3);
        }
    }

    sopts.flags = CORD_SAFETY_F_WRITER_GLOBAL;
    sopts.active_domain_mask = 0x1u;
    sopts.global_critical_mask = 0x1u;
    memset(&hs, 0, sizeof(hs));
    if (cord_safety_create(&hs, safety_name, &sopts) != CORD_OK) {
        _exit(4);
    }
    g.global_session_id = 42u;
    g.state_revision = 7u;
    if (cord_safety_write_global(&hs, &g) != CORD_OK) {
        _exit(5);
    }

    n = write(ready_fd, &byte, 1u);
    if (n != 1) {
        _exit(6);
    }
    for (;;) {
        pause();
    }
}

static int map_file_rw(const char* path, void** out_map, uint32_t* out_size) {
    int fd = open(path, O_RDWR | O_CLOEXEC);
    struct stat st;
    void* map;
    if (fd < 0) {
        return -1;
    }
    if (fstat(fd, &st) != 0 || st.st_size <= 0) {
        (void)close(fd);
        return -1;
    }
    map = mmap(NULL, (size_t)st.st_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    (void)close(fd);
    if (map == MAP_FAILED) {
        return -1;
    }
    *out_map = map;
    *out_size = (uint32_t)st.st_size;
    return 0;
}

static int map_file_readonly(const char* path, void** out_map, uint32_t* out_size) {
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    struct stat st;
    void* map;
    if (fd < 0) {
        return -1;
    }
    if (fstat(fd, &st) != 0 || st.st_size <= 0) {
        (void)close(fd);
        return -1;
    }
    map = mmap(NULL, (size_t)st.st_size, PROT_READ, MAP_SHARED, fd, 0);
    (void)close(fd);
    if (map == MAP_FAILED) {
        return -1;
    }
    *out_map = map;
    *out_size = (uint32_t)st.st_size;
    return 0;
}

static void test_whitebox_odd_seqlock(void) {
    static const char* const chan_name = "cord/actuator/whitebox/state";
    static const char* const safety_name = "cord/sys/whitebox/state";
    cord_chan_opts_t copts = CORD_CHAN_OPTS_INIT;
    cord_chan_t cw;
    cord_chan_t cr;
    cord_frame_meta_t meta;
    cord_safety_opts_t sopts = CORD_SAFETY_OPTS_INIT;
    cord_safety_t sw;
    cord_safety_t sr;
    cord_safety_snapshot_t snap;
    cord_global_safety_t g = CORD_GLOBAL_SAFETY_INIT;
    cord_domain_safety_t d = CORD_DOMAIN_SAFETY_INIT;
    char chan_path[TEST_PATH_MAX_BYTES];
    char safety_path[TEST_PATH_MAX_BYTES];
    void* chan_map = MAP_FAILED;
    uint32_t chan_size = 0u;
    void* safety_map = MAP_FAILED;
    uint32_t safety_size = 0u;
    uint32_t payload[8];
    uint32_t seq;
    uint32_t domain;
    uint64_t t0;
    uint64_t t1;
    int32_t rc;

    /* ---- 通道槽真奇态：read_latest 必须在 <=200us 内返 BUSY ---- */
    copts.slot_stride_bytes = 64u;
    copts.slot_count = 1u;
    copts.ring_depth = 8u;
    memset(&cw, 0, sizeof(cw));
    CORD_TEST_CHECK(cord_chan_create(&cw, chan_name, &copts) == CORD_OK);
    memset(&cr, 0, sizeof(cr));
    CORD_TEST_CHECK(cord_chan_open(&cr, chan_name, NULL) == CORD_OK);
    for (seq = 0u; seq < 8u; ++seq) {
        payload[seq] = 0xABCD0000u + seq;
    }
    CORD_TEST_CHECK(cord_chan_write(&cw, payload, 32u, NULL) == CORD_OK);
    CORD_TEST_CHECK(snprintf(chan_path, sizeof(chan_path), "%s/shm/actuator.whitebox.state", g_runtime_dir) > 0);
    CORD_TEST_CHECK(map_file_rw(chan_path, &chan_map, &chan_size) == 0);
    CORD_TEST_CHECK(chan_size >= CORD_SHM_HDR_BYTES);
    {
        const cord_shm_hdr_t* hdr = (const cord_shm_hdr_t*)chan_map;
        uint64_t payload64 = (uint64_t)hdr->slot_stride_bytes * (uint64_t)hdr->slot_count;
        uint32_t frame_stride = (uint32_t)((64ULL + payload64 + 63ULL) & ~63ULL);
        uint32_t idx = hdr->latest_idx;
        uint8_t* slot_base;
        cord_snap_slot_hdr_t* slot;
        CORD_TEST_CHECK(idx < hdr->ring_depth);
        slot_base = (uint8_t*)chan_map + 192u + (size_t)idx * (size_t)frame_stride;
        slot = (cord_snap_slot_hdr_t*)(void*)slot_base;
        cord_store_u32(&slot->seqlock, 1u);
        cord_barrier_local_full();
    }
    memset(payload, 0, sizeof(payload));
    memset(&meta, 0, sizeof(meta));
    t0 = cord_now_mono_ns();
    rc = cord_chan_read_latest(&cr, payload, 32u, &meta);
    t1 = cord_now_mono_ns();
    CORD_TEST_CHECK(rc == CORD_ERR_BUSY);
    CORD_TEST_CHECK((t1 - t0) <= 200000ULL);
    (void)munmap(chan_map, (size_t)chan_size);
    cord_chan_close(&cr);
    cord_chan_close(&cw);

    /* ---- 安全页某域槽真奇态：仍读出 CL1 与其余正常域，仅卡奇槽进 busy_mask ---- */
    sopts.flags = CORD_SAFETY_F_WRITER_PROXY;
    sopts.active_domain_mask = 0x7u;
    sopts.global_critical_mask = 0x1u;
    sopts.estop_only_mask = 0u;
    memset(&sw, 0, sizeof(sw));
    CORD_TEST_CHECK(cord_safety_create(&sw, safety_name, &sopts) == CORD_OK);
    memset(&sr, 0, sizeof(sr));
    CORD_TEST_CHECK(cord_safety_open(&sr, safety_name, NULL) == CORD_OK);
    g.global_session_id = 77u;
    g.state_revision = 3u;
    CORD_TEST_CHECK(cord_safety_write_global(&sw, &g) == CORD_OK);
    for (domain = 0u; domain < 3u; ++domain) {
        d.struct_size = (uint32_t)sizeof(d);
        d.domain_session_id = 10u + domain;
        d.domain_fsm_state = CORD_FSM_RUN;
        d.domain_flags = CORD_DOM_F_ONLINE;
        d.domain_revision = domain + 1u;
        CORD_TEST_CHECK(cord_safety_write_domain(&sw, domain, &d) == CORD_OK);
    }
    CORD_TEST_CHECK(snprintf(safety_path, sizeof(safety_path), "%s/shm/sys.whitebox.state", g_runtime_dir) > 0);
    CORD_TEST_CHECK(map_file_rw(safety_path, &safety_map, &safety_size) == 0);
    CORD_TEST_CHECK(safety_size >= CORD_SAFETY_PAGE_BYTES);
    {
        cord_safety_page_t* pg = (cord_safety_page_t*)safety_map;
        cord_store_u32(&pg->domains[1].seqlock, 1u);
        cord_barrier_local_full();
    }
    memset(&snap, 0, sizeof(snap));
    snap.struct_size = (uint32_t)sizeof(snap);
    t0 = cord_now_mono_ns();
    rc = cord_safety_read(&sr, &snap);
    t1 = cord_now_mono_ns();
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK((t1 - t0) <= 200000ULL);
    CORD_TEST_CHECK(snap.cl1_valid == 1u);
    CORD_TEST_CHECK(snap.global.global_session_id == 77u);
    CORD_TEST_CHECK(snap.slot_busy_mask == (1u << 1));
    CORD_TEST_CHECK(snap.slot_valid_mask == ((1u << 0) | (1u << 2)));
    CORD_TEST_CHECK(snap.domains[0].domain_session_id == 10u);
    CORD_TEST_CHECK(snap.domains[2].domain_session_id == 12u);
    (void)munmap(safety_map, (size_t)safety_size);
    cord_safety_close(&sr);
    cord_safety_close(&sw);
}

int main(void) {
    static const char* const chan_name = "cord/actuator/lower/state";
    static const char* const safety_name = "cord/sys/safety/state";
    int pipe_fds[2];
    pid_t child;
    pid_t waited;
    ssize_t n;
    char byte = 0;
    int status = 0;
    cord_chan_t hr;
    cord_safety_t hs_r;
    cord_safety_snapshot_t snap;
    cord_safety_info_t old_sinfo = CORD_SAFETY_INFO_INIT;
    cord_safety_info_t new_sinfo = CORD_SAFETY_INFO_INIT;
    cord_global_safety_t g = CORD_GLOBAL_SAFETY_INIT;
    char chan_shm_path[TEST_PATH_MAX_BYTES];
    char safety_shm_path[TEST_PATH_MAX_BYTES];
    void* old_chan_map = MAP_FAILED;
    uint32_t old_chan_size = 0u;
    void* old_safety_map = MAP_FAILED;
    uint32_t old_safety_size = 0u;
    uint32_t payload[8];
    cord_frame_meta_t fmeta;
    cord_chan_opts_t copts2 = CORD_CHAN_OPTS_INIT;
    cord_safety_opts_t sopts2 = CORD_SAFETY_OPTS_INIT;
    cord_chan_t hw2;
    cord_safety_t hs_w2;
    cord_safety_t hs_r2;
    cord_chan_t hr2;
    int i;

    setup_runtime("snapshot_sigkill");
    CORD_TEST_CHECK(pipe(pipe_fds) == 0);
    child = fork();
    CORD_TEST_CHECK(child >= 0);
    if (child == 0) {
        (void)close(pipe_fds[0]);
        child_writer(pipe_fds[1]);
        _exit(0);
    }
    (void)close(pipe_fds[1]);
    n = read(pipe_fds[0], &byte, 1u);
    (void)close(pipe_fds[0]);
    CORD_TEST_CHECK(n == 1 && byte == 'R');

    /* 父进程只读打开旧通道与旧安全页 */
    memset(&hr, 0, sizeof(hr));
    CORD_TEST_CHECK(cord_chan_open(&hr, chan_name, NULL) == CORD_OK);
    memset(&hs_r, 0, sizeof(hs_r));
    CORD_TEST_CHECK(cord_safety_open(&hs_r, safety_name, NULL) == CORD_OK);
    memset(&snap, 0, sizeof(snap));
    snap.struct_size = (uint32_t)sizeof(snap);
    CORD_TEST_CHECK(cord_safety_read(&hs_r, &snap) == CORD_OK);
    CORD_TEST_CHECK(snap.cl1_valid == 1u);
    CORD_TEST_CHECK(snap.global.global_session_id == 42u);
    old_sinfo.struct_size = (uint32_t)sizeof(old_sinfo);
    CORD_TEST_CHECK(cord_safety_get_info(&hs_r, &old_sinfo) == CORD_OK);
    CORD_TEST_CHECK(old_sinfo.shm_instance_id != 0u);

    memset(payload, 0, sizeof(payload));
    memset(&fmeta, 0, sizeof(fmeta));
    CORD_TEST_CHECK(cord_chan_read_latest(&hr, payload, 32u, &fmeta) == CORD_OK);
    CORD_TEST_CHECK(fmeta.frame_seq == 5u);
    CORD_TEST_CHECK(payload[0] == 0xC0DE0005u);

    /* 保留旧 inode 的只读映射，稍后直接验证 superseded 墓碑字 */
    CORD_TEST_CHECK(
        snprintf(chan_shm_path, sizeof(chan_shm_path), "%s/shm/actuator.lower.state", g_runtime_dir) > 0);
    CORD_TEST_CHECK(
        snprintf(safety_shm_path, sizeof(safety_shm_path), "%s/shm/sys.safety.state", g_runtime_dir) > 0);
    CORD_TEST_CHECK(map_file_readonly(chan_shm_path, &old_chan_map, &old_chan_size) == 0);
    CORD_TEST_CHECK(old_chan_size >= CORD_SHM_HDR_BYTES);
    CORD_TEST_CHECK(map_file_readonly(safety_shm_path, &old_safety_map, &old_safety_size) == 0);
    CORD_TEST_CHECK(old_safety_size >= CORD_SAFETY_PAGE_BYTES);

    /* SIGKILL 写者并等待回收 */
    CORD_TEST_CHECK(kill(child, SIGKILL) == 0);
    waited = waitpid(child, &status, 0);
    CORD_TEST_CHECK(waited == child);
    CORD_TEST_CHECK(WIFSIGNALED(status) != 0 && WTERMSIG(status) == SIGKILL);

    /* 第二个写者重建同名通道：持久锁应已被内核释放 */
    copts2.slot_stride_bytes = 64u;
    copts2.slot_count = 1u;
    copts2.ring_depth = 8u;
    memset(&hw2, 0, sizeof(hw2));
    CORD_TEST_CHECK(cord_chan_create(&hw2, chan_name, &copts2) == CORD_OK);
    CORD_TEST_CHECK(cord_load_u32(&((const cord_shm_hdr_t*)old_chan_map)->superseded) != 0u);
    CORD_TEST_CHECK(cord_chan_read_latest(&hr, payload, 32u, &fmeta) == CORD_ERR_SESSION_CHANGED);
    cord_chan_close(&hr);
    memset(&hr2, 0, sizeof(hr2));
    CORD_TEST_CHECK(cord_chan_open(&hr2, chan_name, NULL) == CORD_OK);
    CORD_TEST_CHECK(cord_chan_write(&hw2, payload, 32u, NULL) == CORD_OK);
    memset(&fmeta, 0, sizeof(fmeta));
    CORD_TEST_CHECK(cord_chan_read_latest(&hr2, payload, 32u, &fmeta) == CORD_OK);
    CORD_TEST_CHECK(fmeta.frame_seq == 1u);
    CORD_TEST_CHECK(payload[0] == 0xC0DE0005u);

    /* 第二个安全页写者重建：旧页 superseded，读句柄立即 SESSION_CHANGED */
    sopts2.flags = CORD_SAFETY_F_WRITER_GLOBAL;
    sopts2.active_domain_mask = 0x1u;
    sopts2.global_critical_mask = 0x1u;
    memset(&hs_w2, 0, sizeof(hs_w2));
    CORD_TEST_CHECK(cord_safety_create(&hs_w2, safety_name, &sopts2) == CORD_OK);
    CORD_TEST_CHECK(cord_load_u32(&((const cord_safety_page_t*)old_safety_map)->superseded) != 0u);
    snap.struct_size = (uint32_t)sizeof(snap);
    CORD_TEST_CHECK(cord_safety_read(&hs_r, &snap) == CORD_ERR_SESSION_CHANGED);
    cord_safety_close(&hs_r);
    memset(&hs_r2, 0, sizeof(hs_r2));
    CORD_TEST_CHECK(cord_safety_open(&hs_r2, safety_name, NULL) == CORD_OK);
    snap.struct_size = (uint32_t)sizeof(snap);
    CORD_TEST_CHECK(cord_safety_read(&hs_r2, &snap) == CORD_OK);
    CORD_TEST_CHECK(snap.cl1_valid == 1u);
    CORD_TEST_CHECK(snap.global.global_session_id == 0u);
    CORD_TEST_CHECK(cord_safety_get_info(&hs_r2, &new_sinfo) == CORD_OK);
    CORD_TEST_CHECK(new_sinfo.shm_instance_id != old_sinfo.shm_instance_id);
    g.global_session_id = 99u;
    CORD_TEST_CHECK(cord_safety_write_global(&hs_w2, &g) == CORD_OK);
    snap.struct_size = (uint32_t)sizeof(snap);
    CORD_TEST_CHECK(cord_safety_read(&hs_r2, &snap) == CORD_OK);
    CORD_TEST_CHECK(snap.global.global_session_id == 99u);

    (void)munmap(old_chan_map, (size_t)old_chan_size);
    (void)munmap(old_safety_map, (size_t)old_safety_size);
    for (i = 0; i < 8; ++i) {
        payload[i] = 0u;
    }
    cord_safety_close(&hs_r2);
    cord_safety_close(&hs_w2);
    cord_chan_close(&hr2);
    cord_chan_close(&hw2);
    test_whitebox_odd_seqlock();
    cleanup_runtime();
    printf("test_snapshot_sigkill: OK\n");
    return 0;
}
