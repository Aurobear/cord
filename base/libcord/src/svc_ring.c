/**
 * @file svc_ring.c
 * @brief SVC_RING：控制面 8 槽无锁 RPC 服务环（槽 0 专留安全急停）。
 *
 * 唯一职责：实现 7 个 cord_svc_* 公开符号：8 槽双半区状态机、OFD 槽锁仲裁、
 * 服务端活体锁（byte 8）、futex_waitv 等待与 ic_shm 回退。
 * 严禁堆分配、裸 assert、VLA、递归与 RMW 原子指令。
 */

#include "cord/service.h"
#include "internal.h"

#include <errno.h>
#include <fcntl.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#ifndef CONFIG_CORD_IC_SHM
#define CONFIG_CORD_IC_SHM 0
#endif

#define CORD_SVC_IMPL_MAGIC 0x53564352u /* "SVCR" */
#define CORD_SVC_DEFAULT_PAYLOAD 65536u
#define CORD_SVC_SERVER_LOCK_OFF 8
#define CORD_SVC_WAIT_SLICE_MS 20u
#define CORD_SVC_POLL_SLEEP_US 500L

typedef struct cord_svc_impl_s {
    uint32_t magic;
    uint32_t is_server;
    uint32_t is_emergency;
    uint32_t is_ic;
    uint32_t shm_instance_id;
    uint32_t max_payload_bytes;
    uint32_t aligned_payload;
    uint32_t slot_total_bytes;
    uint32_t map_bytes;
    uint32_t in_flight;
    int lock_fd;
    int shm_fd;
    void* map_base;
    cord_shm_hdr_t* hdr;
    ic_mapping_t ic_map;
} cord_svc_impl_t;

CORD_STATIC_ASSERT(sizeof(cord_svc_impl_t) <= sizeof(cord_svc_t), "cord_svc_impl_t must fit in cord_svc_t");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_svc_impl_t) <= CORD_ALIGNOF(cord_svc_t),
                   "cord_svc_impl_t alignment must fit cord_svc_t");

static cord_svc_impl_t* as_impl(cord_svc_t* h) { return (cord_svc_impl_t*)(void*)h->_opaque; }

static const cord_svc_impl_t* as_cimpl(const cord_svc_t* h) {
    return (const cord_svc_impl_t*)(const void*)h->_opaque;
}

static int handle_valid(const cord_svc_impl_t* impl) {
    return (impl != NULL) && (impl->magic == CORD_SVC_IMPL_MAGIC);
}

/* 安全读取 opts：先只读 4B struct_size 校验足长，绝不越界读调用方栈内存 */
static int32_t read_opts(const cord_svc_opts_t* opts, cord_svc_opts_t* out) {
    uint32_t sz = 0u;
    uint32_t allowed = CORD_SVC_F_IC_SHM | CORD_SVC_F_EMERGENCY_SLOT;
    memset(out, 0, sizeof(*out));
    memcpy(&sz, opts, sizeof(sz));
    if (sz < (uint32_t)sizeof(cord_svc_opts_t)) {
        return CORD_ERR_INVAL;
    }
    memcpy(out, opts, sizeof(*out));
    if (sz > (uint32_t)sizeof(*out)) {
        const uint8_t* tail = (const uint8_t*)opts;
        uint32_t i;
        for (i = (uint32_t)sizeof(*out); i < sz; ++i) {
            if (tail[i] != 0u) {
                return CORD_ERR_UNSUPPORTED;
            }
        }
    }
    if ((out->flags & ~allowed) != 0u) {
        return CORD_ERR_INVAL;
    }
    return CORD_OK;
}

static void sleep_us(long usec) {
    struct timespec ts;
    ts.tv_sec = 0;
    ts.tv_nsec = usec * 1000L;
    (void)nanosleep(&ts, NULL);
}

static uint8_t* slot_base(const cord_svc_impl_t* impl, uint32_t s) {
    return (uint8_t*)impl->map_base + CORD_SHM_HDR_BYTES + (size_t)s * (size_t)impl->slot_total_bytes;
}

static cord_svc_slot_hdr_t* slot_hdr(const cord_svc_impl_t* impl, uint32_t s) {
    return (cord_svc_slot_hdr_t*)(void*)slot_base(impl, s);
}

static uint8_t* slot_req_buf(const cord_svc_impl_t* impl, uint32_t s) {
    return slot_base(impl, s) + (size_t)sizeof(cord_svc_slot_hdr_t);
}

static uint8_t* slot_resp_buf(const cord_svc_impl_t* impl, uint32_t s) {
    return slot_req_buf(impl, s) + (size_t)impl->aligned_payload;
}

/* 客户端独占行 _pad_req[1..2] 内部承载 64 位提交时间戳（不改公开布局） */
static void slot_req_ts_write(cord_svc_slot_hdr_t* sh, uint64_t ts) {
    cord_store_u32(&sh->_pad_req[1], (uint32_t)(ts & 0xFFFFFFFFu));
    cord_store_u32(&sh->_pad_req[2], (uint32_t)(ts >> 32));
}

static uint64_t slot_req_ts_read(const cord_svc_slot_hdr_t* sh) {
    uint64_t lo = (uint64_t)cord_load_u32(&sh->_pad_req[1]);
    uint64_t hi = (uint64_t)cord_load_u32(&sh->_pad_req[2]);
    return lo | (hi << 32);
}

static uint64_t calc_deadline_ns(uint32_t timeout_ms) {
    return cord_now_mono_ns() + (uint64_t)timeout_ms * 1000000ULL;
}

static int32_t calc_layout(uint32_t max_payload, uint32_t* out_aligned, uint32_t* out_slot_total,
                           uint32_t* out_total) {
    uint64_t aligned;
    uint64_t slot_total;
    uint64_t total;
    if (max_payload == 0u) {
        max_payload = CORD_SVC_DEFAULT_PAYLOAD;
    }
    aligned = ((uint64_t)max_payload + 63ULL) & ~63ULL;
    if (aligned > 0xFFFFFFFFULL) {
        return CORD_ERR_RANGE;
    }
    slot_total = 128ULL + aligned * 2ULL;
    if (slot_total > 0xFFFFFFFFULL) {
        return CORD_ERR_RANGE;
    }
    total = (uint64_t)CORD_SHM_HDR_BYTES + slot_total * (uint64_t)CORD_SVC_SLOT_COUNT;
    if (total > 0xFFFFFFFFULL) {
        return CORD_ERR_RANGE;
    }
    *out_aligned = (uint32_t)aligned;
    *out_slot_total = (uint32_t)slot_total;
    *out_total = (uint32_t)total;
    return CORD_OK;
}

static int server_alive(const cord_svc_impl_t* impl) {
    if (impl->is_ic != 0u) {
        /* 跨核 ic_shm 环无 Linux 本地 byte 8 活体锁，由对端硬件/RTOS 语义判活 */
        return 1;
    }
    if (impl->lock_fd < 0) {
        return 0;
    }
    return lock_is_held(impl->lock_fd, (off_t)CORD_SVC_SERVER_LOCK_OFF, (off_t)1) != 0;
}

static void mark_old_superseded(const char* shm_path) {
    int old_fd = -1;
    void* old_map = MAP_FAILED;
    uint32_t old_bytes = 0u;
    cord_shm_hdr_t* old_hdr;
    cord_svc_impl_t old_view;
    uint32_t aligned = 0u;
    uint32_t slot_total = 0u;
    uint32_t old_total = 0u;
    uint32_t s;

    if (shm_open_existing(shm_path, 1, (uint32_t)sizeof(cord_shm_hdr_t), &old_fd, &old_map, &old_bytes) !=
        CORD_OK) {
        return;
    }
    old_hdr = (cord_shm_hdr_t*)old_map;
    if (old_hdr->magic != CORD_SHM_MAGIC || old_hdr->kind != CORD_CH_SVC_RING) {
        (void)munmap(old_map, (size_t)old_bytes);
        (void)close(old_fd);
        return;
    }
    memset(&old_view, 0, sizeof(old_view));
    old_view.map_base = old_map;
    cord_store_u32(&old_hdr->superseded, 1u);
    barrier_store(old_view.is_ic != 0u);
    if (calc_layout(old_hdr->slot_stride_bytes, &aligned, &slot_total, &old_total) == CORD_OK &&
        old_total <= old_bytes) {
        old_view.aligned_payload = aligned;
        old_view.slot_total_bytes = slot_total;
        for (s = 0u; s < CORD_SVC_SLOT_COUNT; ++s) {
            cord_svc_slot_hdr_t* sh = slot_hdr(&old_view, s);
            futex_wake_all_u32(&sh->req_seq);
            futex_wake_all_u32(&sh->resp_seq);
        }
        futex_wake_all_u32(&old_hdr->wake_word);
    }
    (void)munmap(old_map, (size_t)old_bytes);
    (void)close(old_fd);
}

static int32_t validate_layout(const cord_shm_hdr_t* hdr, uint32_t file_bytes, uint32_t* out_aligned,
                               uint32_t* out_slot_total) {
    uint32_t aligned = 0u;
    uint32_t slot_total = 0u;
    uint32_t total = 0u;
    int32_t rc;
    if (hdr->slot_count != CORD_SVC_SLOT_COUNT) {
        return CORD_ERR_CORRUPT;
    }
    rc = calc_layout(hdr->slot_stride_bytes, &aligned, &slot_total, &total);
    if (rc != CORD_OK) {
        return CORD_ERR_CORRUPT;
    }
    if (total != hdr->total_size_bytes || hdr->total_size_bytes > file_bytes) {
        return CORD_ERR_CORRUPT;
    }
    *out_aligned = aligned;
    *out_slot_total = slot_total;
    return CORD_OK;
}

int32_t cord_svc_create(cord_svc_t* h, const char* name, const cord_svc_opts_t* opts) {
    char shm_path[CORD_PATH_MAX_BYTES];
    char lock_path[CORD_PATH_MAX_BYTES];
    char tmp_path[CORD_PATH_MAX_BYTES];
    cord_svc_impl_t* impl;
    int32_t rc;
    int lock_fd = -1;
    int shm_fd = -1;
    void* base = MAP_FAILED;
    cord_svc_opts_t lo;
    uint32_t max_payload = CORD_SVC_DEFAULT_PAYLOAD;
    uint64_t exp_schema = 0ULL;
    uint64_t exp_layout = 0ULL;
    uint32_t aligned = 0u;
    uint32_t slot_total = 0u;
    uint32_t total = 0u;

    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    memset(h, 0, sizeof(*h));
    if (name == NULL) {
        return CORD_ERR_INVAL;
    }
    rc = name_validate(name);
    if (rc != CORD_OK) {
        return rc;
    }
    if (opts != NULL) {
        rc = read_opts(opts, &lo);
        if (rc != CORD_OK) {
            return rc;
        }
        if ((lo.flags & CORD_SVC_F_IC_SHM) != 0u) {
            return CORD_ERR_UNSUPPORTED;
        }
        if (lo.max_payload_bytes != 0u) {
            max_payload = lo.max_payload_bytes;
        }
        exp_schema = lo.expected_schema_hash;
        exp_layout = lo.layout_hash;
    }
    rc = calc_layout(max_payload, &aligned, &slot_total, &total);
    if (rc != CORD_OK) {
        return rc;
    }

    rc = path_lock(name, lock_path, sizeof(lock_path));
    if (rc != CORD_OK) {
        return rc;
    }
    rc = path_shm(name, shm_path, sizeof(shm_path));
    if (rc != CORD_OK) {
        return rc;
    }
    rc = lock_open_file(lock_path, &lock_fd);
    if (rc != CORD_OK) {
        return rc;
    }
    rc = lock_try_range(lock_fd, (off_t)CORD_SVC_SERVER_LOCK_OFF, (off_t)1);
    if (rc != CORD_OK) {
        rc = (rc == CORD_ERR_BUSY) ? CORD_ERR_BUSY : CORD_ERR_IO;
        goto err_lock_close;
    }

    mark_old_superseded(shm_path);

    rc = shm_create_atomic(shm_path, total, &shm_fd, &base, tmp_path, sizeof(tmp_path));
    if (rc != CORD_OK) {
        base = MAP_FAILED;
        goto err_unlock_server;
    }
    memset(base, 0, (size_t)total);
    {
        cord_shm_hdr_t* hdr = (cord_shm_hdr_t*)base;
        size_t nlen = strlen(name);
        if (nlen >= (size_t)CORD_NAME_MAX_BYTES) {
            rc = CORD_ERR_INVAL;
            goto err_unlink_tmp;
        }
        hdr->magic = CORD_SHM_MAGIC;
        hdr->abi_version = CORD_ABI_VERSION;
        hdr->hdr_size = CORD_SHM_HDR_BYTES;
        hdr->kind = CORD_CH_SVC_RING;
        hdr->compat_flags = 0u;
        hdr->incompat_flags = CORD_INCOMPAT_F_HAS_FUTEX;
        hdr->shm_instance_id = rand_u32_nonzero();
        hdr->max_readers = 0u;
        hdr->layout_hash = exp_layout;
        hdr->schema_hash = exp_schema;
        hdr->slot_stride_bytes = max_payload;
        hdr->slot_count = CORD_SVC_SLOT_COUNT;
        hdr->ring_depth = CORD_SVC_SLOT_COUNT;
        hdr->data_offset_bytes = CORD_SHM_HDR_BYTES;
        hdr->total_size_bytes = total;
        hdr->lease_timeout_ms = 0u;
        memcpy(hdr->name, name, nlen + 1u);
        cord_store_u32(&hdr->write_seq, 0u);
        cord_store_u32(&hdr->latest_idx, 0xFFFFFFFFu);
        cord_store_u32(&hdr->wake_word, 0u);
        cord_store_u32(&hdr->superseded, 0u);
        cord_store_u32(&hdr->writer_pid, (uint32_t)getpid());
        cord_store_u32(&hdr->writer_heartbeat, 0u);
        cord_store_u32(&hdr->writer_session_id, 1u);
    }
    {
        cord_svc_impl_t init_view;
        memset(&init_view, 0, sizeof(init_view));
        init_view.is_ic = 0u;
        barrier_store(init_view.is_ic != 0u);
    }

    rc = shm_publish_rename(tmp_path, shm_path);
    if (rc != CORD_OK) {
        goto err_unlink_tmp;
    }

    impl = as_impl(h);
    memset(h, 0, sizeof(*h));
    impl->magic = CORD_SVC_IMPL_MAGIC;
    impl->is_server = 1u;
    impl->is_emergency = 0u;
    impl->is_ic = 0u;
    impl->shm_instance_id = ((cord_shm_hdr_t*)base)->shm_instance_id;
    impl->max_payload_bytes = max_payload;
    impl->aligned_payload = aligned;
    impl->slot_total_bytes = slot_total;
    impl->map_bytes = total;
    impl->lock_fd = lock_fd;
    impl->shm_fd = shm_fd;
    impl->map_base = base;
    impl->hdr = (cord_shm_hdr_t*)base;
    return CORD_OK;

err_unlink_tmp:
    (void)unlink(tmp_path);
    (void)munmap(base, (size_t)total);
    base = MAP_FAILED;
    (void)close(shm_fd);
    shm_fd = -1;
err_unlock_server:
    (void)lock_unlock_range(lock_fd, (off_t)CORD_SVC_SERVER_LOCK_OFF, (off_t)1);
err_lock_close:
    (void)close(lock_fd);
    return rc;
}

static int32_t open_local(cord_svc_t* h, const char* name, uint32_t flags, uint64_t exp_schema,
                          uint64_t exp_layout) {
    char shm_path[CORD_PATH_MAX_BYTES];
    char lock_path[CORD_PATH_MAX_BYTES];
    cord_svc_impl_t* impl;
    cord_shm_hdr_t* hdr;
    int32_t rc;
    int lock_fd = -1;
    int shm_fd = -1;
    void* base = MAP_FAILED;
    uint32_t file_bytes = 0u;
    uint32_t aligned = 0u;
    uint32_t slot_total = 0u;

    rc = path_shm(name, shm_path, sizeof(shm_path));
    if (rc != CORD_OK) {
        return rc;
    }
    rc = path_lock(name, lock_path, sizeof(lock_path));
    if (rc != CORD_OK) {
        return rc;
    }
    rc = shm_open_existing(shm_path, 1, (uint32_t)sizeof(cord_shm_hdr_t), &shm_fd, &base, &file_bytes);
    if (rc != CORD_OK) {
        return rc;
    }
    hdr = (cord_shm_hdr_t*)base;
    rc = shm_validate_hdr(hdr, CORD_CH_SVC_RING, file_bytes, exp_schema, exp_layout);
    if (rc != CORD_OK) {
        goto err_unmap;
    }
    if (cord_load_u32(&hdr->superseded) != 0u) {
        rc = CORD_ERR_SESSION_CHANGED;
        goto err_unmap;
    }
    rc = validate_layout(hdr, file_bytes, &aligned, &slot_total);
    if (rc != CORD_OK) {
        goto err_unmap;
    }
    rc = lock_open_file(lock_path, &lock_fd);
    if (rc != CORD_OK) {
        goto err_unmap;
    }

    impl = as_impl(h);
    memset(h, 0, sizeof(*h));
    impl->magic = CORD_SVC_IMPL_MAGIC;
    impl->is_server = 0u;
    impl->is_emergency = ((flags & CORD_SVC_F_EMERGENCY_SLOT) != 0u) ? 1u : 0u;
    impl->is_ic = 0u;
    impl->shm_instance_id = hdr->shm_instance_id;
    impl->max_payload_bytes = hdr->slot_stride_bytes;
    impl->aligned_payload = aligned;
    impl->slot_total_bytes = slot_total;
    impl->map_bytes = file_bytes;
    impl->lock_fd = lock_fd;
    impl->shm_fd = shm_fd;
    impl->map_base = base;
    impl->hdr = hdr;
    impl->ic_map.fd = -1;
    return CORD_OK;

err_unmap:
    (void)munmap(base, (size_t)file_bytes);
    (void)close(shm_fd);
    return rc;
}

static int32_t open_ic(cord_svc_t* h, const char* name, uint32_t flags, uint64_t exp_schema,
                       uint64_t exp_layout, uint64_t exp_ic_layout, uint64_t ic_base_addr,
                       uint32_t ic_region_bytes) {
    char lock_path[CORD_PATH_MAX_BYTES];
    cord_svc_impl_t* impl;
    cord_shm_hdr_t* hdr;
    ic_mapping_t map;
    int32_t rc;
    int lock_fd = -1;
    uint32_t aligned = 0u;
    uint32_t slot_total = 0u;

    memset(&map, 0, sizeof(map));
    map.fd = -1;
    rc = ic_shm_open_entry(name, CORD_CH_SVC_RING, 1, ic_base_addr, ic_region_bytes, exp_ic_layout, &map);
    if (rc != CORD_OK) {
        return rc;
    }
    if (map.entry_ptr == NULL || map.entry_bytes < (uint32_t)sizeof(cord_shm_hdr_t)) {
        ic_shm_close(&map);
        return CORD_ERR_CORRUPT;
    }
    hdr = (cord_shm_hdr_t*)map.entry_ptr;
    rc = shm_validate_hdr(hdr, CORD_CH_SVC_RING, map.entry_bytes, exp_schema, exp_layout);
    if (rc != CORD_OK) {
        ic_shm_close(&map);
        return rc;
    }
    if (cord_load_u32(&hdr->superseded) != 0u) {
        ic_shm_close(&map);
        return CORD_ERR_SESSION_CHANGED;
    }
    rc = validate_layout(hdr, map.entry_bytes, &aligned, &slot_total);
    if (rc != CORD_OK) {
        ic_shm_close(&map);
        return rc;
    }
    rc = path_ic_svc_lock(name, lock_path, sizeof(lock_path));
    if (rc != CORD_OK) {
        ic_shm_close(&map);
        return rc;
    }
    rc = lock_open_file(lock_path, &lock_fd);
    if (rc != CORD_OK) {
        ic_shm_close(&map);
        return rc;
    }

    impl = as_impl(h);
    memset(h, 0, sizeof(*h));
    impl->magic = CORD_SVC_IMPL_MAGIC;
    impl->is_server = 0u;
    impl->is_emergency = ((flags & CORD_SVC_F_EMERGENCY_SLOT) != 0u) ? 1u : 0u;
    impl->is_ic = 1u;
    impl->shm_instance_id = hdr->shm_instance_id;
    impl->max_payload_bytes = hdr->slot_stride_bytes;
    impl->aligned_payload = aligned;
    impl->slot_total_bytes = slot_total;
    impl->map_bytes = map.entry_bytes;
    impl->lock_fd = lock_fd;
    impl->shm_fd = -1;
    impl->map_base = map.entry_ptr;
    impl->hdr = hdr;
    impl->ic_map = map;
    return CORD_OK;
}

int32_t cord_svc_open(cord_svc_t* h, const char* name, const cord_svc_opts_t* opts) {
    uint32_t flags = 0u;
    uint64_t exp_schema = 0ULL;
    uint64_t exp_layout = 0ULL;
    uint64_t exp_ic_layout = 0ULL;
    uint64_t ic_base_addr = 0ULL;
    uint32_t ic_region_bytes = 0u;
    int32_t rc;

    cord_svc_opts_t lo;

    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    memset(h, 0, sizeof(*h));
    if (name == NULL) {
        return CORD_ERR_INVAL;
    }
    rc = name_validate(name);
    if (rc != CORD_OK) {
        return rc;
    }
    if (opts != NULL) {
        rc = read_opts(opts, &lo);
        if (rc != CORD_OK) {
            return rc;
        }
        flags = lo.flags;
        exp_schema = lo.expected_schema_hash;
        exp_layout = lo.layout_hash;
        exp_ic_layout = lo.ic_layout_hash;
        ic_base_addr = lo.ic_base_addr;
        ic_region_bytes = lo.ic_region_bytes;
    }
    if ((flags & CORD_SVC_F_IC_SHM) != 0u) {
        return open_ic(h, name, flags, exp_schema, exp_layout, exp_ic_layout, ic_base_addr, ic_region_bytes);
    }
    rc = open_local(h, name, flags, exp_schema, exp_layout);
#if CONFIG_CORD_IC_SHM == 1
    if (rc == CORD_ERR_NOENT) {
        rc = open_ic(h, name, flags, exp_schema, exp_layout, exp_ic_layout, ic_base_addr, ic_region_bytes);
    }
#endif
    return rc;
}

void cord_svc_close(cord_svc_t* h) {
    cord_svc_impl_t* impl;
    if (h == NULL) {
        return;
    }
    impl = as_impl(h);
    if (!handle_valid(impl)) {
        return;
    }
    if (impl->is_ic != 0u) {
        ic_shm_close(&impl->ic_map);
    } else {
        if (impl->map_base != NULL && impl->map_base != MAP_FAILED && impl->map_bytes > 0u) {
            (void)munmap(impl->map_base, (size_t)impl->map_bytes);
        }
        if (impl->shm_fd >= 0) {
            (void)close(impl->shm_fd);
        }
    }
    if (impl->lock_fd >= 0) {
        if (impl->is_server != 0u) {
            (void)lock_unlock_range(impl->lock_fd, (off_t)CORD_SVC_SERVER_LOCK_OFF, (off_t)1);
        }
        (void)close(impl->lock_fd);
    }
    memset(h, 0, sizeof(*h));
}

int32_t cord_svc_get_info(const cord_svc_t* h, cord_svc_info_t* out_info) {
    const cord_svc_impl_t* impl;
    if (out_info == NULL) {
        return CORD_ERR_INVAL;
    }
    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    impl = as_cimpl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    if (out_info->struct_size < (uint32_t)sizeof(cord_svc_info_t)) {
        return CORD_ERR_INVAL;
    }
    memset(out_info, 0, sizeof(*out_info));
    out_info->struct_size = (uint32_t)sizeof(*out_info);
    out_info->abi_version = impl->hdr->abi_version;
    out_info->shm_instance_id = impl->shm_instance_id;
    out_info->max_payload_bytes = impl->max_payload_bytes;
    out_info->slot_count = impl->hdr->slot_count;
    out_info->total_size_bytes = impl->hdr->total_size_bytes;
    out_info->layout_hash = impl->hdr->layout_hash;
    out_info->schema_hash = impl->hdr->schema_hash;
    memcpy(out_info->name, impl->hdr->name, CORD_NAME_MAX_BYTES);
    return CORD_OK;
}

/* 尝试抢占槽 i 的 OFD 独占锁并确认槽内无未回包残留（call_id 防串包前提） */
static int try_acquire_slot(cord_svc_impl_t* impl, uint32_t i, uint32_t* out_s) {
    cord_svc_slot_hdr_t* sh;
    uint32_t rseq;
    uint32_t pseq;
    uint32_t busy;

    if (lock_try_range(impl->lock_fd, (off_t)i, (off_t)1) != CORD_OK) {
        return 0;
    }
    sh = slot_hdr(impl, i);
    barrier_load(impl->is_ic != 0u);
    busy = cord_load_u32(&sh->srv_busy);
    rseq = cord_load_u32(&sh->req_seq);
    pseq = cord_load_u32(&sh->resp_seq);
    if (busy != 0u || ((rseq & 1u) == 0u && rseq != pseq)) {
        (void)lock_unlock_range(impl->lock_fd, (off_t)i, (off_t)1);
        return 0;
    }
    *out_s = i;
    return 1;
}

static int32_t svc_call_locked(cord_svc_impl_t* impl, const void* req, uint32_t req_bytes, void* resp,
                               uint32_t resp_cap_bytes, uint32_t* out_resp_bytes, uint32_t timeout_ms) {
    cord_svc_slot_hdr_t* sh;
    uint64_t deadline_ns;
    uint32_t s = 0u;
    uint32_t found = 0u;
    uint32_t call_id;
    uint32_t old_seq;
    uint32_t odd_seq;
    uint32_t commit_seq;
    int32_t rc;

    if (req == NULL && req_bytes != 0u) {
        return CORD_ERR_INVAL;
    }
    if (resp == NULL && resp_cap_bytes != 0u) {
        return CORD_ERR_INVAL;
    }
    if (req_bytes > impl->max_payload_bytes) {
        return CORD_ERR_RANGE;
    }
    if (out_resp_bytes != NULL) {
        *out_resp_bytes = 0u;
    }
    if (cord_load_u32(&impl->hdr->superseded) != 0u) {
        return CORD_ERR_SESSION_CHANGED;
    }
    if (!server_alive(impl)) {
        return CORD_ERR_PEER_DEAD;
    }

    deadline_ns = calc_deadline_ns(timeout_ms);
    /* 单轮抢槽：急停只扫槽 0，普通只扫槽 1..7；全满立即返 BUSY（背压语义） */
    if (impl->is_emergency != 0u) {
        if (try_acquire_slot(impl, 0u, &s) != 0) {
            found = 1u;
        }
    } else {
        uint32_t i;
        for (i = 1u; i < CORD_SVC_SLOT_COUNT; ++i) {
            if (try_acquire_slot(impl, i, &s) != 0) {
                found = 1u;
                break;
            }
        }
    }
    if (found == 0u) {
        if (cord_load_u32(&impl->hdr->superseded) != 0u) {
            return CORD_ERR_SESSION_CHANGED;
        }
        if (!server_alive(impl)) {
            return CORD_ERR_PEER_DEAD;
        }
        return CORD_ERR_BUSY;
    }

    /* 持槽锁：写奇序标记 → 拷贝请求载荷与字段 → 写提交时间戳 → 屏障 → 写提交偶序 → 唤醒服务端 */
    sh = slot_hdr(impl, s);
    old_seq = cord_load_u32(&sh->req_seq);
    odd_seq = ((old_seq & 1u) != 0u) ? old_seq : (old_seq + 1u);
    if (odd_seq == 0u) {
        odd_seq = 1u;
    }
    cord_store_u32(&sh->req_seq, odd_seq);
    barrier_store(impl->is_ic != 0u);

    call_id = rand_u32_nonzero();
    if (req_bytes > 0u) {
        copy_words32(slot_req_buf(impl, s), req, req_bytes);
    }
    cord_store_u32(&sh->call_id, call_id);
    cord_store_u32(&sh->req_bytes, req_bytes);
    cord_store_u32(&sh->client_pid, (uint32_t)getpid());
    cord_store_u32(&sh->timeout_ms, timeout_ms);
    slot_req_ts_write(sh, cord_now_mono_ns());
    barrier_store(impl->is_ic != 0u);

    commit_seq = odd_seq + 1u;
    cord_store_u32(&sh->req_seq, commit_seq);
    barrier_full(impl->is_ic != 0u);
    if (impl->is_ic == 0u) {
        futex_wake_all_u32(&sh->req_seq);
    }

    for (;;) {
        uint32_t pseq_now;
        pseq_now = cord_load_u32(&sh->resp_seq);
        if (pseq_now == commit_seq) {
            uint32_t rcall;
            uint32_t rbytes;
            uint32_t status_u;
            barrier_load(impl->is_ic != 0u);
            rcall = cord_load_u32(&sh->resp_call_id);
            if (rcall != call_id) {
                rc = CORD_ERR_CORRUPT;
                goto out_release;
            }
            rbytes = cord_load_u32(&sh->resp_bytes);
            status_u = cord_load_u32((const uint32_t*)(const void*)&sh->status);
            if (rbytes > impl->max_payload_bytes) {
                rc = CORD_ERR_CORRUPT;
                goto out_release;
            }
            if (rbytes > resp_cap_bytes) {
                if (out_resp_bytes != NULL) {
                    *out_resp_bytes = rbytes;
                }
                rc = CORD_ERR_RANGE;
                goto out_release;
            }
            if (rbytes > 0u) {
                copy_words32(resp, slot_resp_buf(impl, s), rbytes);
            }
            if (out_resp_bytes != NULL) {
                *out_resp_bytes = rbytes;
            }
            rc = (int32_t)status_u;
            goto out_release;
        }
        if (cord_load_u32(&impl->hdr->superseded) != 0u) {
            rc = CORD_ERR_SESSION_CHANGED;
            goto out_release;
        }
        if (!server_alive(impl)) {
            rc = CORD_ERR_PEER_DEAD;
            goto out_release;
        }
        {
            uint64_t now_ns = cord_now_mono_ns();
            uint64_t remain_ns;
            uint32_t slice_ms;
            if (now_ns >= deadline_ns) {
                rc = CORD_ERR_TIMEOUT;
                goto out_release;
            }
            remain_ns = deadline_ns - now_ns;
            if (remain_ns < 1000000ULL) {
                slice_ms = 1u;
            } else {
                uint64_t ms = remain_ns / 1000000ULL;
                slice_ms = (ms > (uint64_t)CORD_SVC_WAIT_SLICE_MS) ? CORD_SVC_WAIT_SLICE_MS : (uint32_t)ms;
                if (slice_ms == 0u) {
                    slice_ms = 1u;
                }
            }
            if (impl->is_ic != 0u) {
                sleep_us(CORD_SVC_POLL_SLEEP_US);
            } else {
                /* 直接传入本轮已校验的 pseq_now，避免重读造成唤醒丢失 */
                (void)futex_wait_u32(&sh->resp_seq, pseq_now, slice_ms);
            }
        }
    }

out_release:
    if (rc == CORD_ERR_TIMEOUT) {
        /* 无 RMW Dekker 取消：直接将 req_seq 置为对应取消奇号并执行全屏障。
         * - 若服务端尚未接单：scan_request 会跳过奇号，旧请求绝不会晚执行；
         * - 若服务端已并发接单（srv_busy == 1）：cord_svc_reply 认可该取消奇号，
         *   仍正常写回 resp_seq 并清零 srv_busy，绝不会永久锁死槽位。 */
        uint32_t rseq = cord_load_u32(&sh->req_seq);
        uint32_t cancel_seq = ((rseq & 1u) != 0u) ? rseq : (rseq + 1u);
        if (cancel_seq == 0u) {
            cancel_seq = 1u;
        }
        cord_store_u32(&sh->req_seq, cancel_seq);
        barrier_full(impl->is_ic != 0u);
        if (impl->is_ic == 0u) {
            futex_wake_all_u32(&sh->req_seq);
        }
    }
    (void)lock_unlock_range(impl->lock_fd, (off_t)s, (off_t)1);
    return rc;
}

int32_t cord_svc_call(cord_svc_t* h, const void* req, uint32_t req_bytes, void* resp, uint32_t resp_cap_bytes,
                      uint32_t* out_resp_bytes, uint32_t timeout_ms) {
    cord_svc_impl_t* impl;
    int32_t rc;

    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    impl = as_impl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    if (impl->is_server != 0u) {
        return CORD_ERR_PERM;
    }
    if (cord_load_u32(&impl->in_flight) != 0u) {
        return CORD_ERR_BUSY;
    }
    cord_store_u32(&impl->in_flight, 1u);
    rc = svc_call_locked(impl, req, req_bytes, resp, resp_cap_bytes, out_resp_bytes, timeout_ms);
    cord_store_u32(&impl->in_flight, 0u);
    return rc;
}

static void finish_reply(cord_svc_impl_t* impl, uint32_t s, cord_svc_slot_hdr_t* sh, uint32_t call_id,
                         uint32_t status_u, uint32_t req_seq, const void* resp, uint32_t resp_bytes) {
    if (resp_bytes > 0u && resp != NULL) {
        copy_words32(slot_resp_buf(impl, s), resp, resp_bytes);
    }
    cord_store_u32(&sh->resp_call_id, call_id);
    cord_store_u32((uint32_t*)(void*)&sh->status, status_u);
    cord_store_u32(&sh->resp_bytes, resp_bytes);
    barrier_store(impl->is_ic != 0u);
    cord_store_u32(&sh->resp_seq, req_seq);
    barrier_store(impl->is_ic != 0u);
    cord_store_u32(&sh->srv_busy, 0u);
    barrier_store(impl->is_ic != 0u);
    if (impl->is_ic == 0u) {
        futex_wake_all_u32(&sh->resp_seq);
    }
}

static int slot_pending_snapshot(const cord_svc_impl_t* impl, uint32_t s, uint32_t* out_seq) {
    const cord_svc_slot_hdr_t* sh = slot_hdr(impl, s);
    uint32_t req_seq = cord_load_u32(&sh->req_seq);
    uint32_t resp_seq;
    uint32_t busy;
    if ((req_seq & 1u) != 0u) {
        return 0;
    }
    resp_seq = cord_load_u32(&sh->resp_seq);
    if (req_seq == resp_seq) {
        return 0;
    }
    busy = cord_load_u32(&sh->srv_busy);
    if (busy != 0u) {
        return 0;
    }
    if (out_seq != NULL) {
        *out_seq = req_seq;
    }
    return 1;
}

static int32_t scan_request(cord_svc_impl_t* impl, cord_svc_token_t* out_tok, void* req_buf,
                            uint32_t req_cap_bytes, uint32_t* out_req_bytes) {
    uint32_t scan_try;

    for (scan_try = 0u; scan_try < CORD_SVC_SLOT_COUNT; ++scan_try) {
        cord_svc_slot_hdr_t* sh;
        uint32_t chosen = CORD_SVC_SLOT_COUNT;
        uint32_t req_seq = 0u;
        uint64_t best_ts = 0u;
        uint32_t s;
        uint32_t call_id;
        uint32_t req_bytes;
        uint32_t cpid;
        uint32_t tmo;

        barrier_load(impl->is_ic != 0u);
        /* 槽 0 安全急停永远最高优，直接优先检查 */
        if (slot_pending_snapshot(impl, 0u, &req_seq) != 0) {
            chosen = 0u;
        } else {
            /* 普通槽 1..7：按客户端提交时间戳 req_ts_mono_ns 最小者先服务（FIFO） */
            for (s = 1u; s < CORD_SVC_SLOT_COUNT; ++s) {
                uint32_t cand_seq = 0u;
                uint64_t ts;
                if (slot_pending_snapshot(impl, s, &cand_seq) == 0) {
                    continue;
                }
                ts = slot_req_ts_read(slot_hdr(impl, s));
                if (chosen == CORD_SVC_SLOT_COUNT || ts < best_ts) {
                    chosen = s;
                    best_ts = ts;
                    req_seq = cand_seq;
                }
            }
        }
        if (chosen >= CORD_SVC_SLOT_COUNT) {
            return CORD_ERR_AGAIN;
        }

        sh = slot_hdr(impl, chosen);
        /* 先置 srv_busy=1 + store-load 全屏障，再复核 req_seq（ARM64 必须 barrier_full） */
        cord_store_u32(&sh->srv_busy, 1u);
        barrier_full(impl->is_ic != 0u);
        if (cord_load_u32(&sh->req_seq) != req_seq) {
            cord_store_u32(&sh->srv_busy, 0u);
            barrier_store(impl->is_ic != 0u);
            continue;
        }
        /* 读-读屏障：确保随后读到的请求字段与载荷先于 req_seq 提交可见 */
        barrier_load(impl->is_ic != 0u);
        call_id = cord_load_u32(&sh->call_id);
        req_bytes = cord_load_u32(&sh->req_bytes);
        cpid = cord_load_u32(&sh->client_pid);
        tmo = cord_load_u32(&sh->timeout_ms);
        if (req_bytes > impl->max_payload_bytes || req_bytes > req_cap_bytes ||
            (req_bytes > 0u && req_buf == NULL)) {
            /* 超长请求自动回填 RANGE 并清 srv_busy，继续扫描其他槽 */
            finish_reply(impl, chosen, sh, call_id, (uint32_t)CORD_ERR_RANGE, req_seq, NULL, 0u);
            continue;
        }
        if (req_bytes > 0u) {
            copy_words32(req_buf, slot_req_buf(impl, chosen), req_bytes);
        }
        memset(out_tok, 0, sizeof(*out_tok));
        out_tok->struct_size = (uint32_t)sizeof(*out_tok);
        out_tok->slot_idx = chosen;
        out_tok->call_id = call_id;
        out_tok->req_seq = req_seq;
        out_tok->client_pid = cpid;
        out_tok->timeout_ms = tmo;
        if (out_req_bytes != NULL) {
            *out_req_bytes = req_bytes;
        }
        return CORD_OK;
    }
    return CORD_ERR_AGAIN;
}

int32_t cord_svc_poll_req(cord_svc_t* h, cord_svc_token_t* out_tok, void* req_buf, uint32_t req_cap_bytes,
                          uint32_t* out_req_bytes, uint32_t timeout_ms) {
    cord_svc_impl_t* impl;
    uint64_t deadline_ns;
    int32_t rc;

    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    impl = as_impl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    if (impl->is_server == 0u && impl->is_ic == 0u) {
        return CORD_ERR_PERM;
    }
    if (out_tok == NULL) {
        return CORD_ERR_INVAL;
    }
    if (req_buf == NULL && req_cap_bytes != 0u) {
        return CORD_ERR_INVAL;
    }
    deadline_ns = calc_deadline_ns(timeout_ms);
    for (;;) {
        uint64_t now_ns;
        uint64_t remain_ns;
        uint32_t slice_ms;
        if (cord_load_u32(&impl->hdr->superseded) != 0u) {
            return CORD_ERR_SESSION_CHANGED;
        }
        rc = scan_request(impl, out_tok, req_buf, req_cap_bytes, out_req_bytes);
        if (rc == CORD_OK) {
            return CORD_OK;
        }
        if (rc != CORD_ERR_AGAIN) {
            return rc;
        }
        if (timeout_ms == 0u) {
            return CORD_ERR_AGAIN;
        }
        now_ns = cord_now_mono_ns();
        if (now_ns >= deadline_ns) {
            return CORD_ERR_TIMEOUT;
        }
        remain_ns = deadline_ns - now_ns;
        slice_ms = (remain_ns < 1000000ULL) ? 1u : (uint32_t)(remain_ns / 1000000ULL);
        if (slice_ms > 50u) {
            slice_ms = 50u;
        }
        if (impl->is_ic != 0u) {
            sleep_us(CORD_SVC_POLL_SLEEP_US);
        } else {
            const uint32_t* addrs[CORD_SVC_SLOT_COUNT];
            uint32_t expected[CORD_SVC_SLOT_COUNT];
            uint32_t s;
            int pending = 0;
            for (s = 0u; s < CORD_SVC_SLOT_COUNT; ++s) {
                cord_svc_slot_hdr_t* sh = slot_hdr(impl, s);
                uint32_t cur_seq = cord_load_u32(&sh->req_seq);
                uint32_t resp_seq = cord_load_u32(&sh->resp_seq);
                addrs[s] = &sh->req_seq;
                expected[s] = cur_seq;
                /* 若有已提交但尚未接单的新请求，绝不进入睡眠，立即回扫 */
                if ((cur_seq & 1u) == 0u && cur_seq != resp_seq &&
                    cord_load_u32(&sh->srv_busy) == 0u) {
                    pending = 1;
                    break;
                }
            }
            if (pending != 0) {
                continue;
            }
            (void)futex_waitv_u32(addrs, expected, CORD_SVC_SLOT_COUNT, slice_ms);
        }
    }
}

int32_t cord_svc_reply(cord_svc_t* h, const cord_svc_token_t* tok, int32_t status, const void* resp,
                       uint32_t resp_bytes) {
    cord_svc_impl_t* impl;
    cord_svc_slot_hdr_t* sh;
    uint32_t s;

    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    impl = as_impl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    if (impl->is_server == 0u && impl->is_ic == 0u) {
        return CORD_ERR_PERM;
    }
    if (tok == NULL) {
        return CORD_ERR_INVAL;
    }
    s = tok->slot_idx;
    if (s >= CORD_SVC_SLOT_COUNT) {
        return CORD_ERR_INVAL;
    }
    if (resp == NULL && resp_bytes != 0u) {
        return CORD_ERR_INVAL;
    }
    if (resp_bytes > impl->max_payload_bytes) {
        return CORD_ERR_RANGE;
    }
    if (cord_load_u32(&impl->hdr->superseded) != 0u) {
        return CORD_ERR_SESSION_CHANGED;
    }
    sh = slot_hdr(impl, s);
    barrier_load(impl->is_ic != 0u);
    if (cord_load_u32(&sh->srv_busy) != 1u) {
        return CORD_ERR_INVAL;
    }
    {
        uint32_t cur_rseq = cord_load_u32(&sh->req_seq);
        uint32_t cancel_seq = tok->req_seq + 1u;
        if (cancel_seq == 0u) {
            cancel_seq = 1u;
        }
        /* srv_busy == 1 期间 try_acquire_slot 阻止任何新客户端进入该槽；
         * 若 cur_rseq 变为 cancel_seq，只可能是已超时的原客户端留下的取消奇号，
         * 仍须走 finish_reply 写回 resp_seq 并清零 srv_busy 以释放槽位。 */
        if (cur_rseq != tok->req_seq && cur_rseq != cancel_seq) {
            return CORD_ERR_INVAL;
        }
    }
    finish_reply(impl, s, sh, tok->call_id, (uint32_t)status, tok->req_seq, resp, resp_bytes);
    return CORD_OK;
}
