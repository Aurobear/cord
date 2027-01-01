/**
 * @file blob_pool.c
 * @brief BLOB_POOL 大包双向零拷贝租约池（仅 local_shm，跨线程句柄安全）。
 *
 * 唯一职责：实现 12 个 cord_blob_* 公开符号：页对齐槽池创建/打开、
 * Dekker 写序握手与读者钉住、基于 local_gen 的跨线程 ABA 防护以及 futex 等待。
 * 严禁堆分配、裸 assert、VLA、递归与 RMW 原子指令。
 */

#include "cord/blob.h"
#include "internal.h"

#include <pthread.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#define CORD_BLOB_IMPL_MAGIC 0x424C4F42u  /* "BLOB" */
#define CORD_BLOB_GEN_INVALID 0xFFFFFFFFu /* 本地无效代（奇，永不等于已发布偶 gen） */
#define CORD_BLOB_READER_NONE 0xFFFFFFFFu
#define CORD_BLOB_HDR_BYTES ((uint32_t)sizeof(cord_blob_hdr_t))
#define CORD_BLOB_MAX_ATTEMPTS 8u

/* 句柄内部实现（尺寸与对齐均有编译期闭锁） */
typedef struct cord_blob_impl_s {
    uint32_t magic;
    uint32_t is_writer;
    uint32_t has_futex;
    uint32_t shm_instance_id;
    uint32_t ring_depth;
    uint32_t max_readers;
    uint32_t slot_stride;
    uint32_t slot_cap;
    uint32_t data_offset;
    uint32_t reader_rows_off;
    uint32_t lease_timeout_ms;
    uint32_t reader_idx;
    uint32_t write_seq_local;
    int32_t writing_slot;
    int lock_fd;
    int shm_fd;
    void* map_base;
    uint32_t map_bytes;
    uint32_t _pad0;
    cord_shm_hdr_t* hdr;
    cord_blob_slot_meta_t* slot_meta;
    cord_blob_reader_row_t* reader_rows;
    pthread_mutex_t mu;
    uint32_t local_gen[CORD_BLOB_MAX_SLOTS];
    uint16_t local_refcnt[CORD_BLOB_MAX_SLOTS];
    uint32_t active_leases;
    uint32_t _pad1;
} cord_blob_impl_t;

CORD_STATIC_ASSERT(sizeof(cord_blob_impl_t) <= sizeof(cord_blob_t),
                   "cord_blob_impl_t must fit in cord_blob_t");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_blob_impl_t) <= CORD_ALIGNOF(cord_blob_t),
                   "cord_blob_impl_t alignment must fit cord_blob_t");

typedef struct cord_blob_layout_s {
    uint32_t reader_rows_off;
    uint32_t data_offset;
    uint32_t slot_stride;
    uint32_t slot_cap;
    uint32_t total_bytes;
} cord_blob_layout_t;

static cord_blob_impl_t* as_impl(cord_blob_t* h) { return (cord_blob_impl_t*)(void*)h->_opaque; }

static const cord_blob_impl_t* as_cimpl(const cord_blob_t* h) {
    return (const cord_blob_impl_t*)(const void*)h->_opaque;
}

static int handle_valid(const cord_blob_impl_t* impl) {
    return (impl != NULL) && (impl->magic == CORD_BLOB_IMPL_MAGIC);
}

/* 安全读取 opts：先只读 4B struct_size 校验足长，再拷贝到清零局部副本 */
static int32_t read_opts(const cord_blob_opts_t* opts, cord_blob_opts_t* out) {
    uint32_t sz = 0u;
    uint32_t allowed = CORD_BLOB_F_HAS_FUTEX;
    memset(out, 0, sizeof(*out));
    memcpy(&sz, opts, sizeof(sz));
    if (sz < (uint32_t)sizeof(cord_blob_opts_t)) {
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

static uint32_t now_ms32(void) { return (uint32_t)(cord_now_mono_ns() / 1000000ULL); }

static uint32_t gen_to_odd(uint32_t g) {
    uint32_t n = g + 1u;
    if ((n & 1u) == 0u) {
        n += 1u;
    }
    if (n == 0u) {
        n = 1u;
    }
    return n;
}

static uint32_t gen_to_even(uint32_t g) {
    uint32_t n = g + 1u;
    if ((n & 1u) != 0u) {
        n += 1u;
    }
    if (n == 0u) {
        n = 2u; /* 跳过 0，保持偶稳态 */
    }
    return n;
}

static int32_t compute_layout(uint32_t slot_bytes, uint32_t ring_depth, uint32_t max_readers,
                              cord_blob_layout_t* out) {
    uint64_t stride;
    uint64_t rows_end;
    uint64_t data_off;
    uint64_t total;

    if (slot_bytes < CORD_BLOB_HDR_BYTES || ring_depth < 2u || ring_depth > CORD_BLOB_MAX_SLOTS ||
        max_readers < 1u || max_readers > CORD_BLOB_MAX_READERS) {
        return CORD_ERR_INVAL;
    }
    stride = ((uint64_t)slot_bytes + 4095ULL) & ~4095ULL;
    if (stride > 0xFFFFFFFFULL) {
        return CORD_ERR_RANGE;
    }
    rows_end = (uint64_t)CORD_SHM_HDR_BYTES + (uint64_t)ring_depth * 64ULL + (uint64_t)max_readers * 320ULL;
    data_off = (rows_end + 4095ULL) & ~4095ULL;
    total = data_off + (uint64_t)ring_depth * stride;
    if (total > 0xFFFFFFFFULL) {
        return CORD_ERR_RANGE;
    }
    out->reader_rows_off = (uint32_t)((uint64_t)CORD_SHM_HDR_BYTES + (uint64_t)ring_depth * 64ULL);
    out->data_offset = (uint32_t)data_off;
    out->slot_stride = (uint32_t)stride;
    out->slot_cap = (uint32_t)(stride - (uint64_t)CORD_BLOB_HDR_BYTES);
    out->total_bytes = (uint32_t)total;
    return CORD_OK;
}

static uint8_t* slot_ptr(const cord_blob_impl_t* impl, uint32_t s) {
    return (uint8_t*)impl->map_base + (size_t)impl->data_offset + (size_t)s * (size_t)impl->slot_stride;
}

static void zero_slot_hdr(cord_blob_hdr_t* sh) {
    uint32_t* words = (uint32_t*)(void*)sh;
    uint32_t i;
    for (i = 0u; i < (uint32_t)(sizeof(cord_blob_hdr_t) / 4u); ++i) {
        cord_store_u32(&words[i], 0u);
    }
}

static void fill_lease(const cord_blob_impl_t* impl, uint32_t s, uint32_t g, cord_blob_lease_t* out) {
    memset(out, 0, sizeof(*out));
    out->struct_size = (uint32_t)sizeof(*out);
    out->shm_instance_id = impl->shm_instance_id;
    out->slot_idx = s;
    out->gen = g;
    out->payload_offset_bytes = impl->data_offset + s * impl->slot_stride + CORD_BLOB_HDR_BYTES;
    out->payload_bytes = cord_load_u32(&impl->slot_meta[s].payload_bytes);
}

static int row_alive(const cord_blob_impl_t* impl, uint32_t r) {
    if (r == impl->reader_idx) {
        return 1;
    }
    if (impl->lock_fd < 0) {
        return 0;
    }
    return lock_is_held(impl->lock_fd, (off_t)(1 + (int)r), (off_t)1) != 0;
}

static void init_reader_row(cord_blob_reader_row_t* row) {
    uint32_t old_epoch = cord_load_u32(&row->reader_epoch);
    uint32_t i;
    cord_store_u64(&row->pinned_mask, 0ULL);
    cord_store_u32(&row->reader_pid, (uint32_t)getpid());
    cord_store_u32(&row->reader_epoch, old_epoch + 1u);
    for (i = 0u; i < CORD_BLOB_MAX_SLOTS; ++i) {
        cord_store_u32(&row->lease_start_ms[i], 0u);
    }
    cord_barrier_local_store();
}

static int32_t claim_reader_row(int lock_fd, uint32_t max_readers, uint32_t* out_idx) {
    uint32_t r;
    for (r = 0u; r < max_readers; ++r) {
        if (lock_try_range(lock_fd, (off_t)(1 + (int)r), (off_t)1) == CORD_OK) {
            *out_idx = r;
            return CORD_OK;
        }
    }
    return CORD_ERR_BUSY;
}

/* 清理已死读者的残留位图：临时抢到其行锁后才清零，避免与同槽新读者竞态 */
static void cleanup_dead_readers(cord_blob_impl_t* impl) {
    uint32_t r;
    for (r = 0u; r < impl->max_readers; ++r) {
        if (r == impl->reader_idx) {
            continue;
        }
        if (lock_is_held(impl->lock_fd, (off_t)(1 + (int)r), (off_t)1) != 0) {
            continue;
        }
        if (lock_try_range(impl->lock_fd, (off_t)(1 + (int)r), (off_t)1) != CORD_OK) {
            continue;
        }
        {
            cord_blob_reader_row_t* row = &impl->reader_rows[r];
            uint32_t epoch = cord_load_u32(&row->reader_epoch);
            cord_store_u64(&row->pinned_mask, 0ULL);
            cord_store_u32(&row->reader_pid, 0u);
            cord_store_u32(&row->reader_epoch, epoch + 1u);
            cord_barrier_local_store();
        }
        (void)lock_unlock_range(impl->lock_fd, (off_t)(1 + (int)r), (off_t)1);
    }
}

/* 判定槽 s 是否被活读者钉住：活租约绝不强拆，绝不覆写正在读取的槽位 */
static int slot_pinned_fresh(const cord_blob_impl_t* impl, uint32_t s) {
    uint64_t bit = 1ULL << s;
    uint32_t r;
    for (r = 0u; r < impl->max_readers; ++r) {
        const cord_blob_reader_row_t* row = &impl->reader_rows[r];
        uint64_t mask;
        if (!row_alive(impl, r)) {
            continue;
        }
        mask = cord_load_u64(&row->pinned_mask);
        if ((mask & bit) != 0ULL) {
            return 1;
        }
    }
    return 0;
}

/* Dekker 读者钉住（必须在 impl->mu 保护下调用）；返回 OK 或 AGAIN */
static int32_t pin_slot(cord_blob_impl_t* impl, uint32_t s, uint32_t g) {
    cord_blob_reader_row_t* row;
    uint64_t bit = 1ULL << s;
    uint64_t mask;

    if ((g & 1u) != 0u || g == CORD_BLOB_GEN_INVALID) {
        return CORD_ERR_AGAIN;
    }
    if (impl->reader_idx >= impl->max_readers) {
        return CORD_ERR_PERM;
    }
    row = &impl->reader_rows[impl->reader_idx];

    if (impl->local_refcnt[s] > 0u) {
        uint32_t cur_gen = cord_load_u32(&impl->slot_meta[s].gen);
        if (cur_gen == impl->local_gen[s] && impl->local_gen[s] == g) {
            if (impl->local_refcnt[s] == UINT16_MAX) {
                return CORD_ERR_BUSY;
            }
            mask = cord_load_u64(&row->pinned_mask);
            if ((mask & bit) == 0ULL) {
                return CORD_ERR_AGAIN; /* 位图被超时驱逐清除而写者尚未完成换代 */
            }
            /* 复用已钉住槽时刷新起租时刻并复核同代已发布稳态（防超时误驱逐） */
            cord_store_u32(&row->lease_start_ms[s], now_ms32());
            cord_barrier_local_full();
            {
                uint32_t g2 = cord_load_u32(&impl->slot_meta[s].gen);
                uint32_t st2 = cord_load_u32(&impl->slot_meta[s].state);
                if (g2 != g || st2 != CORD_BLOB_SLOT_PUBLISHED) {
                    return CORD_ERR_AGAIN;
                }
            }
            impl->local_refcnt[s] = (uint16_t)(impl->local_refcnt[s] + 1u);
            impl->active_leases++;
            return CORD_OK;
        }
        /* 原租约已被驱逐换代：丢弃过期本地引用计数与代标记 */
        impl->local_refcnt[s] = 0u;
        impl->local_gen[s] = CORD_BLOB_GEN_INVALID;
    } else {
        impl->local_gen[s] = CORD_BLOB_GEN_INVALID;
    }

    cord_store_u32(&row->lease_start_ms[s], now_ms32());
    cord_barrier_local_store();
    mask = cord_load_u64(&row->pinned_mask);
    cord_store_u64(&row->pinned_mask, mask | bit);
    cord_barrier_local_full();

    {
        uint32_t g2 = cord_load_u32(&impl->slot_meta[s].gen);
        uint32_t st2 = cord_load_u32(&impl->slot_meta[s].state);
        if (g2 != g || st2 != CORD_BLOB_SLOT_PUBLISHED) {
            mask = cord_load_u64(&row->pinned_mask);
            cord_store_u64(&row->pinned_mask, mask & ~bit);
            cord_barrier_local_store();
            return CORD_ERR_AGAIN;
        }
    }
    impl->local_gen[s] = g;
    impl->local_refcnt[s] = 1u;
    impl->active_leases++;
    return CORD_OK;
}

static void release_impl_resources(cord_blob_impl_t* impl, int has_mutex) {
    if (has_mutex) {
        (void)pthread_mutex_destroy(&impl->mu);
    }
    if (impl->lock_fd >= 0) {
        if (impl->is_writer != 0u) {
            (void)lock_unlock_range(impl->lock_fd, (off_t)0, (off_t)1);
        }
        if (impl->reader_idx < impl->max_readers) {
            (void)lock_unlock_range(impl->lock_fd, (off_t)(1 + (int)impl->reader_idx), (off_t)1);
        }
        (void)close(impl->lock_fd);
        impl->lock_fd = -1;
    }
    if (impl->map_base != NULL && impl->map_base != MAP_FAILED && impl->map_bytes > 0u) {
        (void)munmap(impl->map_base, (size_t)impl->map_bytes);
        impl->map_base = NULL;
    }
    if (impl->shm_fd >= 0) {
        (void)close(impl->shm_fd);
        impl->shm_fd = -1;
    }
}

static void mark_old_superseded(const char* shm_path) {
    int old_fd = -1;
    void* old_map = MAP_FAILED;
    uint32_t old_bytes = 0u;
    if (shm_open_existing(shm_path, 1, CORD_SHM_HDR_BYTES, &old_fd, &old_map, &old_bytes) == CORD_OK) {
        if (old_bytes >= CORD_SHM_HDR_BYTES) {
            cord_shm_hdr_t* old_hdr = (cord_shm_hdr_t*)old_map;
            if (cord_load_u32(&old_hdr->magic) == CORD_SHM_MAGIC) {
                cord_store_u32(&old_hdr->superseded, 1u);
                cord_barrier_local_store();
                if ((cord_load_u32(&old_hdr->incompat_flags) & CORD_INCOMPAT_F_HAS_FUTEX) != 0u) {
                    uint32_t w = cord_load_u32(&old_hdr->wake_word) + 1u;
                    if (w == 0u) {
                        w = 1u;
                    }
                    cord_store_u32(&old_hdr->wake_word, w);
                    cord_barrier_local_store();
                    futex_wake_all_u32(&old_hdr->wake_word);
                }
            }
        }
        (void)munmap(old_map, (size_t)old_bytes);
        (void)close(old_fd);
    }
}

int32_t cord_blob_create(cord_blob_t* h, const char* name, const cord_blob_opts_t* opts) {
    char shm_path[CORD_PATH_MAX_BYTES];
    char lock_path[CORD_PATH_MAX_BYTES];
    char tmp_path[CORD_PATH_MAX_BYTES];
    cord_blob_layout_t lay;
    cord_blob_impl_t* impl;
    int32_t rc;
    int lock_fd = -1;
    int shm_fd = -1;
    void* base = MAP_FAILED;
    cord_blob_opts_t lo;
    uint32_t has_futex = 0u;
    uint32_t mrc;
    uint32_t li;

    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    memset(h, 0, sizeof(*h));
    impl = as_impl(h);
    for (li = 0u; li < CORD_BLOB_MAX_SLOTS; ++li) {
        impl->local_gen[li] = CORD_BLOB_GEN_INVALID;
    }
    if (name == NULL || opts == NULL) {
        return CORD_ERR_INVAL;
    }
    rc = name_validate(name);
    if (rc != CORD_OK) {
        return rc;
    }
    rc = read_opts(opts, &lo);
    if (rc != CORD_OK) {
        return rc;
    }
    rc = compute_layout(lo.slot_bytes, lo.ring_depth, lo.max_readers, &lay);
    if (rc != CORD_OK) {
        return rc;
    }
    if ((lo.flags & CORD_BLOB_F_HAS_FUTEX) != 0u) {
        has_futex = 1u;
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
    rc = lock_try_range(lock_fd, (off_t)0, (off_t)1);
    if (rc != CORD_OK) {
        rc = (rc == CORD_ERR_BUSY) ? CORD_ERR_BUSY : CORD_ERR_IO;
        goto err_lock_close;
    }

    mark_old_superseded(shm_path);

    rc = shm_create_atomic(shm_path, lay.total_bytes, &shm_fd, &base, tmp_path, sizeof(tmp_path));
    if (rc != CORD_OK) {
        base = MAP_FAILED;
        goto err_unlock_writer;
    }
    memset(base, 0, (size_t)lay.total_bytes);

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
        hdr->kind = CORD_CH_BLOB_POOL;
        hdr->compat_flags = 0u;
        hdr->incompat_flags = (has_futex != 0u) ? CORD_INCOMPAT_F_HAS_FUTEX : 0u;
        hdr->shm_instance_id = rand_u32_nonzero();
        hdr->max_readers = lo.max_readers;
        hdr->layout_hash = lo.layout_hash;
        hdr->schema_hash = lo.expected_schema_hash;
        hdr->slot_stride_bytes = lay.slot_stride;
        hdr->slot_count = lo.ring_depth;
        hdr->ring_depth = lo.ring_depth;
        hdr->data_offset_bytes = lay.data_offset;
        hdr->total_size_bytes = lay.total_bytes;
        hdr->lease_timeout_ms = lo.lease_timeout_ms;
        memcpy(hdr->name, name, nlen + 1u);
        cord_store_u32(&hdr->write_seq, 0u);
        cord_store_u32(&hdr->latest_idx, 0xFFFFFFFFu);
        cord_store_u32(&hdr->wake_word, 0u);
        cord_store_u32(&hdr->superseded, 0u);
        cord_store_u32(&hdr->writer_pid, (uint32_t)getpid());
        cord_store_u32(&hdr->writer_heartbeat, 0u);
        cord_store_u32(&hdr->writer_session_id, 1u);
    }
    cord_barrier_local_store();

    rc = shm_publish_rename(tmp_path, shm_path);
    if (rc != CORD_OK) {
        goto err_unlink_tmp;
    }

    impl->magic = CORD_BLOB_IMPL_MAGIC;
    impl->is_writer = 1u;
    impl->has_futex = has_futex;
    impl->ring_depth = lo.ring_depth;
    impl->max_readers = lo.max_readers;
    impl->slot_stride = lay.slot_stride;
    impl->slot_cap = lay.slot_cap;
    impl->data_offset = lay.data_offset;
    impl->reader_rows_off = lay.reader_rows_off;
    impl->lease_timeout_ms = lo.lease_timeout_ms;
    impl->reader_idx = CORD_BLOB_READER_NONE;
    impl->writing_slot = -1;
    impl->lock_fd = lock_fd;
    impl->shm_fd = shm_fd;
    impl->map_base = base;
    impl->map_bytes = lay.total_bytes;
    impl->hdr = (cord_shm_hdr_t*)base;
    impl->slot_meta = (cord_blob_slot_meta_t*)(void*)((uint8_t*)base + CORD_SHM_HDR_BYTES);
    impl->reader_rows = (cord_blob_reader_row_t*)(void*)((uint8_t*)base + lay.reader_rows_off);
    impl->shm_instance_id = impl->hdr->shm_instance_id;

    /* 写句柄不霸占读者槽：reader_idx 保持 NONE，读取 API 返回 CORD_ERR_PERM */
    mrc = (uint32_t)pthread_mutex_init(&impl->mu, NULL);
    if (mrc != 0u) {
        memset(h, 0, sizeof(*h));
        rc = CORD_ERR_IO;
        goto err_unmap;
    }
    return CORD_OK;

err_unlink_tmp:
    (void)unlink(tmp_path);
err_unmap:
    (void)munmap(base, (size_t)lay.total_bytes);
    base = MAP_FAILED;
    (void)close(shm_fd);
    shm_fd = -1;
err_unlock_writer:
    (void)lock_unlock_range(lock_fd, (off_t)0, (off_t)1);
err_lock_close:
    (void)close(lock_fd);
    return rc;
}

int32_t cord_blob_open(cord_blob_t* h, const char* name, const cord_blob_opts_t* opts) {
    char shm_path[CORD_PATH_MAX_BYTES];
    char lock_path[CORD_PATH_MAX_BYTES];
    cord_blob_layout_t lay;
    cord_blob_impl_t* impl;
    cord_shm_hdr_t* hdr;
    uint64_t exp_schema = 0ULL;
    uint64_t exp_layout = 0ULL;
    int32_t rc;
    int lock_fd = -1;
    int shm_fd = -1;
    void* base = MAP_FAILED;
    uint32_t file_bytes = 0u;
    uint32_t reader_idx = CORD_BLOB_READER_NONE;
    uint32_t mrc;
    cord_blob_opts_t lo;
    uint32_t li;

    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    memset(h, 0, sizeof(*h));
    impl = as_impl(h);
    for (li = 0u; li < CORD_BLOB_MAX_SLOTS; ++li) {
        impl->local_gen[li] = CORD_BLOB_GEN_INVALID;
    }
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
        exp_schema = lo.expected_schema_hash;
        exp_layout = lo.layout_hash;
    }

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
    rc = shm_validate_hdr(hdr, CORD_CH_BLOB_POOL, file_bytes, exp_schema, exp_layout);
    if (rc != CORD_OK) {
        goto err_unmap;
    }
    if (cord_load_u32(&hdr->superseded) != 0u) {
        rc = CORD_ERR_SESSION_CHANGED;
        goto err_unmap;
    }
    if (hdr->slot_stride_bytes < 4096u || (hdr->slot_stride_bytes % 4096u) != 0u) {
        rc = CORD_ERR_CORRUPT;
        goto err_unmap;
    }
    rc = compute_layout(hdr->slot_stride_bytes, hdr->ring_depth, hdr->max_readers, &lay);
    if (rc != CORD_OK) {
        rc = CORD_ERR_CORRUPT;
        goto err_unmap;
    }
    if (lay.data_offset != hdr->data_offset_bytes || lay.total_bytes != hdr->total_size_bytes ||
        hdr->total_size_bytes > file_bytes) {
        rc = CORD_ERR_CORRUPT;
        goto err_unmap;
    }
    rc = lock_open_file(lock_path, &lock_fd);
    if (rc != CORD_OK) {
        goto err_unmap;
    }
    rc = claim_reader_row(lock_fd, hdr->max_readers, &reader_idx);
    if (rc != CORD_OK) {
        goto err_lock_close;
    }

    impl->magic = CORD_BLOB_IMPL_MAGIC;
    impl->is_writer = 0u;
    impl->has_futex = ((hdr->incompat_flags & CORD_INCOMPAT_F_HAS_FUTEX) != 0u) ? 1u : 0u;
    impl->shm_instance_id = hdr->shm_instance_id;
    impl->ring_depth = hdr->ring_depth;
    impl->max_readers = hdr->max_readers;
    impl->slot_stride = lay.slot_stride;
    impl->slot_cap = lay.slot_cap;
    impl->data_offset = lay.data_offset;
    impl->reader_rows_off = lay.reader_rows_off;
    impl->lease_timeout_ms = hdr->lease_timeout_ms;
    impl->reader_idx = reader_idx;
    impl->writing_slot = -1;
    impl->lock_fd = lock_fd;
    impl->shm_fd = shm_fd;
    impl->map_base = base;
    impl->map_bytes = file_bytes;
    impl->hdr = hdr;
    impl->slot_meta = (cord_blob_slot_meta_t*)(void*)((uint8_t*)base + CORD_SHM_HDR_BYTES);
    impl->reader_rows = (cord_blob_reader_row_t*)(void*)((uint8_t*)base + lay.reader_rows_off);
    init_reader_row(&impl->reader_rows[reader_idx]);
    mrc = (uint32_t)pthread_mutex_init(&impl->mu, NULL);
    if (mrc != 0u) {
        memset(h, 0, sizeof(*h));
        rc = CORD_ERR_IO;
        goto err_unlock_reader;
    }
    return CORD_OK;

err_unlock_reader:
    (void)lock_unlock_range(lock_fd, (off_t)(1 + (int)reader_idx), (off_t)1);
err_lock_close:
    (void)close(lock_fd);
err_unmap:
    (void)munmap(base, (size_t)file_bytes);
    (void)close(shm_fd);
    return rc;
}

int32_t cord_blob_close(cord_blob_t* h) {
    cord_blob_impl_t* impl;
    uint32_t reader_idx;
    int has_mutex = 0;

    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    impl = as_impl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    if (pthread_mutex_lock(&impl->mu) != 0) {
        return CORD_ERR_IO;
    }
    if (impl->active_leases > 0u) {
        (void)pthread_mutex_unlock(&impl->mu);
        return CORD_ERR_ACTIVE_LEASES;
    }
    reader_idx = impl->reader_idx;
    if (reader_idx < impl->max_readers) {
        cord_store_u64(&impl->reader_rows[reader_idx].pinned_mask, 0ULL);
        cord_barrier_local_store();
    }
    has_mutex = 1;
    if (has_mutex) {
        (void)pthread_mutex_unlock(&impl->mu);
    }
    release_impl_resources(impl, 1);
    memset(h, 0, sizeof(*h));
    return CORD_OK;
}

int32_t cord_blob_get_info(const cord_blob_t* h, cord_blob_info_t* out_info) {
    const cord_blob_impl_t* impl;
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
    if (out_info->struct_size < (uint32_t)sizeof(cord_blob_info_t)) {
        return CORD_ERR_INVAL;
    }
    memset(out_info, 0, sizeof(*out_info));
    out_info->struct_size = (uint32_t)sizeof(*out_info);
    out_info->abi_version = impl->hdr->abi_version;
    out_info->shm_instance_id = impl->shm_instance_id;
    out_info->slot_bytes = impl->slot_stride;
    out_info->ring_depth = impl->ring_depth;
    out_info->max_readers = impl->max_readers;
    out_info->lease_timeout_ms = impl->lease_timeout_ms;
    out_info->total_size_bytes = impl->hdr->total_size_bytes;
    out_info->layout_hash = impl->hdr->layout_hash;
    out_info->schema_hash = impl->hdr->schema_hash;
    memcpy(out_info->name, impl->hdr->name, CORD_NAME_MAX_BYTES);
    return CORD_OK;
}

int32_t cord_blob_begin_write(cord_blob_t* h, uint32_t min_bytes, cord_blob_hdr_t** out_hdr,
                              void** out_payload, uint32_t* out_cap_bytes) {
    cord_blob_impl_t* impl;
    uint32_t depth;
    uint32_t attempt;
    uint64_t tried = 0ULL;

    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    impl = as_impl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    if (out_hdr == NULL || out_payload == NULL || out_cap_bytes == NULL) {
        return CORD_ERR_INVAL;
    }
    if (impl->is_writer == 0u) {
        return CORD_ERR_PERM;
    }
    if (impl->writing_slot >= 0) {
        return CORD_ERR_BUSY;
    }
    if (min_bytes > impl->slot_cap) {
        return CORD_ERR_RANGE;
    }
    if (cord_load_u32(&impl->hdr->superseded) != 0u) {
        return CORD_ERR_SESSION_CHANGED;
    }
    depth = impl->ring_depth;

    for (attempt = 0u; attempt < depth; ++attempt) {
        int32_t found = -1;
        int origin_published = 0;
        uint32_t i;
        uint32_t s;
        uint32_t latest;
        uint32_t odd_gen;
        uint8_t* slot_base;
        cord_blob_hdr_t* sh;

        /* 1. 优先选择 FREE 槽 */
        for (i = 0u; i < depth; ++i) {
            if ((tried & (1ULL << i)) != 0ULL) {
                continue;
            }
            if (cord_load_u32(&impl->slot_meta[i].state) == CORD_BLOB_SLOT_FREE) {
                found = (int32_t)i;
                break;
            }
        }

        /* 2. 否则回收最老的未钉住已发布槽（跳过 latest_idx；活租约绝不强拆） */
        if (found < 0) {
            uint32_t best_seq = 0u;
            cleanup_dead_readers(impl);
            latest = cord_load_u32(&impl->hdr->latest_idx);
            cord_barrier_local_load();
            for (i = 0u; i < depth; ++i) {
                uint32_t st;
                uint32_t g;
                uint32_t seq;
                if ((tried & (1ULL << i)) != 0ULL) {
                    continue;
                }
                if (depth > 1u && i == latest) {
                    continue;
                }
                st = cord_load_u32(&impl->slot_meta[i].state);
                if (st != CORD_BLOB_SLOT_PUBLISHED) {
                    continue;
                }
                g = cord_load_u32(&impl->slot_meta[i].gen);
                if ((g & 1u) != 0u) {
                    continue;
                }
                if (slot_pinned_fresh(impl, i) != 0) {
                    continue;
                }
                seq = cord_load_u32(&impl->slot_meta[i].frame_seq);
                if (found < 0 || (int32_t)(seq - best_seq) < 0) {
                    found = (int32_t)i;
                    best_seq = seq;
                    origin_published = 1;
                }
            }
        }
        if (found < 0) {
            return CORD_ERR_POOL_EXHAUSTED;
        }
        s = (uint32_t)found;

        /* 3. Dekker 写序握手：置奇 gen + RECLAIMING → 屏障 → 复扫读者钉住位 */
        uint32_t old_gen = cord_load_u32(&impl->slot_meta[s].gen);
        odd_gen = gen_to_odd(old_gen);
        cord_store_u32(&impl->slot_meta[s].gen, odd_gen);
        cord_store_u32(&impl->slot_meta[s].state, CORD_BLOB_SLOT_RECLAIMING);
        cord_barrier_local_full();
        if (slot_pinned_fresh(impl, s) != 0) {
            /* Dekker 撞车：槽载荷未改动，已发布槽恢复原 old_gen 避免误报 LEASE_EVICTED */
            uint32_t restore_gen = (origin_published != 0) ? old_gen : gen_to_even(odd_gen);
            cord_store_u32(&impl->slot_meta[s].gen, restore_gen);
            cord_store_u32(&impl->slot_meta[s].state,
                           (origin_published != 0) ? CORD_BLOB_SLOT_PUBLISHED : CORD_BLOB_SLOT_FREE);
            cord_barrier_local_store();
            tried |= (1ULL << s);
            continue;
        }
        cord_store_u32(&impl->slot_meta[s].state, CORD_BLOB_SLOT_WRITING);
        cord_barrier_local_store();
        impl->writing_slot = (int32_t)s;
        slot_base = slot_ptr(impl, s);
        sh = (cord_blob_hdr_t*)(void*)slot_base;
        zero_slot_hdr(sh);
        *out_hdr = sh;
        *out_payload = (void*)(slot_base + CORD_BLOB_HDR_BYTES);
        *out_cap_bytes = impl->slot_cap;
        return CORD_OK;
    }
    return CORD_ERR_POOL_EXHAUSTED;
}

int32_t cord_blob_abort_write(cord_blob_t* h) {
    cord_blob_impl_t* impl;
    uint32_t s;
    uint32_t even_gen;

    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    impl = as_impl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    if (impl->is_writer == 0u) {
        return CORD_ERR_PERM;
    }
    if (impl->writing_slot < 0) {
        return CORD_ERR_INVAL;
    }
    s = (uint32_t)impl->writing_slot;
    even_gen = gen_to_even(cord_load_u32(&impl->slot_meta[s].gen));
    cord_store_u32(&impl->slot_meta[s].gen, even_gen);
    cord_store_u32(&impl->slot_meta[s].state, CORD_BLOB_SLOT_FREE);
    cord_barrier_local_store();
    impl->writing_slot = -1;
    return CORD_OK;
}

int32_t cord_blob_commit_write(cord_blob_t* h, uint32_t payload_bytes, uint32_t flags) {
    cord_blob_impl_t* impl;
    uint32_t s;
    uint32_t seq;
    uint32_t even_gen;
    cord_blob_slot_meta_t* meta;
    cord_blob_hdr_t* sh;

    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    impl = as_impl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    if (impl->is_writer == 0u) {
        return CORD_ERR_PERM;
    }
    if (impl->writing_slot < 0) {
        return CORD_ERR_INVAL;
    }
    if (payload_bytes > impl->slot_cap) {
        return CORD_ERR_RANGE;
    }
    s = (uint32_t)impl->writing_slot;
    seq = impl->write_seq_local + 1u;
    if (seq == 0u) {
        seq = 1u;
    }
    impl->write_seq_local = seq;
    meta = &impl->slot_meta[s];
    sh = (cord_blob_hdr_t*)(void*)slot_ptr(impl, s);

    cord_store_u32(&sh->payload_bytes, payload_bytes);
    cord_store_u32(&sh->frame_seq, seq);
    cord_store_u32(&sh->flags, flags);
    cord_store_u32(&meta->payload_bytes, payload_bytes);
    cord_store_u32(&meta->frame_seq, seq);
    cord_store_u64(&meta->commit_mono_ns, cord_now_mono_ns());
    cord_barrier_local_store();

    even_gen = gen_to_even(cord_load_u32(&meta->gen));
    cord_store_u32(&meta->gen, even_gen);
    cord_store_u32(&meta->state, CORD_BLOB_SLOT_PUBLISHED);
    cord_barrier_local_store();

    cord_store_u32(&impl->hdr->latest_idx, s);
    cord_barrier_local_store();
    cord_store_u32(&impl->hdr->write_seq, seq);
    cord_store_u32(&impl->hdr->writer_heartbeat, seq);
    if (impl->has_futex != 0u) {
        cord_store_u32(&impl->hdr->wake_word, seq);
    }
    cord_barrier_local_store();
    if (impl->has_futex != 0u) {
        futex_wake_all_u32(&impl->hdr->wake_word);
    }
    impl->writing_slot = -1;
    return CORD_OK;
}

int32_t cord_blob_acquire_latest(cord_blob_t* h, cord_blob_lease_t* out_lease) {
    cord_blob_impl_t* impl;
    int32_t rc;
    uint32_t s;
    uint32_t attempt;

    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    impl = as_impl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    if (out_lease == NULL) {
        return CORD_ERR_INVAL;
    }
    if (cord_load_u32(&impl->hdr->superseded) != 0u) {
        return CORD_ERR_SESSION_CHANGED;
    }
    if (cord_load_u32(&impl->hdr->write_seq) == 0u) {
        return CORD_ERR_AGAIN;
    }
    cord_barrier_local_load();
    for (attempt = 0u; attempt < CORD_BLOB_MAX_ATTEMPTS; ++attempt) {
        uint32_t st;
        uint32_t g;
        s = cord_load_u32(&impl->hdr->latest_idx);
        if (s >= impl->ring_depth) {
            return CORD_ERR_AGAIN;
        }
        if (pthread_mutex_lock(&impl->mu) != 0) {
            return CORD_ERR_IO;
        }
        cord_barrier_local_load();
        st = cord_load_u32(&impl->slot_meta[s].state);
        g = cord_load_u32(&impl->slot_meta[s].gen);
        if (st != CORD_BLOB_SLOT_PUBLISHED || (g & 1u) != 0u) {
            (void)pthread_mutex_unlock(&impl->mu);
            continue;
        }
        rc = pin_slot(impl, s, g);
        if (rc == CORD_OK) {
            fill_lease(impl, s, g, out_lease);
            (void)pthread_mutex_unlock(&impl->mu);
            return CORD_OK;
        }
        (void)pthread_mutex_unlock(&impl->mu);
        if (rc != CORD_ERR_AGAIN) {
            return rc;
        }
    }
    return CORD_ERR_AGAIN;
}

int32_t cord_blob_acquire_next(cord_blob_t* h, cord_cursor_t* cur, cord_blob_lease_t* out_lease,
                               uint32_t* out_missed) {
    cord_blob_impl_t* impl;
    int32_t rc;
    uint32_t attempt;

    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    impl = as_impl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    if (cur == NULL || out_lease == NULL) {
        return CORD_ERR_INVAL;
    }
    if (out_missed != NULL) {
        *out_missed = 0u;
    }
    if (cord_load_u32(&impl->hdr->superseded) != 0u) {
        return CORD_ERR_SESSION_CHANGED;
    }
    if (cur->reserved[0] != 0u && cur->reserved[0] != impl->shm_instance_id) {
        cur->initialized = 0u;
        cur->last_seq = 0u;
    }
    cur->reserved[0] = impl->shm_instance_id;
    for (attempt = 0u; attempt < CORD_BLOB_MAX_ATTEMPTS; ++attempt) {
        uint32_t s;
        uint32_t g;
        if (cur->initialized == 0u) {
            uint32_t st;
            if (cord_load_u32(&impl->hdr->write_seq) == 0u) {
                return CORD_ERR_AGAIN;
            }
            cord_barrier_local_load();
            s = cord_load_u32(&impl->hdr->latest_idx);
            if (s >= impl->ring_depth) {
                return CORD_ERR_AGAIN;
            }
            if (pthread_mutex_lock(&impl->mu) != 0) {
                return CORD_ERR_IO;
            }
            cord_barrier_local_load();
            st = cord_load_u32(&impl->slot_meta[s].state);
            g = cord_load_u32(&impl->slot_meta[s].gen);
            if (st != CORD_BLOB_SLOT_PUBLISHED || (g & 1u) != 0u) {
                (void)pthread_mutex_unlock(&impl->mu);
                continue;
            }
            rc = pin_slot(impl, s, g);
            if (rc == CORD_OK) {
                uint32_t actual_seq = cord_load_u32(&impl->slot_meta[s].frame_seq);
                if (actual_seq == 0u) {
                    (void)pthread_mutex_unlock(&impl->mu);
                    continue;
                }
                cur->last_seq = actual_seq;
                cur->initialized = 1u;
                if (out_missed != NULL) {
                    *out_missed = 0u;
                }
                fill_lease(impl, s, g, out_lease);
                (void)pthread_mutex_unlock(&impl->mu);
                return CORD_OK;
            }
            (void)pthread_mutex_unlock(&impl->mu);
            if (rc != CORD_ERR_AGAIN) {
                return rc;
            }
            continue;
        }

        /* initialized != 0：非取模线性扫描，取 frame_seq 严格大于 last_seq 的最小者 */
        if (pthread_mutex_lock(&impl->mu) != 0) {
            return CORD_ERR_IO;
        }
        {
            int32_t best = -1;
            uint32_t best_seq = 0u;
            uint32_t best_gen = 0u;
            uint32_t i;
            cord_barrier_local_load();
            for (i = 0u; i < impl->ring_depth; ++i) {
                uint32_t st = cord_load_u32(&impl->slot_meta[i].state);
                uint32_t gi;
                uint32_t sq;
                if (st != CORD_BLOB_SLOT_PUBLISHED) {
                    continue;
                }
                gi = cord_load_u32(&impl->slot_meta[i].gen);
                if ((gi & 1u) != 0u) {
                    continue;
                }
                cord_barrier_local_load();
                sq = cord_load_u32(&impl->slot_meta[i].frame_seq);
                if ((int32_t)(sq - cur->last_seq) <= 0) {
                    continue;
                }
                if (best < 0 || (int32_t)(sq - best_seq) < 0) {
                    best = (int32_t)i;
                    best_seq = sq;
                    best_gen = gi;
                }
            }
            if (best < 0) {
                (void)pthread_mutex_unlock(&impl->mu);
                return CORD_ERR_AGAIN;
            }
            s = (uint32_t)best;
            g = best_gen;
            rc = pin_slot(impl, s, g);
            if (rc == CORD_OK) {
                uint32_t actual_seq = cord_load_u32(&impl->slot_meta[s].frame_seq);
                if (actual_seq != best_seq) {
                    (void)pthread_mutex_unlock(&impl->mu);
                    continue;
                }
                {
                    uint32_t missed = (uint32_t)(actual_seq - cur->last_seq - 1u);
                    if (out_missed != NULL) {
                        *out_missed += missed;
                    }
                }
                cur->last_seq = actual_seq;
                fill_lease(impl, s, g, out_lease);
                (void)pthread_mutex_unlock(&impl->mu);
                return CORD_OK;
            }
            (void)pthread_mutex_unlock(&impl->mu);
            if (rc != CORD_ERR_AGAIN) {
                return rc;
            }
        }
    }
    return CORD_ERR_AGAIN;
}

int32_t cord_blob_view(const cord_blob_t* h, const cord_blob_lease_t* lease, const cord_blob_hdr_t** out_hdr,
                       const void** out_payload, uint32_t* out_bytes) {
    const cord_blob_impl_t* impl;
    uint32_t s;
    uint32_t st;
    uint32_t g;
    const uint8_t* slot_base;

    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    impl = as_cimpl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    if (lease == NULL) {
        return CORD_ERR_INVAL;
    }
    if (lease->shm_instance_id != impl->shm_instance_id) {
        return CORD_ERR_INVAL;
    }
    s = lease->slot_idx;
    if (s >= impl->ring_depth) {
        return CORD_ERR_INVAL;
    }
    if (cord_load_u32(&impl->hdr->superseded) != 0u) {
        return CORD_ERR_SESSION_CHANGED;
    }
    cord_barrier_local_load();
    st = cord_load_u32(&impl->slot_meta[s].state);
    g = cord_load_u32(&impl->slot_meta[s].gen);
    if (st != CORD_BLOB_SLOT_PUBLISHED || g != lease->gen || (g & 1u) != 0u) {
        return CORD_ERR_LEASE_EVICTED;
    }
    if (out_bytes != NULL) {
        uint32_t pb = cord_load_u32(&impl->slot_meta[s].payload_bytes);
        if (pb > impl->slot_cap) {
            return CORD_ERR_CORRUPT;
        }
        *out_bytes = pb;
    }
    slot_base =
        (const uint8_t*)impl->map_base + (size_t)impl->data_offset + (size_t)s * (size_t)impl->slot_stride;
    if (out_hdr != NULL) {
        *out_hdr = (const cord_blob_hdr_t*)(const void*)slot_base;
    }
    if (out_payload != NULL) {
        *out_payload = (const void*)(slot_base + CORD_BLOB_HDR_BYTES);
    }
    return CORD_OK;
}

int32_t cord_blob_release(cord_blob_t* h, cord_blob_lease_t* lease) {
    cord_blob_impl_t* impl;
    uint32_t s;
    int evicted = 0;

    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    impl = as_impl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    if (lease == NULL) {
        return CORD_ERR_INVAL;
    }
    if (lease->shm_instance_id != impl->shm_instance_id) {
        return CORD_ERR_INVAL;
    }
    s = lease->slot_idx;
    if (s >= impl->ring_depth) {
        return CORD_ERR_INVAL;
    }
    cord_barrier_local_load();
    if (pthread_mutex_lock(&impl->mu) != 0) {
        return CORD_ERR_IO;
    }
    if (impl->active_leases == 0u) {
        (void)pthread_mutex_unlock(&impl->mu);
        return CORD_ERR_INVAL;
    }
    if (lease->gen != impl->local_gen[s]) {
        /* 跨线程 ABA：旧代租约绝不能触碰新代 local_refcnt 与 pinned_mask */
        impl->active_leases--;
        memset(lease, 0, sizeof(*lease));
        (void)pthread_mutex_unlock(&impl->mu);
        return CORD_ERR_LEASE_EVICTED;
    }
    if (impl->local_refcnt[s] > 0u) {
        impl->local_refcnt[s] = (uint16_t)(impl->local_refcnt[s] - 1u);
    }
    impl->active_leases--;
    if (impl->local_refcnt[s] == 0u) {
        if (impl->reader_idx < impl->max_readers) {
            cord_blob_reader_row_t* row = &impl->reader_rows[impl->reader_idx];
            uint64_t mask = cord_load_u64(&row->pinned_mask);
            cord_store_u64(&row->pinned_mask, mask & ~(1ULL << s));
            cord_barrier_local_store();
        }
        impl->local_gen[s] = CORD_BLOB_GEN_INVALID;
    }
    if (cord_load_u32(&impl->slot_meta[s].gen) != lease->gen) {
        evicted = 1;
    }
    memset(lease, 0, sizeof(*lease));
    (void)pthread_mutex_unlock(&impl->mu);
    return (evicted != 0) ? CORD_ERR_LEASE_EVICTED : CORD_OK;
}

int32_t cord_blob_wait(cord_blob_t* h, uint32_t last_seq, uint32_t timeout_ms) {
    cord_blob_impl_t* impl;
    int32_t rc;

    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    impl = as_impl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    if (cord_load_u32(&impl->hdr->superseded) != 0u) {
        return CORD_ERR_SESSION_CHANGED;
    }
    if ((cord_load_u32(&impl->hdr->incompat_flags) & CORD_INCOMPAT_F_HAS_FUTEX) == 0u) {
        return CORD_ERR_UNSUPPORTED;
    }
    if (cord_load_u32(&impl->hdr->write_seq) != last_seq) {
        return CORD_OK;
    }
    rc = futex_wait_u32(&impl->hdr->wake_word, last_seq, timeout_ms);
    if (cord_load_u32(&impl->hdr->superseded) != 0u) {
        return CORD_ERR_SESSION_CHANGED;
    }
    return rc;
}
