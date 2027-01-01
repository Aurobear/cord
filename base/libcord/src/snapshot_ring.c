/**
 * @file snapshot_ring.c
 * @brief SNAPSHOT_RING 单步确定性写、10us 有界无锁读与 read_next 套圈统计。
 *
 * 唯一职责：定长高速快照环的 create/open/close/get_info/write/read_latest/
 * read_next/wait 实现。写入严格无 RMW，读取自旋严格有界，单写者由 F_OFD 锁保证。
 */

#include "cord/channel.h"
#include "internal.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#define CORD_CHAN_IMPL_MAGIC 0x43484E49u /* 'CHNI' */
#define CORD_CHAN_OPTS_MIN 60u
#define CORD_CHAN_GEOM_HDR 192u

typedef struct cord_chan_impl_s {
    uint32_t magic;
    uint32_t write_mode;
    uint32_t is_ic;
    uint32_t flags;
    uint32_t locked;
    int32_t lock_fd;
    int32_t shm_fd;
    off_t lock_start;
    off_t lock_len;
    uint32_t shm_instance_id;
    uint32_t slot_stride_bytes;
    uint32_t slot_count;
    uint32_t ring_depth;
    uint32_t frame_stride;
    uint32_t max_payload;
    uint32_t total_size_bytes;
    uint32_t map_bytes;
    uint32_t write_seq_local;
    uint32_t heartbeat_local;
    cord_shm_hdr_t* hdr;
    uint8_t* map_base;
    ic_mapping_t ic;
} cord_chan_impl_t;

CORD_STATIC_ASSERT(sizeof(cord_chan_impl_t) <= sizeof(cord_chan_t), "cord_chan_impl_t exceeds cord_chan_t");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_chan_impl_t) <= CORD_ALIGNOF(cord_chan_t),
                   "cord_chan_impl_t alignment exceeds cord_chan_t");

static cord_chan_impl_t* as_impl(cord_chan_t* h) { return (cord_chan_impl_t*)(void*)h->_opaque; }

static const cord_chan_impl_t* as_cimpl(const cord_chan_t* h) {
    return (const cord_chan_impl_t*)(const void*)h->_opaque;
}

static int handle_valid(const cord_chan_impl_t* impl) {
    return (impl != NULL) && (impl->magic == CORD_CHAN_IMPL_MAGIC) && (impl->hdr != NULL) &&
           (impl->map_base != NULL);
}

static int32_t compute_geometry(uint32_t slot_stride, uint32_t slot_count, uint32_t ring_depth,
                                uint32_t* out_frame_stride, uint32_t* out_max_payload, uint32_t* out_total) {
    uint64_t payload64;
    uint64_t raw;
    uint64_t stride64;
    uint64_t total64;

    if (slot_stride == 0u || (slot_stride & 7u) != 0u) {
        return CORD_ERR_INVAL;
    }
    if (slot_count == 0u) {
        return CORD_ERR_INVAL;
    }
    if (ring_depth < 4u || !is_pow2_u32(ring_depth)) {
        return CORD_ERR_INVAL;
    }
    payload64 = (uint64_t)slot_stride * (uint64_t)slot_count;
    if (payload64 > 0xFFFFFFFFull) {
        return CORD_ERR_RANGE;
    }
    raw = 64ull + payload64;
    if (raw > 0xFFFFFFFFull) {
        return CORD_ERR_RANGE;
    }
    stride64 = (raw + 63ull) & ~63ull;
    if (stride64 > 0xFFFFFFFFull) {
        return CORD_ERR_RANGE;
    }
    total64 = (uint64_t)CORD_CHAN_GEOM_HDR + ((uint64_t)ring_depth * stride64);
    if (total64 > 0xFFFFFFFFull) {
        return CORD_ERR_RANGE;
    }
    *out_frame_stride = (uint32_t)stride64;
    *out_max_payload = (uint32_t)payload64;
    *out_total = (uint32_t)total64;
    return CORD_OK;
}

static cord_snap_slot_hdr_t* slot_at(const cord_chan_impl_t* impl, uint32_t idx) {
    size_t off = (size_t)CORD_CHAN_GEOM_HDR + ((size_t)idx * (size_t)impl->frame_stride);
    return (cord_snap_slot_hdr_t*)(void*)(impl->map_base + off);
}

static uint8_t* slot_payload(cord_snap_slot_hdr_t* slot) { return (uint8_t*)(void*)(slot + 1); }

static void mark_old_superseded(const char* shm_path) {
    int old_fd = -1;
    void* old_map = MAP_FAILED;
    uint32_t old_bytes = 0u;
    int32_t rc;

    rc = shm_open_existing(shm_path, 1, CORD_SHM_HDR_BYTES, &old_fd, &old_map, &old_bytes);
    if (rc != CORD_OK) {
        return;
    }
    if (old_bytes >= CORD_SHM_HDR_BYTES) {
        cord_shm_hdr_t* old_hdr = (cord_shm_hdr_t*)old_map;
        if (cord_load_u32(&old_hdr->magic) == CORD_SHM_MAGIC) {
            uint32_t incompat;
            cord_store_u32(&old_hdr->superseded, 1u);
            cord_barrier_local_store();
            incompat = cord_load_u32(&old_hdr->incompat_flags);
            if ((incompat & CORD_INCOMPAT_F_HAS_FUTEX) != 0u &&
                (incompat & (CORD_INCOMPAT_F_RT_NO_SYSCALL | CORD_INCOMPAT_F_IC_SHM)) == 0u) {
                uint32_t wake = cord_load_u32(&old_hdr->wake_word) + 1u;
                if (wake == 0u) {
                    wake = 1u;
                }
                cord_store_u32(&old_hdr->wake_word, wake);
                cord_barrier_local_store();
                futex_wake_all_u32(&old_hdr->wake_word);
            }
        }
    }
    (void)munmap(old_map, (size_t)old_bytes);
    (void)close(old_fd);
}

static int32_t read_slot(const cord_chan_impl_t* impl, uint32_t idx, void* dst, uint32_t dst_bytes,
                         cord_frame_meta_t* out_meta, uint64_t* deadline_ns) {
    cord_snap_slot_hdr_t* slot;
    uint8_t* payload;

    if (idx >= impl->ring_depth) {
        return CORD_ERR_BUSY;
    }
    slot = slot_at(impl, idx);
    payload = slot_payload(slot);

    for (;;) {
        uint32_t s1 = cord_load_u32(&slot->seqlock);
        uint32_t frame_seq;
        uint32_t payload_bytes;
        uint32_t frame_flags;
        uint32_t writer_session_id;
        uint64_t write_ns;
        uint32_t s2;

        if ((s1 & 1u) != 0u) {
            if (spin_expired(deadline_ns) != 0) {
                return CORD_ERR_BUSY;
            }
            cord_cpu_relax();
            continue;
        }
        barrier_load(impl->is_ic != 0u);
        frame_seq = cord_load_u32(&slot->frame_seq);
        write_ns = cord_load_u64(&slot->write_mono_ns);
        payload_bytes = cord_load_u32(&slot->payload_bytes);
        frame_flags = cord_load_u32(&slot->frame_flags);
        writer_session_id = cord_load_u32(&slot->writer_session_id);
        if (payload_bytes <= dst_bytes && payload_bytes <= impl->max_payload) {
            copy_words32(dst, payload, payload_bytes);
        }
        barrier_load(impl->is_ic != 0u);
        s2 = cord_load_u32(&slot->seqlock);
        if (s1 == s2) {
            if (payload_bytes > impl->max_payload) {
                return CORD_ERR_CORRUPT;
            }
            if (payload_bytes > dst_bytes) {
                return CORD_ERR_RANGE;
            }
            if (out_meta != NULL) {
                memset(out_meta, 0, sizeof(*out_meta));
                out_meta->write_mono_ns = write_ns;
                out_meta->frame_seq = frame_seq;
                out_meta->payload_bytes = payload_bytes;
                out_meta->frame_flags = frame_flags;
                out_meta->writer_session_id = writer_session_id;
            }
            return CORD_OK;
        }
        if (spin_expired(deadline_ns) != 0) {
            return CORD_ERR_BUSY;
        }
        cord_cpu_relax();
    }
}

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_chan_create(cord_chan_t* h, const char* name,
                                                        const cord_chan_opts_t* opts) {
    uint32_t flags;
    uint32_t struct_size;
    uint32_t frame_stride = 0u;
    uint32_t max_payload = 0u;
    uint32_t total = 0u;
    uint32_t incompat = 0u;
    int reader_owned;
    int32_t rc;
    char shm_path[CORD_PATH_MAX_BYTES];
    char lock_path[CORD_PATH_MAX_BYTES];
    char tmp_path[CORD_PATH_MAX_BYTES];
    int lock_fd = -1;
    int shm_fd = -1;
    void* map = MAP_FAILED;
    int locked = 0;
    off_t lock_start = 0;
    off_t lock_len = 0;
    cord_shm_hdr_t* hdr;
    cord_chan_impl_t* impl;
    size_t name_len;

    if (h == NULL || name == NULL || opts == NULL) {
        return CORD_ERR_INVAL;
    }
    memset(h, 0, sizeof(*h));
    tmp_path[0] = '\0';

    rc = name_validate(name);
    if (rc != CORD_OK) {
        return rc;
    }
    memcpy(&struct_size, opts, sizeof(struct_size));
    if (struct_size < 8u) {
        return CORD_ERR_INVAL;
    }
    memcpy(&flags, (const uint8_t*)opts + 4u, sizeof(flags));
    rc = opts_validate(opts, CORD_CHAN_OPTS_MIN, (uint32_t)sizeof(cord_chan_opts_t), flags,
                       CORD_CHAN_F_CREATE_READER_OWNED | CORD_CHAN_F_RT_NO_SYSCALL | CORD_CHAN_F_HAS_FUTEX);
    if (rc != CORD_OK) {
        return rc;
    }
    rc = compute_geometry(opts->slot_stride_bytes, opts->slot_count, opts->ring_depth, &frame_stride,
                          &max_payload, &total);
    if (rc != CORD_OK) {
        return rc;
    }
    if ((flags & CORD_CHAN_F_RT_NO_SYSCALL) != 0u) {
        incompat |= CORD_INCOMPAT_F_RT_NO_SYSCALL;
    }
    if ((flags & CORD_CHAN_F_HAS_FUTEX) != 0u) {
        incompat |= CORD_INCOMPAT_F_HAS_FUTEX;
    }
    reader_owned = ((flags & CORD_CHAN_F_CREATE_READER_OWNED) != 0u) ? 1 : 0;

    rc = path_shm(name, shm_path, sizeof(shm_path));
    if (rc != CORD_OK) {
        return rc;
    }
    rc = path_lock(name, lock_path, sizeof(lock_path));
    if (rc != CORD_OK) {
        return rc;
    }
    rc = lock_open_file(lock_path, &lock_fd);
    if (rc != CORD_OK) {
        return rc;
    }
    if (reader_owned != 0) {
        lock_start = 1;
        lock_len = 1;
    } else {
        lock_start = 0;
        lock_len = 1;
    }
    rc = lock_try_range(lock_fd, lock_start, lock_len);
    if (rc != CORD_OK) {
        goto err_lock_fd;
    }
    locked = 1;

    mark_old_superseded(shm_path);

    rc = shm_create_atomic(shm_path, total, &shm_fd, &map, tmp_path, sizeof(tmp_path));
    if (rc != CORD_OK) {
        goto err_unlock;
    }
    memset(map, 0, (size_t)total);
    hdr = (cord_shm_hdr_t*)map;
    cord_store_u32(&hdr->magic, CORD_SHM_MAGIC);
    cord_store_u32(&hdr->abi_version, CORD_ABI_VERSION);
    cord_store_u32(&hdr->hdr_size, CORD_SHM_HDR_BYTES);
    cord_store_u32(&hdr->kind, CORD_CH_SNAPSHOT_RING);
    cord_store_u32(&hdr->compat_flags, 0u);
    cord_store_u32(&hdr->incompat_flags, incompat);
    cord_store_u32(&hdr->shm_instance_id, rand_u32_nonzero());
    cord_store_u32(&hdr->max_readers, 0u);
    cord_store_u64(&hdr->layout_hash, opts->layout_hash);
    cord_store_u64(&hdr->schema_hash, opts->expected_schema_hash);
    cord_store_u32(&hdr->slot_stride_bytes, opts->slot_stride_bytes);
    cord_store_u32(&hdr->slot_count, opts->slot_count);
    cord_store_u32(&hdr->ring_depth, opts->ring_depth);
    cord_store_u32(&hdr->data_offset_bytes, CORD_CHAN_GEOM_HDR);
    cord_store_u32(&hdr->total_size_bytes, total);
    cord_store_u32(&hdr->lease_timeout_ms, 0u);
    name_len = strlen(name);
    memcpy(hdr->name, name, name_len + 1u);
    cord_store_u32(&hdr->write_seq, 0u);
    cord_store_u32(&hdr->latest_idx, 0xFFFFFFFFu);
    cord_store_u32(&hdr->wake_word, 0u);
    cord_store_u32(&hdr->superseded, 0u);
    cord_store_u32(&hdr->writer_pid, (reader_owned != 0) ? 0u : (uint32_t)getpid());
    cord_store_u32(&hdr->writer_heartbeat, 0u);
    cord_store_u32(&hdr->writer_session_id, (reader_owned != 0) ? 0u : 1u);
    cord_barrier_local_full();

    if (reader_owned != 0) {
        if (mprotect(map, (size_t)total, PROT_READ) != 0) {
            rc = CORD_ERR_IO;
            goto err_tmp;
        }
    }
    rc = shm_publish_rename(tmp_path, shm_path);
    if (rc != CORD_OK) {
        goto err_tmp;
    }

    impl = as_impl(h);
    memset(impl, 0, sizeof(*impl));
    impl->magic = CORD_CHAN_IMPL_MAGIC;
    impl->write_mode = (reader_owned != 0) ? 0u : 1u;
    impl->is_ic = 0u;
    impl->flags = flags;
    impl->locked = 1u;
    impl->lock_fd = lock_fd;
    impl->shm_fd = shm_fd;
    impl->lock_start = lock_start;
    impl->lock_len = lock_len;
    impl->shm_instance_id = cord_load_u32(&hdr->shm_instance_id);
    impl->slot_stride_bytes = opts->slot_stride_bytes;
    impl->slot_count = opts->slot_count;
    impl->ring_depth = opts->ring_depth;
    impl->frame_stride = frame_stride;
    impl->max_payload = max_payload;
    impl->total_size_bytes = total;
    impl->map_bytes = total;
    impl->write_seq_local = 0u;
    impl->heartbeat_local = 0u;
    impl->hdr = hdr;
    impl->map_base = (uint8_t*)map;
    impl->ic.fd = -1;
    return CORD_OK;

err_tmp:
    if (tmp_path[0] != '\0') {
        (void)unlink(tmp_path);
    }
    if (map != MAP_FAILED) {
        (void)munmap(map, (size_t)total);
    }
    if (shm_fd >= 0) {
        (void)close(shm_fd);
    }
err_unlock:
    if (locked != 0 && lock_fd >= 0) {
        (void)lock_unlock_range(lock_fd, lock_start, lock_len);
    }
err_lock_fd:
    if (lock_fd >= 0) {
        (void)close(lock_fd);
    }
    return rc;
}

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_chan_open(cord_chan_t* h, const char* name,
                                                      const cord_chan_opts_t* opts) {
    uint32_t flags = 0u;
    uint64_t expected_schema = 0u;
    uint64_t expected_layout = 0u;
    uint64_t expected_ic_layout = 0u;
    uint64_t ic_base = 0u;
    uint32_t ic_bytes = 0u;
    int write_mode = 0;
    int is_ic = 0;
    int allow_ic = 0;
    int32_t rc;
    char shm_path[CORD_PATH_MAX_BYTES];
    char lock_path[CORD_PATH_MAX_BYTES];
    int lock_fd = -1;
    int shm_fd = -1;
    void* map = MAP_FAILED;
    int locked = 0;
    off_t lock_start = 0;
    off_t lock_len = 0;
    uint32_t file_bytes = 0u;
    cord_shm_hdr_t* hdr = NULL;
    ic_mapping_t icmap;
    uint32_t frame_stride = 0u;
    uint32_t max_payload = 0u;
    uint32_t total = 0u;
    uint32_t h_stride;
    uint32_t h_count;
    uint32_t h_depth;
    uint32_t sess;
    cord_chan_impl_t* impl;

    if (h == NULL || name == NULL) {
        return CORD_ERR_INVAL;
    }
    memset(h, 0, sizeof(*h));
    memset(&icmap, 0, sizeof(icmap));
    icmap.fd = -1;

    rc = name_validate(name);
    if (rc != CORD_OK) {
        return rc;
    }
    if (opts != NULL) {
        uint32_t struct_size = 0u;
        uint32_t allowed =
            CORD_CHAN_F_OPEN_WRITER | CORD_CHAN_F_RT_NO_SYSCALL | CORD_CHAN_F_HAS_FUTEX | CORD_CHAN_F_IC_SHM;
        memcpy(&struct_size, opts, sizeof(struct_size));
        if (struct_size < 8u) {
            return CORD_ERR_INVAL;
        }
        memcpy(&flags, (const uint8_t*)opts + 4u, sizeof(flags));
        rc = opts_validate(opts, CORD_CHAN_OPTS_MIN, (uint32_t)sizeof(cord_chan_opts_t), flags, allowed);
        if (rc != CORD_OK) {
            return rc;
        }
        expected_schema = opts->expected_schema_hash;
        expected_layout = opts->layout_hash;
        expected_ic_layout = opts->ic_layout_hash;
        ic_base = opts->ic_base_addr;
        ic_bytes = opts->ic_region_bytes;
        write_mode = ((flags & CORD_CHAN_F_OPEN_WRITER) != 0u) ? 1 : 0;
    }

    rc = path_shm(name, shm_path, sizeof(shm_path));
    if (rc != CORD_OK) {
        return rc;
    }
    if (write_mode != 0) {
        rc = path_lock(name, lock_path, sizeof(lock_path));
        if (rc != CORD_OK) {
            return rc;
        }
        rc = lock_open_file(lock_path, &lock_fd);
        if (rc != CORD_OK) {
            return rc;
        }
        lock_start = 0;
        lock_len = 1;
        rc = lock_try_range(lock_fd, lock_start, lock_len);
        if (rc != CORD_OK) {
            goto err_lock_fd;
        }
        locked = 1;
    }

    rc = shm_open_existing(shm_path, write_mode, CORD_SHM_HDR_BYTES, &shm_fd, &map, &file_bytes);
    if (rc != CORD_OK) {
        allow_ic = (opts != NULL && (flags & CORD_CHAN_F_IC_SHM) != 0u) ? 1 : 0;
#if CONFIG_CORD_IC_SHM == 1
        allow_ic = 1;
#endif
        if (rc == CORD_ERR_NOENT && allow_ic != 0) {
            rc = ic_shm_open_entry(name, CORD_CH_SNAPSHOT_RING, write_mode, ic_base, ic_bytes,
                                   expected_ic_layout, &icmap);
            if (rc != CORD_OK) {
                goto err_unlock;
            }
            is_ic = 1;
            hdr = (cord_shm_hdr_t*)icmap.entry_ptr;
            file_bytes = icmap.entry_bytes;
            if (hdr == NULL || file_bytes < CORD_SHM_HDR_BYTES) {
                rc = CORD_ERR_CORRUPT;
                goto err_ic;
            }
        } else {
            goto err_unlock;
        }
    } else {
        hdr = (cord_shm_hdr_t*)map;
    }

    rc = shm_validate_hdr(hdr, CORD_CH_SNAPSHOT_RING, file_bytes, expected_schema, expected_layout);
    if (rc != CORD_OK) {
        goto err_hdr;
    }
    h_stride = cord_load_u32(&hdr->slot_stride_bytes);
    h_count = cord_load_u32(&hdr->slot_count);
    h_depth = cord_load_u32(&hdr->ring_depth);
    rc = compute_geometry(h_stride, h_count, h_depth, &frame_stride, &max_payload, &total);
    if (rc != CORD_OK) {
        rc = CORD_ERR_CORRUPT;
        goto err_hdr;
    }
    if (cord_load_u32(&hdr->data_offset_bytes) != CORD_CHAN_GEOM_HDR ||
        cord_load_u32(&hdr->total_size_bytes) != total) {
        rc = CORD_ERR_CORRUPT;
        goto err_hdr;
    }
    if (opts != NULL) {
        if (opts->slot_stride_bytes != 0u && opts->slot_stride_bytes != h_stride) {
            rc = CORD_ERR_INVAL;
            goto err_hdr;
        }
        if (opts->slot_count != 0u && opts->slot_count != h_count) {
            rc = CORD_ERR_INVAL;
            goto err_hdr;
        }
        if (opts->ring_depth != 0u && opts->ring_depth != h_depth) {
            rc = CORD_ERR_INVAL;
            goto err_hdr;
        }
    }
    if (write_mode != 0) {
        sess = cord_load_u32(&hdr->writer_session_id);
        sess = sess + 1u;
        if (sess == 0u) {
            sess = 1u;
        }
        cord_store_u32(&hdr->writer_pid, (uint32_t)getpid());
        cord_store_u32(&hdr->writer_session_id, sess);
        barrier_store(is_ic);
    }

    impl = as_impl(h);
    memset(impl, 0, sizeof(*impl));
    impl->magic = CORD_CHAN_IMPL_MAGIC;
    impl->write_mode = (write_mode != 0) ? 1u : 0u;
    impl->is_ic = (is_ic != 0) ? 1u : 0u;
    impl->flags = flags;
    impl->locked = (locked != 0) ? 1u : 0u;
    impl->lock_fd = lock_fd;
    impl->shm_fd = (is_ic != 0) ? -1 : shm_fd;
    impl->lock_start = lock_start;
    impl->lock_len = lock_len;
    impl->shm_instance_id = cord_load_u32(&hdr->shm_instance_id);
    impl->slot_stride_bytes = h_stride;
    impl->slot_count = h_count;
    impl->ring_depth = h_depth;
    impl->frame_stride = frame_stride;
    impl->max_payload = max_payload;
    impl->total_size_bytes = total;
    impl->map_bytes = file_bytes;
    impl->write_seq_local = cord_load_u32(&hdr->write_seq);
    impl->heartbeat_local = cord_load_u32(&hdr->writer_heartbeat);
    impl->hdr = hdr;
    impl->map_base = (uint8_t*)hdr;
    impl->ic = icmap;
    return CORD_OK;

err_hdr:
    if (is_ic != 0) {
        goto err_ic;
    }
    goto err_local;
err_ic:
    ic_shm_close(&icmap);
    goto err_unlock;
err_local:
    if (map != MAP_FAILED) {
        (void)munmap(map, (size_t)file_bytes);
    }
    if (shm_fd >= 0) {
        (void)close(shm_fd);
    }
err_unlock:
    if (locked != 0 && lock_fd >= 0) {
        (void)lock_unlock_range(lock_fd, lock_start, lock_len);
    }
err_lock_fd:
    if (lock_fd >= 0) {
        (void)close(lock_fd);
    }
    return rc;
}

CORD_ABI_EXPORT void cord_chan_close(cord_chan_t* h) {
    cord_chan_impl_t* impl;
    if (h == NULL) {
        return;
    }
    impl = as_impl(h);
    if (impl->magic != CORD_CHAN_IMPL_MAGIC) {
        memset(h, 0, sizeof(*h));
        return;
    }
    if (impl->is_ic != 0u) {
        ic_shm_close(&impl->ic);
    } else if (impl->map_base != NULL) {
        (void)munmap((void*)impl->map_base, (size_t)impl->map_bytes);
    }
    if (impl->is_ic == 0u && impl->shm_fd >= 0) {
        (void)close(impl->shm_fd);
    }
    if (impl->lock_fd >= 0) {
        if (impl->locked != 0u) {
            (void)lock_unlock_range(impl->lock_fd, impl->lock_start, impl->lock_len);
        }
        (void)close(impl->lock_fd);
    }
    memset(h, 0, sizeof(*h));
}

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_chan_get_info(const cord_chan_t* h, cord_chan_info_t* out_info) {
    const cord_chan_impl_t* impl;
    const cord_shm_hdr_t* hdr;
    uint32_t struct_size = 0u;

    if (h == NULL || out_info == NULL) {
        return CORD_ERR_INVAL;
    }
    impl = as_cimpl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    memcpy(&struct_size, out_info, sizeof(struct_size));
    if (struct_size < (uint32_t)sizeof(cord_chan_info_t)) {
        return CORD_ERR_INVAL;
    }
    hdr = impl->hdr;
    barrier_load(impl->is_ic != 0u);
    memset(out_info, 0, sizeof(*out_info));
    out_info->struct_size = (uint32_t)sizeof(*out_info);
    out_info->abi_version = cord_load_u32(&hdr->abi_version);
    out_info->kind = cord_load_u32(&hdr->kind);
    out_info->compat_flags = cord_load_u32(&hdr->compat_flags);
    out_info->incompat_flags = cord_load_u32(&hdr->incompat_flags);
    out_info->shm_instance_id = cord_load_u32(&hdr->shm_instance_id);
    out_info->slot_stride_bytes = cord_load_u32(&hdr->slot_stride_bytes);
    out_info->slot_count = cord_load_u32(&hdr->slot_count);
    out_info->ring_depth = cord_load_u32(&hdr->ring_depth);
    out_info->total_size_bytes = cord_load_u32(&hdr->total_size_bytes);
    out_info->layout_hash = cord_load_u64(&hdr->layout_hash);
    out_info->schema_hash = cord_load_u64(&hdr->schema_hash);
    memcpy(out_info->name, hdr->name, CORD_NAME_MAX_BYTES);
    return CORD_OK;
}

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_chan_write(cord_chan_t* h, const void* src, uint32_t bytes,
                                                       const cord_frame_meta_t* meta) {
    cord_chan_impl_t* impl;
    cord_shm_hdr_t* hdr;
    cord_snap_slot_hdr_t* slot;
    uint8_t* payload;
    uint32_t next_seq;
    uint32_t idx;
    uint32_t old_seq;
    uint32_t odd;
    uint32_t even;
    uint32_t session;
    uint32_t incompat;
    uint32_t hb;
    uint64_t write_ns;

    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    if (src == NULL && bytes > 0u) {
        return CORD_ERR_INVAL;
    }
    impl = as_impl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    if (impl->write_mode == 0u) {
        return CORD_ERR_PERM;
    }
    hdr = impl->hdr;
    barrier_load(impl->is_ic != 0u);
    if (cord_load_u32(&hdr->superseded) != 0u) {
        return CORD_ERR_SESSION_CHANGED;
    }
    if (bytes > impl->max_payload) {
        return CORD_ERR_RANGE;
    }

    next_seq = impl->write_seq_local + 1u;
    if (next_seq == 0u) {
        next_seq = 1u;
    }
    idx = (next_seq - 1u) & (impl->ring_depth - 1u);
    slot = slot_at(impl, idx);
    payload = slot_payload(slot);

    old_seq = cord_load_u32(&slot->seqlock);
    odd = (old_seq & ~1u) + 1u;
    even = odd + 1u;
    if (even == 0u) {
        even = 2u;
    }
    cord_store_u32(&slot->seqlock, odd);
    barrier_store(impl->is_ic != 0u);
    write_ns = ((meta != NULL) && (meta->write_mono_ns != 0u)) ? meta->write_mono_ns : cord_now_mono_ns();
    session = cord_load_u32(&hdr->writer_session_id);
    cord_store_u32(&slot->frame_seq, next_seq);
    cord_store_u64(&slot->write_mono_ns, write_ns);
    cord_store_u32(&slot->payload_bytes, bytes);
    cord_store_u32(&slot->frame_flags, (meta != NULL) ? meta->frame_flags : 0u);
    cord_store_u32(&slot->writer_session_id, session);
    cord_store_u32(&slot->_pad_hdr, 0u);
    copy_words32(payload, src, bytes);
    barrier_store(impl->is_ic != 0u);
    cord_store_u32(&slot->seqlock, even);
    barrier_store(impl->is_ic != 0u);

    cord_store_u32(&hdr->latest_idx, idx);
    barrier_store(impl->is_ic != 0u);
    cord_store_u32(&hdr->write_seq, next_seq);
    hb = impl->heartbeat_local + 1u;
    impl->heartbeat_local = hb;
    cord_store_u32(&hdr->writer_heartbeat, hb);
    impl->write_seq_local = next_seq;

    incompat = cord_load_u32(&hdr->incompat_flags);
    if ((incompat & CORD_INCOMPAT_F_HAS_FUTEX) != 0u &&
        (incompat & (CORD_INCOMPAT_F_RT_NO_SYSCALL | CORD_INCOMPAT_F_IC_SHM)) == 0u) {
        cord_store_u32(&hdr->wake_word, next_seq);
        barrier_store(impl->is_ic != 0u);
        futex_wake_all_u32(&hdr->wake_word);
    }
    return CORD_OK;
}

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_chan_read_latest(cord_chan_t* h, void* dst, uint32_t dst_bytes,
                                                             cord_frame_meta_t* out_meta) {
    const cord_chan_impl_t* impl;
    uint32_t write_seq;
    uint32_t idx;
    uint64_t deadline = 0u;
    cord_frame_meta_t meta;
    int32_t rc;

    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    if (dst == NULL && dst_bytes > 0u) {
        return CORD_ERR_INVAL;
    }
    impl = as_cimpl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    barrier_load(impl->is_ic != 0u);
    if (cord_load_u32(&impl->hdr->superseded) != 0u) {
        return CORD_ERR_SESSION_CHANGED;
    }
    write_seq = cord_load_u32(&impl->hdr->write_seq);
    if (write_seq == 0u) {
        return CORD_ERR_AGAIN;
    }
    barrier_load(impl->is_ic != 0u);
    idx = cord_load_u32(&impl->hdr->latest_idx);
    memset(&meta, 0, sizeof(meta));
    rc = read_slot(impl, idx, dst, dst_bytes, &meta, &deadline);
    if (rc != CORD_OK) {
        return rc;
    }
    if (out_meta != NULL) {
        *out_meta = meta;
    }
    return CORD_OK;
}

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_chan_read_next(cord_chan_t* h, cord_cursor_t* cur, void* dst,
                                                           uint32_t dst_bytes, cord_frame_meta_t* out_meta,
                                                           uint32_t* out_missed) {
    const cord_chan_impl_t* impl;
    uint32_t cursor_seq;
    uint32_t missed = 0u;
    uint32_t safe_window;
    uint64_t deadline = 0u;
    cord_frame_meta_t meta;
    int32_t rc;

    if (h == NULL || cur == NULL) {
        return CORD_ERR_INVAL;
    }
    if (dst == NULL && dst_bytes > 0u) {
        return CORD_ERR_INVAL;
    }
    if (out_missed != NULL) {
        *out_missed = 0u;
    }
    impl = as_cimpl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    barrier_load(impl->is_ic != 0u);
    if (cord_load_u32(&impl->hdr->superseded) != 0u) {
        return CORD_ERR_SESSION_CHANGED;
    }
    /* 跨 SHM 重建实例复用旧游标时重置，避免静默跳过新段前 N 帧 */
    if (cur->reserved[0] != 0u && cur->reserved[0] != impl->shm_instance_id) {
        cur->initialized = 0u;
        cur->last_seq = 0u;
    }
    cur->reserved[0] = impl->shm_instance_id;
    safe_window = impl->ring_depth - 2u;

    if (cur->initialized == 0u) {
        for (;;) {
            uint32_t wseq = cord_load_u32(&impl->hdr->write_seq);
            uint32_t target;
            uint32_t idx;
            if (wseq == 0u) {
                return CORD_ERR_AGAIN;
            }
            target = wseq;
            idx = (target - 1u) & (impl->ring_depth - 1u);
            memset(&meta, 0, sizeof(meta));
            rc = read_slot(impl, idx, dst, dst_bytes, &meta, &deadline);
            if (rc != CORD_OK) {
                return rc;
            }
            if (meta.frame_seq == target) {
                cur->initialized = 1u;
                cur->last_seq = target;
                if (out_meta != NULL) {
                    *out_meta = meta;
                }
                if (out_missed != NULL) {
                    *out_missed = 0u;
                }
                return CORD_OK;
            }
            if (spin_expired(&deadline) != 0) {
                return CORD_ERR_BUSY;
            }
            cord_cpu_relax();
        }
    }

    cursor_seq = cur->last_seq;
    for (;;) {
        uint32_t wseq = cord_load_u32(&impl->hdr->write_seq);
        uint32_t lag = wseq - cursor_seq;
        uint32_t target;
        uint32_t idx;

        if (lag == 0u) {
            return CORD_ERR_AGAIN;
        }
        if (lag > safe_window) {
            uint32_t skip_target = wseq - safe_window + 1u;
            uint32_t skip;
            if (skip_target == 0u) {
                skip_target = 1u;
            }
            skip = skip_target - cursor_seq - 1u;
            if (skip > 0u) {
                missed += skip;
            }
            cursor_seq = skip_target - 1u;
            target = skip_target;
        } else {
            target = cursor_seq + 1u;
            if (target == 0u) {
                target = 1u;
            }
        }
        idx = (target - 1u) & (impl->ring_depth - 1u);
        memset(&meta, 0, sizeof(meta));
        rc = read_slot(impl, idx, dst, dst_bytes, &meta, &deadline);
        if (rc != CORD_OK) {
            return rc;
        }
        if (meta.frame_seq == target) {
            cur->initialized = 1u;
            cur->last_seq = target;
            if (out_meta != NULL) {
                *out_meta = meta;
            }
            if (out_missed != NULL) {
                *out_missed = missed;
            }
            return CORD_OK;
        }
        if (spin_expired(&deadline) != 0) {
            return CORD_ERR_BUSY;
        }
        cord_cpu_relax();
    }
}

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_chan_wait(cord_chan_t* h, uint32_t last_seq,
                                                      uint32_t timeout_ms) {
    const cord_chan_impl_t* impl;
    uint32_t incompat;

    if (h == NULL) {
        return CORD_ERR_INVAL;
    }
    impl = as_cimpl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    incompat = cord_load_u32(&impl->hdr->incompat_flags);
    if ((incompat & (CORD_INCOMPAT_F_RT_NO_SYSCALL | CORD_INCOMPAT_F_IC_SHM)) != 0u) {
        return CORD_ERR_UNSUPPORTED;
    }
    if ((incompat & CORD_INCOMPAT_F_HAS_FUTEX) == 0u) {
        return CORD_ERR_UNSUPPORTED;
    }
    barrier_load(impl->is_ic != 0u);
    if (cord_load_u32(&impl->hdr->superseded) != 0u) {
        return CORD_ERR_SESSION_CHANGED;
    }
    if (cord_load_u32(&impl->hdr->write_seq) != last_seq) {
        return CORD_OK;
    }
    {
        int32_t rc = futex_wait_u32(&impl->hdr->wake_word, last_seq, timeout_ms);
        if (rc == CORD_OK) {
            barrier_load(impl->is_ic != 0u);
            if (cord_load_u32(&impl->hdr->superseded) != 0u) {
                return CORD_ERR_SESSION_CHANGED;
            }
        }
        return rc;
    }
}
