/**
 * @file safety_page.c
 * @brief 1024B 多域全局安全状态页纯机制原读/分槽写实现。
 *
 * 唯一职责：cord/sys/safety/state 的创建/打开/关闭、纯无状态逐槽 seqlock 原读、
 * 全局行与单域槽写原语。库内不承载任何心跳判活、防抖或联锁策略。
 */

#include "cord/safety.h"
#include "internal.h"

#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#define CORD_SAFETY_IMPL_MAGIC 0x53414649u /* 'SAFI' */
#define CORD_SAFETY_OPTS_MIN 52u
#define CORD_SAFETY_MASK_ALL 0xFFFu
#define CORD_SAFETY_LOCK_CL1_LEN 13
#define CORD_SAFETY_DOMAIN_SPIN_BUDGET_NS 2000ULL /* 单域槽 2us，防单槽卡奇吃光整页 10us */

typedef struct cord_safety_impl_s {
    uint32_t magic;
    uint32_t write_mode;
    uint32_t is_ic;
    uint32_t writer_flags;
    uint32_t domain_id;
    uint32_t locked;
    int32_t lock_fd;
    int32_t shm_fd;
    off_t lock_start;
    off_t lock_len;
    uint32_t map_bytes;
    cord_safety_page_t* page;
    ic_mapping_t ic;
} cord_safety_impl_t;

CORD_STATIC_ASSERT(sizeof(cord_safety_impl_t) <= sizeof(cord_safety_t),
                   "cord_safety_impl_t exceeds cord_safety_t");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_safety_impl_t) <= CORD_ALIGNOF(cord_safety_t),
                   "cord_safety_impl_t alignment exceeds cord_safety_t");

static cord_safety_impl_t* as_impl(cord_safety_t* h) { return (cord_safety_impl_t*)(void*)h->_opaque; }

static const cord_safety_impl_t* as_cimpl(const cord_safety_t* h) {
    return (const cord_safety_impl_t*)(const void*)h->_opaque;
}

static int handle_valid(const cord_safety_impl_t* impl) {
    return (impl != NULL) && (impl->magic == CORD_SAFETY_IMPL_MAGIC) && (impl->page != NULL);
}

static int32_t validate_page(const cord_safety_page_t* pg, uint64_t expected_layout,
                             uint64_t expected_ic_layout) {
    uint32_t magic;
    uint32_t psize;
    uint32_t abi;
    uint32_t max_domains;
    uint32_t incompat;

    if (pg == NULL) {
        return CORD_ERR_INVAL;
    }
    magic = cord_load_u32(&pg->magic);
    if (magic != CORD_SAFETY_MAGIC) {
        return CORD_ERR_CORRUPT;
    }
    psize = cord_load_u32(&pg->page_size);
    if (psize != CORD_SAFETY_PAGE_BYTES) {
        return CORD_ERR_CORRUPT;
    }
    max_domains = cord_load_u32(&pg->max_domains);
    if (max_domains != CORD_SAFETY_MAX_DOMAINS) {
        return CORD_ERR_CORRUPT;
    }
    abi = cord_load_u32(&pg->abi_version);
    if ((abi >> 16) != CORD_ABI_MAJOR) {
        return CORD_ERR_ABI_MISMATCH;
    }
    incompat = cord_load_u32(&pg->incompat_flags);
    if ((incompat & ~CORD_INCOMPAT_F_IC_SHM) != 0u) {
        return CORD_ERR_INCOMPAT_FLAGS;
    }
    if (expected_layout != 0u && cord_load_u64(&pg->layout_hash) != expected_layout) {
        return CORD_ERR_LAYOUT_MISMATCH;
    }
    if (expected_ic_layout != 0u && cord_load_u64(&pg->ic_layout_hash) != expected_ic_layout) {
        return CORD_ERR_LAYOUT_MISMATCH;
    }
    return CORD_OK;
}

static void mark_old_superseded(const char* shm_path) {
    int old_fd = -1;
    void* old_map = MAP_FAILED;
    uint32_t old_bytes = 0u;
    int32_t rc;

    rc = shm_open_existing(shm_path, 1, CORD_SAFETY_PAGE_BYTES, &old_fd, &old_map, &old_bytes);
    if (rc != CORD_OK) {
        return;
    }
    if (old_bytes >= CORD_SAFETY_PAGE_BYTES) {
        cord_safety_page_t* old_pg = (cord_safety_page_t*)old_map;
        if (cord_load_u32(&old_pg->magic) == CORD_SAFETY_MAGIC) {
            cord_store_u32(&old_pg->global_estop_latch, 1u);
            cord_store_u32(&old_pg->superseded, 1u);
            cord_barrier_local_store();
        }
    }
    (void)munmap(old_map, (size_t)old_bytes);
    (void)close(old_fd);
}

static int read_cl1(const cord_safety_impl_t* impl, cord_global_safety_t* out, uint64_t* deadline_ns) {
    const cord_safety_page_t* pg = impl->page;

    for (;;) {
        uint32_t s1 = cord_load_u32(&pg->cl1_seqlock);
        uint32_t gsess;
        uint32_t glatch;
        uint32_t gesrc;
        uint32_t gproxy;
        uint32_t grev;
        uint64_t grx;
        uint32_t s2;

        if ((s1 & 1u) != 0u) {
            if (spin_expired(deadline_ns) != 0) {
                return 0;
            }
            cord_cpu_relax();
            continue;
        }
        barrier_load(impl->is_ic != 0u);
        gsess = cord_load_u32(&pg->global_session_id);
        glatch = cord_load_u32(&pg->global_estop_latch);
        gesrc = cord_load_u32(&pg->estop_source_mask);
        gproxy = cord_load_u32(&pg->proxy_flags);
        grev = cord_load_u32(&pg->state_revision);
        grx = cord_load_u64(&pg->proxy_rx_mono_ns);
        barrier_load(impl->is_ic != 0u);
        s2 = cord_load_u32(&pg->cl1_seqlock);
        if (s1 == s2) {
            memset(out, 0, sizeof(*out));
            out->struct_size = (uint32_t)sizeof(*out);
            out->flags = 0u;
            out->global_session_id = gsess;
            out->global_estop_latch = glatch;
            out->estop_source_mask = gesrc;
            out->proxy_flags = gproxy;
            out->state_revision = grev;
            out->proxy_rx_mono_ns = grx;
            return 1;
        }
        if (spin_expired(deadline_ns) != 0) {
            return 0;
        }
        cord_cpu_relax();
    }
}

static int domain_spin_expired(uint64_t* local_deadline_ns, uint64_t page_deadline_ns) {
    uint64_t now = cord_now_mono_ns();
    if (*local_deadline_ns == 0u) {
        *local_deadline_ns = now + CORD_SAFETY_DOMAIN_SPIN_BUDGET_NS;
    }
    return (now >= *local_deadline_ns) || (now >= page_deadline_ns);
}

static int read_domain(const cord_safety_impl_t* impl, uint32_t domain_id, cord_domain_safety_t* out,
                       uint64_t page_deadline_ns) {
    const cord_domain_slot_t* slot = &impl->page->domains[domain_id];
    uint64_t local_deadline_ns = 0u;

    for (;;) {
        uint32_t s1 = cord_load_u32(&slot->seqlock);
        uint32_t s_sess;
        uint32_t s_epoch;
        uint32_t s_fsm;
        uint32_t s_flags;
        uint32_t s_scope;
        uint32_t s_bits;
        uint32_t s_hb;
        uint32_t s_hbto;
        uint64_t s_last;
        uint32_t s_rev;
        uint32_t s2;

        if ((s1 & 1u) != 0u) {
            if (domain_spin_expired(&local_deadline_ns, page_deadline_ns) != 0) {
                return 0;
            }
            cord_cpu_relax();
            continue;
        }
        barrier_load(impl->is_ic != 0u);
        s_sess = cord_load_u32(&slot->domain_session_id);
        s_epoch = cord_load_u32(&slot->active_epoch);
        s_fsm = cord_load_u32(&slot->domain_fsm_state);
        s_flags = cord_load_u32(&slot->domain_flags);
        s_scope = cord_load_u32(&slot->fault_scope);
        s_bits = cord_load_u32(&slot->fault_summary_bits);
        s_hb = cord_load_u32(&slot->heartbeat);
        s_hbto = cord_load_u32(&slot->heartbeat_timeout_ms);
        s_last = cord_load_u64(&slot->last_update_mono_ns);
        s_rev = cord_load_u32(&slot->domain_revision);
        barrier_load(impl->is_ic != 0u);
        s2 = cord_load_u32(&slot->seqlock);
        if (s1 == s2) {
            memset(out, 0, sizeof(*out));
            out->struct_size = (uint32_t)sizeof(*out);
            out->flags = 0u;
            out->domain_session_id = s_sess;
            out->active_epoch = s_epoch;
            out->domain_fsm_state = s_fsm;
            out->domain_flags = s_flags;
            out->fault_scope = s_scope;
            out->fault_summary_bits = s_bits;
            out->heartbeat = s_hb;
            out->heartbeat_timeout_ms = s_hbto;
            out->last_update_mono_ns = s_last;
            out->domain_revision = s_rev;
            return 1;
        }
        if (domain_spin_expired(&local_deadline_ns, page_deadline_ns) != 0) {
            return 0;
        }
        cord_cpu_relax();
    }
}

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_safety_create(cord_safety_t* h, const char* name,
                                                          const cord_safety_opts_t* opts) {
    uint32_t flags;
    uint32_t struct_size;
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
    uint32_t i;
    cord_safety_page_t* pg;
    cord_safety_impl_t* impl;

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
    rc = opts_validate(opts, CORD_SAFETY_OPTS_MIN, (uint32_t)sizeof(cord_safety_opts_t), flags,
                       CORD_SAFETY_F_WRITER_GLOBAL | CORD_SAFETY_F_WRITER_PROXY);
    if (rc != CORD_OK) {
        return rc;
    }
    if ((flags & (CORD_SAFETY_F_WRITER_GLOBAL | CORD_SAFETY_F_WRITER_PROXY)) == 0u) {
        return CORD_ERR_INVAL;
    }
    if ((opts->active_domain_mask & ~CORD_SAFETY_MASK_ALL) != 0u) {
        return CORD_ERR_INVAL;
    }
    if ((opts->global_critical_mask & ~opts->active_domain_mask) != 0u) {
        return CORD_ERR_INVAL;
    }
    if ((opts->estop_only_mask & ~opts->active_domain_mask) != 0u) {
        return CORD_ERR_INVAL;
    }
    if ((opts->global_critical_mask & opts->estop_only_mask) != 0u) {
        return CORD_ERR_INVAL;
    }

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
    if ((flags & CORD_SAFETY_F_WRITER_PROXY) != 0u) {
        lock_start = 0;
        lock_len = CORD_SAFETY_LOCK_CL1_LEN;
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

    rc = shm_create_atomic(shm_path, CORD_SAFETY_PAGE_BYTES, &shm_fd, &map, tmp_path, sizeof(tmp_path));
    if (rc != CORD_OK) {
        goto err_unlock;
    }
    memset(map, 0, CORD_SAFETY_PAGE_BYTES);
    pg = (cord_safety_page_t*)map;
    cord_store_u32(&pg->magic, CORD_SAFETY_MAGIC);
    cord_store_u32(&pg->abi_version, CORD_ABI_VERSION);
    cord_store_u32(&pg->page_size, CORD_SAFETY_PAGE_BYTES);
    cord_store_u32(&pg->max_domains, CORD_SAFETY_MAX_DOMAINS);
    cord_store_u32(&pg->active_domain_mask, opts->active_domain_mask);
    cord_store_u32(&pg->global_critical_mask, opts->global_critical_mask);
    cord_store_u32(&pg->estop_only_mask, opts->estop_only_mask);
    cord_store_u32(&pg->incompat_flags, 0u);
    cord_store_u64(&pg->layout_hash, opts->layout_hash);
    cord_store_u64(&pg->ic_layout_hash, opts->ic_layout_hash);
    cord_store_u32(&pg->shm_instance_id, rand_u32_nonzero());
    cord_store_u32(&pg->cl1_seqlock, 0u);
    cord_store_u32(&pg->global_estop_latch, 0u);
    cord_store_u32(&pg->superseded, 0u);
    for (i = 0u; i < CORD_SAFETY_MAX_DOMAINS; ++i) {
        if ((opts->active_domain_mask & (1u << i)) != 0u) {
            cord_store_u32(&pg->domains[i].domain_id, i);
            cord_store_u32(&pg->domains[i].domain_flags, CORD_DOM_F_CMD_INHIBIT);
        }
    }
    cord_barrier_local_full();

    rc = shm_publish_rename(tmp_path, shm_path);
    if (rc != CORD_OK) {
        goto err_tmp;
    }

    impl = as_impl(h);
    memset(impl, 0, sizeof(*impl));
    impl->magic = CORD_SAFETY_IMPL_MAGIC;
    impl->write_mode = 1u;
    impl->is_ic = 0u;
    impl->writer_flags = flags;
    impl->domain_id = opts->domain_id;
    impl->locked = 1u;
    impl->lock_fd = lock_fd;
    impl->shm_fd = shm_fd;
    impl->lock_start = lock_start;
    impl->lock_len = lock_len;
    impl->map_bytes = CORD_SAFETY_PAGE_BYTES;
    impl->page = pg;
    impl->ic.fd = -1;
    return CORD_OK;

err_tmp:
    if (tmp_path[0] != '\0') {
        (void)unlink(tmp_path);
    }
    if (map != MAP_FAILED) {
        (void)munmap(map, CORD_SAFETY_PAGE_BYTES);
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

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_safety_open(cord_safety_t* h, const char* name,
                                                        const cord_safety_opts_t* opts) {
    uint32_t flags = 0u;
    uint64_t expected_layout = 0u;
    uint64_t expected_ic_layout = 0u;
    uint64_t ic_base = 0u;
    uint32_t ic_bytes = 0u;
    uint32_t domain_id = 0u;
    uint32_t writer_mask;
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
    cord_safety_page_t* pg = NULL;
    ic_mapping_t icmap;
    cord_safety_impl_t* impl;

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
        uint32_t allowed = CORD_SAFETY_F_WRITER_GLOBAL | CORD_SAFETY_F_WRITER_DOMAIN |
                           CORD_SAFETY_F_WRITER_PROXY | CORD_SAFETY_F_IC_SHM;
        memcpy(&struct_size, opts, sizeof(struct_size));
        if (struct_size < 8u) {
            return CORD_ERR_INVAL;
        }
        memcpy(&flags, (const uint8_t*)opts + 4u, sizeof(flags));
        rc = opts_validate(opts, CORD_SAFETY_OPTS_MIN, (uint32_t)sizeof(cord_safety_opts_t), flags, allowed);
        if (rc != CORD_OK) {
            return rc;
        }
        expected_layout = opts->layout_hash;
        expected_ic_layout = opts->ic_layout_hash;
        ic_base = opts->ic_base_addr;
        ic_bytes = opts->ic_region_bytes;
        domain_id = opts->domain_id;
    }
    writer_mask =
        flags & (CORD_SAFETY_F_WRITER_GLOBAL | CORD_SAFETY_F_WRITER_DOMAIN | CORD_SAFETY_F_WRITER_PROXY);
    if ((writer_mask & (writer_mask - 1u)) != 0u) {
        return CORD_ERR_INVAL;
    }
    write_mode = (writer_mask != 0u) ? 1 : 0;
    if ((writer_mask & CORD_SAFETY_F_WRITER_DOMAIN) != 0u) {
        if (domain_id >= CORD_SAFETY_MAX_DOMAINS) {
            return CORD_ERR_INVAL;
        }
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
        if ((writer_mask & CORD_SAFETY_F_WRITER_PROXY) != 0u) {
            lock_start = 0;
            lock_len = CORD_SAFETY_LOCK_CL1_LEN;
        } else if ((writer_mask & CORD_SAFETY_F_WRITER_DOMAIN) != 0u) {
            lock_start = (off_t)(1u + domain_id);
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
    }

    rc = shm_open_existing(shm_path, write_mode, CORD_SAFETY_PAGE_BYTES, &shm_fd, &map, &file_bytes);
    if (rc != CORD_OK) {
        allow_ic = (opts != NULL && (flags & CORD_SAFETY_F_IC_SHM) != 0u) ? 1 : 0;
#if CONFIG_CORD_IC_SHM == 1
        allow_ic = 1;
#endif
        if (rc == CORD_ERR_NOENT && allow_ic != 0) {
            rc = ic_shm_open_safety(write_mode, ic_base, ic_bytes, expected_ic_layout, &icmap);
            if (rc != CORD_OK) {
                goto err_unlock;
            }
            is_ic = 1;
            pg = (cord_safety_page_t*)icmap.entry_ptr;
            file_bytes = icmap.entry_bytes;
            if (pg == NULL || file_bytes < CORD_SAFETY_PAGE_BYTES) {
                rc = CORD_ERR_CORRUPT;
                goto err_ic;
            }
        } else {
            goto err_unlock;
        }
    } else {
        pg = (cord_safety_page_t*)map;
    }

    rc = validate_page(pg, expected_layout, expected_ic_layout);
    if (rc != CORD_OK) {
        goto err_page;
    }
    if (write_mode != 0 && (writer_mask & CORD_SAFETY_F_WRITER_DOMAIN) != 0u) {
        uint32_t active = cord_load_u32(&pg->active_domain_mask) & CORD_SAFETY_MASK_ALL;
        if ((active & (1u << domain_id)) == 0u) {
            rc = CORD_ERR_INVAL;
            goto err_page;
        }
    }

    impl = as_impl(h);
    memset(impl, 0, sizeof(*impl));
    impl->magic = CORD_SAFETY_IMPL_MAGIC;
    impl->write_mode = (write_mode != 0) ? 1u : 0u;
    impl->is_ic = (is_ic != 0) ? 1u : 0u;
    impl->writer_flags = flags;
    impl->domain_id = domain_id;
    impl->locked = (locked != 0) ? 1u : 0u;
    impl->lock_fd = lock_fd;
    impl->shm_fd = (is_ic != 0) ? -1 : shm_fd;
    impl->lock_start = lock_start;
    impl->lock_len = lock_len;
    impl->map_bytes = file_bytes;
    impl->page = pg;
    impl->ic = icmap;
    return CORD_OK;

err_page:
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

CORD_ABI_EXPORT void cord_safety_close(cord_safety_t* h) {
    cord_safety_impl_t* impl;
    if (h == NULL) {
        return;
    }
    impl = as_impl(h);
    if (impl->magic != CORD_SAFETY_IMPL_MAGIC) {
        memset(h, 0, sizeof(*h));
        return;
    }
    if (impl->is_ic != 0u) {
        ic_shm_close(&impl->ic);
    } else if (impl->page != NULL) {
        (void)munmap((void*)impl->page, (size_t)impl->map_bytes);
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

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_safety_get_info(const cord_safety_t* h,
                                                            cord_safety_info_t* out_info) {
    const cord_safety_impl_t* impl;
    const cord_safety_page_t* pg;
    uint32_t struct_size = 0u;

    if (h == NULL || out_info == NULL) {
        return CORD_ERR_INVAL;
    }
    impl = as_cimpl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    memcpy(&struct_size, out_info, sizeof(struct_size));
    if (struct_size < (uint32_t)sizeof(cord_safety_info_t)) {
        return CORD_ERR_INVAL;
    }
    pg = impl->page;
    barrier_load(impl->is_ic != 0u);
    memset(out_info, 0, sizeof(*out_info));
    out_info->struct_size = (uint32_t)sizeof(*out_info);
    out_info->abi_version = cord_load_u32(&pg->abi_version);
    out_info->max_domains = cord_load_u32(&pg->max_domains);
    out_info->active_domain_mask = cord_load_u32(&pg->active_domain_mask);
    out_info->global_critical_mask = cord_load_u32(&pg->global_critical_mask);
    out_info->estop_only_mask = cord_load_u32(&pg->estop_only_mask);
    out_info->shm_instance_id = cord_load_u32(&pg->shm_instance_id);
    out_info->layout_hash = cord_load_u64(&pg->layout_hash);
    out_info->ic_layout_hash = cord_load_u64(&pg->ic_layout_hash);
    return CORD_OK;
}

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_safety_read(const cord_safety_t* h,
                                                        cord_safety_snapshot_t* out_snap) {
    const cord_safety_impl_t* impl;
    const cord_safety_page_t* pg;
    uint32_t struct_size = 0u;
    uint32_t active_mask;
    uint32_t d;
    uint64_t deadline = 0u;
    cord_global_safety_t gtmp;
    cord_domain_safety_t dtmp;

    if (h == NULL || out_snap == NULL) {
        return CORD_ERR_INVAL;
    }
    impl = as_cimpl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    memcpy(&struct_size, out_snap, sizeof(struct_size));
    if (struct_size < (uint32_t)sizeof(cord_safety_snapshot_t)) {
        return CORD_ERR_INVAL;
    }
    pg = impl->page;
    memset(out_snap, 0, sizeof(*out_snap));
    out_snap->struct_size = (uint32_t)sizeof(*out_snap);

    barrier_load(impl->is_ic != 0u);
    if (cord_load_u32(&pg->superseded) != 0u) {
        return CORD_ERR_SESSION_CHANGED;
    }
    deadline = cord_now_mono_ns() + CORD_SPIN_BUDGET_NS;
    memset(&gtmp, 0, sizeof(gtmp));
    if (read_cl1(impl, &gtmp, &deadline) != 0) {
        out_snap->cl1_valid = 1u;
        out_snap->global = gtmp;
    }
    barrier_load(impl->is_ic != 0u);
    if (cord_load_u32(&pg->superseded) != 0u) {
        return CORD_ERR_SESSION_CHANGED;
    }

    active_mask = cord_load_u32(&pg->active_domain_mask) & CORD_SAFETY_MASK_ALL;
    for (d = 0u; d < CORD_SAFETY_MAX_DOMAINS; ++d) {
        if ((active_mask & (1u << d)) == 0u) {
            continue;
        }
        memset(&dtmp, 0, sizeof(dtmp));
        if (read_domain(impl, d, &dtmp, deadline) != 0) {
            out_snap->slot_valid_mask |= (1u << d);
            out_snap->domains[d] = dtmp;
        } else {
            out_snap->slot_busy_mask |= (1u << d);
        }
    }

    barrier_load(impl->is_ic != 0u);
    if (cord_load_u32(&pg->superseded) != 0u) {
        return CORD_ERR_SESSION_CHANGED;
    }
    return CORD_OK;
}

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_safety_write_global(cord_safety_t* h,
                                                                const cord_global_safety_t* st) {
    cord_safety_impl_t* impl;
    cord_safety_page_t* pg;
    uint32_t st_size = 0u;
    uint32_t old_seq;
    uint32_t base;
    uint32_t odd;
    uint32_t even;

    if (h == NULL || st == NULL) {
        return CORD_ERR_INVAL;
    }
    impl = as_impl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    memcpy(&st_size, st, sizeof(st_size));
    if (st_size < (uint32_t)sizeof(cord_global_safety_t)) {
        return CORD_ERR_INVAL;
    }
    if (impl->write_mode == 0u) {
        return CORD_ERR_PERM;
    }
    if ((impl->writer_flags & (CORD_SAFETY_F_WRITER_GLOBAL | CORD_SAFETY_F_WRITER_PROXY)) == 0u) {
        return CORD_ERR_PERM;
    }
    pg = impl->page;
    barrier_load(impl->is_ic != 0u);
    if (cord_load_u32(&pg->superseded) != 0u) {
        return CORD_ERR_SESSION_CHANGED;
    }

    old_seq = cord_load_u32(&pg->cl1_seqlock);
    base = old_seq & ~1u;
    odd = base + 1u;
    even = base + 2u;
    if (even == 0u) {
        even = 2u;
    }
    cord_store_u32(&pg->cl1_seqlock, odd);
    barrier_store(impl->is_ic != 0u);
    cord_store_u32(&pg->global_session_id, st->global_session_id);
    cord_store_u32(&pg->global_estop_latch, st->global_estop_latch);
    cord_store_u32(&pg->estop_source_mask, st->estop_source_mask);
    cord_store_u32(&pg->proxy_flags, st->proxy_flags);
    cord_store_u32(&pg->state_revision, st->state_revision);
    cord_store_u64(&pg->proxy_rx_mono_ns, st->proxy_rx_mono_ns);
    barrier_store(impl->is_ic != 0u);
    cord_store_u32(&pg->cl1_seqlock, even);
    barrier_store(impl->is_ic != 0u);
    return CORD_OK;
}

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_safety_write_domain(cord_safety_t* h, uint32_t domain_id,
                                                                const cord_domain_safety_t* st) {
    cord_safety_impl_t* impl;
    cord_safety_page_t* pg;
    cord_domain_slot_t* slot;
    uint32_t st_size = 0u;
    uint32_t active;
    uint32_t old_seq;
    uint32_t base;
    uint32_t odd;
    uint32_t even;
    uint32_t i;

    if (h == NULL || st == NULL) {
        return CORD_ERR_INVAL;
    }
    if (domain_id >= CORD_SAFETY_MAX_DOMAINS) {
        return CORD_ERR_INVAL;
    }
    impl = as_impl(h);
    if (!handle_valid(impl)) {
        return CORD_ERR_INVAL;
    }
    memcpy(&st_size, st, sizeof(st_size));
    if (st_size < (uint32_t)sizeof(cord_domain_safety_t)) {
        return CORD_ERR_INVAL;
    }
    if (impl->write_mode == 0u) {
        return CORD_ERR_PERM;
    }
    pg = impl->page;
    barrier_load(impl->is_ic != 0u);
    active = cord_load_u32(&pg->active_domain_mask) & CORD_SAFETY_MASK_ALL;
    if ((impl->writer_flags & CORD_SAFETY_F_WRITER_PROXY) != 0u) {
        if ((active & (1u << domain_id)) == 0u) {
            return CORD_ERR_INVAL;
        }
    } else if ((impl->writer_flags & CORD_SAFETY_F_WRITER_DOMAIN) != 0u) {
        if (domain_id != impl->domain_id) {
            return CORD_ERR_PERM;
        }
        if ((active & (1u << domain_id)) == 0u) {
            return CORD_ERR_INVAL;
        }
    } else {
        return CORD_ERR_PERM;
    }
    if (cord_load_u32(&pg->superseded) != 0u) {
        return CORD_ERR_SESSION_CHANGED;
    }

    slot = &pg->domains[domain_id];
    old_seq = cord_load_u32(&slot->seqlock);
    base = old_seq & ~1u;
    odd = base + 1u;
    even = base + 2u;
    if (even == 0u) {
        even = 2u;
    }
    cord_store_u32(&slot->seqlock, odd);
    barrier_store(impl->is_ic != 0u);
    cord_store_u32(&slot->domain_id, domain_id);
    cord_store_u32(&slot->domain_session_id, st->domain_session_id);
    cord_store_u32(&slot->active_epoch, st->active_epoch);
    cord_store_u32(&slot->domain_fsm_state, st->domain_fsm_state);
    cord_store_u32(&slot->domain_flags, st->domain_flags);
    cord_store_u32(&slot->fault_scope, st->fault_scope);
    cord_store_u32(&slot->fault_summary_bits, st->fault_summary_bits);
    cord_store_u32(&slot->heartbeat, st->heartbeat);
    cord_store_u32(&slot->heartbeat_timeout_ms, st->heartbeat_timeout_ms);
    cord_store_u64(&slot->last_update_mono_ns, st->last_update_mono_ns);
    cord_store_u32(&slot->domain_revision, st->domain_revision);
    for (i = 0u; i < 3u; ++i) {
        cord_store_u32(&slot->reserved[i], 0u);
    }
    barrier_store(impl->is_ic != 0u);
    cord_store_u32(&slot->seqlock, even);
    barrier_store(impl->is_ic != 0u);
    return CORD_OK;
}
