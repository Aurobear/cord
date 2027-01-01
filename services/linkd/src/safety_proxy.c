/**
 * @file safety_proxy.c
 * @brief 算力盒侧 12 域代理安全页：CL1 与 Slot[0..11] 写回、断流置 STALE 且不清锁存。
 */

#include "safety_proxy.h"

#include "cord/error.h"
#include "cord/shm_layout.h"

#include <string.h>

#define PROXY_WRITE_ATTEMPTS 3u

static void fill_proxy_opts(cord_safety_opts_t* opts) {
    memset(opts, 0, sizeof(*opts));
    opts->struct_size = (uint32_t)sizeof(*opts);
    opts->flags = CORD_SAFETY_F_WRITER_PROXY;
    opts->active_domain_mask = 0xFFFu;
    opts->global_critical_mask = 0xFFFu;
    opts->estop_only_mask = 0u;
}

static int32_t open_handle(linkd_safety_proxy_t* sp) {
    cord_safety_opts_t opts;
    int32_t rc;

    fill_proxy_opts(&opts);
    rc = cord_safety_open(&sp->handle, CORD_LINKD_SAFETY_NAME, &opts);
    if (rc == CORD_ERR_NOENT) {
        rc = cord_safety_create(&sp->handle, CORD_LINKD_SAFETY_NAME, &opts);
    }
    if (rc != CORD_OK) {
        return rc;
    }
    sp->opened = 1u;
    return CORD_OK;
}

static void reopen_handle(linkd_safety_proxy_t* sp) {
    if (sp->opened != 0u) {
        cord_safety_close(&sp->handle);
        sp->opened = 0u;
    }
}

static int32_t read_local_once(linkd_safety_proxy_t* sp, cord_safety_snapshot_t* out) {
    int32_t rc;
    memset(out, 0, sizeof(*out));
    out->struct_size = (uint32_t)sizeof(*out);
    rc = cord_safety_read(&sp->handle, out);
    if (rc == CORD_OK && out->cl1_valid != 0u) {
        sp->last_latch |= out->global.global_estop_latch;
        sp->last_source_mask |= out->global.estop_source_mask;
    }
    return rc;
}

static int32_t read_local(linkd_safety_proxy_t* sp, cord_safety_snapshot_t* out) {
    int32_t rc = read_local_once(sp, out);
    if (rc == CORD_ERR_SESSION_CHANGED) {
        reopen_handle(sp);
        rc = open_handle(sp);
        if (rc != CORD_OK) {
            return rc;
        }
        rc = read_local_once(sp, out);
    }
    return rc;
}

/* 冷启动/断流保守态：立即写入 PROXY_STALE，并按位或保留已有锁存与来源掩码 */
static int32_t write_stale_global(linkd_safety_proxy_t* sp) {
    uint32_t attempt;
    for (attempt = 0u; attempt < PROXY_WRITE_ATTEMPTS; ++attempt) {
        cord_safety_snapshot_t local;
        cord_global_safety_t global;
        int32_t rc = read_local(sp, &local);
        if (rc == CORD_ERR_SESSION_CHANGED) {
            reopen_handle(sp);
            rc = open_handle(sp);
            if (rc != CORD_OK) {
                return rc;
            }
            continue;
        }
        if (rc != CORD_OK) {
            return rc;
        }
        memset(&global, 0, sizeof(global));
        global.struct_size = (uint32_t)sizeof(global);
        global.global_session_id = local.global.global_session_id;
        global.global_estop_latch = local.global.global_estop_latch | sp->last_latch;
        global.estop_source_mask = local.global.estop_source_mask | sp->last_source_mask;
        global.proxy_flags = local.global.proxy_flags | CORD_SAFETY_F_PROXY_STALE;
        global.state_revision = local.global.state_revision;
        global.proxy_rx_mono_ns = local.global.proxy_rx_mono_ns;
        rc = cord_safety_write_global(&sp->handle, &global);
        if (rc == CORD_ERR_SESSION_CHANGED) {
            reopen_handle(sp);
            rc = open_handle(sp);
            if (rc != CORD_OK) {
                return rc;
            }
            continue;
        }
        if (rc == CORD_OK) {
            sp->stale = 1u;
        }
        return rc;
    }
    return CORD_ERR_SESSION_CHANGED;
}

CORD_NODISCARD int32_t linkd_safety_proxy_open(linkd_safety_proxy_t* sp, uint32_t timeout_ms) {
    int32_t rc;

    if (sp == NULL) {
        return CORD_ERR_INVAL;
    }
    memset(sp, 0, sizeof(*sp));
    sp->timeout_ms = (timeout_ms == 0u) ? 200u : timeout_ms;
    sp->opened_ns = cord_now_mono_ns();
    sp->last_rx_ns = sp->opened_ns;
    rc = open_handle(sp);
    if (rc != CORD_OK) {
        sp->opened = 0u;
        return rc;
    }
    rc = write_stale_global(sp);
    if (rc != CORD_OK) {
        reopen_handle(sp);
        return rc;
    }
    return CORD_OK;
}

void linkd_safety_proxy_close(linkd_safety_proxy_t* sp) {
    if (sp == NULL) {
        return;
    }
    if (sp->opened != 0u) {
        cord_safety_close(&sp->handle);
    }
    memset(sp, 0, sizeof(*sp));
}

static int32_t write_snapshot(linkd_safety_proxy_t* sp, const cord_safety_snapshot_t* remote, uint64_t now_ns,
                              uint32_t* out_latch) {
    uint32_t attempt;

    for (attempt = 0u; attempt < PROXY_WRITE_ATTEMPTS; ++attempt) {
        cord_safety_snapshot_t local;
        cord_safety_info_t info;
        cord_global_safety_t global;
        uint32_t active_mask;
        uint32_t valid_mask;
        uint32_t d;
        int retry = 0;
        int32_t rc = read_local(sp, &local);

        if (rc == CORD_ERR_SESSION_CHANGED) {
            reopen_handle(sp);
            rc = open_handle(sp);
            if (rc != CORD_OK) {
                return rc;
            }
            continue;
        }
        if (rc != CORD_OK) {
            return rc;
        }
        memset(&info, 0, sizeof(info));
        info.struct_size = (uint32_t)sizeof(info);
        rc = cord_safety_get_info(&sp->handle, &info);
        if (rc != CORD_OK) {
            return rc;
        }
        active_mask = info.active_domain_mask & 0xFFFu;
        valid_mask = remote->slot_valid_mask & active_mask;
        for (d = 0u; d < CORD_SAFETY_MAX_DOMAINS; ++d) {
            cord_domain_safety_t dom;
            if ((valid_mask & (1u << d)) == 0u) {
                continue;
            }
            dom = remote->domains[d];
            dom.struct_size = (uint32_t)sizeof(dom);
            rc = cord_safety_write_domain(&sp->handle, d, &dom);
            if (rc == CORD_ERR_SESSION_CHANGED) {
                reopen_handle(sp);
                rc = open_handle(sp);
                if (rc != CORD_OK) {
                    return rc;
                }
                retry = 1;
                break;
            }
            if (rc != CORD_OK) {
                return rc;
            }
        }
        if (retry != 0) {
            continue;
        }
        memset(&global, 0, sizeof(global));
        global.struct_size = (uint32_t)sizeof(global);
        global.global_session_id = remote->global.global_session_id;
        global.global_estop_latch =
            local.global.global_estop_latch | sp->last_latch | remote->global.global_estop_latch;
        global.estop_source_mask =
            local.global.estop_source_mask | sp->last_source_mask | remote->global.estop_source_mask;
        global.proxy_flags = remote->global.proxy_flags & ~CORD_SAFETY_F_PROXY_STALE;
        global.state_revision = remote->global.state_revision;
        global.proxy_rx_mono_ns = now_ns;
        rc = cord_safety_write_global(&sp->handle, &global);
        if (rc == CORD_ERR_SESSION_CHANGED) {
            reopen_handle(sp);
            rc = open_handle(sp);
            if (rc != CORD_OK) {
                return rc;
            }
            continue;
        }
        if (rc != CORD_OK) {
            return rc;
        }
        sp->last_latch = global.global_estop_latch;
        sp->last_source_mask = global.estop_source_mask;
        if (out_latch != NULL) {
            *out_latch = global.global_estop_latch;
        }
        return CORD_OK;
    }
    return CORD_ERR_SESSION_CHANGED;
}

CORD_NODISCARD int32_t linkd_safety_proxy_apply(linkd_safety_proxy_t* sp,
                                                const cord_safety_snapshot_t* remote) {
    uint64_t now_ns;
    int32_t rc;

    if (sp == NULL || remote == NULL) {
        return CORD_ERR_INVAL;
    }
    if (sp->opened == 0u) {
        rc = open_handle(sp);
        if (rc != CORD_OK) {
            return rc;
        }
    }
    now_ns = cord_now_mono_ns();
    rc = write_snapshot(sp, remote, now_ns, NULL);
    if (rc != CORD_OK) {
        return rc;
    }
    sp->has_rx = 1u;
    sp->last_rx_ns = now_ns;
    sp->stale = 0u;
    sp->last_remote_global_session = remote->global.global_session_id;
    return CORD_OK;
}

static int32_t mark_stale(linkd_safety_proxy_t* sp) { return write_stale_global(sp); }

CORD_NODISCARD int32_t linkd_safety_proxy_tick(linkd_safety_proxy_t* sp, uint64_t now_ns) {
    uint64_t timeout_ns;
    uint64_t base_ns;
    uint64_t age_ns;

    if (sp == NULL || sp->opened == 0u) {
        return CORD_OK;
    }
    if (sp->stale != 0u) {
        return CORD_OK;
    }
    timeout_ns = (uint64_t)sp->timeout_ms * 1000000ULL;
    base_ns = (sp->has_rx != 0u) ? sp->last_rx_ns : sp->opened_ns;
    age_ns = (now_ns >= base_ns) ? (now_ns - base_ns) : 0u;
    if (age_ns <= timeout_ns) {
        return CORD_OK;
    }
    return mark_stale(sp);
}

uint32_t linkd_safety_proxy_is_stale(const linkd_safety_proxy_t* sp) {
    if (sp == NULL) {
        return 0u;
    }
    return sp->stale;
}
