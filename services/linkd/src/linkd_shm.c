/**
 * @file linkd_shm.c
 * @brief 本地影子 SHM 托管（import 写者 / export READER_OWNED）、manifest 构造与资源释放。
 */

#include "linkd_internal.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

static const char* runtime_root_of(const cord_linkd_core_t* core) {
    if (core->cfg.runtime_dir[0] != '\0') {
        return core->cfg.runtime_dir;
    }
    return "/run/cord";
}

static int32_t build_shm_path(const cord_linkd_core_t* core, const char* name, char* out, size_t cap) {
    char rel[CORD_NAME_MAX_BYTES];
    size_t len;
    size_t i;
    size_t j = 0u;
    int n;

    if (name == NULL || out == NULL || cap == 0u) {
        return CORD_ERR_INVAL;
    }
    len = strlen(name);
    if (len < 6u || len >= (size_t)CORD_NAME_MAX_BYTES) {
        return CORD_ERR_RANGE;
    }
    for (i = 5u; i < len; ++i) {
        char c = name[i];
        if (c == '/') {
            c = '.';
        }
        if ((j + 1u) >= sizeof(rel)) {
            return CORD_ERR_RANGE;
        }
        rel[j] = c;
        j++;
    }
    rel[j] = '\0';
    n = snprintf(out, cap, "%s/shm/%s", runtime_root_of(core), rel);
    if (n < 0 || (size_t)n >= cap) {
        return CORD_ERR_RANGE;
    }
    return CORD_OK;
}

int32_t linkd_route_shm_stat(cord_linkd_core_t* core, route_rt_t* rt, uint64_t* out_dev, uint64_t* out_ino) {
    char path[512];
    struct stat st;
    int32_t rc = build_shm_path(core, rt->cfg.name, path, sizeof(path));
    if (rc != CORD_OK) {
        return rc;
    }
    if (stat(path, &st) != 0) {
        return CORD_ERR_NOENT;
    }
    if (out_dev != NULL) {
        *out_dev = (uint64_t)st.st_dev;
    }
    if (out_ino != NULL) {
        *out_ino = (uint64_t)st.st_ino;
    }
    return CORD_OK;
}

static void route_record_shm(cord_linkd_core_t* core, route_rt_t* rt) {
    uint64_t dev = 0u;
    uint64_t ino = 0u;
    if (linkd_route_shm_stat(core, rt, &dev, &ino) == CORD_OK) {
        rt->shm_dev = dev;
        rt->shm_ino = ino;
        rt->shm_ino_valid = 1u;
    } else {
        rt->shm_ino_valid = 0u;
    }
}

static int32_t route_check_shm_identity(cord_linkd_core_t* core, route_rt_t* rt) {
    uint64_t dev = 0u;
    uint64_t ino = 0u;
    int32_t rc;
    if (rt->shm_ino_valid == 0u) {
        return CORD_OK;
    }
    rc = linkd_route_shm_stat(core, rt, &dev, &ino);
    if (rc != CORD_OK) {
        return CORD_ERR_SESSION_CHANGED;
    }
    if (dev != rt->shm_dev || ino != rt->shm_ino) {
        return CORD_ERR_SESSION_CHANGED;
    }
    return CORD_OK;
}

static int32_t chan_alloc_buf_from_info(route_rt_t* rt) {
    cord_chan_info_t info;
    uint64_t product;
    uint8_t* buf;

    memset(&info, 0, sizeof(info));
    info.struct_size = (uint32_t)sizeof(info);
    if (cord_chan_get_info(&rt->chan, &info) != CORD_OK) {
        return CORD_ERR_CORRUPT;
    }
    product = (uint64_t)info.slot_stride_bytes * (uint64_t)info.slot_count;
    if (product == 0u || product > 0xFFFFFFFFULL) {
        return CORD_ERR_RANGE;
    }
    if (rt->buf != NULL && rt->buf_cap == (uint32_t)product) {
        rt->max_payload = (uint32_t)product;
        return CORD_OK;
    }
    buf = (uint8_t*)calloc(1u, (size_t)product);
    if (buf == NULL) {
        return CORD_ERR_NOMEM;
    }
    free(rt->buf);
    rt->buf = buf;
    rt->buf_cap = (uint32_t)product;
    rt->max_payload = (uint32_t)product;
    return CORD_OK;
}

static int32_t blob_refresh_info(route_rt_t* rt) {
    cord_blob_info_t info;
    memset(&info, 0, sizeof(info));
    info.struct_size = (uint32_t)sizeof(info);
    if (cord_blob_get_info(&rt->blob, &info) != CORD_OK) {
        return CORD_ERR_CORRUPT;
    }
    if (info.slot_bytes < (uint32_t)sizeof(cord_blob_hdr_t)) {
        return CORD_ERR_RANGE;
    }
    rt->max_payload = info.slot_bytes - (uint32_t)sizeof(cord_blob_hdr_t);
    return CORD_OK;
}

CORD_NODISCARD int32_t linkd_route_import_chan(cord_linkd_core_t* core, route_rt_t* rt,
                                               const cord_wire_hdr_t* hdr, const uint8_t* payload,
                                               uint32_t bytes) {
    cord_frame_meta_t meta;
    int32_t rc;

    if (bytes > rt->max_payload) {
        core->stats.frames_dropped += 1u;
        return CORD_ERR_RANGE;
    }
    memset(&meta, 0, sizeof(meta));
    meta.write_mono_ns = cord_now_mono_ns();
    meta.payload_bytes = bytes;
    meta.frame_flags = 0u;
    (void)hdr;
    rc = cord_chan_write(&rt->chan, payload, bytes, &meta);
    if (rc != CORD_OK) {
        core->stats.frames_dropped += 1u;
    }
    return rc;
}

CORD_NODISCARD int32_t linkd_route_import_blob(cord_linkd_core_t* core, route_rt_t* rt,
                                               const cord_wire_hdr_t* hdr, const uint8_t* payload,
                                               uint32_t bytes) {
    cord_blob_hdr_t remote_hdr;
    cord_blob_hdr_t* bh = NULL;
    void* dst = NULL;
    uint32_t cap = 0u;
    const uint8_t* data;
    uint32_t data_bytes;
    int32_t rc;

    if (bytes < (uint32_t)sizeof(cord_blob_hdr_t) || payload == NULL) {
        core->stats.frames_dropped += 1u;
        return CORD_ERR_CORRUPT;
    }
    memcpy(&remote_hdr, payload, sizeof(remote_hdr));
    data = payload + sizeof(cord_blob_hdr_t);
    data_bytes = bytes - (uint32_t)sizeof(cord_blob_hdr_t);
    if (data_bytes > rt->max_payload) {
        core->stats.frames_dropped += 1u;
        return CORD_ERR_RANGE;
    }
    rc = cord_blob_begin_write(&rt->blob, data_bytes, &bh, &dst, &cap);
    if (rc != CORD_OK) {
        core->stats.frames_dropped += 1u;
        return rc;
    }
    if (data_bytes > cap) {
        ignore_rc(cord_blob_abort_write(&rt->blob));
        core->stats.frames_dropped += 1u;
        return CORD_ERR_RANGE;
    }
    if (data_bytes > 0u) {
        memcpy(dst, data, (size_t)data_bytes);
    }
    *bh = remote_hdr;
    bh->stamp_mono_ns = remote_hdr.stamp_mono_ns;
    bh->hal_session_id = remote_hdr.hal_session_id;
    bh->payload_bytes = data_bytes;
    bh->payload_crc32c = cord_wire_crc32c(data, (size_t)data_bytes);
    (void)hdr;
    rc = cord_blob_commit_write(&rt->blob, data_bytes, 0u);
    if (rc != CORD_OK) {
        ignore_rc(cord_blob_abort_write(&rt->blob));
        core->stats.frames_dropped += 1u;
        return rc;
    }
    core->stats.blob_rx += 1u;
    return CORD_OK;
}

CORD_NODISCARD int32_t linkd_init_route_chan(cord_linkd_core_t* core, route_rt_t* rt) {
    cord_chan_opts_t opts;
    uint64_t product;
    int32_t rc;

    if (rt->cfg.slot_stride == 0u || rt->cfg.slot_count == 0u) {
        return CORD_ERR_INVAL;
    }
    product = (uint64_t)rt->cfg.slot_stride * (uint64_t)rt->cfg.slot_count;
    if (product == 0u || product > 0xFFFFFFFFULL) {
        return CORD_ERR_RANGE;
    }
    memset(&opts, 0, sizeof(opts));
    opts.struct_size = (uint32_t)sizeof(opts);
    opts.flags = 0u;
    opts.slot_stride_bytes = rt->cfg.slot_stride;
    opts.slot_count = rt->cfg.slot_count;
    opts.ring_depth = rt->cfg.ring_depth;
    opts.expected_schema_hash = rt->cfg.schema_hash;
    opts.layout_hash = rt->cfg.layout_hash;
    rt->max_payload = (uint32_t)product;
    rt->last_open_try_ns = 0u;
    if (rt->cfg.direction == CORD_LINKD_DIR_IMPORT) {
        rc = cord_chan_create(&rt->chan, rt->cfg.name, &opts);
        if (rc != CORD_OK) {
            return rc;
        }
        rt->chan_open = 1u;
        return CORD_OK;
    }
    rc = cord_chan_open(&rt->chan, rt->cfg.name, &opts);
    if (rc == CORD_ERR_NOENT) {
        opts.flags = CORD_CHAN_F_CREATE_READER_OWNED;
        rc = cord_chan_create(&rt->chan, rt->cfg.name, &opts);
        if (rc == CORD_OK) {
            cord_chan_close(&rt->chan);
            opts.flags = 0u;
            rc = cord_chan_open(&rt->chan, rt->cfg.name, &opts);
        }
        opts.flags = 0u;
    }
    if (rc == CORD_ERR_NOENT) {
        rt->chan_open = 0u;
        return CORD_OK;
    }
    if (rc != CORD_OK) {
        return rc;
    }
    rc = chan_alloc_buf_from_info(rt);
    if (rc != CORD_OK) {
        cord_chan_close(&rt->chan);
        return rc;
    }
    rt->chan_open = 1u;
    rt->chan_cursor.last_seq = 0u;
    rt->chan_cursor.initialized = 0u;
    memset(rt->chan_cursor.reserved, 0, sizeof(rt->chan_cursor.reserved));
    route_record_shm(core, rt);
    return CORD_OK;
}

CORD_NODISCARD int32_t linkd_init_route_blob(cord_linkd_core_t* core, route_rt_t* rt) {
    cord_blob_opts_t opts;
    int32_t rc;

    if (rt->cfg.slot_stride < (uint32_t)sizeof(cord_blob_hdr_t)) {
        return CORD_ERR_RANGE;
    }
    memset(&opts, 0, sizeof(opts));
    opts.struct_size = (uint32_t)sizeof(opts);
    opts.flags = 0u;
    opts.slot_bytes = rt->cfg.slot_stride;
    opts.ring_depth = rt->cfg.ring_depth;
    opts.max_readers = rt->cfg.max_readers;
    opts.lease_timeout_ms = rt->cfg.lease_timeout_ms;
    opts.expected_schema_hash = rt->cfg.schema_hash;
    opts.layout_hash = rt->cfg.layout_hash;
    rt->last_open_try_ns = 0u;
    if (rt->cfg.direction == CORD_LINKD_DIR_IMPORT) {
        rc = cord_blob_create(&rt->blob, rt->cfg.name, &opts);
        if (rc != CORD_OK) {
            return rc;
        }
        rt->blob_open = 1u;
        rt->blob_is_writer = 1u;
        rc = blob_refresh_info(rt);
        if (rc != CORD_OK) {
            ignore_rc(cord_blob_close(&rt->blob));
            rt->blob_open = 0u;
            return rc;
        }
        return CORD_OK;
    }
    rc = cord_blob_open(&rt->blob, rt->cfg.name, &opts);
    if (rc == CORD_ERR_NOENT) {
        rt->blob_open = 0u;
        return CORD_OK;
    }
    if (rc != CORD_OK) {
        return rc;
    }
    rc = blob_refresh_info(rt);
    if (rc != CORD_OK) {
        ignore_rc(cord_blob_close(&rt->blob));
        return rc;
    }
    rt->blob_open = 1u;
    rt->blob_is_writer = 0u;
    rt->blob_cursor.last_seq = 0u;
    rt->blob_cursor.initialized = 0u;
    memset(rt->blob_cursor.reserved, 0, sizeof(rt->blob_cursor.reserved));
    route_record_shm(core, rt);
    return CORD_OK;
}

CORD_NODISCARD int32_t linkd_service_try_open(cord_linkd_core_t* core, svc_rt_t* svc, uint64_t now_ns) {
    cord_svc_opts_t opts;
    int32_t rc = CORD_OK;
    int32_t first_err = CORD_OK;

    (void)core;
    if (svc->cfg.direction == CORD_LINKD_DIR_IMPORT) {
        if (svc->opened != 0u) {
            return CORD_OK;
        }
        if (svc->last_open_try_ns != 0u && now_ns < svc->last_open_try_ns + CORE_LAZY_OPEN_INTERVAL_NS) {
            return CORD_ERR_AGAIN;
        }
        svc->last_open_try_ns = now_ns;
        memset(&opts, 0, sizeof(opts));
        opts.struct_size = (uint32_t)sizeof(opts);
        opts.flags = 0u;
        opts.max_payload_bytes = svc->buf_cap;
        opts.expected_schema_hash = svc->cfg.schema_hash;
        rc = cord_svc_create(&svc->handle, svc->cfg.name, &opts);
        if (rc == CORD_OK) {
            svc->opened = 1u;
            return CORD_OK;
        }
        return rc;
    }
    if (svc->opened != 0u && svc->emergency_opened != 0u) {
        return CORD_OK;
    }
    if (svc->last_open_try_ns != 0u && now_ns < svc->last_open_try_ns + CORE_LAZY_OPEN_INTERVAL_NS) {
        return CORD_ERR_AGAIN;
    }
    svc->last_open_try_ns = now_ns;
    if (svc->opened == 0u) {
        memset(&opts, 0, sizeof(opts));
        opts.struct_size = (uint32_t)sizeof(opts);
        opts.flags = 0u;
        opts.expected_schema_hash = svc->cfg.schema_hash;
        rc = cord_svc_open(&svc->handle, svc->cfg.name, &opts);
        if (rc == CORD_OK) {
            svc->opened = 1u;
        } else {
            first_err = rc;
        }
    }
    if (svc->emergency_opened == 0u) {
        memset(&opts, 0, sizeof(opts));
        opts.struct_size = (uint32_t)sizeof(opts);
        opts.flags = CORD_SVC_F_EMERGENCY_SLOT;
        opts.expected_schema_hash = svc->cfg.schema_hash;
        rc = cord_svc_open(&svc->emergency_handle, svc->cfg.name, &opts);
        if (rc == CORD_OK) {
            svc->emergency_opened = 1u;
        } else if (first_err == CORD_OK) {
            first_err = rc;
        }
    }
    if (svc->opened != 0u && svc->emergency_opened != 0u) {
        return CORD_OK;
    }
    return (first_err != CORD_OK) ? first_err : CORD_ERR_NOENT;
}

CORD_NODISCARD int32_t linkd_init_service(cord_linkd_core_t* core, svc_rt_t* svc) {
    uint32_t cap;
    int32_t rc;

    cap = (svc->cfg.max_payload_bytes == 0u) ? CORD_LINKD_DEFAULT_SVC_PAYLOAD : svc->cfg.max_payload_bytes;
    svc->buf_cap = cap;
    svc->buf = (uint8_t*)calloc(1u, (size_t)cap);
    if (svc->buf == NULL) {
        return CORD_ERR_NOMEM;
    }
    if (pthread_mutex_init(&svc->mu, NULL) != 0) {
        free(svc->buf);
        svc->buf = NULL;
        return CORD_ERR_IO;
    }
    if (pthread_cond_init(&svc->cv, NULL) != 0) {
        (void)pthread_mutex_destroy(&svc->mu);
        free(svc->buf);
        svc->buf = NULL;
        return CORD_ERR_IO;
    }
    svc->sync_inited = 1u;
    svc->next_req_id = 1u;
    svc->last_open_try_ns = 0u;
    rc = linkd_service_try_open(core, svc, cord_now_mono_ns());
    if (rc != CORD_OK) {
        if (svc->cfg.direction == CORD_LINKD_DIR_EXPORT &&
            (rc == CORD_ERR_NOENT || rc == CORD_ERR_BUSY || rc == CORD_ERR_AGAIN ||
             svc->opened != 0u || svc->emergency_opened != 0u)) {
            return CORD_OK;
        }
        return rc;
    }
    return CORD_OK;
}

CORD_NODISCARD int32_t linkd_build_manifest(cord_linkd_core_t* core) {
    char tmp[CORE_MANIFEST_CAP];
    int off = 0;
    uint32_t i;
    int n;

    n = snprintf(tmp, sizeof(tmp),
                 "{\"schema_version\":\"1.0\",\"producer\":\"linkd_%u\",\"origin_node_id\":\"%u\","
                 "\"node_id\":%u,\"routes\":[",
                 core->cfg.node_id, core->cfg.node_id, core->cfg.node_id);
    if (n < 0 || (size_t)n >= sizeof(tmp)) {
        return CORD_ERR_RANGE;
    }
    off = n;
    for (i = 0u; i < core->route_count; ++i) {
        const cord_linkd_route_cfg_t* r = &core->routes[i].cfg;
        n = snprintf(tmp + off, sizeof(tmp) - (size_t)off,
                     "%s{\"channel\":\"%s\",\"direction\":%u,\"kind\":%u,\"lane\":%u", (i == 0u) ? "" : ",",
                     r->name, r->direction, r->kind, r->lane);
        if (n < 0 || (size_t)off + (size_t)n >= sizeof(tmp)) {
            return CORD_ERR_RANGE;
        }
        off += n;
        n = snprintf(tmp + off, sizeof(tmp) - (size_t)off, ",\"schema_hash\":%llu}",
                     (unsigned long long)r->schema_hash);
        if (n < 0 || (size_t)off + (size_t)n >= sizeof(tmp)) {
            return CORD_ERR_RANGE;
        }
        off += n;
    }
    n = snprintf(tmp + off, sizeof(tmp) - (size_t)off, "],\"services\":[");
    if (n < 0 || (size_t)off + (size_t)n >= sizeof(tmp)) {
        return CORD_ERR_RANGE;
    }
    off += n;
    for (i = 0u; i < core->svc_count; ++i) {
        const cord_linkd_service_cfg_t* s = &core->svcs[i].cfg;
        n = snprintf(tmp + off, sizeof(tmp) - (size_t)off,
                     "%s{\"service\":\"%s\",\"direction\":%u,\"lane\":%u}", (i == 0u) ? "" : ",", s->name,
                     s->direction, s->lane);
        if (n < 0 || (size_t)off + (size_t)n >= sizeof(tmp)) {
            return CORD_ERR_RANGE;
        }
        off += n;
    }
    n = snprintf(tmp + off, sizeof(tmp) - (size_t)off, "]}");
    if (n < 0 || (size_t)off + (size_t)n >= sizeof(tmp)) {
        return CORD_ERR_RANGE;
    }
    off += n;
    core->manifest_json = (char*)malloc((size_t)off + 1u);
    if (core->manifest_json == NULL) {
        return CORD_ERR_NOMEM;
    }
    memcpy(core->manifest_json, tmp, (size_t)off);
    core->manifest_json[off] = '\0';
    core->manifest_len = (uint32_t)off;
    return CORD_OK;
}

void linkd_release_local_resources(cord_linkd_core_t* core, int close_blobs) {
    uint32_t i;
    if (core == NULL) {
        return;
    }
    for (i = 0u; i < core->route_count; ++i) {
        route_rt_t* rt = &core->routes[i];
        if (rt->blob_open != 0u && close_blobs != 0) {
            if (cord_blob_close(&rt->blob) == CORD_OK) {
                rt->blob_open = 0u;
            }
        }
        if (rt->chan_open != 0u) {
            cord_chan_close(&rt->chan);
            rt->chan_open = 0u;
        }
        free(rt->buf);
        rt->buf = NULL;
    }
    for (i = 0u; i < core->svc_count; ++i) {
        svc_rt_t* svc = &core->svcs[i];
        uint32_t q;
        if (svc->sync_inited != 0u) {
            for (q = 0u; q < CORD_LINKD_RPC_QUEUE_CAP; ++q) {
                free(svc->queue[q].payload);
                svc->queue[q].payload = NULL;
            }
            for (q = 0u; q < CORD_LINKD_RPC_DONE_CAP; ++q) {
                free(svc->done[q].payload);
                svc->done[q].payload = NULL;
            }
            (void)pthread_cond_destroy(&svc->cv);
            (void)pthread_mutex_destroy(&svc->mu);
            svc->sync_inited = 0u;
        }
        if (svc->opened != 0u) {
            cord_svc_close(&svc->handle);
            svc->opened = 0u;
        }
        if (svc->emergency_opened != 0u) {
            cord_svc_close(&svc->emergency_handle);
            svc->emergency_opened = 0u;
        }
        free(svc->buf);
        svc->buf = NULL;
    }
    if (core->safety_export_open != 0u) {
        cord_safety_close(&core->safety_local);
        core->safety_export_open = 0u;
    }
    if (core->safety_proxy_open != 0u) {
        linkd_safety_proxy_close(&core->safety_proxy);
        core->safety_proxy_open = 0u;
    }
    free(core->manifest_json);
    core->manifest_json = NULL;
}

CORD_NODISCARD int32_t linkd_reopen_export_route(cord_linkd_core_t* core, route_rt_t* rt) {
    int32_t rc;
    if (rt->cfg.direction != CORD_LINKD_DIR_EXPORT) {
        return CORD_ERR_INVAL;
    }
    if (rt->cfg.kind == CORD_LINKD_KIND_CHAN) {
        cord_chan_opts_t opts;
        if (rt->chan_open != 0u) {
            cord_chan_close(&rt->chan);
            rt->chan_open = 0u;
        }
        memset(&opts, 0, sizeof(opts));
        opts.struct_size = (uint32_t)sizeof(opts);
        opts.slot_stride_bytes = rt->cfg.slot_stride;
        opts.slot_count = rt->cfg.slot_count;
        opts.ring_depth = rt->cfg.ring_depth;
        opts.expected_schema_hash = rt->cfg.schema_hash;
        opts.layout_hash = rt->cfg.layout_hash;
        rc = cord_chan_open(&rt->chan, rt->cfg.name, &opts);
        if (rc != CORD_OK) {
            return rc;
        }
        rc = chan_alloc_buf_from_info(rt);
        if (rc != CORD_OK) {
            cord_chan_close(&rt->chan);
            return rc;
        }
        rt->chan_open = 1u;
        memset(&rt->chan_cursor, 0, sizeof(rt->chan_cursor));
        route_record_shm(core, rt);
        return CORD_OK;
    }
    {
        cord_blob_opts_t opts;
        if (rt->blob_open != 0u) {
            int32_t crc = cord_blob_close(&rt->blob);
            if (crc != CORD_OK) {
                return crc;
            }
            rt->blob_open = 0u;
        }
        memset(&opts, 0, sizeof(opts));
        opts.struct_size = (uint32_t)sizeof(opts);
        opts.slot_bytes = rt->cfg.slot_stride;
        opts.ring_depth = rt->cfg.ring_depth;
        opts.max_readers = rt->cfg.max_readers;
        opts.lease_timeout_ms = rt->cfg.lease_timeout_ms;
        opts.expected_schema_hash = rt->cfg.schema_hash;
        opts.layout_hash = rt->cfg.layout_hash;
        rc = cord_blob_open(&rt->blob, rt->cfg.name, &opts);
        if (rc != CORD_OK) {
            return rc;
        }
        rc = blob_refresh_info(rt);
        if (rc != CORD_OK) {
            ignore_rc(cord_blob_close(&rt->blob));
            return rc;
        }
        rt->blob_open = 1u;
        rt->blob_is_writer = 0u;
        memset(&rt->blob_cursor, 0, sizeof(rt->blob_cursor));
        route_record_shm(core, rt);
        (void)core;
        return CORD_OK;
    }
}

int32_t linkd_route_check_identity(cord_linkd_core_t* core, route_rt_t* rt) {
    return route_check_shm_identity(core, rt);
}
