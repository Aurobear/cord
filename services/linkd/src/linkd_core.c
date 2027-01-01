/**
 * @file linkd_core.c
 * @brief cord-linkd 核心网桥：本地影子 SHM 托管、跨板纯字节透传、RPC 路由与防环判序。
 */

#include "linkd_internal.h"
#include "manifest_sync.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static uint64_t now_ns(void) { return cord_now_mono_ns(); }

static void sleep_ms(uint32_t ms) {
    struct timespec ts;
    ts.tv_sec = (time_t)(ms / 1000u);
    ts.tv_nsec = (long)((ms % 1000u) * 1000000u);
    (void)nanosleep(&ts, NULL);
}

static uint32_t make_session_id(void) {
    uint64_t pid = (uint64_t)(uint32_t)getpid();
    uint64_t x = now_ns() ^ (pid << 32u) ^ (pid * 0x9E3779B97F4A7C15ULL);
    uint32_t v;
    x ^= x << 13u;
    x ^= x >> 7u;
    x ^= x << 17u;
    v = (uint32_t)(x & 0xFFFFFFFFULL) ^ (uint32_t)(x >> 32u);
    if (v == 0u) {
        v = 1u;
    }
    return v;
}

static const char* runtime_root_of(const cord_linkd_config_t* cfg) {
    return (cfg->runtime_dir[0] != '\0') ? cfg->runtime_dir : "/run/cord";
}

void cord_linkd_config_init(cord_linkd_config_t* cfg) {
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->max_hops = CORD_LINKD_DEFAULT_MAX_HOPS;
    cfg->safety_timeout_ms = CORD_LINKD_DEFAULT_SAFETY_MS;
    cfg->manifest_export = 1u;
    {
        const char* env = getenv("CORD_RUNTIME_DIR");
        if (env != NULL && env[0] != '\0') {
            (void)snprintf(cfg->runtime_dir, sizeof(cfg->runtime_dir), "%s", env);
        } else {
            (void)snprintf(cfg->runtime_dir, sizeof(cfg->runtime_dir), "%s", "/run/cord");
        }
    }
}

static int32_t build_key(const cord_linkd_core_t* core, const char* name, char* out, size_t cap) {
    int n;
    if (core == NULL || name == NULL || out == NULL || cap == 0u) {
        return CORD_ERR_INVAL;
    }
    n = snprintf(out, cap, "v1/%s/%s", core->cfg.robot_id, name);
    if (n < 0 || (size_t)n >= cap || (size_t)n >= (size_t)CORD_LINKD_KEY_MAX) {
        return CORD_ERR_RANGE;
    }
    return CORD_OK;
}

static const char* strip_key_prefix(const cord_linkd_core_t* core, const char* wire_key) {
    char prefix[CORD_LINKD_ROBOT_ID_MAX + 8u];
    size_t plen;
    int n = snprintf(prefix, sizeof(prefix), "v1/%s/", core->cfg.robot_id);
    if (n < 0 || (size_t)n >= sizeof(prefix)) {
        return NULL;
    }
    plen = (size_t)n;
    if (strncmp(wire_key, prefix, plen) != 0) {
        return NULL;
    }
    return wire_key + plen;
}

static void fill_hdr(cord_linkd_core_t* core, cord_wire_hdr_t* hdr, uint16_t flags, uint32_t source_seq,
                     uint64_t schema_hash, uint64_t stamp_ns, uint32_t payload_bytes, uint32_t crc,
                     uint32_t hal_session_id, uint32_t active_epoch) {
    memset(hdr, 0, sizeof(*hdr));
    hdr->magic = CORD_WIRE_MAGIC;
    hdr->version = (uint8_t)CORD_WIRE_VERSION;
    hdr->hop_count = 0u;
    hdr->flags = flags;
    hdr->origin_node_id = core->cfg.node_id;
    hdr->sender_session_id = core->self_session_id;
    hdr->source_seq = source_seq;
    hdr->domain_id = CORD_WIRE_DOMAIN_GLOBAL;
    hdr->schema_hash = schema_hash;
    hdr->source_stamp_ns = stamp_ns;
    hdr->payload_bytes = payload_bytes;
    hdr->payload_crc32c = crc;
    hdr->hal_session_id = hal_session_id;
    hdr->active_epoch = active_epoch;
}

static int32_t transport_send(cord_linkd_core_t* core, uint32_t lane, const char* wire_key,
                              const cord_wire_hdr_t* hdr, const cord_wire_iov_t* iov, uint32_t iov_count,
                              cord_link_on_drop_fn on_drop, void* on_drop_arg) {
    if (core->stopping != 0u || core->transport.ops == NULL || core->transport.ctx == NULL ||
        core->transport.ops->send_iov == NULL) {
        if (on_drop != NULL) {
            on_drop(on_drop_arg);
        }
        return CORD_ERR_IO;
    }
    return core->transport.ops->send_iov(core->transport.ctx, lane, wire_key, hdr, iov, iov_count, on_drop,
                                         on_drop_arg);
}

static lease_rec_t* lease_acquire(cord_linkd_core_t* core, cord_blob_t* blob,
                                  const cord_blob_lease_t* lease) {
    uint32_t i;
    lease_rec_t* rec = NULL;

    (void)pthread_mutex_lock(&core->lease_mu);
    for (i = 0u; i < CORE_MAX_LEASES; ++i) {
        if (core->leases[i].active == 0u) {
            rec = &core->leases[i];
            rec->core = core;
            rec->blob = blob;
            rec->lease = *lease;
            rec->active = 1u;
            core->active_leases += 1u;
            break;
        }
    }
    (void)pthread_mutex_unlock(&core->lease_mu);
    return rec;
}

static void core_on_drop(void* arg) {
    lease_rec_t* rec = (lease_rec_t*)arg;
    cord_linkd_core_t* core;
    cord_blob_t* blob;
    cord_blob_lease_t lease;
    int32_t rc;

    if (rec == NULL || rec->core == NULL) {
        return;
    }
    core = rec->core;
    (void)pthread_mutex_lock(&core->lease_mu);
    if (rec->active == 0u) {
        (void)pthread_mutex_unlock(&core->lease_mu);
        return;
    }
    rec->active = 0u;
    blob = rec->blob;
    lease = rec->lease;
    if (core->active_leases > 0u) {
        core->active_leases -= 1u;
    }
    rc = cord_blob_release(blob, &lease);
    if (rc != CORD_OK && rc != CORD_ERR_LEASE_EVICTED) {
        core->stats.blob_release_errors += 1u;
    }
    (void)pthread_mutex_unlock(&core->lease_mu);
}

static route_rt_t* find_route(cord_linkd_core_t* core, const char* name) {
    uint32_t i;
    for (i = 0u; i < core->route_count; ++i) {
        if (strncmp(core->routes[i].cfg.name, name, CORD_NAME_MAX_BYTES) == 0) {
            return &core->routes[i];
        }
    }
    return NULL;
}

static svc_rt_t* find_service(cord_linkd_core_t* core, const char* name) {
    uint32_t i;
    for (i = 0u; i < core->svc_count; ++i) {
        if (strncmp(core->svcs[i].cfg.name, name, CORD_NAME_MAX_BYTES) == 0) {
            return &core->svcs[i];
        }
    }
    return NULL;
}

static int json_string_field_equals(const uint8_t* payload, uint32_t bytes, const char* field,
                                    const char* value) {
    char field_lit[32];
    size_t flen;
    size_t vlen;
    uint32_t pos;
    int n = snprintf(field_lit, sizeof(field_lit), "\"%s\"", field);
    if (n < 0 || (size_t)n >= sizeof(field_lit)) {
        return 0;
    }
    flen = (size_t)n;
    vlen = strlen(value);
    for (pos = 0u; (uint64_t)pos + (uint64_t)flen <= (uint64_t)bytes; ++pos) {
        uint32_t cur;
        if (memcmp(payload + pos, field_lit, flen) != 0) {
            continue;
        }
        cur = pos + (uint32_t)flen;
        while (cur < bytes && (payload[cur] == (uint8_t)' ' || payload[cur] == (uint8_t)'\t' ||
                               payload[cur] == (uint8_t)'\n' || payload[cur] == (uint8_t)'\r')) {
            ++cur;
        }
        if (cur >= bytes || payload[cur] != (uint8_t)':') {
            continue;
        }
        ++cur;
        while (cur < bytes && (payload[cur] == (uint8_t)' ' || payload[cur] == (uint8_t)'\t' ||
                               payload[cur] == (uint8_t)'\n' || payload[cur] == (uint8_t)'\r')) {
            ++cur;
        }
        if (cur >= bytes || payload[cur] != (uint8_t)'"') {
            continue;
        }
        ++cur;
        if ((uint64_t)cur + (uint64_t)vlen <= (uint64_t)bytes && memcmp(payload + cur, value, vlen) == 0) {
            uint32_t end = cur + (uint32_t)vlen;
            if (end < bytes && payload[end] == (uint8_t)'"') {
                return 1;
            }
        }
    }
    return 0;
}

static uint32_t payload_is_emergency(const uint8_t* payload, uint32_t bytes) {
    if (payload == NULL || bytes == 0u) {
        return 0u;
    }
    if (json_string_field_equals(payload, bytes, "op", "estop") != 0 ||
        json_string_field_equals(payload, bytes, "op", "shutdown_begin") != 0 ||
        json_string_field_equals(payload, bytes, "state", "estop") != 0 ||
        json_string_field_equals(payload, bytes, "state", "disabled") != 0) {
        return 1u;
    }
    return 0u;
}

static int32_t send_service_resp(cord_linkd_core_t* core, svc_rt_t* svc, const char* name, uint32_t req_id,
                                 int32_t status, const void* payload, uint32_t bytes, uint32_t timeout_ms) {
    cord_wire_hdr_t hdr;
    cord_wire_iov_t iov;
    char key[CORD_LINKD_KEY_MAX];
    int32_t rc;

    rc = build_key(core, name, key, sizeof(key));
    if (rc != CORD_OK) {
        return rc;
    }
    svc->tx_seq += 1u;
    fill_hdr(core, &hdr, (uint16_t)(CORD_WIRE_F_SVC_RESP | CORD_WIRE_F_CTRL_QOS), svc->tx_seq,
             svc->cfg.schema_hash, now_ns(), bytes, cord_wire_crc32c(payload, (size_t)bytes), 0u, 0u);
    hdr.rpc_status = status;
    hdr.rpc_timeout_ms = timeout_ms;
    hdr.reserved[0] = req_id;
    iov.base = payload;
    iov.len = bytes;
    iov.reserved = 0u;
    rc = transport_send(core, CORD_LINKD_LANE_CTRL, key, &hdr, &iov, 1u, NULL, NULL);
    if (rc == CORD_OK) {
        core->stats.frames_tx += 1u;
    } else {
        core->stats.frames_dropped += 1u;
    }
    return rc;
}

static void worker_reset_handles(svc_rt_t* svc) {
    if (svc->opened != 0u) {
        cord_svc_close(&svc->handle);
        svc->opened = 0u;
    }
    if (svc->emergency_opened != 0u) {
        cord_svc_close(&svc->emergency_handle);
        svc->emergency_opened = 0u;
    }
    svc->last_open_try_ns = 0u;
}

static void* service_worker_main(void* arg) {
    svc_rt_t* svc = (svc_rt_t*)arg;
    cord_linkd_core_t* core = svc->core;

    for (;;) {
        rpc_job_t job;
        uint8_t* resp_copy = NULL;
        uint32_t resp_bytes = 0u;
        int32_t status = CORD_OK;
        int attempt;

        memset(&job, 0, sizeof(job));
        (void)pthread_mutex_lock(&svc->mu);
        while (svc->worker_stop == 0u && svc->q_count == 0u) {
            (void)pthread_cond_wait(&svc->cv, &svc->mu);
        }
        if (svc->worker_stop != 0u) {
            (void)pthread_mutex_unlock(&svc->mu);
            break;
        }
        job = svc->queue[svc->q_head];
        memset(&svc->queue[svc->q_head], 0, sizeof(svc->queue[svc->q_head]));
        svc->q_head = (svc->q_head + 1u) % CORD_LINKD_RPC_QUEUE_CAP;
        svc->q_count -= 1u;
        (void)pthread_cond_broadcast(&svc->cv);
        (void)pthread_mutex_unlock(&svc->mu);

        for (attempt = 0; attempt < 2; ++attempt) {
            cord_svc_t* handle;
            uint32_t opened;
            int32_t orc;
            if (job.is_emergency != 0u) {
                if (svc->emergency_opened == 0u) {
                    svc->last_open_try_ns = 0u;
                    orc = linkd_service_try_open(core, svc, cord_now_mono_ns());
                    if (svc->emergency_opened == 0u) {
                        status = (orc != CORD_OK) ? orc : CORD_ERR_NOENT;
                        break;
                    }
                }
                handle = &svc->emergency_handle;
                opened = svc->emergency_opened;
            } else {
                if (svc->opened == 0u) {
                    orc = linkd_service_try_open(core, svc, cord_now_mono_ns());
                    if (svc->opened == 0u) {
                        status = (orc != CORD_OK) ? orc : CORD_ERR_NOENT;
                        break;
                    }
                }
                handle = &svc->handle;
                opened = svc->opened;
            }
            if (opened == 0u) {
                status = CORD_ERR_NOENT;
                break;
            }
            resp_bytes = 0u;
            status = cord_svc_call(handle, job.payload, job.payload_bytes, svc->buf, svc->buf_cap,
                                   &resp_bytes, job.timeout_ms);
            if (status == CORD_ERR_SESSION_CHANGED) {
                worker_reset_handles(svc);
                svc->last_open_try_ns = 0u;
                orc = linkd_service_try_open(core, svc, cord_now_mono_ns());
                if ((job.is_emergency != 0u ? svc->emergency_opened : svc->opened) == 0u) {
                    status = (orc != CORD_OK) ? orc : CORD_ERR_SESSION_CHANGED;
                    break;
                }
                continue;
            }
            break;
        }
        if (status == CORD_OK && resp_bytes > 0u && resp_bytes <= svc->buf_cap) {
            resp_copy = (uint8_t*)malloc((size_t)resp_bytes);
            if (resp_copy == NULL) {
                status = CORD_ERR_NOMEM;
                resp_bytes = 0u;
            } else {
                memcpy(resp_copy, svc->buf, (size_t)resp_bytes);
            }
        } else {
            resp_bytes = 0u;
        }
        free(job.payload);
        job.payload = NULL;

        (void)pthread_mutex_lock(&svc->mu);
        while (svc->worker_stop == 0u && svc->d_count >= CORD_LINKD_RPC_DONE_CAP) {
            (void)pthread_cond_wait(&svc->cv, &svc->mu);
        }
        if (svc->worker_stop != 0u) {
            (void)pthread_mutex_unlock(&svc->mu);
            free(resp_copy);
            break;
        }
        svc->done[svc->d_tail].req_id = job.req_id;
        svc->done[svc->d_tail].timeout_ms = job.timeout_ms;
        svc->done[svc->d_tail].status = status;
        svc->done[svc->d_tail].payload_bytes = resp_bytes;
        svc->done[svc->d_tail].payload = resp_copy;
        svc->d_tail = (svc->d_tail + 1u) % CORD_LINKD_RPC_DONE_CAP;
        svc->d_count += 1u;
        (void)pthread_cond_broadcast(&svc->cv);
        (void)pthread_mutex_unlock(&svc->mu);
    }
    return NULL;
}

static int32_t handle_service_req(cord_linkd_core_t* core, svc_rt_t* svc, const char* name,
                                  const cord_wire_hdr_t* hdr, const uint8_t* payload, uint32_t bytes) {
    uint32_t timeout_ms;
    uint32_t req_id = hdr->reserved[0];
    rpc_job_t job;
    uint8_t* copy = NULL;

    if (svc->cfg.direction != CORD_LINKD_DIR_EXPORT) {
        core->stats.frames_dropped += 1u;
        return CORD_ERR_INVAL;
    }
    if (linkd_payload_has_valid_target_session(payload, bytes) == 0) {
        core->stats.rejected_wildcard += 1u;
        return send_service_resp(core, svc, name, req_id, CORD_ERR_PERM, NULL, 0u, hdr->rpc_timeout_ms);
    }
    if (bytes > 0u) {
        copy = (uint8_t*)malloc((size_t)bytes);
        if (copy == NULL) {
            return send_service_resp(core, svc, name, req_id, CORD_ERR_NOMEM, NULL, 0u, hdr->rpc_timeout_ms);
        }
        memcpy(copy, payload, (size_t)bytes);
    }
    timeout_ms = (hdr->rpc_timeout_ms == 0u) ? 1000u : hdr->rpc_timeout_ms;
    if (timeout_ms > 5000u) {
        timeout_ms = 5000u;
    }
    memset(&job, 0, sizeof(job));
    job.req_id = req_id;
    job.timeout_ms = timeout_ms;
    job.payload_bytes = bytes;
    job.is_emergency = payload_is_emergency(payload, bytes);
    job.payload = copy;

    (void)pthread_mutex_lock(&svc->mu);
    if (svc->worker_started == 0u || svc->q_count >= CORD_LINKD_RPC_QUEUE_CAP) {
        (void)pthread_mutex_unlock(&svc->mu);
        free(copy);
        return send_service_resp(core, svc, name, req_id, CORD_ERR_BUSY, NULL, 0u, hdr->rpc_timeout_ms);
    }
    svc->queue[svc->q_tail] = job;
    svc->q_tail = (svc->q_tail + 1u) % CORD_LINKD_RPC_QUEUE_CAP;
    svc->q_count += 1u;
    (void)pthread_cond_broadcast(&svc->cv);
    (void)pthread_mutex_unlock(&svc->mu);
    core->stats.service_req_rx += 1u;
    return CORD_OK;
}

static int32_t handle_service_resp(cord_linkd_core_t* core, svc_rt_t* svc, const cord_wire_hdr_t* hdr,
                                   const uint8_t* payload, uint32_t bytes) {
    uint32_t i;
    uint32_t req_id = hdr->reserved[0];
    svc_pending_t* match = NULL;
    int32_t rc;

    if (svc->cfg.direction != CORD_LINKD_DIR_IMPORT || svc->opened == 0u) {
        core->stats.frames_dropped += 1u;
        return CORD_ERR_INVAL;
    }
    for (i = 0u; i < CORD_LINKD_MAX_PENDING_RPC; ++i) {
        if (svc->pending[i].active != 0u && svc->pending[i].req_id == req_id) {
            match = &svc->pending[i];
            break;
        }
    }
    if (match == NULL) {
        core->stats.frames_dropped += 1u;
        return CORD_ERR_INVAL;
    }
    rc = cord_svc_reply(&svc->handle, &match->token, hdr->rpc_status, payload, bytes);
    if (rc == CORD_ERR_SESSION_CHANGED) {
        uint32_t s;
        cord_svc_close(&svc->handle);
        svc->opened = 0u;
        svc->last_open_try_ns = now_ns();
        for (s = 0u; s < CORD_LINKD_MAX_PENDING_RPC; ++s) {
            svc->pending[s].active = 0u;
        }
        svc->pending_count = 0u;
    } else {
        match->active = 0u;
        if (svc->pending_count > 0u) {
            svc->pending_count -= 1u;
        }
    }
    core->stats.service_resp_rx += 1u;
    return rc;
}

static int32_t core_on_frame(void* varg, uint32_t lane, const char* wire_key, const cord_wire_hdr_t* hdr,
                             const uint8_t* payload, uint32_t payload_bytes) {
    cord_linkd_core_t* core = (cord_linkd_core_t*)varg;
    const char* name;
    route_rt_t* rt;
    svc_rt_t* svc;
    int32_t rc;

    (void)lane;
    if (core == NULL || hdr == NULL || wire_key == NULL) {
        return 1;
    }
    if (core->stopping != 0u) {
        return 1;
    }
    name = strip_key_prefix(core, wire_key);
    if (name == NULL) {
        core->stats.frames_dropped += 1u;
        return 1;
    }
    if (payload_bytes != hdr->payload_bytes) {
        core->stats.frames_dropped += 1u;
        return 1;
    }
    rc = linkd_wire_validate(hdr, core->cfg.node_id, core->cfg.max_hops);
    if (rc != CORD_OK) {
        if (hdr->origin_node_id == core->cfg.node_id) {
            core->stats.echo_drops += 1u;
        } else if ((uint32_t)hdr->hop_count >= core->cfg.max_hops) {
            core->stats.hop_drops += 1u;
        } else {
            core->stats.frames_dropped += 1u;
        }
        return 1;
    }
    if ((hdr->flags & CORD_WIRE_F_BLOB) != 0u || hdr->payload_crc32c != 0u) {
        uint32_t crc = cord_wire_crc32c(payload, (size_t)payload_bytes);
        if (crc != hdr->payload_crc32c) {
            core->stats.crc_errors += 1u;
            core->stats.frames_dropped += 1u;
            return 1;
        }
    }
    if (strcmp(name, CORD_LINKD_SAFETY_NAME) == 0) {
        rc = linkd_dedup_check(&core->dedup, name, hdr->origin_node_id, hdr->sender_session_id,
                               hdr->source_seq);
        if (rc != CORD_OK) {
            core->stats.order_drops += 1u;
            return 1;
        }
        core->stats.frames_rx += 1u;
        if (core->cfg.safety_proxy != 0u && core->safety_proxy_open != 0u &&
            payload_bytes >= (uint32_t)sizeof(cord_safety_snapshot_t)) {
            cord_safety_snapshot_t snap;
            memcpy(&snap, payload, sizeof(snap));
            if (snap.cl1_valid != 0u && snap.struct_size == (uint32_t)sizeof(snap)) {
                ignore_rc(linkd_safety_proxy_apply(&core->safety_proxy, &snap));
            }
        }
        return 0;
    }
    if (strncmp(name, "cord/sys/manifest/", 18) == 0) {
        const char* origin_node = name + 18;
        char expect[16];
        int n = snprintf(expect, sizeof(expect), "%u", hdr->origin_node_id);
        if (n < 0 || (size_t)n >= sizeof(expect) || strcmp(origin_node, expect) != 0) {
            core->stats.frames_dropped += 1u;
            return 1;
        }
        rc = linkd_dedup_check(&core->dedup, name, hdr->origin_node_id, hdr->sender_session_id,
                               hdr->source_seq);
        if (rc != CORD_OK) {
            core->stats.order_drops += 1u;
            return 1;
        }
        core->stats.frames_rx += 1u;
        rc = linkd_manifest_write_shard(runtime_root_of(&core->cfg), origin_node, payload, payload_bytes);
        if (rc == CORD_OK) {
            core->stats.manifest_writes += 1u;
            return 0;
        }
        core->stats.frames_dropped += 1u;
        return 1;
    }
    rt = find_route(core, name);
    if (rt != NULL) {
        if (rt->cfg.direction != CORD_LINKD_DIR_IMPORT) {
            core->stats.frames_dropped += 1u;
            return 1;
        }
        if (rt->cfg.schema_hash != 0u && hdr->schema_hash != rt->cfg.schema_hash) {
            core->stats.frames_dropped += 1u;
            return 1;
        }
        rc = linkd_dedup_check(&core->dedup, name, hdr->origin_node_id, hdr->sender_session_id,
                               hdr->source_seq);
        if (rc != CORD_OK) {
            core->stats.order_drops += 1u;
            return 1;
        }
        core->stats.frames_rx += 1u;
        if (rt->cfg.kind == CORD_LINKD_KIND_CHAN) {
            return linkd_route_import_chan(core, rt, hdr, payload, payload_bytes);
        }
        return linkd_route_import_blob(core, rt, hdr, payload, payload_bytes);
    }
    svc = find_service(core, name);
    if (svc != NULL) {
        if ((hdr->flags & (CORD_WIRE_F_SVC_REQ | CORD_WIRE_F_SVC_RESP)) == 0u) {
            core->stats.frames_dropped += 1u;
            return 1;
        }
        if (svc->cfg.schema_hash != 0u && hdr->schema_hash != svc->cfg.schema_hash) {
            core->stats.frames_dropped += 1u;
            return 1;
        }
        rc = linkd_dedup_check(&core->dedup, name, hdr->origin_node_id, hdr->sender_session_id,
                               hdr->source_seq);
        if (rc != CORD_OK) {
            core->stats.order_drops += 1u;
            return 1;
        }
        core->stats.frames_rx += 1u;
        if ((hdr->flags & CORD_WIRE_F_SVC_REQ) != 0u) {
            return handle_service_req(core, svc, name, hdr, payload, payload_bytes);
        }
        return handle_service_resp(core, svc, hdr, payload, payload_bytes);
    }
    core->stats.frames_dropped += 1u;
    return 1;
}

static int32_t send_export_chan(cord_linkd_core_t* core, route_rt_t* rt) {
    uint32_t sent = 0u;

    if (rt->chan_open == 0u) {
        return CORD_OK;
    }
    while (sent < 8u) {
        cord_cursor_t next_cursor = rt->chan_cursor;
        cord_frame_meta_t meta;
        uint32_t missed = 0u;
        uint32_t crc;
        cord_wire_hdr_t hdr;
        cord_wire_iov_t iov;
        char key[CORD_LINKD_KEY_MAX];
        int32_t rc;

        memset(&meta, 0, sizeof(meta));
        rc = cord_chan_read_next(&rt->chan, &next_cursor, rt->buf, rt->buf_cap, &meta, &missed);
        if (rc == CORD_ERR_AGAIN) {
            break;
        }
        if (rc == CORD_ERR_SESSION_CHANGED) {
            cord_chan_close(&rt->chan);
            rt->chan_open = 0u;
            rt->last_open_try_ns = now_ns();
            break;
        }
        if (rc != CORD_OK) {
            core->stats.frames_dropped += 1u;
            break;
        }
        if (meta.payload_bytes > rt->buf_cap) {
            core->stats.frames_dropped += 1u;
            break;
        }
        if (build_key(core, rt->cfg.name, key, sizeof(key)) != CORD_OK) {
            break;
        }
        crc = cord_wire_crc32c(rt->buf, (size_t)meta.payload_bytes);
        rt->tx_seq += 1u;
        fill_hdr(core, &hdr, (uint16_t)CORD_WIRE_F_POD, rt->tx_seq, rt->cfg.schema_hash, meta.write_mono_ns,
                 meta.payload_bytes, crc, 0u, 0u);
        if (rt->cfg.lane == CORD_LINKD_LANE_CTRL) {
            hdr.flags |= (uint16_t)CORD_WIRE_F_CTRL_QOS;
        }
        iov.base = rt->buf;
        iov.len = meta.payload_bytes;
        iov.reserved = 0u;
        rc = transport_send(core, rt->cfg.lane, key, &hdr, &iov, 1u, NULL, NULL);
        if (rc != CORD_OK) {
            core->stats.frames_dropped += 1u;
            break;
        }
        rt->chan_cursor = next_cursor;
        core->stats.frames_tx += 1u;
        sent += 1u;
    }
    return CORD_OK;
}

static int32_t send_export_blob(cord_linkd_core_t* core, route_rt_t* rt) {
    uint32_t sent = 0u;

    if (rt->blob_open == 0u) {
        return CORD_OK;
    }
    while (sent < 4u) {
        cord_cursor_t next_cursor = rt->blob_cursor;
        cord_blob_lease_t lease;
        uint32_t missed = 0u;
        const cord_blob_hdr_t* bh = NULL;
        const void* ptr = NULL;
        uint32_t bytes = 0u;
        uint32_t crc;
        cord_wire_hdr_t hdr;
        cord_wire_iov_t crc_iov[2];
        cord_wire_iov_t iov[2];
        lease_rec_t* rec;
        char key[CORD_LINKD_KEY_MAX];
        int32_t rc;

        memset(&lease, 0, sizeof(lease));
        lease.struct_size = (uint32_t)sizeof(lease);
        rc = cord_blob_acquire_next(&rt->blob, &next_cursor, &lease, &missed);
        if (rc == CORD_ERR_AGAIN) {
            break;
        }
        if (rc == CORD_ERR_SESSION_CHANGED) {
            if (rt->blob_open != 0u) {
                if (cord_blob_close(&rt->blob) == CORD_OK) {
                    rt->blob_open = 0u;
                }
            }
            rt->last_open_try_ns = now_ns();
            break;
        }
        if (rc != CORD_OK) {
            core->stats.frames_dropped += 1u;
            break;
        }
        rc = cord_blob_view(&rt->blob, &lease, &bh, &ptr, &bytes);
        if (rc != CORD_OK || bh == NULL) {
            ignore_rc(cord_blob_release(&rt->blob, &lease));
            core->stats.frames_dropped += 1u;
            break;
        }
        crc_iov[0].base = bh;
        crc_iov[0].len = (uint32_t)sizeof(cord_blob_hdr_t);
        crc_iov[0].reserved = 0u;
        crc_iov[1].base = ptr;
        crc_iov[1].len = bytes;
        crc_iov[1].reserved = 0u;
        crc = cord_wire_crc32c_iov(crc_iov, 2u);
        rt->tx_seq += 1u;
        fill_hdr(
            core, &hdr,
            (uint16_t)(CORD_WIRE_F_BLOB | (rt->cfg.lane == CORD_LINKD_LANE_CTRL ? CORD_WIRE_F_CTRL_QOS : 0u)),
            rt->tx_seq, rt->cfg.schema_hash, bh->stamp_mono_ns, (uint32_t)sizeof(cord_blob_hdr_t) + bytes,
            crc, bh->hal_session_id, 0u);
        if (build_key(core, rt->cfg.name, key, sizeof(key)) != CORD_OK) {
            ignore_rc(cord_blob_release(&rt->blob, &lease));
            break;
        }
        rec = lease_acquire(core, &rt->blob, &lease);
        if (rec == NULL) {
            ignore_rc(cord_blob_release(&rt->blob, &lease));
            core->stats.frames_dropped += 1u;
            break;
        }
        iov[0].base = bh;
        iov[0].len = (uint32_t)sizeof(cord_blob_hdr_t);
        iov[0].reserved = 0u;
        iov[1].base = ptr;
        iov[1].len = bytes;
        iov[1].reserved = 0u;
        rc = transport_send(core, rt->cfg.lane, key, &hdr, iov, 2u, core_on_drop, rec);
        if (rc != CORD_OK) {
            core->stats.frames_dropped += 1u;
            break;
        }
        rt->blob_cursor = next_cursor;
        core->stats.frames_tx += 1u;
        core->stats.blob_tx += 1u;
        sent += 1u;
    }
    return CORD_OK;
}

static void poll_export_routes(cord_linkd_core_t* core, uint64_t now) {
    uint32_t i;
    for (i = 0u; i < core->route_count; ++i) {
        route_rt_t* rt = &core->routes[i];
        int opened;
        if (rt->cfg.direction != CORD_LINKD_DIR_EXPORT) {
            continue;
        }
        opened = (rt->cfg.kind == CORD_LINKD_KIND_CHAN) ? (int)rt->chan_open : (int)rt->blob_open;
        if (opened != 0) {
            if (linkd_route_check_identity(core, rt) != CORD_OK) {
                if (rt->cfg.kind == CORD_LINKD_KIND_CHAN) {
                    cord_chan_close(&rt->chan);
                    rt->chan_open = 0u;
                } else if (rt->blob_open != 0u && cord_blob_close(&rt->blob) == CORD_OK) {
                    rt->blob_open = 0u;
                }
                rt->last_open_try_ns = now;
                continue;
            }
        }
        opened = (rt->cfg.kind == CORD_LINKD_KIND_CHAN) ? (int)rt->chan_open : (int)rt->blob_open;
        if (opened == 0) {
            if (rt->last_open_try_ns != 0u && now < rt->last_open_try_ns + CORE_LAZY_OPEN_INTERVAL_NS) {
                continue;
            }
            rt->last_open_try_ns = now;
            if (linkd_reopen_export_route(core, rt) != CORD_OK) {
                continue;
            }
        }
        if (rt->cfg.kind == CORD_LINKD_KIND_CHAN) {
            (void)send_export_chan(core, rt);
        } else {
            (void)send_export_blob(core, rt);
        }
    }
}

static void poll_service_proxies(cord_linkd_core_t* core, uint64_t now) {
    uint32_t i;
    for (i = 0u; i < core->svc_count; ++i) {
        svc_rt_t* svc = &core->svcs[i];
        uint32_t s;
        uint32_t free_slots;
        int session_broken = 0;

        if (svc->cfg.direction != CORD_LINKD_DIR_IMPORT) {
            continue;
        }
        if (svc->opened == 0u) {
            if (linkd_service_try_open(core, svc, now) != CORD_OK) {
                continue;
            }
        }
        for (s = 0u; s < CORD_LINKD_MAX_PENDING_RPC; ++s) {
            if (svc->pending[s].active != 0u && now >= svc->pending[s].deadline_ns) {
                int32_t rrc =
                    cord_svc_reply(&svc->handle, &svc->pending[s].token, CORD_ERR_TIMEOUT, NULL, 0u);
                if (rrc == CORD_ERR_SESSION_CHANGED) {
                    session_broken = 1;
                }
                svc->pending[s].active = 0u;
                if (svc->pending_count > 0u) {
                    svc->pending_count -= 1u;
                }
                core->stats.frames_dropped += 1u;
            }
        }
        if (session_broken != 0) {
            cord_svc_close(&svc->handle);
            svc->opened = 0u;
            svc->last_open_try_ns = now;
            for (s = 0u; s < CORD_LINKD_MAX_PENDING_RPC; ++s) {
                svc->pending[s].active = 0u;
            }
            svc->pending_count = 0u;
            continue;
        }
        free_slots = CORD_LINKD_MAX_PENDING_RPC - svc->pending_count;
        while (free_slots > 0u) {
            cord_svc_token_t tok;
            uint32_t req_bytes = 0u;
            char key[CORD_LINKD_KEY_MAX];
            cord_wire_hdr_t hdr;
            cord_wire_iov_t iov;
            uint32_t timeout_ms;
            uint32_t req_id;
            uint32_t slot_idx = CORD_LINKD_MAX_PENDING_RPC;
            int32_t rc;

            memset(&tok, 0, sizeof(tok));
            rc = cord_svc_poll_req(&svc->handle, &tok, svc->buf, svc->buf_cap, &req_bytes, 0u);
            if (rc == CORD_ERR_AGAIN || rc == CORD_ERR_TIMEOUT) {
                break;
            }
            if (rc == CORD_ERR_SESSION_CHANGED) {
                cord_svc_close(&svc->handle);
                svc->opened = 0u;
                svc->last_open_try_ns = now;
                for (s = 0u; s < CORD_LINKD_MAX_PENDING_RPC; ++s) {
                    svc->pending[s].active = 0u;
                }
                svc->pending_count = 0u;
                break;
            }
            if (rc != CORD_OK) {
                break;
            }
            if (linkd_payload_has_valid_target_session(svc->buf, req_bytes) == 0) {
                core->stats.rejected_wildcard += 1u;
                ignore_rc(cord_svc_reply(&svc->handle, &tok, CORD_ERR_PERM, NULL, 0u));
                continue;
            }
            if (build_key(core, svc->cfg.name, key, sizeof(key)) != CORD_OK) {
                ignore_rc(cord_svc_reply(&svc->handle, &tok, CORD_ERR_RANGE, NULL, 0u));
                continue;
            }
            for (s = 0u; s < CORD_LINKD_MAX_PENDING_RPC; ++s) {
                if (svc->pending[s].active == 0u) {
                    slot_idx = s;
                    break;
                }
            }
            if (slot_idx >= CORD_LINKD_MAX_PENDING_RPC) {
                ignore_rc(cord_svc_reply(&svc->handle, &tok, CORD_ERR_BUSY, NULL, 0u));
                continue;
            }
            req_id = svc->next_req_id;
            if (req_id == 0u) {
                req_id = 1u;
            }
            for (;;) {
                uint32_t collide = 0u;
                for (s = 0u; s < CORD_LINKD_MAX_PENDING_RPC; ++s) {
                    if (svc->pending[s].active != 0u && svc->pending[s].req_id == req_id) {
                        collide = 1u;
                        break;
                    }
                }
                if (collide == 0u) {
                    break;
                }
                req_id += 1u;
                if (req_id == 0u) {
                    req_id = 1u;
                }
            }
            svc->next_req_id = req_id + 1u;
            if (svc->next_req_id == 0u) {
                svc->next_req_id = 1u;
            }
            svc->tx_seq += 1u;
            timeout_ms = (tok.timeout_ms == 0u) ? 1000u : tok.timeout_ms;
            fill_hdr(core, &hdr, (uint16_t)(CORD_WIRE_F_SVC_REQ | CORD_WIRE_F_CTRL_QOS), svc->tx_seq,
                     svc->cfg.schema_hash, now, req_bytes, cord_wire_crc32c(svc->buf, (size_t)req_bytes), 0u,
                     0u);
            hdr.rpc_timeout_ms = tok.timeout_ms;
            hdr.reserved[0] = req_id;
            iov.base = svc->buf;
            iov.len = req_bytes;
            iov.reserved = 0u;
            rc = transport_send(core, CORD_LINKD_LANE_CTRL, key, &hdr, &iov, 1u, NULL, NULL);
            if (rc != CORD_OK) {
                ignore_rc(cord_svc_reply(&svc->handle, &tok, CORD_ERR_IO, NULL, 0u));
                continue;
            }
            svc->pending[slot_idx].active = 1u;
            svc->pending[slot_idx].req_id = req_id;
            svc->pending[slot_idx].token = tok;
            svc->pending[slot_idx].deadline_ns = now + ((uint64_t)timeout_ms * 1000000ULL) + 50000000ULL;
            svc->pending_count += 1u;
            free_slots -= 1u;
            core->stats.frames_tx += 1u;
            core->stats.service_req_tx += 1u;
        }
    }
}

static void poll_service_workers(cord_linkd_core_t* core) {
    uint32_t i;
    for (i = 0u; i < core->svc_count; ++i) {
        svc_rt_t* svc = &core->svcs[i];
        if (svc->cfg.direction != CORD_LINKD_DIR_EXPORT || svc->sync_inited == 0u) {
            continue;
        }
        for (;;) {
            rpc_done_t done;
            int have = 0;
            (void)pthread_mutex_lock(&svc->mu);
            if (svc->d_count > 0u) {
                done = svc->done[svc->d_head];
                memset(&svc->done[svc->d_head], 0, sizeof(svc->done[svc->d_head]));
                svc->d_head = (svc->d_head + 1u) % CORD_LINKD_RPC_DONE_CAP;
                svc->d_count -= 1u;
                (void)pthread_cond_broadcast(&svc->cv);
                have = 1;
            }
            (void)pthread_mutex_unlock(&svc->mu);
            if (have == 0) {
                break;
            }
            ignore_rc(send_service_resp(core, svc, svc->cfg.name, done.req_id, done.status, done.payload,
                                        done.payload_bytes, done.timeout_ms));
            free(done.payload);
        }
    }
}

static void poll_safety_export(cord_linkd_core_t* core, uint64_t now) {
    cord_safety_snapshot_t snap;
    char key[CORD_LINKD_KEY_MAX];
    cord_wire_hdr_t hdr;
    cord_wire_iov_t iov;
    int32_t rc;

    if (core->cfg.safety_export == 0u) {
        return;
    }
    if (core->last_safety_tx_ns != 0u && now < core->last_safety_tx_ns + CORE_SAFETY_INTERVAL_NS) {
        return;
    }
    core->last_safety_tx_ns = now;
    if (core->safety_export_open == 0u) {
        rc = cord_safety_open(&core->safety_local, CORD_LINKD_SAFETY_NAME, NULL);
        if (rc == CORD_ERR_NOENT) {
            return;
        }
        if (rc != CORD_OK) {
            return;
        }
        core->safety_export_open = 1u;
    }
    memset(&snap, 0, sizeof(snap));
    snap.struct_size = (uint32_t)sizeof(snap);
    rc = cord_safety_read(&core->safety_local, &snap);
    if (rc == CORD_ERR_SESSION_CHANGED) {
        cord_safety_close(&core->safety_local);
        core->safety_export_open = 0u;
        return;
    }
    if (rc != CORD_OK) {
        return;
    }
    if (snap.cl1_valid == 0u) {
        return;
    }
    if (build_key(core, CORD_LINKD_SAFETY_NAME, key, sizeof(key)) != CORD_OK) {
        return;
    }
    core->safety_seq += 1u;
    fill_hdr(core, &hdr, (uint16_t)(CORD_WIRE_F_HAS_SAFETY | CORD_WIRE_F_CTRL_QOS), core->safety_seq, 0u, now,
             (uint32_t)sizeof(snap), cord_wire_crc32c(&snap, sizeof(snap)), snap.global.global_session_id,
             0u);
    iov.base = &snap;
    iov.len = (uint32_t)sizeof(snap);
    iov.reserved = 0u;
    rc = transport_send(core, CORD_LINKD_LANE_CTRL, key, &hdr, &iov, 1u, NULL, NULL);
    if (rc == CORD_OK) {
        core->stats.frames_tx += 1u;
    }
}

static void poll_safety_proxy(cord_linkd_core_t* core, uint64_t now) {
    uint32_t stale;
    if (core->cfg.safety_proxy == 0u || core->safety_proxy_open == 0u) {
        return;
    }
    ignore_rc(linkd_safety_proxy_tick(&core->safety_proxy, now));
    stale = linkd_safety_proxy_is_stale(&core->safety_proxy);
    if (stale != 0u && core->proxy_was_stale == 0u) {
        core->stats.safety_stale_sets += 1u;
    }
    core->proxy_was_stale = stale;
}

static void poll_manifest_export(cord_linkd_core_t* core, uint64_t now) {
    char name[64];
    char key[CORD_LINKD_KEY_MAX];
    cord_wire_hdr_t hdr;
    cord_wire_iov_t iov;
    int32_t rc;
    uint32_t connected = 0u;

    if (core->cfg.manifest_export == 0u || core->manifest_json == NULL || core->manifest_len == 0u) {
        return;
    }
    if (core->transport.ops != NULL && core->transport.ops->is_connected != NULL) {
        connected = core->transport.ops->is_connected(core->transport.ctx, CORD_LINKD_LANE_CTRL);
    }
    if (connected != 0u && core->manifest_was_connected == 0u) {
        core->last_manifest_tx_ns = 0u;
    }
    core->manifest_was_connected = connected;
    if (core->last_manifest_tx_ns != 0u && now < core->last_manifest_tx_ns + CORE_MANIFEST_INTERVAL_NS) {
        return;
    }
    core->last_manifest_tx_ns = now;
    (void)snprintf(name, sizeof(name), "cord/sys/manifest/%u", core->cfg.node_id);
    if (build_key(core, name, key, sizeof(key)) != CORD_OK) {
        return;
    }
    core->manifest_seq += 1u;
    fill_hdr(core, &hdr, (uint16_t)(CORD_WIRE_F_POD | CORD_WIRE_F_CTRL_QOS), core->manifest_seq, 0u, now,
             core->manifest_len, cord_wire_crc32c(core->manifest_json, (size_t)core->manifest_len), 0u, 0u);
    iov.base = core->manifest_json;
    iov.len = core->manifest_len;
    iov.reserved = 0u;
    rc = transport_send(core, CORD_LINKD_LANE_CTRL, key, &hdr, &iov, 1u, NULL, NULL);
    if (rc == CORD_OK) {
        core->stats.frames_tx += 1u;
    }
}

static void stop_service_workers(cord_linkd_core_t* core) {
    uint32_t i;
    for (i = 0u; i < core->svc_count; ++i) {
        svc_rt_t* svc = &core->svcs[i];
        if (svc->worker_started == 0u) {
            continue;
        }
        (void)pthread_mutex_lock(&svc->mu);
        svc->worker_stop = 1u;
        (void)pthread_cond_broadcast(&svc->cv);
        (void)pthread_mutex_unlock(&svc->mu);
        (void)pthread_join(svc->worker_thread, NULL);
        svc->worker_started = 0u;
    }
}

static int32_t start_service_workers(cord_linkd_core_t* core) {
    uint32_t i;
    for (i = 0u; i < core->svc_count; ++i) {
        svc_rt_t* svc = &core->svcs[i];
        if (svc->cfg.direction != CORD_LINKD_DIR_EXPORT || svc->sync_inited == 0u) {
            continue;
        }
        svc->worker_stop = 0u;
        if (pthread_create(&svc->worker_thread, NULL, service_worker_main, svc) != 0) {
            stop_service_workers(core);
            return CORD_ERR_IO;
        }
        svc->worker_started = 1u;
    }
    return CORD_OK;
}

CORD_NODISCARD int32_t cord_linkd_core_create(cord_linkd_core_t** out, const cord_linkd_config_t* cfg,
                                              cord_link_transport_t transport) {
    cord_linkd_core_t* core;
    uint32_t i;
    int32_t rc;

    if (out == NULL || cfg == NULL || cfg->node_id == 0u || cfg->robot_id[0] == '\0') {
        return CORD_ERR_INVAL;
    }
    if (cfg->route_count > CORD_LINKD_MAX_ROUTES || cfg->service_count > CORD_LINKD_MAX_SERVICES) {
        return CORD_ERR_RANGE;
    }
    core = (cord_linkd_core_t*)calloc(1u, sizeof(*core));
    if (core == NULL) {
        return CORD_ERR_NOMEM;
    }
    core->cfg = *cfg;
    core->transport = transport;
    if (core->cfg.max_hops == 0u) {
        core->cfg.max_hops = CORD_LINKD_DEFAULT_MAX_HOPS;
    }
    if (core->cfg.safety_timeout_ms == 0u) {
        core->cfg.safety_timeout_ms = CORD_LINKD_DEFAULT_SAFETY_MS;
    }
    if (core->cfg.runtime_dir[0] == '\0') {
        const char* env = getenv("CORD_RUNTIME_DIR");
        (void)snprintf(core->cfg.runtime_dir, sizeof(core->cfg.runtime_dir), "%s",
                       (env != NULL && env[0] != '\0') ? env : "/run/cord");
    }
    core->self_session_id = make_session_id();
    linkd_dedup_init(&core->dedup);
    (void)pthread_mutex_init(&core->lease_mu, NULL);

    core->route_count = cfg->route_count;
    for (i = 0u; i < core->route_count; ++i) {
        route_rt_t* rt = &core->routes[i];
        rt->cfg = cfg->routes[i];
        if (rt->cfg.name[0] == '\0') {
            rc = CORD_ERR_INVAL;
            goto err_cleanup;
        }
        if (rt->cfg.lane >= CORD_LINKD_LANE_COUNT) {
            rt->cfg.lane =
                (rt->cfg.kind == CORD_LINKD_KIND_BLOB) ? CORD_LINKD_LANE_BULK : CORD_LINKD_LANE_CTRL;
        }
        if (rt->cfg.kind == CORD_LINKD_KIND_CHAN) {
            if (rt->cfg.slot_stride == 0u) {
                rt->cfg.slot_stride = CORD_LINKD_DEFAULT_SLOT_STRIDE;
            }
            if (rt->cfg.slot_count == 0u) {
                rt->cfg.slot_count = CORD_LINKD_DEFAULT_SLOT_COUNT;
            }
            if (rt->cfg.ring_depth == 0u) {
                rt->cfg.ring_depth = CORD_LINKD_DEFAULT_RING_DEPTH;
            }
            rc = linkd_init_route_chan(core, rt);
        } else if (rt->cfg.kind == CORD_LINKD_KIND_BLOB) {
            if (rt->cfg.slot_stride == 0u) {
                rt->cfg.slot_stride = CORD_LINKD_DEFAULT_BLOB_BYTES;
            }
            if (rt->cfg.ring_depth == 0u) {
                rt->cfg.ring_depth = CORD_LINKD_DEFAULT_RING_DEPTH;
            }
            if (rt->cfg.max_readers == 0u) {
                rt->cfg.max_readers = CORD_LINKD_DEFAULT_MAX_READERS;
            }
            if (rt->cfg.lease_timeout_ms == 0u) {
                rt->cfg.lease_timeout_ms = CORD_LINKD_DEFAULT_LEASE_MS;
            }
            rc = linkd_init_route_blob(core, rt);
        } else {
            rc = CORD_ERR_INVAL;
        }
        if (rc != CORD_OK) {
            goto err_cleanup;
        }
    }
    core->svc_count = cfg->service_count;
    for (i = 0u; i < core->svc_count; ++i) {
        svc_rt_t* svc = &core->svcs[i];
        svc->cfg = cfg->services[i];
        svc->core = core;
        if (svc->cfg.name[0] == '\0') {
            rc = CORD_ERR_INVAL;
            goto err_cleanup;
        }
        if (svc->cfg.lane >= CORD_LINKD_LANE_COUNT) {
            svc->cfg.lane = CORD_LINKD_LANE_CTRL;
        }
        rc = linkd_init_service(core, svc);
        if (rc != CORD_OK) {
            goto err_cleanup;
        }
    }
    if (core->cfg.safety_proxy != 0u) {
        rc = linkd_safety_proxy_open(&core->safety_proxy, core->cfg.safety_timeout_ms);
        if (rc != CORD_OK) {
            goto err_cleanup;
        }
        core->safety_proxy_open = 1u;
    }
    if (core->cfg.safety_export != 0u) {
        rc = cord_safety_open(&core->safety_local, CORD_LINKD_SAFETY_NAME, NULL);
        if (rc == CORD_OK) {
            core->safety_export_open = 1u;
        } else if (rc != CORD_ERR_NOENT) {
            goto err_cleanup;
        }
    }
    if (core->cfg.manifest_export != 0u) {
        rc = linkd_build_manifest(core);
        if (rc != CORD_OK) {
            goto err_cleanup;
        }
    }
    *out = core;
    return CORD_OK;

err_cleanup:
    linkd_release_local_resources(core, 1);
    (void)pthread_mutex_destroy(&core->lease_mu);
    free(core);
    return rc;
}

void cord_linkd_core_destroy(cord_linkd_core_t* core) {
    if (core == NULL) {
        return;
    }
    if (core->shutdown_done == 0u) {
        ignore_rc(cord_linkd_core_shutdown(core, 1000u));
    } else {
        linkd_release_local_resources(core, 0);
    }
    (void)pthread_mutex_destroy(&core->lease_mu);
    free(core);
}

CORD_NODISCARD int32_t cord_linkd_core_start(cord_linkd_core_t* core) {
    int32_t rc;
    if (core == NULL || core->transport.ops == NULL || core->transport.ctx == NULL ||
        core->transport.ops->start == NULL) {
        return CORD_ERR_INVAL;
    }
    rc = core->transport.ops->start(core->transport.ctx);
    if (rc != CORD_OK) {
        return rc;
    }
    core->started = 1u;
    rc = start_service_workers(core);
    if (rc != CORD_OK) {
        core->started = 0u;
        return rc;
    }
    return CORD_OK;
}

CORD_NODISCARD int32_t cord_linkd_core_step(cord_linkd_core_t* core, uint32_t timeout_ms) {
    int32_t rc;
    uint64_t now;

    if (core == NULL || core->started == 0u || core->stopping != 0u) {
        return CORD_ERR_INVAL;
    }
    rc = core->transport.ops->recv_poll(core->transport.ctx, CORD_LINKD_LANE_CTRL, CORD_LINKD_NAPI_BUDGET,
                                        timeout_ms, core_on_frame, core);
    if (rc < 0) {
        return rc;
    }
    rc = core->transport.ops->recv_poll(core->transport.ctx, CORD_LINKD_LANE_BULK,
                                        CORD_LINKD_NAPI_BUDGET_BULK, 0u, core_on_frame, core);
    if (rc < 0) {
        return rc;
    }
    now = now_ns();
    poll_export_routes(core, now);
    poll_service_proxies(core, now);
    poll_service_workers(core);
    poll_safety_export(core, now);
    poll_safety_proxy(core, now);
    poll_manifest_export(core, now);
    return CORD_OK;
}

CORD_NODISCARD int32_t cord_linkd_core_shutdown(cord_linkd_core_t* core, uint32_t drain_timeout_ms) {
    uint64_t deadline;
    uint32_t leases_left;
    int32_t first_err = CORD_OK;

    if (core == NULL) {
        return CORD_ERR_INVAL;
    }
    if (core->shutdown_done != 0u) {
        return CORD_OK;
    }
    core->stopping = 1u;
    if (core->transport_closed == 0u) {
        if (core->transport.ops != NULL && core->transport.ctx != NULL &&
            core->transport.ops->close != NULL) {
            core->transport.ops->close(core->transport.ctx);
        }
        core->transport_closed = 1u;
    }
    stop_service_workers(core);
    deadline = now_ns() + ((uint64_t)drain_timeout_ms * 1000000ULL);
    for (;;) {
        uint32_t active;
        (void)pthread_mutex_lock(&core->lease_mu);
        active = core->active_leases;
        (void)pthread_mutex_unlock(&core->lease_mu);
        if (active == 0u || now_ns() >= deadline) {
            break;
        }
        sleep_ms(1u);
    }
    (void)pthread_mutex_lock(&core->lease_mu);
    leases_left = core->active_leases;
    (void)pthread_mutex_unlock(&core->lease_mu);
    if (leases_left != 0u) {
        first_err = CORD_ERR_ACTIVE_LEASES;
    }
    linkd_release_local_resources(core, leases_left == 0u);
    core->shutdown_done = 1u;
    return first_err;
}

const cord_linkd_stats_t* cord_linkd_core_stats(const cord_linkd_core_t* core) {
    return (core != NULL) ? &core->stats : NULL;
}

uint32_t cord_linkd_core_active_leases(const cord_linkd_core_t* core) {
    uint32_t count;
    if (core == NULL) {
        return 0u;
    }
    (void)pthread_mutex_lock((pthread_mutex_t*)&core->lease_mu);
    count = core->active_leases;
    (void)pthread_mutex_unlock((pthread_mutex_t*)&core->lease_mu);
    return count;
}
