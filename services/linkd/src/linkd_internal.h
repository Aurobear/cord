/**
 * @file linkd_internal.h
 * @brief cord-linkd 核心内部共享数据结构与本地影子 SHM 托管辅助声明。
 */

#ifndef CORD_LINKD_INTERNAL_H
#define CORD_LINKD_INTERNAL_H

#include "cord/blob.h"
#include "cord/channel.h"
#include "cord/error.h"
#include "cord/safety.h"
#include "cord/service.h"
#include "cord/shm_layout.h"
#include "cord/wire.h"
#include "linkd_core.h"
#include "linkd_proto.h"
#include "safety_proxy.h"

#include <pthread.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORE_MAX_LEASES 64u
#define CORE_MANIFEST_CAP 8192u
#define CORE_SAFETY_INTERVAL_NS 10000000ULL
#define CORE_MANIFEST_INTERVAL_NS 1000000000ULL
#define CORE_LAZY_OPEN_INTERVAL_NS 20000000ULL
#define CORD_LINKD_MAX_PENDING_RPC 8u
#define CORD_LINKD_RPC_QUEUE_CAP 16u
#define CORD_LINKD_RPC_DONE_CAP 16u

static inline void ignore_rc(int32_t rc) {
    (void)rc;
}

typedef struct lease_rec_s {
    cord_linkd_core_t* core;
    cord_blob_t* blob;
    cord_blob_lease_t lease;
    uint32_t active;
    uint32_t reserved;
} lease_rec_t;

typedef struct route_rt_s {
    cord_linkd_route_cfg_t cfg;
    cord_chan_t chan;
    cord_blob_t blob;
    uint32_t chan_open;
    uint32_t blob_open;
    uint32_t blob_is_writer;
    uint32_t shm_ino_valid;
    cord_cursor_t chan_cursor;
    cord_cursor_t blob_cursor;
    uint8_t* buf;
    uint32_t buf_cap;
    uint32_t max_payload;
    uint32_t tx_seq;
    uint64_t last_open_try_ns;
    uint64_t shm_dev;
    uint64_t shm_ino;
} route_rt_t;

typedef struct svc_pending_s {
    uint32_t active;
    uint32_t req_id;
    cord_svc_token_t token;
    uint64_t deadline_ns;
} svc_pending_t;

typedef struct rpc_job_s {
    uint32_t req_id;
    uint32_t timeout_ms;
    uint32_t payload_bytes;
    uint32_t is_emergency;
    uint8_t* payload;
} rpc_job_t;

typedef struct rpc_done_s {
    uint32_t req_id;
    uint32_t timeout_ms;
    int32_t status;
    uint32_t payload_bytes;
    uint8_t* payload;
} rpc_done_t;

typedef struct svc_rt_s {
    cord_linkd_service_cfg_t cfg;
    struct cord_linkd_core_s* core;
    cord_svc_t handle;
    cord_svc_t emergency_handle;
    uint32_t opened;
    uint32_t emergency_opened;
    uint32_t tx_seq;
    uint32_t next_req_id;
    uint8_t* buf;
    uint32_t buf_cap;
    uint32_t pending_count;
    uint32_t sync_inited;
    svc_pending_t pending[CORD_LINKD_MAX_PENDING_RPC];
    uint64_t last_open_try_ns;
    pthread_t worker_thread;
    pthread_mutex_t mu;
    pthread_cond_t cv;
    uint32_t worker_started;
    uint32_t worker_stop;
    rpc_job_t queue[CORD_LINKD_RPC_QUEUE_CAP];
    uint32_t q_head;
    uint32_t q_tail;
    uint32_t q_count;
    rpc_done_t done[CORD_LINKD_RPC_DONE_CAP];
    uint32_t d_head;
    uint32_t d_tail;
    uint32_t d_count;
} svc_rt_t;

struct cord_linkd_core_s {
    cord_linkd_config_t cfg;
    cord_link_transport_t transport;
    route_rt_t routes[CORD_LINKD_MAX_ROUTES];
    uint32_t route_count;
    svc_rt_t svcs[CORD_LINKD_MAX_SERVICES];
    uint32_t svc_count;
    linkd_dedup_table_t dedup;
    uint32_t self_session_id;
    linkd_safety_proxy_t safety_proxy;
    uint32_t safety_proxy_open;
    uint32_t proxy_was_stale;
    cord_safety_t safety_local;
    uint32_t safety_export_open;
    uint32_t safety_seq;
    uint32_t manifest_seq;
    uint32_t started;
    uint32_t stopping;
    uint32_t shutdown_done;
    uint32_t transport_closed;
    uint32_t manifest_was_connected;
    uint64_t last_safety_tx_ns;
    uint64_t last_manifest_tx_ns;
    char* manifest_json;
    uint32_t manifest_len;
    lease_rec_t leases[CORE_MAX_LEASES];
    pthread_mutex_t lease_mu;
    uint32_t active_leases;
    cord_linkd_stats_t stats;
};

void linkd_release_local_resources(cord_linkd_core_t* core, int close_blobs);
CORD_NODISCARD int32_t linkd_init_route_chan(cord_linkd_core_t* core, route_rt_t* rt);
CORD_NODISCARD int32_t linkd_init_route_blob(cord_linkd_core_t* core, route_rt_t* rt);
CORD_NODISCARD int32_t linkd_init_service(cord_linkd_core_t* core, svc_rt_t* svc);
CORD_NODISCARD int32_t linkd_build_manifest(cord_linkd_core_t* core);
CORD_NODISCARD int32_t linkd_reopen_export_route(cord_linkd_core_t* core, route_rt_t* rt);
CORD_NODISCARD int32_t linkd_route_import_chan(cord_linkd_core_t* core, route_rt_t* rt,
                                               const cord_wire_hdr_t* hdr, const uint8_t* payload,
                                               uint32_t bytes);
CORD_NODISCARD int32_t linkd_route_import_blob(cord_linkd_core_t* core, route_rt_t* rt,
                                               const cord_wire_hdr_t* hdr, const uint8_t* payload,
                                               uint32_t bytes);
CORD_NODISCARD int32_t linkd_service_try_open(cord_linkd_core_t* core, svc_rt_t* svc, uint64_t now_ns);
int32_t linkd_route_shm_stat(cord_linkd_core_t* core, route_rt_t* rt, uint64_t* out_dev, uint64_t* out_ino);
int32_t linkd_route_check_identity(cord_linkd_core_t* core, route_rt_t* rt);

#ifdef __cplusplus
}
#endif

#endif /* CORD_LINKD_INTERNAL_H */
