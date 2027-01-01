/**
 * @file linkd_core.h
 * @brief cord-linkd 跨板纯字节网桥核心配置、生命周期、统计与 CPU 核亲和 API。
 */

#ifndef CORD_LINKD_CORE_H
#define CORD_LINKD_CORE_H

#include "cord/error.h"
#include "cord/shm_layout.h"
#include "transport.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_LINKD_DIR_IMPORT 1u
#define CORD_LINKD_DIR_EXPORT 2u
#define CORD_LINKD_KIND_CHAN 1u
#define CORD_LINKD_KIND_BLOB 2u

#define CORD_LINKD_MAX_ROUTES 32u
#define CORD_LINKD_MAX_SERVICES 16u
#define CORD_LINKD_ROBOT_ID_MAX 64u
#define CORD_LINKD_RUNTIME_MAX 256u
#define CORD_LINKD_CPUS_WORDS 4u

#define CORD_LINKD_DEFAULT_SLOT_STRIDE 256u
#define CORD_LINKD_DEFAULT_SLOT_COUNT 1u
#define CORD_LINKD_DEFAULT_RING_DEPTH 8u
#define CORD_LINKD_DEFAULT_BLOB_BYTES 65536u
#define CORD_LINKD_DEFAULT_MAX_READERS 8u
#define CORD_LINKD_DEFAULT_LEASE_MS 50u
#define CORD_LINKD_DEFAULT_SVC_PAYLOAD 65536u
#define CORD_LINKD_DEFAULT_SAFETY_MS 200u
#define CORD_LINKD_DEFAULT_MAX_HOPS 4u

typedef struct cord_linkd_cpumask_s {
    uint64_t words[CORD_LINKD_CPUS_WORDS];
} cord_linkd_cpumask_t;

typedef struct cord_linkd_route_cfg_s {
    char name[CORD_NAME_MAX_BYTES];
    uint32_t direction;
    uint32_t kind;
    uint32_t lane;
    uint32_t slot_stride; /* chan: slot_stride_bytes; blob: slot_bytes */
    uint32_t slot_count;  /* chan only */
    uint32_t ring_depth;
    uint32_t max_readers;      /* blob only */
    uint32_t lease_timeout_ms; /* blob only */
    uint64_t schema_hash;
    uint64_t layout_hash;
} cord_linkd_route_cfg_t;

typedef struct cord_linkd_service_cfg_s {
    char name[CORD_NAME_MAX_BYTES];
    uint32_t direction;
    uint32_t lane;
    uint32_t max_payload_bytes;
    uint32_t reserved0;
    uint64_t schema_hash;
} cord_linkd_service_cfg_t;

typedef struct cord_linkd_config_s {
    uint32_t node_id;
    char robot_id[CORD_LINKD_ROBOT_ID_MAX];
    char runtime_dir[CORD_LINKD_RUNTIME_MAX];
    uint32_t max_hops;
    uint32_t safety_timeout_ms;
    uint32_t safety_export;
    uint32_t safety_proxy;
    uint32_t manifest_export;
    uint32_t route_count;
    cord_linkd_route_cfg_t routes[CORD_LINKD_MAX_ROUTES];
    uint32_t service_count;
    cord_linkd_service_cfg_t services[CORD_LINKD_MAX_SERVICES];
} cord_linkd_config_t;

typedef struct cord_linkd_stats_s {
    uint64_t frames_tx;
    uint64_t frames_rx;
    uint64_t frames_dropped;
    uint64_t crc_errors;
    uint64_t echo_drops;
    uint64_t hop_drops;
    uint64_t order_drops;
    uint64_t rejected_wildcard;
    uint64_t manifest_writes;
    uint64_t safety_stale_sets;
    uint64_t blob_tx;
    uint64_t blob_rx;
    uint64_t service_req_tx;
    uint64_t service_resp_rx;
    uint64_t service_req_rx;
    uint64_t blob_release_errors;
} cord_linkd_stats_t;

typedef struct cord_linkd_core_s cord_linkd_core_t;

void cord_linkd_config_init(cord_linkd_config_t* cfg);

CORD_NODISCARD int32_t cord_linkd_core_create(cord_linkd_core_t** out, const cord_linkd_config_t* cfg,
                                              cord_link_transport_t transport);
void cord_linkd_core_destroy(cord_linkd_core_t* core);

CORD_NODISCARD int32_t cord_linkd_core_start(cord_linkd_core_t* core);
CORD_NODISCARD int32_t cord_linkd_core_step(cord_linkd_core_t* core, uint32_t timeout_ms);
CORD_NODISCARD int32_t cord_linkd_core_shutdown(cord_linkd_core_t* core, uint32_t drain_timeout_ms);
const cord_linkd_stats_t* cord_linkd_core_stats(const cord_linkd_core_t* core);
uint32_t cord_linkd_core_active_leases(const cord_linkd_core_t* core);

/* 绑定当前进程到非隔离 housekeeping_cpus（SCHED_OTHER）并扫描 /proc/self/task/<tid>/status */
CORD_NODISCARD int32_t linkd_pin_and_verify_cpus(const cord_linkd_cpumask_t* housekeeping_mask,
                                                 const cord_linkd_cpumask_t* isolated_mask);
/* 仅扫描当前进程全部线程是否落入 isolated_mask；*out_offenders 记录违规线程数 */
CORD_NODISCARD int32_t linkd_verify_threads_avoid_isolated(const cord_linkd_cpumask_t* isolated_mask,
                                                           uint32_t* out_offenders);

#ifdef __cplusplus
}
#endif

#endif /* CORD_LINKD_CORE_H */
