/**
 * @file service.h
 * @brief 控制面 8 槽无锁 RPC 服务环（SVC_RING，槽 0 专留安全急停）公开 C11 接口。
 */

#ifndef CORD_SERVICE_H
#define CORD_SERVICE_H

#include <stdint.h>

#include "cord/error.h"
#include "cord/shm_layout.h"
#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

/* cord_svc_opts_t.flags */
#define CORD_SVC_F_IC_SHM         (1u << 0)
#define CORD_SVC_F_EMERGENCY_SLOT (1u << 1)

/* 256B 不透明栈句柄 */
typedef struct cord_svc_s {
    CORD_ALIGNAS(8) uint8_t _opaque[256];
} cord_svc_t;

CORD_STATIC_ASSERT(sizeof(cord_svc_t) == 256u, "cord_svc_t must be 256B");

/* 32B 服务端请求令牌（轻量栈值对象，豁免 64B 倍数） */
typedef struct cord_svc_token_s {
    uint32_t struct_size;
    uint32_t slot_idx;
    uint32_t call_id;
    uint32_t req_seq;
    uint32_t client_pid;
    uint32_t timeout_ms;
    uint32_t reserved[2];
} cord_svc_token_t;

CORD_STATIC_ASSERT(sizeof(cord_svc_token_t) == 32u, "cord_svc_token_t must be 32B");

#define CORD_SVC_TOKEN_INIT \
    { (uint32_t)sizeof(cord_svc_token_t), 0u, 0u, 0u, 0u, 0u, { 0u, 0u } }

/* 64B 服务创建/打开选项 */
typedef struct cord_svc_opts_s {
    uint32_t struct_size;
    uint32_t flags;
    uint32_t max_payload_bytes;
    uint32_t _pad0;
    uint64_t expected_schema_hash;
    uint64_t layout_hash;
    uint64_t ic_layout_hash;
    uint64_t ic_base_addr;
    uint32_t ic_region_bytes;
    uint32_t reserved[3];
} cord_svc_opts_t;

CORD_STATIC_ASSERT(sizeof(cord_svc_opts_t) == 64u, "cord_svc_opts_t must be 64B");

#define CORD_SVC_OPTS_INIT \
    { (uint32_t)sizeof(cord_svc_opts_t), 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, { 0u, 0u, 0u } }

/* 128B 服务只读信息 */
typedef struct cord_svc_info_s {
    uint32_t struct_size;
    uint32_t abi_version;
    uint32_t shm_instance_id;
    uint32_t max_payload_bytes;
    uint32_t slot_count;
    uint32_t total_size_bytes;
    uint64_t layout_hash;
    uint64_t schema_hash;
    char     name[CORD_NAME_MAX_BYTES];
    uint32_t reserved[10];
} cord_svc_info_t;

CORD_STATIC_ASSERT(sizeof(cord_svc_info_t) == 128u, "cord_svc_info_t must be 128B");

#define CORD_SVC_INFO_INIT                                                                        \
    { (uint32_t)sizeof(cord_svc_info_t), 0u, 0u, 0u, 0u, 0u, 0u, 0u, { 0 },                       \
      { 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u } }

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_svc_create(cord_svc_t* h,
                                                       const char* name,
                                                       const cord_svc_opts_t* opts);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_svc_open(cord_svc_t* h,
                                                     const char* name,
                                                     const cord_svc_opts_t* opts);

CORD_ABI_EXPORT void cord_svc_close(cord_svc_t* h);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_svc_get_info(const cord_svc_t* h,
                                                         cord_svc_info_t* out_info);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_svc_call(cord_svc_t* h,
                                                     const void* req,
                                                     uint32_t req_bytes,
                                                     void* resp,
                                                     uint32_t resp_cap_bytes,
                                                     uint32_t* out_resp_bytes,
                                                     uint32_t timeout_ms);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_svc_poll_req(cord_svc_t* h,
                                                         cord_svc_token_t* out_tok,
                                                         void* req_buf,
                                                         uint32_t req_cap_bytes,
                                                         uint32_t* out_req_bytes,
                                                         uint32_t timeout_ms);

CORD_ABI_EXPORT CORD_NODISCARD int32_t cord_svc_reply(cord_svc_t* h,
                                                      const cord_svc_token_t* tok,
                                                      int32_t status,
                                                      const void* resp,
                                                      uint32_t resp_bytes);

#ifdef __cplusplus
}
#endif

#endif /* CORD_SERVICE_H */
