/**
 * @file safety_proxy.h
 * @brief 算力盒侧 12 域代理安全页与断流 PROTECT_STALE 保护接口。
 */

#ifndef CORD_LINKD_SAFETY_PROXY_H
#define CORD_LINKD_SAFETY_PROXY_H

#include "cord/error.h"
#include "cord/safety.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_LINKD_SAFETY_NAME "cord/sys/safety/state"

typedef struct linkd_safety_proxy_s {
    cord_safety_t handle;
    uint32_t opened;
    uint32_t stale;
    uint32_t has_rx;
    uint32_t timeout_ms;
    uint32_t last_latch;
    uint32_t last_source_mask;
    uint32_t last_remote_global_session;
    uint64_t last_rx_ns;
    uint64_t opened_ns;
} linkd_safety_proxy_t;

CORD_NODISCARD int32_t linkd_safety_proxy_open(linkd_safety_proxy_t* sp, uint32_t timeout_ms);
void linkd_safety_proxy_close(linkd_safety_proxy_t* sp);

/* 收到远端完整 12 域安全快照：仅 |= 叠加 local latch，更新 session/epoch 后清 PROXY_STALE */
CORD_NODISCARD int32_t linkd_safety_proxy_apply(linkd_safety_proxy_t* sp,
                                                const cord_safety_snapshot_t* remote);

/* 周期检查心跳超时：仅置位 PROXY_STALE，绝不覆盖/清零 global_estop_latch */
CORD_NODISCARD int32_t linkd_safety_proxy_tick(linkd_safety_proxy_t* sp, uint64_t now_ns);

uint32_t linkd_safety_proxy_is_stale(const linkd_safety_proxy_t* sp);

#ifdef __cplusplus
}
#endif

#endif /* CORD_LINKD_SAFETY_PROXY_H */
