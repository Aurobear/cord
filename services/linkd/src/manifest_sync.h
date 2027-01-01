/**
 * @file manifest_sync.h
 * @brief manifest.d 跨板分片同步：独立持久锁 + 同目录 tmp/fsync/rename 原子落盘。
 */

#ifndef CORD_LINKD_MANIFEST_SYNC_H
#define CORD_LINKD_MANIFEST_SYNC_H

#include "cord/error.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

CORD_NODISCARD int32_t linkd_manifest_write_shard(const char* runtime_root, const char* origin_node,
                                                  const void* payload, uint32_t payload_bytes);

#ifdef __cplusplus
}
#endif

#endif /* CORD_LINKD_MANIFEST_SYNC_H */
