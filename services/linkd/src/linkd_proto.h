/**
 * @file linkd_proto.h
 * @brief cord-linkd 线协议校验、三层防环判重与跨板控制包 target_hal_session_id 白名单接口。
 */

#ifndef CORD_LINKD_PROTO_H
#define CORD_LINKD_PROTO_H

#include "cord/error.h"
#include "cord/wire.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_LINKD_DEDUP_SLOTS 128u
#define CORD_LINKD_DEDUP_KEY_MAX 128u

typedef struct linkd_dedup_entry_s {
    uint32_t used;
    char key[CORD_LINKD_DEDUP_KEY_MAX];
    uint32_t origin_node_id;
    uint32_t sender_session_id;
    uint32_t last_source_seq;
} linkd_dedup_entry_t;

typedef struct linkd_dedup_table_s {
    linkd_dedup_entry_t entries[CORD_LINKD_DEDUP_SLOTS];
    uint32_t next_evict;
} linkd_dedup_table_t;

/* 基础门禁：magic/version/防回声/hop 上限 */
CORD_NODISCARD int32_t linkd_wire_validate(const cord_wire_hdr_t* hdr, uint32_t self_node_id,
                                           uint32_t max_hops);

void linkd_dedup_init(linkd_dedup_table_t* table);

/* 按 (key, origin_node_id) 跟踪 sender_session_id 与 source_seq；
 * 返回 CORD_OK 接受，CORD_ERR_AGAIN 丢弃乱序/重复包。 */
CORD_NODISCARD int32_t linkd_dedup_check(linkd_dedup_table_t* table, const char* key, uint32_t origin_node_id,
                                         uint32_t sender_session_id, uint32_t source_seq);

/* 跨板控制包必须显式携带合法正整数 "target_hal_session_id" (1..0xFFFFFFFF)；
 * 缺省、0、null、-0、负数、溢出、非数字字符串等一律返回 0（fail-closed 拒绝）。 */
CORD_NODISCARD int32_t linkd_payload_has_valid_target_session(const uint8_t* payload, uint32_t payload_bytes);

#ifdef __cplusplus
}
#endif

#endif /* CORD_LINKD_PROTO_H */
