/**
 * @file linkd_proto.c
 * @brief 线协议基础校验、半空间有符号差判序与 target_hal_session_id 严格白名单校验。
 */

#include "linkd_proto.h"

#include <string.h>

static int32_t key_matches(const linkd_dedup_entry_t* entry, const char* key, uint32_t origin_node_id) {
    if (entry->used == 0u || entry->origin_node_id != origin_node_id) {
        return 0;
    }
    return strncmp(entry->key, key, CORD_LINKD_DEDUP_KEY_MAX) == 0;
}

static void entry_reset(linkd_dedup_entry_t* entry, const char* key, uint32_t origin_node_id,
                        uint32_t sender_session_id, uint32_t source_seq) {
    size_t len = strlen(key);
    if (len >= (size_t)CORD_LINKD_DEDUP_KEY_MAX) {
        len = (size_t)CORD_LINKD_DEDUP_KEY_MAX - 1u;
    }
    memset(entry, 0, sizeof(*entry));
    memcpy(entry->key, key, len);
    entry->key[len] = '\0';
    entry->used = 1u;
    entry->origin_node_id = origin_node_id;
    entry->sender_session_id = sender_session_id;
    entry->last_source_seq = source_seq;
}

CORD_NODISCARD int32_t linkd_wire_validate(const cord_wire_hdr_t* hdr, uint32_t self_node_id,
                                           uint32_t max_hops) {
    if (hdr == NULL) {
        return CORD_ERR_INVAL;
    }
    if (hdr->magic != CORD_WIRE_MAGIC) {
        return CORD_ERR_CORRUPT;
    }
    if (hdr->version != CORD_WIRE_VERSION) {
        return CORD_ERR_ABI_MISMATCH;
    }
    if (hdr->origin_node_id == 0u || hdr->origin_node_id == self_node_id) {
        return CORD_ERR_INVAL;
    }
    if (hdr->sender_session_id == 0u) {
        return CORD_ERR_INVAL;
    }
    if ((uint32_t)hdr->hop_count >= max_hops) {
        return CORD_ERR_RANGE;
    }
    return CORD_OK;
}

void linkd_dedup_init(linkd_dedup_table_t* table) {
    if (table == NULL) {
        return;
    }
    memset(table, 0, sizeof(*table));
}

CORD_NODISCARD int32_t linkd_dedup_check(linkd_dedup_table_t* table, const char* key, uint32_t origin_node_id,
                                         uint32_t sender_session_id, uint32_t source_seq) {
    uint32_t i;
    linkd_dedup_entry_t* entry = NULL;

    if (table == NULL || key == NULL || key[0] == '\0') {
        return CORD_ERR_INVAL;
    }
    for (i = 0u; i < CORD_LINKD_DEDUP_SLOTS; ++i) {
        if (key_matches(&table->entries[i], key, origin_node_id) != 0) {
            entry = &table->entries[i];
            break;
        }
    }
    if (entry == NULL) {
        uint32_t idx = table->next_evict % CORD_LINKD_DEDUP_SLOTS;
        table->next_evict = (idx + 1u) % CORD_LINKD_DEDUP_SLOTS;
        entry = &table->entries[idx];
        entry_reset(entry, key, origin_node_id, sender_session_id, source_seq);
        return CORD_OK;
    }
    if (entry->sender_session_id != sender_session_id) {
        entry_reset(entry, key, origin_node_id, sender_session_id, source_seq);
        return CORD_OK;
    }
    if ((int32_t)(source_seq - entry->last_source_seq) <= 0) {
        return CORD_ERR_AGAIN;
    }
    entry->last_source_seq = source_seq;
    return CORD_OK;
}

static int match_literal(const uint8_t* payload, uint32_t bytes, uint32_t pos, const char* lit) {
    size_t lit_len = strlen(lit);
    if ((uint64_t)pos + (uint64_t)lit_len > (uint64_t)bytes) {
        return 0;
    }
    return memcmp(payload + pos, lit, lit_len) == 0;
}

static uint32_t skip_space(const uint8_t* payload, uint32_t bytes, uint32_t pos) {
    while (pos < bytes) {
        uint8_t c = payload[pos];
        if (c == (uint8_t)' ' || c == (uint8_t)'\t' || c == (uint8_t)'\n' || c == (uint8_t)'\r') {
            ++pos;
        } else {
            break;
        }
    }
    return pos;
}

static int parse_positive_u32(const uint8_t* payload, uint32_t bytes, uint32_t pos, uint32_t* out,
                              uint32_t* out_end) {
    uint64_t value = 0u;
    uint32_t digits = 0u;

    if (pos >= bytes || payload[pos] < (uint8_t)'0' || payload[pos] > (uint8_t)'9') {
        return 0;
    }
    if (payload[pos] == (uint8_t)'0') {
        /* 拒绝 "0" 与任何前导零非规范写法 */
        return 0;
    }
    while (pos < bytes && payload[pos] >= (uint8_t)'0' && payload[pos] <= (uint8_t)'9') {
        if (digits >= 10u) {
            return 0;
        }
        value = value * 10ULL + (uint64_t)(uint32_t)(payload[pos] - (uint8_t)'0');
        if (value > 0xFFFFFFFFULL) {
            return 0;
        }
        ++digits;
        ++pos;
    }
    if (digits == 0u) {
        return 0;
    }
    pos = skip_space(payload, bytes, pos);
    if (pos >= bytes) {
        return 0;
    }
    if (payload[pos] != (uint8_t)',' && payload[pos] != (uint8_t)'}' && payload[pos] != (uint8_t)']') {
        return 0;
    }
    *out = (uint32_t)value;
    *out_end = pos;
    return 1;
}

CORD_NODISCARD int32_t linkd_payload_has_valid_target_session(const uint8_t* payload,
                                                              uint32_t payload_bytes) {
    static const char field[] = "\"target_hal_session_id\"";
    const uint32_t field_len = (uint32_t)(sizeof(field) - 1u);
    uint32_t pos = 0u;
    uint32_t found = 0u;
    int depth = 0;

    if (payload == NULL || payload_bytes == 0u) {
        return 0;
    }
    while (pos < payload_bytes) {
        uint8_t ch = payload[pos];
        if (ch == (uint8_t)'{') {
            ++depth;
            ++pos;
            continue;
        }
        if (ch == (uint8_t)'}') {
            if (depth <= 0) {
                return 0;
            }
            --depth;
            ++pos;
            continue;
        }
        if (ch == (uint8_t)'"') {
            if (depth == 1 && match_literal(payload, payload_bytes, pos, field) != 0) {
                uint32_t cur = skip_space(payload, payload_bytes, pos + field_len);
                uint32_t value = 0u;
                uint32_t end = 0u;
                if (cur >= payload_bytes || payload[cur] != (uint8_t)':') {
                    return 0;
                }
                cur = skip_space(payload, payload_bytes, cur + 1u);
                if (parse_positive_u32(payload, payload_bytes, cur, &value, &end) == 0 || value == 0u) {
                    return 0;
                }
                found = 1u;
                pos = end;
                continue;
            }
            /* 跳过普通字符串字面量（含转义），防止字符串值或嵌套对象绕过顶层键检查 */
            ++pos;
            while (pos < payload_bytes) {
                if (payload[pos] == (uint8_t)'\\') {
                    pos += 2u;
                    continue;
                }
                if (payload[pos] == (uint8_t)'"') {
                    ++pos;
                    break;
                }
                ++pos;
            }
            continue;
        }
        ++pos;
    }
    return (found != 0u && depth == 0) ? 1 : 0;
}
