/**
 * @file manifest_client.hpp
 * @brief /run/cord/manifest.d 只读分片扫描、F_OFD_GETLK 活体核验与聚合输出。
 *
 * 唯一职责：供 cordctl 与单测解析活跃 manifest 分片，提取 domains/channels/
 * control_service，并跳过未持锁的死进程残留分片。
 */

#ifndef CORD_TOOLS_MANIFEST_CLIENT_HPP
#define CORD_TOOLS_MANIFEST_CLIENT_HPP

#include <cstdint>
#include <string>
#include <vector>

namespace cord::tools {

struct ManifestChannel {
    std::string name;
    std::string producer;
    std::string domain;
    std::string kind;
    std::string slot_type;
    uint64_t schema_hash = 0u;
    uint32_t stride = 0u;
    uint32_t count = 0u;
    uint32_t ring_depth = 0u;
};

struct ManifestDomain {
    std::string name;
    uint32_t domain_id = 0u;
    uint32_t domain_session_id = 0u;
    uint32_t global_session_id = 0u;
    uint32_t state_revision = 0u;
    uint32_t domain_revision = 0u;
    std::string control_service;
    std::string producer;
};

struct ManifestShard {
    std::string producer;
    std::string path;
    std::string raw_json;
    std::string control_service;
    std::string origin_node_id;
    std::string layout_hash;
};

struct ManifestSnapshot {
    std::vector<ManifestShard> shards;
    std::vector<ManifestDomain> domains;
    std::vector<ManifestChannel> channels;
    std::vector<std::string> control_services;
    std::vector<std::string> diagnostics;
    bool duplicate_producer = false;
    bool schema_conflict = false;
};

[[nodiscard]] std::string runtime_dir();
[[nodiscard]] bool manifest_lock_alive(const std::string& producer);
[[nodiscard]] bool manifest_lock_alive_in(const std::string& root, const std::string& producer);
[[nodiscard]] ManifestSnapshot scan_manifest_dir();
[[nodiscard]] ManifestSnapshot scan_manifest_dir_in(const std::string& root);
[[nodiscard]] std::string render_manifest_json(const ManifestSnapshot& snapshot);
[[nodiscard]] std::string render_manifest_table(const ManifestSnapshot& snapshot);
[[nodiscard]] const ManifestDomain* find_domain_by_name(const ManifestSnapshot& snapshot,
                                                        const std::string& name);
[[nodiscard]] const ManifestChannel* find_channel_by_name(const ManifestSnapshot& snapshot,
                                                          const std::string& name);
[[nodiscard]] std::string resolve_control_service(const ManifestSnapshot& snapshot,
                                                  const std::string& domain);

}  // namespace cord::tools

#endif /* CORD_TOOLS_MANIFEST_CLIENT_HPP */
