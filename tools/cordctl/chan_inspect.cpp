/**
 * @file chan_inspect.cpp
 * @brief cordctl 实时通信观测三件套与 watch 增强实现（只读 SHM + F_OFD 锁探针）。
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "chan_inspect.hpp"

#include "manifest_client.hpp"
#include "pod_decode.hpp"
#include "rpc_client.hpp"

#include <cord/cord.h>

#include <algorithm>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace cord::tools {
namespace {

volatile std::sig_atomic_t g_chan_stop = 0;
void chan_sigint_handler(int sig) {
    (void)sig;
    g_chan_stop = 1;
}

int emit_error(bool json, int code, const std::string& message) {
    if (json) {
        std::printf("{\"error\":%s,\"exit_code\":%d}\n", json_escape_string(message).c_str(), code);
        std::fflush(stdout);
    }
    std::fprintf(stderr, "cordctl: %s\n", message.c_str());
    return code;
}

using namespace detail;

struct ListEntry {
    ShmNode node;
    ManifestInfo manifest;
    WriterInfo writer;
};

int run_chan_list(bool json, const std::vector<std::string>& args) {
    bool include_all = false;
    for (const std::string& arg : args) {
        if (arg == "--all")
            include_all = true;
        else
            return emit_error(json, 2, "unexpected chan list argument: " + arg);
    }
    const ManifestSnapshot snapshot = scan_manifest_dir();
    std::vector<std::string> filenames;
    DIR* dir = ::opendir(shm_dir_path().c_str());
    if (dir != nullptr) {
        struct dirent* entry = nullptr;
        while ((entry = ::readdir(dir)) != nullptr) {
            const std::string name(entry->d_name);
            if (name == "." || name == ".." || name[0] == '.')
                continue;
            filenames.push_back(name);
        }
        ::closedir(dir);
    }
    std::sort(filenames.begin(), filenames.end());
    std::vector<ListEntry> entries;
    for (const std::string& filename : filenames) {
        ShmNode node;
        if (!read_shm_node(shm_dir_path() + "/" + filename, filename, node))
            continue;
        ListEntry item;
        item.node = node;
        item.manifest = lookup_manifest(snapshot, node.name);
        item.writer = probe_writer(node.name, node.protocol, node.header_writer_pid);
        entries.push_back(item);
    }
    for (const ManifestChannel& channel : snapshot.channels) {
        bool exists = false;
        for (const ListEntry& item : entries) {
            if (item.node.name == channel.name) {
                exists = true;
                break;
            }
        }
        if (exists)
            continue;
        ListEntry item;
        item.node.name = channel.name;
        item.node.protocol = protocol_from_manifest_kind(channel.kind);
        item.node.kind = kind_from_protocol(item.node.protocol);
        item.node.schema_hash = channel.schema_hash;
        item.node.slot_count = channel.count;
        item.node.slot_stride_bytes = channel.stride;
        item.node.ring_depth = channel.ring_depth;
        item.manifest.found = true;
        item.manifest.domain = channel.domain;
        item.manifest.producer = channel.producer;
        item.manifest.slot_type = channel.slot_type;
        item.manifest.schema_hash = channel.schema_hash;
        item.manifest.stride = channel.stride;
        item.manifest.count = channel.count;
        item.manifest.ring_depth = channel.ring_depth;
        entries.push_back(item);
    }
    std::sort(entries.begin(), entries.end(),
              [](const ListEntry& a, const ListEntry& b) { return a.node.name < b.node.name; });
    if (!json) {
        std::printf(
            "NAME\tPROTOCOL\tDOMAIN\tPRODUCER\tWRITER_PID\tWRITER_COMM\tGEOMETRY\tSCHEMA_HASH\tACTIVE\n");
        for (const ListEntry& item : entries) {
            if (!include_all && !item.writer.active)
                continue;
            std::printf("%s\t%s\t%s\t%s\t%u\t%s\t%s\t%s\t%s\n", item.node.name.c_str(),
                        protocol_name(item.node.protocol), item.manifest.domain.c_str(),
                        item.manifest.producer.c_str(), item.writer.pid, item.writer.comm.c_str(),
                        geometry_string(item.node).c_str(), hex64(item.node.schema_hash).c_str(),
                        item.writer.active ? "true" : "false");
        }
        return 0;
    }
    std::string channels_json = "[";
    bool first = true;
    for (const ListEntry& item : entries) {
        if (!include_all && !item.writer.active)
            continue;
        JsonObj obj;
        obj.add_string("name", item.node.name);
        obj.add_string("protocol", protocol_name(item.node.protocol));
        obj.add_u32("kind", item.node.kind);
        obj.add_string("domain", item.manifest.domain);
        obj.add_string("producer", item.manifest.producer);
        obj.add_u32("writer_pid", item.writer.pid);
        obj.add_string("writer_comm", item.writer.comm);
        obj.add_bool("active", item.writer.active);
        obj.add_string("geometry", geometry_string(item.node));
        obj.add_u32("slot_count", item.node.slot_count);
        obj.add_u32("slot_stride_bytes", item.node.slot_stride_bytes);
        obj.add_u32("ring_depth", item.node.ring_depth);
        if (item.node.protocol == Protocol::BlobPool)
            obj.add_u32("slot_bytes", item.node.slot_stride_bytes);
        obj.add_string("schema_hash", hex64(item.node.schema_hash));
        obj.add_string("layout_hash", hex64(item.node.layout_hash));
        obj.add_u32("shm_instance_id", item.node.shm_instance_id);
        obj.add_u32("total_size_bytes", item.node.total_size_bytes);
        obj.add_string("slot_type", item.manifest.slot_type);
        if (!first)
            channels_json.push_back(',');
        first = false;
        channels_json += obj.str();
    }
    channels_json.push_back(']');
    JsonObj root;
    root.add_raw("channels", channels_json);
    std::printf("%s\n", root.str().c_str());
    std::fflush(stdout);
    return 0;
}

struct InfoData {
    std::string name;
    Protocol protocol = Protocol::Unknown;
    uint32_t kind = 0u;
    uint32_t abi_version = 0u;
    uint32_t shm_instance_id = 0u;
    uint64_t layout_hash = 0u;
    uint64_t schema_hash = 0u;
    uint32_t slot_count = 0u;
    uint32_t slot_stride_bytes = 0u;
    uint32_t ring_depth = 0u;
    uint32_t total_size_bytes = 0u;
    uint32_t max_readers = 0u;
    uint32_t lease_timeout_ms = 0u;
    uint32_t max_domains = 0u;
    uint32_t active_domain_mask = 0u;
    bool has_latest = false;
    uint32_t latest_frame_seq = 0u;
    uint32_t latest_writer_session_id = 0u;
    uint64_t latest_write_mono_ns = 0u;
    double latest_age_ms = 0.0;
    uint32_t latest_payload_bytes = 0u;
    uint32_t latest_slot_idx = 0u;
    uint32_t latest_gen = 0u;
    std::string latest_error;
};

void set_latest_age(InfoData& data, uint64_t stamp_ns) {
    const uint64_t now = cord_now_mono_ns();
    const uint64_t age_ns = (now >= stamp_ns) ? (now - stamp_ns) : 0u;
    data.latest_age_ms = static_cast<double>(age_ns) / 1000000.0;
}

bool should_try_next_protocol(int32_t rc) noexcept {
    return rc == CORD_ERR_CORRUPT;
}

Protocol hint_local_protocol(const std::string& channel) {
    ShmNode node;
    const std::string filename = shm_filename(channel);
    if (!read_shm_node(shm_dir_path() + "/" + filename, filename, node))
        return Protocol::Unknown;
    return node.protocol;
}

bool probe_info(const std::string& channel, InfoData& data, int32_t& out_rc) {
    const Protocol hint = hint_local_protocol(channel);
    int32_t rc = CORD_ERR_NOENT;
    if (hint == Protocol::Unknown || hint == Protocol::SnapshotRing) {
        cord_chan_t chan;
        std::memset(&chan, 0, sizeof(chan));
        rc = cord_chan_open(&chan, channel.c_str(), nullptr);
        if (rc == CORD_OK) {
            cord_chan_info_t info = CORD_CHAN_INFO_INIT;
            info.struct_size = static_cast<uint32_t>(sizeof(info));
            rc = cord_chan_get_info(&chan, &info);
            if (rc != CORD_OK) {
                cord_chan_close(&chan);
                out_rc = rc;
                return false;
            }
            data.name = channel;
            data.protocol = Protocol::SnapshotRing;
            data.kind = info.kind;
            data.abi_version = info.abi_version;
            data.shm_instance_id = info.shm_instance_id;
            data.layout_hash = info.layout_hash;
            data.schema_hash = info.schema_hash;
            data.slot_count = info.slot_count;
            data.slot_stride_bytes = info.slot_stride_bytes;
            data.ring_depth = info.ring_depth;
            data.total_size_bytes = info.total_size_bytes;
            const uint64_t max_payload = static_cast<uint64_t>(info.slot_stride_bytes) * info.slot_count;
            if (max_payload > 0u && max_payload <= 64ULL * 1024ULL * 1024ULL) {
                std::vector<uint8_t> buffer(static_cast<size_t>(max_payload));
                cord_frame_meta_t meta = CORD_FRAME_META_INIT;
                rc = cord_chan_read_latest(&chan, buffer.data(), static_cast<uint32_t>(buffer.size()), &meta);
                if (rc == CORD_OK) {
                    data.has_latest = true;
                    data.latest_frame_seq = meta.frame_seq;
                    data.latest_writer_session_id = meta.writer_session_id;
                    data.latest_write_mono_ns = meta.write_mono_ns;
                    data.latest_payload_bytes = meta.payload_bytes;
                    set_latest_age(data, meta.write_mono_ns);
                } else if (rc != CORD_ERR_AGAIN) {
                    data.latest_error = cord_err_str(rc);
                }
            }
            cord_chan_close(&chan);
            out_rc = CORD_OK;
            return true;
        }
        if (hint == Protocol::SnapshotRing || !should_try_next_protocol(rc)) {
            out_rc = rc;
            return false;
        }
    }
    if (hint == Protocol::Unknown || hint == Protocol::BlobPool) {
        cord_blob_t blob;
        std::memset(&blob, 0, sizeof(blob));
        rc = cord_blob_open(&blob, channel.c_str(), nullptr);
        if (rc == CORD_OK) {
            cord_blob_info_t info = CORD_BLOB_INFO_INIT;
            info.struct_size = static_cast<uint32_t>(sizeof(info));
            rc = cord_blob_get_info(&blob, &info);
            if (rc != CORD_OK) {
                (void)cord_blob_close(&blob);
                out_rc = rc;
                return false;
            }
            data.name = channel;
            data.protocol = Protocol::BlobPool;
            data.kind = CORD_CH_BLOB_POOL;
            data.abi_version = info.abi_version;
            data.shm_instance_id = info.shm_instance_id;
            data.layout_hash = info.layout_hash;
            data.schema_hash = info.schema_hash;
            data.slot_count = info.ring_depth;
            data.slot_stride_bytes = info.slot_bytes;
            data.ring_depth = info.ring_depth;
            data.total_size_bytes = info.total_size_bytes;
            data.max_readers = info.max_readers;
            data.lease_timeout_ms = info.lease_timeout_ms;
            cord_blob_lease_t lease = CORD_BLOB_LEASE_INIT;
            lease.struct_size = static_cast<uint32_t>(sizeof(lease));
            rc = cord_blob_acquire_latest(&blob, &lease);
            if (rc == CORD_OK) {
                const cord_blob_hdr_t* hdr = nullptr;
                const void* payload = nullptr;
                uint32_t payload_bytes = 0u;
                const int32_t view_rc = cord_blob_view(&blob, &lease, &hdr, &payload, &payload_bytes);
                if (view_rc == CORD_OK && hdr != nullptr) {
                    data.has_latest = true;
                    data.latest_frame_seq = hdr->frame_seq;
                    data.latest_writer_session_id = hdr->hal_session_id;
                    data.latest_write_mono_ns = hdr->stamp_mono_ns;
                    data.latest_payload_bytes = hdr->payload_bytes;
                    data.latest_slot_idx = lease.slot_idx;
                    data.latest_gen = lease.gen;
                    set_latest_age(data, hdr->stamp_mono_ns);
                } else if (view_rc != CORD_OK) {
                    data.latest_error = cord_err_str(view_rc);
                }
                (void)cord_blob_release(&blob, &lease);
            } else if (rc != CORD_ERR_AGAIN) {
                data.latest_error = cord_err_str(rc);
            }
            (void)cord_blob_close(&blob);
            out_rc = CORD_OK;
            return true;
        }
        if (hint == Protocol::BlobPool || !should_try_next_protocol(rc)) {
            out_rc = rc;
            return false;
        }
    }
    if (hint == Protocol::Unknown || hint == Protocol::SvcRing) {
        cord_svc_t svc;
        std::memset(&svc, 0, sizeof(svc));
        rc = cord_svc_open(&svc, channel.c_str(), nullptr);
        if (rc == CORD_OK) {
            cord_svc_info_t info = CORD_SVC_INFO_INIT;
            info.struct_size = static_cast<uint32_t>(sizeof(info));
            rc = cord_svc_get_info(&svc, &info);
            if (rc != CORD_OK) {
                cord_svc_close(&svc);
                out_rc = rc;
                return false;
            }
            data.name = channel;
            data.protocol = Protocol::SvcRing;
            data.kind = CORD_CH_SVC_RING;
            data.abi_version = info.abi_version;
            data.shm_instance_id = info.shm_instance_id;
            data.layout_hash = info.layout_hash;
            data.schema_hash = info.schema_hash;
            data.slot_count = info.slot_count;
            data.slot_stride_bytes = info.max_payload_bytes;
            data.ring_depth = info.slot_count;
            data.total_size_bytes = info.total_size_bytes;
            cord_svc_close(&svc);
            out_rc = CORD_OK;
            return true;
        }
        if (hint == Protocol::SvcRing || !should_try_next_protocol(rc)) {
            out_rc = rc;
            return false;
        }
    }
    if (hint == Protocol::Unknown || hint == Protocol::SafetyPage) {
        cord_safety_t safety;
        std::memset(&safety, 0, sizeof(safety));
        rc = cord_safety_open(&safety, channel.c_str(), nullptr);
        if (rc == CORD_OK) {
            cord_safety_info_t info = CORD_SAFETY_INFO_INIT;
            info.struct_size = static_cast<uint32_t>(sizeof(info));
            rc = cord_safety_get_info(&safety, &info);
            if (rc != CORD_OK) {
                cord_safety_close(&safety);
                out_rc = rc;
                return false;
            }
            data.name = channel;
            data.protocol = Protocol::SafetyPage;
            data.abi_version = info.abi_version;
            data.shm_instance_id = info.shm_instance_id;
            data.layout_hash = info.layout_hash;
            data.slot_count = info.max_domains;
            data.slot_stride_bytes = 64u;
            data.total_size_bytes = CORD_SAFETY_PAGE_BYTES;
            data.max_domains = info.max_domains;
            data.active_domain_mask = info.active_domain_mask;
            cord_safety_close(&safety);
            out_rc = CORD_OK;
            return true;
        }
    }
    out_rc = rc;
    return false;
}

int run_chan_info(bool json, const std::vector<std::string>& args) {
    if (args.size() != 1u)
        return emit_error(json, 2, "usage: cordctl chan info <channel>");
    const std::string channel = args[0];
    InfoData data;
    int32_t rc = CORD_OK;
    if (!probe_info(channel, data, rc))
        return emit_error(json, cord_error_to_exit(rc),
                          "cannot open channel " + channel + ": " + cord_err_str(rc));
    const ManifestSnapshot snapshot = scan_manifest_dir();
    const ManifestInfo manifest = lookup_manifest(snapshot, channel);
    ShmNode header_node;
    (void)read_shm_node(shm_dir_path() + "/" + shm_filename(channel), shm_filename(channel), header_node);
    const WriterInfo writer = probe_writer(channel, data.protocol, header_node.header_writer_pid);
    if (!json) {
        std::printf("name=%s protocol=%s kind=%u abi_version=%u shm_instance_id=%u\n", data.name.c_str(),
                    protocol_name(data.protocol), data.kind, data.abi_version, data.shm_instance_id);
        std::printf("layout_hash=%s schema_hash=%s geometry=%s total_size_bytes=%u\n",
                    hex64(data.layout_hash).c_str(), hex64(data.schema_hash).c_str(),
                    (std::to_string(data.slot_count) + "x" + std::to_string(data.slot_stride_bytes)).c_str(),
                    data.total_size_bytes);
        std::printf("writer_pid=%u writer_comm=%s active=%s domain=%s producer=%s\n", writer.pid,
                    writer.comm.c_str(), writer.active ? "true" : "false", manifest.domain.c_str(),
                    manifest.producer.c_str());
        if (!manifest.slot_names.empty()) {
            std::string names;
            for (size_t i = 0u; i < manifest.slot_names.size(); ++i) {
                if (i > 0u)
                    names += ",";
                names += manifest.slot_names[i];
            }
            std::printf("slot_names=[%s]\n", names.c_str());
        }
        if (data.has_latest) {
            std::printf(
                "latest frame_seq=%u writer_session_id=%u write_mono_ns=%llu age_ms=%.3f payload_bytes=%u\n",
                data.latest_frame_seq, data.latest_writer_session_id,
                static_cast<unsigned long long>(data.latest_write_mono_ns), data.latest_age_ms,
                data.latest_payload_bytes);
        } else {
            std::printf("latest none%s%s\n",
                        data.latest_error.empty() ? "" : " error=", data.latest_error.c_str());
        }
        return 0;
    }
    JsonObj root;
    root.add_string("name", data.name);
    root.add_string("protocol", protocol_name(data.protocol));
    root.add_u32("kind", data.kind);
    root.add_u32("abi_version", data.abi_version);
    root.add_u32("shm_instance_id", data.shm_instance_id);
    root.add_string("layout_hash", hex64(data.layout_hash));
    root.add_string("schema_hash", hex64(data.schema_hash));
    root.add_u32("slot_count", data.slot_count);
    root.add_u32("slot_stride_bytes", data.slot_stride_bytes);
    root.add_u32("ring_depth", data.ring_depth);
    root.add_u32("total_size_bytes", data.total_size_bytes);
    if (data.protocol == Protocol::BlobPool) {
        root.add_u32("slot_bytes", data.slot_stride_bytes);
        root.add_u32("max_readers", data.max_readers);
        root.add_u32("lease_timeout_ms", data.lease_timeout_ms);
    }
    if (data.protocol == Protocol::SafetyPage) {
        root.add_u32("max_domains", data.max_domains);
        root.add_u32("active_domain_mask", data.active_domain_mask);
    }
    root.add_u32("writer_pid", writer.pid);
    root.add_string("writer_comm", writer.comm);
    root.add_bool("active", writer.active);
    root.add_string("domain", manifest.domain);
    root.add_string("producer", manifest.producer);
    root.add_string("slot_type", manifest.slot_type);
    std::string names_json = "[";
    for (size_t i = 0u; i < manifest.slot_names.size(); ++i) {
        if (i > 0u)
            names_json.push_back(',');
        names_json += json_escape_string(manifest.slot_names[i]);
    }
    names_json.push_back(']');
    root.add_raw("slot_names", names_json);
    if (data.has_latest) {
        JsonObj latest;
        latest.add_u32("frame_seq", data.latest_frame_seq);
        latest.add_u32("writer_session_id", data.latest_writer_session_id);
        latest.add_u64("write_mono_ns", data.latest_write_mono_ns);
        latest.add_double("age_ms", data.latest_age_ms);
        latest.add_u32("payload_bytes", data.latest_payload_bytes);
        if (data.protocol == Protocol::BlobPool) {
            latest.add_u32("slot_idx", data.latest_slot_idx);
            latest.add_u32("gen", data.latest_gen);
        }
        root.add_raw("latest", latest.str());
    } else {
        root.add_raw("latest", "null");
        if (!data.latest_error.empty())
            root.add_string("latest_error", data.latest_error);
    }
    std::printf("%s\n", root.str().c_str());
    std::fflush(stdout);
    return 0;
}

struct HzSample {
    uint64_t ts_ns = 0u;
    uint32_t bytes = 0u;
    uint32_t session = 0u;
};
struct HzStats {
    double hz = 0.0;
    double min_ms = 0.0;
    double p50_ms = 0.0;
    double p99_ms = 0.0;
    double max_ms = 0.0;
    double kbps = 0.0;
    uint64_t frames = 0u;
    uint64_t bytes = 0u;
};

double percentile_ms(const std::vector<double>& sorted, double fraction) {
    if (sorted.empty())
        return 0.0;
    const double raw = std::ceil(fraction * static_cast<double>(sorted.size() - 1u));
    size_t index = static_cast<size_t>(raw);
    if (index >= sorted.size())
        index = sorted.size() - 1u;
    return sorted[index];
}

HzStats compute_hz_stats(const std::vector<HzSample>& samples) {
    HzStats stats;
    stats.frames = static_cast<uint64_t>(samples.size());
    if (samples.size() < 2u) {
        for (const HzSample& sample : samples)
            stats.bytes += sample.bytes;
        return stats;
    }
    std::vector<double> intervals;
    intervals.reserve(samples.size() - 1u);
    uint64_t interval_bytes = 0u;
    for (size_t i = 1u; i < samples.size(); ++i) {
        const uint64_t diff =
            (samples[i].ts_ns >= samples[i - 1u].ts_ns) ? (samples[i].ts_ns - samples[i - 1u].ts_ns) : 0u;
        intervals.push_back(static_cast<double>(diff) / 1000000.0);
        interval_bytes += samples[i].bytes;
    }
    stats.bytes = interval_bytes;
    std::sort(intervals.begin(), intervals.end());
    stats.min_ms = intervals.front();
    stats.max_ms = intervals.back();
    stats.p50_ms = percentile_ms(intervals, 0.5);
    stats.p99_ms = percentile_ms(intervals, 0.99);
    const uint64_t span_ns =
        (samples.back().ts_ns >= samples.front().ts_ns) ? (samples.back().ts_ns - samples.front().ts_ns) : 0u;
    if (span_ns > 0u) {
        const double span_s = static_cast<double>(span_ns) / 1000000000.0;
        stats.hz = static_cast<double>(samples.size() - 1u) / span_s;
        stats.kbps = static_cast<double>(interval_bytes) / span_s / 1024.0;
    }
    return stats;
}

void print_hz_stats(bool json, const std::string& channel, Protocol protocol, uint32_t window,
                    const HzStats& stats, uint64_t missed, uint64_t session_changes) {
    if (json) {
        JsonObj obj;
        obj.add_string("channel", channel);
        obj.add_string("protocol", protocol_name(protocol));
        obj.add_u32("window", window);
        obj.add_u64("frames", stats.frames);
        obj.add_double("hz", stats.hz);
        obj.add_double("min_ms", stats.min_ms);
        obj.add_double("p50_ms", stats.p50_ms);
        obj.add_double("p99_ms", stats.p99_ms);
        obj.add_double("max_ms", stats.max_ms);
        obj.add_double("kbps", stats.kbps);
        obj.add_u64("shm_missed", missed);
        obj.add_u64("session_changes", session_changes);
        obj.add_u64("bytes", stats.bytes);
        std::printf("%s\n", obj.str().c_str());
    } else {
        std::printf(
            "channel=%s protocol=%s hz=%.2f frames=%llu min_ms=%.3f p50_ms=%.3f p99_ms=%.3f "
            "max_ms=%.3f kbps=%.2f shm_missed=%llu session_changes=%llu\n",
            channel.c_str(), protocol_name(protocol), stats.hz, static_cast<unsigned long long>(stats.frames),
            stats.min_ms, stats.p50_ms, stats.p99_ms, stats.max_ms, stats.kbps,
            static_cast<unsigned long long>(missed), static_cast<unsigned long long>(session_changes));
    }
    std::fflush(stdout);
}

int run_chan_hz(bool json, const std::vector<std::string>& args) {
    if (args.empty())
        return emit_error(json, 2, "usage: cordctl chan hz <channel> [--window N] [--count M]");
    const std::string channel = args[0];
    uint32_t window = 100u;
    uint64_t max_count = 0u;
    for (size_t i = 1u; i < args.size(); ++i) {
        if (args[i] == "--window") {
            if (i + 1u >= args.size() || !parse_u32_text(args[i + 1u], window) || window < 2u)
                return emit_error(json, 2, "invalid --window value");
            ++i;
        } else if (args[i] == "--count") {
            if (i + 1u >= args.size() || !parse_u64_text(args[i + 1u], max_count))
                return emit_error(json, 2, "invalid --count value");
            ++i;
        } else {
            return emit_error(json, 2, "unexpected chan hz argument: " + args[i]);
        }
    }
    std::signal(SIGINT, chan_sigint_handler);
    g_chan_stop = 0;
    const Protocol hint = hint_local_protocol(channel);
    int32_t rc = CORD_ERR_NOENT;
    if (hint == Protocol::Unknown || hint == Protocol::SnapshotRing) {
        cord_chan_t chan;
        std::memset(&chan, 0, sizeof(chan));
        rc = cord_chan_open(&chan, channel.c_str(), nullptr);
        if (rc == CORD_OK) {
            cord_chan_info_t info = CORD_CHAN_INFO_INIT;
            info.struct_size = static_cast<uint32_t>(sizeof(info));
            rc = cord_chan_get_info(&chan, &info);
            if (rc != CORD_OK) {
                cord_chan_close(&chan);
                return emit_error(json, cord_error_to_exit(rc),
                                  "channel info failed: " + std::string(cord_err_str(rc)));
            }
            const uint64_t max_payload = static_cast<uint64_t>(info.slot_stride_bytes) * info.slot_count;
            if (max_payload == 0u || max_payload > 64ULL * 1024ULL * 1024ULL) {
                cord_chan_close(&chan);
                return emit_error(json, 1, "channel geometry invalid");
            }
            std::vector<uint8_t> buffer(static_cast<size_t>(max_payload));
            cord_cursor_t cursor = CORD_CURSOR_INIT;
            std::vector<HzSample> samples;
            uint64_t missed_total = 0u, session_changes = 0u, printed = 0u;
            uint32_t last_session = 0u;
            uint64_t last_second_ns = cord_now_mono_ns();
            int result = 0;
            while (g_chan_stop == 0) {
                cord_frame_meta_t meta = CORD_FRAME_META_INIT;
                uint32_t missed = 0u;
                rc = cord_chan_read_next(&chan, &cursor, buffer.data(), static_cast<uint32_t>(buffer.size()),
                                         &meta, &missed);
                bool got = false;
                HzSample sample;
                if (rc == CORD_OK) {
                    missed_total += missed;
                    if (last_session != 0u && meta.writer_session_id != 0u &&
                        meta.writer_session_id != last_session)
                        ++session_changes;
                    last_session = meta.writer_session_id;
                    sample.ts_ns = meta.write_mono_ns;
                    sample.bytes = meta.payload_bytes;
                    sample.session = meta.writer_session_id;
                    got = true;
                } else if (rc == CORD_ERR_AGAIN || rc == CORD_ERR_BUSY) {
                    sleep_ms(2u);
                } else {
                    result = emit_error(json, cord_error_to_exit(rc),
                                        std::string("channel read failed: ") + cord_err_str(rc));
                    break;
                }
                if (got) {
                    if (!samples.empty() && sample.ts_ns < samples.back().ts_ns)
                        samples.clear();
                    samples.push_back(sample);
                    if (samples.size() > static_cast<size_t>(window))
                        samples.erase(samples.begin());
                    if (max_count > 0u && samples.size() >= static_cast<size_t>(window)) {
                        print_hz_stats(json, channel, Protocol::SnapshotRing, window,
                                       compute_hz_stats(samples), missed_total, session_changes);
                        if (++printed >= max_count)
                            break;
                        samples.clear();
                    }
                }
                if (max_count == 0u) {
                    const uint64_t now = cord_now_mono_ns();
                    if (now >= last_second_ns && now - last_second_ns >= 1000000000ULL) {
                        last_second_ns = now;
                        const bool stalled =
                            !samples.empty() && now > samples.back().ts_ns &&
                            (now - samples.back().ts_ns) >= 1000000000ULL;
                        print_hz_stats(json, channel, Protocol::SnapshotRing, window,
                                       stalled ? HzStats{} : compute_hz_stats(samples), missed_total,
                                       session_changes);
                    }
                }
            }
            cord_chan_close(&chan);
            return (g_chan_stop != 0) ? static_cast<int>(ToolExitCode::Interrupted) : result;
        }
        if (hint == Protocol::SnapshotRing || !should_try_next_protocol(rc)) {
            return emit_error(json, cord_error_to_exit(rc),
                              "cannot open channel " + channel + ": " + cord_err_str(rc));
        }
    }
    if (hint != Protocol::Unknown && hint != Protocol::BlobPool) {
        return emit_error(json, cord_error_to_exit(CORD_ERR_UNSUPPORTED),
                          "channel protocol does not support hz: " + channel);
    }
    cord_blob_t blob;
    std::memset(&blob, 0, sizeof(blob));
    rc = cord_blob_open(&blob, channel.c_str(), nullptr);
    if (rc != CORD_OK)
        return emit_error(json, cord_error_to_exit(rc),
                          "cannot open channel " + channel + ": " + cord_err_str(rc));
    cord_cursor_t cursor = CORD_CURSOR_INIT;
    std::vector<HzSample> samples;
    uint64_t missed_total = 0u, session_changes = 0u, printed = 0u;
    uint32_t last_session = 0u;
    uint64_t last_second_ns = cord_now_mono_ns();
    int result = 0;
    while (g_chan_stop == 0) {
        cord_blob_lease_t lease = CORD_BLOB_LEASE_INIT;
        lease.struct_size = static_cast<uint32_t>(sizeof(lease));
        uint32_t missed = 0u;
        rc = cord_blob_acquire_next(&blob, &cursor, &lease, &missed);
        bool got = false;
        HzSample sample;
        if (rc == CORD_OK) {
            const cord_blob_hdr_t* hdr = nullptr;
            const void* payload = nullptr;
            uint32_t payload_bytes = 0u;
            const int32_t view_rc = cord_blob_view(&blob, &lease, &hdr, &payload, &payload_bytes);
            if (view_rc == CORD_OK && hdr != nullptr) {
                missed_total += missed;
                const uint32_t session = hdr->hal_session_id;
                if (last_session != 0u && session != 0u && session != last_session)
                    ++session_changes;
                last_session = session;
                sample.ts_ns = hdr->stamp_mono_ns;
                sample.bytes = hdr->payload_bytes;
                sample.session = session;
                got = true;
            }
            (void)cord_blob_release(&blob, &lease);
        } else if (rc == CORD_ERR_AGAIN || rc == CORD_ERR_BUSY) {
            sleep_ms(2u);
        } else {
            result = emit_error(json, cord_error_to_exit(rc),
                                std::string("blob acquire failed: ") + cord_err_str(rc));
            break;
        }
        if (got) {
            if (!samples.empty() && sample.ts_ns < samples.back().ts_ns)
                samples.clear();
            samples.push_back(sample);
            if (samples.size() > static_cast<size_t>(window))
                samples.erase(samples.begin());
            if (max_count > 0u && samples.size() >= static_cast<size_t>(window)) {
                print_hz_stats(json, channel, Protocol::BlobPool, window, compute_hz_stats(samples),
                               missed_total, session_changes);
                if (++printed >= max_count)
                    break;
                samples.clear();
            }
        }
        if (max_count == 0u) {
            const uint64_t now = cord_now_mono_ns();
            if (now >= last_second_ns && now - last_second_ns >= 1000000000ULL) {
                last_second_ns = now;
                const bool stalled = !samples.empty() && now > samples.back().ts_ns &&
                                     (now - samples.back().ts_ns) >= 1000000000ULL;
                print_hz_stats(json, channel, Protocol::BlobPool, window,
                               stalled ? HzStats{} : compute_hz_stats(samples), missed_total,
                               session_changes);
            }
        }
    }
    (void)cord_blob_close(&blob);
    return (g_chan_stop != 0) ? static_cast<int>(ToolExitCode::Interrupted) : result;
}

uint32_t head_hash(const uint8_t* data, uint32_t bytes) {
    uint32_t checksum = 0u;
    const uint32_t limit = (bytes < 64u) ? bytes : 64u;
    for (uint32_t i = 0u; i < limit; ++i)
        checksum = (checksum * 131u) + data[i];
    return checksum;
}

int run_watch(bool json, const std::vector<std::string>& args) {
    if (args.empty())
        return emit_error(json, 2,
                          "usage: cordctl watch <channel> [--decode [auto|<pod>|raw]] [--rate-hz N] "
                          "[--slot K] [--count N]");
    const std::string channel = args[0];
    bool decode_enabled = false;
    std::string decode_mode = "auto";
    double rate_hz = 0.0;
    int64_t slot_filter = -1;
    uint64_t max_count = 0u;
    for (size_t i = 1u; i < args.size(); ++i) {
        if (args[i] == "--decode") {
            decode_enabled = true;
            decode_mode = "auto";
            if (i + 1u < args.size() && !args[i + 1u].empty() && args[i + 1u][0] != '-') {
                decode_mode = args[i + 1u];
                ++i;
            }
            if (decode_mode != "auto") {
                PodKind parsed = PodKind::Raw;
                if (!parse_pod_kind(decode_mode, parsed))
                    return emit_error(json, 2, "invalid --decode kind: " + decode_mode);
            }
        } else if (args[i] == "--rate-hz") {
            if (i + 1u >= args.size() || !parse_double_text(args[i + 1u], rate_hz) || rate_hz < 0.0 ||
                (rate_hz > 0.0 && (rate_hz < 1e-3 || rate_hz > 1e6)))
                return emit_error(json, 2, "invalid --rate-hz value (allowed 0 or [1e-3, 1e6])");
            ++i;
        } else if (args[i] == "--slot") {
            uint32_t slot = 0u;
            if (i + 1u >= args.size() || !parse_u32_text(args[i + 1u], slot))
                return emit_error(json, 2, "invalid --slot value");
            slot_filter = static_cast<int64_t>(slot);
            ++i;
        } else if (args[i] == "--count") {
            if (i + 1u >= args.size() || !parse_u64_text(args[i + 1u], max_count))
                return emit_error(json, 2, "invalid --count value");
            ++i;
        } else {
            return emit_error(json, 2, "unexpected watch argument: " + args[i]);
        }
    }
    uint64_t rate_interval_ns = 0u;
    if (rate_hz > 0.0) {
        const double interval = 1000000000.0 / rate_hz;
        rate_interval_ns = (interval >= 1.0) ? static_cast<uint64_t>(interval) : 1u;
    }
    std::signal(SIGINT, chan_sigint_handler);
    g_chan_stop = 0;
    const ManifestSnapshot snapshot = scan_manifest_dir();
    const ManifestInfo manifest = lookup_manifest(snapshot, channel);
    const Protocol hint = hint_local_protocol(channel);
    int32_t rc = CORD_ERR_NOENT;
    if (hint == Protocol::Unknown || hint == Protocol::SnapshotRing) {
        cord_chan_t chan;
        std::memset(&chan, 0, sizeof(chan));
        rc = cord_chan_open(&chan, channel.c_str(), nullptr);
        if (rc == CORD_OK) {
            cord_chan_info_t info = CORD_CHAN_INFO_INIT;
            info.struct_size = static_cast<uint32_t>(sizeof(info));
            rc = cord_chan_get_info(&chan, &info);
            if (rc != CORD_OK) {
                cord_chan_close(&chan);
                return emit_error(json, cord_error_to_exit(rc),
                                  "channel info failed: " + std::string(cord_err_str(rc)));
            }
            if (slot_filter >= 0 && static_cast<uint64_t>(slot_filter) >= info.slot_count) {
                cord_chan_close(&chan);
                return emit_error(json, 2, "slot out of range");
            }
            PodKind kind = PodKind::Raw;
            if (decode_enabled) {
                if (decode_mode == "auto")
                    kind = detect_pod_kind(channel, info.slot_stride_bytes, manifest.slot_type);
                else
                    (void)parse_pod_kind(decode_mode, kind);
            }
            const uint64_t max_payload = static_cast<uint64_t>(info.slot_stride_bytes) * info.slot_count;
            if (max_payload == 0u || max_payload > 64ULL * 1024ULL * 1024ULL) {
                cord_chan_close(&chan);
                return emit_error(json, 1, "channel geometry invalid");
            }
            std::vector<uint8_t> buffer(static_cast<size_t>(max_payload));
            cord_cursor_t cursor = CORD_CURSOR_INIT;
            uint64_t printed = 0u, last_print_ns = 0u;
            int result = 0;
            while (g_chan_stop == 0) {
                cord_frame_meta_t meta = CORD_FRAME_META_INIT;
                uint32_t missed = 0u;
                rc = cord_chan_read_next(&chan, &cursor, buffer.data(), static_cast<uint32_t>(buffer.size()),
                                         &meta, &missed);
                if (rc == CORD_ERR_AGAIN || rc == CORD_ERR_BUSY) {
                    sleep_ms(2u);
                    continue;
                }
                if (rc != CORD_OK) {
                    result = emit_error(json, cord_error_to_exit(rc),
                                        std::string("channel read failed: ") + cord_err_str(rc));
                    break;
                }
                bool should_print = true;
                if (rate_interval_ns > 0u) {
                    const uint64_t now = cord_now_mono_ns();
                    if (last_print_ns != 0u && now >= last_print_ns && now - last_print_ns < rate_interval_ns)
                        should_print = false;
                    else
                        last_print_ns = now;
                }
                if (!should_print)
                    continue;
                const uint32_t bytes = (meta.payload_bytes <= buffer.size())
                                           ? meta.payload_bytes
                                           : static_cast<uint32_t>(buffer.size());
                if (decode_enabled) {
                    PodDecodeRequest request;
                    request.kind = kind;
                    request.slot_stride_bytes = info.slot_stride_bytes;
                    request.slot_count = info.slot_count;
                    request.slot_filter = slot_filter;
                    request.slot_names = &manifest.slot_names;
                    const std::string body = json ? format_pod_json(request, buffer.data(), bytes)
                                                  : format_pod_text(request, buffer.data(), bytes);
                    if (json) {
                        JsonObj obj;
                        obj.add_string("channel", channel);
                        obj.add_u32("frame_seq", meta.frame_seq);
                        obj.add_u64("write_mono_ns", meta.write_mono_ns);
                        obj.add_u32("payload_bytes", bytes);
                        obj.add_u32("missed", missed);
                        obj.add_raw("decode", body);
                        std::printf("%s\n", obj.str().c_str());
                        std::fflush(stdout);
                    } else {
                        std::printf("seq=%u ts=%llu bytes=%u missed=%u %s\n", meta.frame_seq,
                                    static_cast<unsigned long long>(meta.write_mono_ns), bytes, missed,
                                    body.c_str());
                    }
                } else if (json) {
                    std::printf(
                        "{\"channel\":%s,\"frame_seq\":%u,\"write_mono_ns\":%llu,"
                        "\"payload_bytes\":%u,\"missed\":%u,\"head_hash\":%u}\n",
                        json_escape_string(channel).c_str(), meta.frame_seq,
                        static_cast<unsigned long long>(meta.write_mono_ns), bytes, missed,
                        head_hash(buffer.data(), bytes));
                    std::fflush(stdout);
                } else {
                    std::printf("seq=%u ts=%llu bytes=%u missed=%u hash=%08x\n", meta.frame_seq,
                                static_cast<unsigned long long>(meta.write_mono_ns), bytes, missed,
                                head_hash(buffer.data(), bytes));
                }
                if (max_count > 0u && ++printed >= max_count)
                    break;
            }
            cord_chan_close(&chan);
            return (g_chan_stop != 0) ? static_cast<int>(ToolExitCode::Interrupted) : result;
        }
        if (hint == Protocol::SnapshotRing || !should_try_next_protocol(rc)) {
            return emit_error(json, cord_error_to_exit(rc),
                              "cannot open channel " + channel + ": " + cord_err_str(rc));
        }
    }
    if (hint != Protocol::Unknown && hint != Protocol::BlobPool) {
        return emit_error(json, cord_error_to_exit(CORD_ERR_UNSUPPORTED),
                          "channel protocol does not support watch: " + channel);
    }
    cord_blob_t blob;
    std::memset(&blob, 0, sizeof(blob));
    rc = cord_blob_open(&blob, channel.c_str(), nullptr);
    if (rc != CORD_OK)
        return emit_error(json, cord_error_to_exit(rc),
                          "cannot open channel " + channel + ": " + cord_err_str(rc));
    if (slot_filter > 0) {
        (void)cord_blob_close(&blob);
        return emit_error(json, 2, "slot out of range");
    }
    PodKind kind = PodKind::Blob;
    if (decode_enabled && decode_mode != "auto") {
        (void)parse_pod_kind(decode_mode, kind);
        if (kind != PodKind::Blob && kind != PodKind::Raw) {
            (void)cord_blob_close(&blob);
            return emit_error(json, 2, "decode kind not supported for BLOB_POOL");
        }
    }
    cord_cursor_t cursor = CORD_CURSOR_INIT;
    uint64_t printed = 0u, last_print_ns = 0u;
    int result = 0;
    while (g_chan_stop == 0) {
        cord_blob_lease_t lease = CORD_BLOB_LEASE_INIT;
        lease.struct_size = static_cast<uint32_t>(sizeof(lease));
        uint32_t missed = 0u;
        rc = cord_blob_acquire_next(&blob, &cursor, &lease, &missed);
        if (rc == CORD_ERR_AGAIN || rc == CORD_ERR_BUSY) {
            sleep_ms(2u);
            continue;
        }
        if (rc != CORD_OK) {
            result = emit_error(json, cord_error_to_exit(rc),
                                std::string("blob acquire failed: ") + cord_err_str(rc));
            break;
        }
        const cord_blob_hdr_t* hdr = nullptr;
        const void* payload = nullptr;
        uint32_t payload_bytes = 0u;
        const int32_t view_rc = cord_blob_view(&blob, &lease, &hdr, &payload, &payload_bytes);
        if (view_rc != CORD_OK || hdr == nullptr) {
            (void)cord_blob_release(&blob, &lease);
            result = emit_error(json, cord_error_to_exit(view_rc),
                                std::string("blob view failed: ") + cord_err_str(view_rc));
            break;
        }
        bool should_print = true;
        if (rate_interval_ns > 0u) {
            const uint64_t now = cord_now_mono_ns();
            if (last_print_ns != 0u && now >= last_print_ns && now - last_print_ns < rate_interval_ns)
                should_print = false;
            else
                last_print_ns = now;
        }
        if (should_print) {
            const uint8_t* hdr_bytes = reinterpret_cast<const uint8_t*>(hdr);
            const uint32_t hdr_len = static_cast<uint32_t>(sizeof(cord_blob_hdr_t));
            if (decode_enabled) {
                PodDecodeRequest request;
                request.kind = kind;
                const std::string body = json ? format_pod_json(request, hdr_bytes, hdr_len)
                                              : format_pod_text(request, hdr_bytes, hdr_len);
                if (json) {
                    JsonObj obj;
                    obj.add_string("channel", channel);
                    obj.add_string("protocol", protocol_name(Protocol::BlobPool));
                    obj.add_u32("frame_seq", hdr->frame_seq);
                    obj.add_u64("write_mono_ns", hdr->stamp_mono_ns);
                    obj.add_u32("payload_bytes", hdr->payload_bytes);
                    obj.add_u32("missed", missed);
                    obj.add_raw("decode", body);
                    std::printf("%s\n", obj.str().c_str());
                    std::fflush(stdout);
                } else {
                    std::printf("blob seq=%u ts=%llu bytes=%u missed=%u %s\n", hdr->frame_seq,
                                static_cast<unsigned long long>(hdr->stamp_mono_ns), hdr->payload_bytes,
                                missed, body.c_str());
                }
            } else if (json) {
                std::printf(
                    "{\"channel\":%s,\"protocol\":\"BLOB_POOL\",\"frame_seq\":%u,"
                    "\"write_mono_ns\":%llu,\"payload_bytes\":%u,\"missed\":%u,\"head_hash\":%u}\n",
                    json_escape_string(channel).c_str(), hdr->frame_seq,
                    static_cast<unsigned long long>(hdr->stamp_mono_ns), hdr->payload_bytes, missed,
                    head_hash(hdr_bytes, hdr_len));
                std::fflush(stdout);
            } else {
                std::printf("blob seq=%u ts=%llu bytes=%u missed=%u hash=%08x\n", hdr->frame_seq,
                            static_cast<unsigned long long>(hdr->stamp_mono_ns), hdr->payload_bytes, missed,
                            head_hash(hdr_bytes, hdr_len));
            }
            ++printed;
        }
        (void)cord_blob_release(&blob, &lease);
        if (should_print && max_count > 0u && printed >= max_count)
            break;
    }
    (void)cord_blob_close(&blob);
    return (g_chan_stop != 0) ? static_cast<int>(ToolExitCode::Interrupted) : result;
}

}  // namespace

int run_chan_command(bool json, const std::vector<std::string>& args) {
    if (args.empty())
        return emit_error(
            json, 2,
            "usage: cordctl chan <list [--all]|info <channel>|hz <channel> [--window N] [--count M]>");
    const std::string action = args[0];
    std::vector<std::string> rest(args.begin() + 1, args.end());
    if (action == "list")
        return run_chan_list(json, rest);
    if (action == "info")
        return run_chan_info(json, rest);
    if (action == "hz")
        return run_chan_hz(json, rest);
    return emit_error(json, 2, "invalid chan action: " + action);
}

int run_watch_command(bool json, const std::vector<std::string>& args) {
    return run_watch(json, args);
}

}  // namespace cord::tools
