/**
 * @file recorder.cpp
 * @brief 防爆盘 MCAP 录包器与 raw→Foxglove 离线转换实现。
 *
 * 唯一职责：单 Reader 线程采集 SNAPSHOT_RING/BLOB_POOL 帧写入预分配 SPSC 环，
 * 后台写盘线程编码/落盘 MCAP 分片，双层防爆盘（statvfs 余量 + inode 下限）、
 * F_OFD_SETLK 活跃分片锁、按片附带 manifest.d 元数据，以及离线转换。
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "recorder.hpp"

#include "manifest_client.hpp"
#include "cdr1.h"

#include <cord/cord.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <dirent.h>
#include <fcntl.h>
#include <string>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/types.h>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

namespace cord::tools {
namespace {

std::atomic<bool> g_record_stop{false};

constexpr size_t kEnvelopeHeaderBytes = 32u;
constexpr size_t kBlobHeaderBytes = 128u;
constexpr uint64_t kMiB = 1024ULL * 1024ULL;

enum class ChannelKind : uint32_t {
    JointState = 0u,
    Imu = 1u,
    RawImage = 2u,
    PointCloud2 = 3u,
    RawBytes = 4u,
};

struct ManifestChannelInfo {
    std::string name;
    std::string slot_type;
    std::string kind;
};

struct ConvSchema {
    uint16_t id = 0;
    std::string name;
    std::string encoding;
    std::string data;
};

void put_u32(uint8_t* dst, uint32_t value) {
    dst[0] = static_cast<uint8_t>(value & 0xFFu);
    dst[1] = static_cast<uint8_t>((value >> 8) & 0xFFu);
    dst[2] = static_cast<uint8_t>((value >> 16) & 0xFFu);
    dst[3] = static_cast<uint8_t>((value >> 24) & 0xFFu);
}

void put_u64(uint8_t* dst, uint64_t value) {
    for (uint32_t i = 0u; i < 8u; ++i) {
        dst[i] = static_cast<uint8_t>((value >> (i * 8u)) & 0xFFu);
    }
}

uint32_t load_u32(const uint8_t* src) {
    return static_cast<uint32_t>(src[0]) | (static_cast<uint32_t>(src[1]) << 8) |
           (static_cast<uint32_t>(src[2]) << 16) | (static_cast<uint32_t>(src[3]) << 24);
}

uint64_t load_u64(const uint8_t* src) {
    uint64_t value = 0u;
    for (uint32_t i = 0u; i < 8u; ++i) {
        value |= (static_cast<uint64_t>(src[i]) << (i * 8u));
    }
    return value;
}

void sleep_us(uint64_t usec) {
    struct timespec ts;
    ts.tv_sec = static_cast<time_t>(usec / 1000000ULL);
    ts.tv_nsec = static_cast<long>((usec % 1000000ULL) * 1000ULL);
    (void)::nanosleep(&ts, nullptr);
}

bool ends_with(const std::string& text, const std::string& suffix) {
    return text.size() >= suffix.size() &&
           text.compare(text.size() - suffix.size(), suffix.size(), suffix) == 0;
}

std::string runtime_root() {
    const char* env = std::getenv("CORD_RUNTIME_DIR");
    if (env != nullptr && env[0] != '\0') {
        return std::string(env);
    }
    return std::string("/run/cord");
}

bool mkdir_p(const std::string& path) {
    if (path.empty()) {
        return false;
    }
    std::string current;
    current.reserve(path.size() + 1u);
    for (size_t i = 0u; i < path.size(); ++i) {
        const char ch = path[i];
        current.push_back(ch);
        if (ch == '/' && current.size() > 1u) {
            if (::mkdir(current.c_str(), 0755) != 0 && errno != EEXIST) {
                return false;
            }
        }
    }
    if (::mkdir(current.c_str(), 0755) != 0 && errno != EEXIST) {
        return false;
    }
    return true;
}

bool path_exists(const std::string& path) {
    struct stat st;
    return ::stat(path.c_str(), &st) == 0;
}

bool read_file_text(const std::string& path, std::string& out) {
    int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }
    out.clear();
    char buffer[4096];
    for (;;) {
        const ssize_t got = ::read(fd, buffer, sizeof(buffer));
        if (got < 0) {
            if (errno == EINTR) {
                continue;
            }
            ::close(fd);
            return false;
        }
        if (got == 0) {
            break;
        }
        out.append(buffer, static_cast<size_t>(got));
    }
    ::close(fd);
    return true;
}

std::vector<ManifestChannelInfo> scan_manifest_channels() {
    std::vector<ManifestChannelInfo> result;
    const ManifestSnapshot snapshot = scan_manifest_dir_in(runtime_root());
    for (const ManifestChannel& channel : snapshot.channels) {
        ManifestChannelInfo info;
        info.name = channel.name;
        info.slot_type = channel.slot_type;
        info.kind = channel.kind;
        result.push_back(info);
    }
    return result;
}

ChannelKind classify_channel(const std::string& name, const std::string& slot_type) {
    if (slot_type.find("imu") != std::string::npos ||
        (name.find("cord/sensor/") == 0u && name.find("imu") != std::string::npos)) {
        return ChannelKind::Imu;
    }
    if (slot_type.find("joint") != std::string::npos ||
        (name.rfind("cord/actuator/", 0u) == 0u && ends_with(name, "/state"))) {
        return ChannelKind::JointState;
    }
    if (name.find("color") != std::string::npos || name.find("/image") != std::string::npos) {
        return ChannelKind::RawImage;
    }
    if (name.find("points") != std::string::npos || name.find("lidar") != std::string::npos) {
        return ChannelKind::PointCloud2;
    }
    return ChannelKind::RawBytes;
}

ChannelKind kind_from_raw_schema_name(const std::string& schema_name, const std::string& topic) {
    if (schema_name == "cord_pod/JointState") {
        return ChannelKind::JointState;
    }
    if (schema_name == "cord_pod/Imu") {
        return ChannelKind::Imu;
    }
    if (schema_name == "cord_pod/RawImage") {
        return ChannelKind::RawImage;
    }
    if (schema_name == "cord_pod/PointCloud2") {
        return ChannelKind::PointCloud2;
    }
    if (schema_name == "cord_pod/RawBytes") {
        return ChannelKind::RawBytes;
    }
    if (topic.rfind("cord/actuator/", 0u) == 0u && ends_with(topic, "/state")) {
        return ChannelKind::JointState;
    }
    if (topic.find("imu") != std::string::npos) {
        return ChannelKind::Imu;
    }
    if (topic.find("color") != std::string::npos || topic.find("/image") != std::string::npos) {
        return ChannelKind::RawImage;
    }
    if (topic.find("points") != std::string::npos) {
        return ChannelKind::PointCloud2;
    }
    return ChannelKind::RawBytes;
}

const char* kind_type_name(ChannelKind kind) {
    switch (kind) {
    case ChannelKind::JointState:
        return "JointState";
    case ChannelKind::Imu:
        return "Imu";
    case ChannelKind::RawImage:
        return "RawImage";
    case ChannelKind::PointCloud2:
        return "PointCloud2";
    case ChannelKind::RawBytes:
    default:
        return "RawBytes";
    }
}

const char* foxglove_schema_name(ChannelKind kind) {
    switch (kind) {
    case ChannelKind::JointState:
        return "sensor_msgs/msg/JointState";
    case ChannelKind::Imu:
        return "sensor_msgs/msg/Imu";
    case ChannelKind::RawImage:
        return "foxglove_msgs/msg/RawImage";
    case ChannelKind::PointCloud2:
        return "sensor_msgs/msg/PointCloud2";
    case ChannelKind::RawBytes:
    default:
        return "cord_msgs/msg/RawBytes";
    }
}

std::string foxglove_schema_data(ChannelKind kind) {
    switch (kind) {
    case ChannelKind::JointState:
        return "std_msgs/Header header\n"
               "string[] name\n"
               "float64[] position\n"
               "float64[] velocity\n"
               "float64[] effort\n"
               "\n"
               "================================================================================\n"
               "MSG: std_msgs/Header\n"
               "builtin_interfaces/Time stamp\n"
               "string frame_id\n"
               "\n"
               "================================================================================\n"
               "MSG: builtin_interfaces/Time\n"
               "int32 sec\n"
               "uint32 nanosec\n";
    case ChannelKind::Imu:
        return "std_msgs/Header header\n"
               "geometry_msgs/Quaternion orientation\n"
               "float64[9] orientation_covariance\n"
               "geometry_msgs/Vector3 angular_velocity\n"
               "float64[9] angular_velocity_covariance\n"
               "geometry_msgs/Vector3 linear_acceleration\n"
               "float64[9] linear_acceleration_covariance\n"
               "\n"
               "================================================================================\n"
               "MSG: std_msgs/Header\n"
               "builtin_interfaces/Time stamp\n"
               "string frame_id\n"
               "\n"
               "================================================================================\n"
               "MSG: builtin_interfaces/Time\n"
               "int32 sec\n"
               "uint32 nanosec\n"
               "\n"
               "================================================================================\n"
               "MSG: geometry_msgs/Quaternion\n"
               "float64 x\nfloat64 y\nfloat64 z\nfloat64 w\n"
               "\n"
               "================================================================================\n"
               "MSG: geometry_msgs/Vector3\n"
               "float64 x\nfloat64 y\nfloat64 z\n";
    case ChannelKind::RawImage:
        return "builtin_interfaces/Time timestamp\n"
               "string frame_id\n"
               "uint32 width\n"
               "uint32 height\n"
               "string encoding\n"
               "uint32 step\n"
               "uint8[] data\n"
               "\n"
               "================================================================================\n"
               "MSG: builtin_interfaces/Time\n"
               "int32 sec\n"
               "uint32 nanosec\n";
    case ChannelKind::PointCloud2:
        return "std_msgs/Header header\n"
               "uint32 height\n"
               "uint32 width\n"
               "sensor_msgs/PointField[] fields\n"
               "bool is_bigendian\n"
               "uint32 point_step\n"
               "uint32 row_step\n"
               "uint8[] data\n"
               "bool is_dense\n"
               "\n"
               "================================================================================\n"
               "MSG: std_msgs/Header\n"
               "builtin_interfaces/Time stamp\n"
               "string frame_id\n"
               "\n"
               "================================================================================\n"
               "MSG: builtin_interfaces/Time\n"
               "int32 sec\n"
               "uint32 nanosec\n"
               "\n"
               "================================================================================\n"
               "MSG: sensor_msgs/PointField\n"
               "string name\n"
               "uint32 offset\n"
               "uint8 datatype\n"
               "uint32 count\n";
    case ChannelKind::RawBytes:
    default:
        return "uint8[] data\n";
    }
}

void schema_for_kind(RecordMode mode, ChannelKind kind, uint16_t id, ConvSchema& out) {
    out.id = id;
    if (mode == RecordMode::Raw) {
        out.name = std::string("cord_pod/") + kind_type_name(kind);
        out.encoding = "cord-pod";
        if (kind == ChannelKind::JointState) {
            out.data = "{\"c_struct\":\"cord_joint_state_t\",\"total_bytes\":128}";
        } else if (kind == ChannelKind::Imu) {
            out.data = "{\"c_struct\":\"cord_imu_t\",\"total_bytes\":128}";
        } else if (kind == ChannelKind::RawImage) {
            out.data = "{\"c_struct\":\"cord_blob_hdr_t+payload\",\"media\":\"image\"}";
        } else if (kind == ChannelKind::PointCloud2) {
            out.data = "{\"c_struct\":\"cord_blob_hdr_t+payload\",\"media\":\"pointcloud\"}";
        } else {
            out.data = "{\"c_struct\":\"raw_bytes\"}";
        }
    } else {
        out.name = foxglove_schema_name(kind);
        out.encoding = "ros2msg";
        out.data = foxglove_schema_data(kind);
    }
}

std::string guess_image_encoding(uint32_t width, uint32_t height, size_t payload_len) {
    const uint64_t pixels = static_cast<uint64_t>(width) * static_cast<uint64_t>(height);
    if (pixels > 0u) {
        if (static_cast<uint64_t>(payload_len) == pixels * 3u) {
            return "rgb8";
        }
        if (static_cast<uint64_t>(payload_len) == pixels * 4u) {
            return "rgba8";
        }
        if (static_cast<uint64_t>(payload_len) == pixels) {
            return "mono8";
        }
    }
    return "raw";
}

uint32_t compute_image_step(uint32_t width, uint32_t height, size_t payload_len,
                            const std::string& encoding) {
    uint64_t bytes_per_pixel = 1u;
    if (encoding == "rgb8") {
        bytes_per_pixel = 3u;
    } else if (encoding == "rgba8") {
        bytes_per_pixel = 4u;
    } else if (encoding == "mono8") {
        bytes_per_pixel = 1u;
    }
    uint64_t step = static_cast<uint64_t>(width) * bytes_per_pixel;
    if (height > 0u && payload_len >= static_cast<size_t>(height)) {
        const uint64_t actual = static_cast<uint64_t>(payload_len) / static_cast<uint64_t>(height);
        if (actual >= static_cast<uint64_t>(width)) {
            step = actual;
        }
    }
    if (step < static_cast<uint64_t>(width)) {
        step = static_cast<uint64_t>(width);
    }
    if (step > 0xFFFFFFFFULL) {
        step = 0xFFFFFFFFULL;
    }
    return static_cast<uint32_t>(step);
}

bool encode_foxglove_payload(ChannelKind kind, const uint8_t* data, size_t size, uint64_t stamp_ns,
                             std::vector<uint8_t>& out, std::string& out_error) {
    const int32_t sec = static_cast<int32_t>(stamp_ns / 1000000000ULL);
    const uint32_t nsec = static_cast<uint32_t>(stamp_ns % 1000000000ULL);
    out.clear();
    if (kind == ChannelKind::JointState) {
        if (size % sizeof(cord_joint_state_t) != 0u) {
            out_error = "joint state payload size is not a multiple of 128";
            return false;
        }
        const size_t count = size / sizeof(cord_joint_state_t);
        std::vector<cord_joint_state_t> joints(count);
        if (count > 0u) {
            std::memcpy(joints.data(), data, size);
        }
        const size_t cap = 1024u + count * 512u;
        out.resize(cap);
        size_t written = 0u;
        const int32_t rc =
            cord_cdr1_encode_joint_state(out.data(), out.size(), &written, sec, nsec, "base_link",
                                         joints.data(), static_cast<uint32_t>(count));
        if (rc != CORD_OK) {
            out_error = "JointState CDR encode failed";
            return false;
        }
        out.resize(written);
        return true;
    }
    if (kind == ChannelKind::Imu) {
        if (size < sizeof(cord_imu_t)) {
            out_error = "imu payload too small";
            return false;
        }
        cord_imu_t imu;
        std::memcpy(&imu, data, sizeof(imu));
        out.resize(4096u);
        size_t written = 0u;
        const int32_t rc =
            cord_cdr1_encode_imu(out.data(), out.size(), &written, sec, nsec, "imu_link", &imu);
        if (rc != CORD_OK) {
            out_error = "Imu CDR encode failed";
            return false;
        }
        out.resize(written);
        return true;
    }
    if (kind == ChannelKind::RawImage || kind == ChannelKind::PointCloud2) {
        if (size < kBlobHeaderBytes) {
            out_error = "blob payload missing 128B header";
            return false;
        }
        cord_blob_hdr_t header;
        std::memcpy(&header, data, sizeof(header));
        const uint8_t* payload = data + kBlobHeaderBytes;
        const size_t payload_len = size - kBlobHeaderBytes;
        if (kind == ChannelKind::RawImage) {
            const std::string encoding = guess_image_encoding(header.width, header.height, payload_len);
            const uint32_t step =
                (header.stride_bytes != 0u)
                    ? header.stride_bytes
                    : compute_image_step(header.width, header.height, payload_len, encoding);
            out.resize(1024u + payload_len);
            size_t written = 0u;
            const int32_t rc = cord_cdr1_encode_raw_image(
                out.data(), out.size(), &written, sec, nsec, "camera", header.width, header.height,
                encoding.c_str(), step, payload, static_cast<uint32_t>(payload_len));
            if (rc != CORD_OK) {
                out_error = "RawImage CDR encode failed";
                return false;
            }
            out.resize(written);
            return true;
        }
        const cord_cdr1_point_field_t fields[4] = {
            {"x", 0u, 7u, 1u},
            {"y", 4u, 7u, 1u},
            {"z", 8u, 7u, 1u},
            {"intensity", 12u, 7u, 1u},
        };
        const uint32_t points = static_cast<uint32_t>(payload_len / 16u);
        out.resize(2048u + payload_len);
        size_t written = 0u;
        const int32_t rc = cord_cdr1_encode_pointcloud2(
            out.data(), out.size(), &written, sec, nsec, "lidar", 1u, points, fields, 4u, 0u, 16u,
            static_cast<uint32_t>(payload_len), payload, static_cast<uint32_t>(payload_len), 1u);
        if (rc != CORD_OK) {
            out_error = "PointCloud2 CDR encode failed";
            return false;
        }
        out.resize(written);
        return true;
    }
    if (size > 0xFFFFFFFFULL) {
        out_error = "RawBytes payload exceeds uint32";
        return false;
    }
    out.resize(size + 16u);
    size_t written = 0u;
    const int32_t rc =
        cord_cdr1_encode_raw_bytes(data, static_cast<uint32_t>(size), out.data(), out.size(), &written);
    if (rc != CORD_OK) {
        out_error = "RawBytes CDR encode failed";
        return false;
    }
    out.resize(written);
    return true;
}

void write_envelope(uint8_t* dst, uint32_t channel_index, uint32_t sequence, uint64_t log_time,
                    uint64_t publish_time, uint32_t payload_size) {
    put_u32(dst, channel_index);
    put_u32(dst + 4u, sequence);
    put_u64(dst + 8u, log_time);
    put_u64(dst + 16u, publish_time);
    put_u32(dst + 24u, payload_size);
    put_u32(dst + 28u, 0u);
}

}  // namespace

struct Recorder::SchemaDef {
    uint16_t id = 0;
    std::string name;
    std::string encoding;
    std::string data;
    ChannelKind kind = ChannelKind::RawBytes;
};

struct Recorder::ChannelRuntime {
    std::string name;
    ChannelKind kind = ChannelKind::RawBytes;
    bool is_blob = false;
    cord_chan_t chan;
    bool chan_open = false;
    cord_blob_t blob;
    bool blob_open = false;
    cord_cursor_t cursor;
    uint32_t max_payload = 0u;
    uint32_t slot_stride = 0u;
    uint32_t slot_count = 0u;
    uint16_t out_channel_id = 0u;
    uint16_t schema_id = 0u;
    std::vector<uint8_t> frame_buffer;
};

void request_record_stop() {
    g_record_stop.store(true, std::memory_order_release);
}

void reset_record_stop() {
    g_record_stop.store(false, std::memory_order_release);
}

Recorder::Recorder(RecordOptions options)
    : options_(std::move(options)),
      ring_(static_cast<size_t>(options_.ring_mb == 0u ? 1u : options_.ring_mb) * 1024u * 1024u),
      reader_missed_(0u),
      reader_dropped_(0u),
      reader_stop_(false) {
}

Recorder::~Recorder() {
    if (writer_open_) {
        finalize_shard();
    }
    for (auto& channel : channels_) {
        if (channel->chan_open) {
            cord_chan_close(&channel->chan);
            channel->chan_open = false;
        }
        if (channel->blob_open) {
            (void)cord_blob_close(&channel->blob);
            channel->blob_open = false;
        }
    }
}

bool Recorder::resolve_channels(std::string& out_error) {
    std::vector<std::string> names = options_.channels;
    std::vector<ManifestChannelInfo> manifest_channels;
    if (names.empty()) {
        manifest_channels = scan_manifest_channels();
        for (const ManifestChannelInfo& info : manifest_channels) {
            names.push_back(info.name);
        }
    }
    if (names.empty()) {
        out_error = "no channels specified and no active manifest channels found";
        return false;
    }
    const bool explicit_channels = !options_.channels.empty();
    for (const std::string& name : names) {
        std::string slot_type;
        for (const ManifestChannelInfo& info : manifest_channels) {
            if (info.name == name) {
                slot_type = info.slot_type;
                if (slot_type.empty()) {
                    slot_type = info.kind;
                }
                break;
            }
        }
        auto runtime = std::make_unique<ChannelRuntime>();
        runtime->name = name;
        std::memset(&runtime->chan, 0, sizeof(runtime->chan));
        std::memset(&runtime->blob, 0, sizeof(runtime->blob));
        runtime->cursor = CORD_CURSOR_INIT;
        runtime->kind = classify_channel(name, slot_type);

        int32_t rc = cord_chan_open(&runtime->chan, name.c_str(), nullptr);
        if (rc == CORD_OK) {
            runtime->chan_open = true;
            cord_chan_info_t info = CORD_CHAN_INFO_INIT;
            info.struct_size = static_cast<uint32_t>(sizeof(info));
            rc = cord_chan_get_info(&runtime->chan, &info);
            if (rc != CORD_OK) {
                cord_chan_close(&runtime->chan);
                runtime->chan_open = false;
                if (explicit_channels) {
                    out_error = "channel info failed for " + name;
                    return false;
                }
                continue;
            }
            runtime->slot_stride = info.slot_stride_bytes;
            runtime->slot_count = info.slot_count;
            const uint64_t max_payload =
                static_cast<uint64_t>(info.slot_stride_bytes) * static_cast<uint64_t>(info.slot_count);
            if (max_payload == 0u || max_payload > 64ULL * 1024ULL * 1024ULL) {
                cord_chan_close(&runtime->chan);
                runtime->chan_open = false;
                if (explicit_channels) {
                    out_error = "channel geometry invalid for " + name;
                    return false;
                }
                continue;
            }
            runtime->max_payload = static_cast<uint32_t>(max_payload);
            runtime->frame_buffer.resize(kEnvelopeHeaderBytes + runtime->max_payload);
        } else {
            std::memset(&runtime->blob, 0, sizeof(runtime->blob));
            rc = cord_blob_open(&runtime->blob, name.c_str(), nullptr);
            if (rc != CORD_OK) {
                if (explicit_channels) {
                    out_error = "channel unavailable: " + name + " (" + cord_err_str(rc) + ")";
                    return false;
                }
                continue;
            }
            runtime->blob_open = true;
            runtime->is_blob = true;
            cord_blob_info_t info = CORD_BLOB_INFO_INIT;
            info.struct_size = static_cast<uint32_t>(sizeof(info));
            rc = cord_blob_get_info(&runtime->blob, &info);
            if (rc != CORD_OK) {
                (void)cord_blob_close(&runtime->blob);
                runtime->blob_open = false;
                if (explicit_channels) {
                    out_error = "blob info failed for " + name;
                    return false;
                }
                continue;
            }
            runtime->max_payload = info.slot_bytes;
            runtime->frame_buffer.resize(kEnvelopeHeaderBytes + kBlobHeaderBytes +
                                         static_cast<size_t>(info.slot_bytes));
        }
        channels_.push_back(std::move(runtime));
    }
    if (channels_.empty()) {
        out_error = "no recordable channels resolved";
        return false;
    }
    for (size_t i = 0u; i < channels_.size(); ++i) {
        ChannelRuntime& channel = *channels_[i];
        channel.out_channel_id = static_cast<uint16_t>(i + 1u);
        uint16_t schema_id = 0u;
        for (const SchemaDef& existing : schemas_) {
            if (existing.kind == channel.kind) {
                schema_id = existing.id;
                break;
            }
        }
        if (schema_id == 0u) {
            ConvSchema conv;
            const uint16_t new_id = static_cast<uint16_t>(schemas_.size() + 1u);
            schema_for_kind(options_.mode, channel.kind, new_id, conv);
            SchemaDef def;
            def.id = conv.id;
            def.name = conv.name;
            def.encoding = conv.encoding;
            def.data = conv.data;
            def.kind = channel.kind;
            schemas_.push_back(def);
            schema_id = new_id;
        }
        channel.schema_id = schema_id;
    }
    return true;
}

bool Recorder::append_attachments(std::string& out_error) {
    const uint64_t now_ns = cord_now_mono_ns();
    const ManifestSnapshot snapshot = scan_manifest_dir_in(runtime_root());
    for (const ManifestShard& shard : snapshot.shards) {
        const std::string attach_name = "manifest." + shard.producer + ".json";
        if (!writer_.add_attachment(now_ns, now_ns, attach_name, "application/json", shard.raw_json.data(),
                                    shard.raw_json.size(), out_error)) {
            return false;
        }
    }
    const char* extra_paths[] = {
        "/etc/cord/resolved_rdt.json",
        "/var/lib/cord/resolved_rdt.json",
        "/var/lib/cord/calibration.json",
        "/etc/cord/calibration.json",
    };
    for (const char* path : extra_paths) {
        if (!path_exists(path)) {
            continue;
        }
        std::string content;
        if (!read_file_text(path, content)) {
            continue;
        }
        const std::string full(path);
        const size_t slash = full.find_last_of('/');
        const std::string base = (slash == std::string::npos) ? full : full.substr(slash + 1u);
        if (!writer_.add_attachment(now_ns, now_ns, base, "application/json", content.data(), content.size(),
                                    out_error)) {
            return false;
        }
    }
    return true;
}

bool Recorder::open_shard(std::string& out_error) {
    if (!mkdir_p(options_.out_dir)) {
        out_error = "cannot create output directory: " + options_.out_dir;
        return false;
    }
    const time_t now = ::time(nullptr);
    struct tm utc;
    (void)::gmtime_r(&now, &utc);
    char stamp[32];
    if (::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &utc) == 0u) {
        std::snprintf(stamp, sizeof(stamp), "00000000_000000");
    }
    char base_name[128];
    const char* mode_tag = (options_.mode == RecordMode::Raw) ? "raw" : "fox";
    const int written = std::snprintf(base_name, sizeof(base_name), "cord_%s_%s_%ld_%06u.mcap", mode_tag,
                                      stamp, static_cast<long>(::getpid()), shard_index_);
    if (written < 0 || static_cast<size_t>(written) >= sizeof(base_name)) {
        out_error = "shard file name too long";
        return false;
    }
    final_path_ = options_.out_dir + "/" + base_name;
    part_path_ = final_path_ + ".part";
    if (!writer_.open(part_path_, true, out_error)) {
        return false;
    }
    for (const SchemaDef& def : schemas_) {
        if (!writer_.add_schema(def.id, def.name, def.encoding, def.data, out_error)) {
            writer_.abort();
            (void)::unlink(part_path_.c_str());
            return false;
        }
    }
    const char* message_encoding = (options_.mode == RecordMode::Raw) ? "application/x-cord-pod" : "cdr";
    for (const auto& channel : channels_) {
        const std::map<std::string, std::string> metadata;
        if (!writer_.add_channel(channel->out_channel_id, channel->schema_id, channel->name, message_encoding,
                                 metadata, out_error)) {
            writer_.abort();
            (void)::unlink(part_path_.c_str());
            return false;
        }
    }
    if (!append_attachments(out_error)) {
        writer_.abort();
        (void)::unlink(part_path_.c_str());
        return false;
    }
    writer_open_ = true;
    shard_index_ += 1u;
    return true;
}

bool shard_file_locked(const std::string& path) {
    const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        return true;
    }
    struct flock lock;
    std::memset(&lock, 0, sizeof(lock));
    lock.l_type = F_WRLCK;
    lock.l_whence = SEEK_SET;
    lock.l_start = 0;
    lock.l_len = 0;
    const int rc = ::fcntl(fd, F_OFD_GETLK, &lock);
    ::close(fd);
    if (rc != 0) {
        return true;
    }
    return lock.l_type != F_UNLCK;
}

bool keep_marker_exists(const std::string& path) {
    if (path_exists(path + ".keep")) {
        return true;
    }
    if (ends_with(path, ".mcap")) {
        const std::string stem_keep = path.substr(0u, path.size() - 5u) + ".keep";
        if (path_exists(stem_keep)) {
            return true;
        }
    }
    return false;
}

void Recorder::cleanup_old_files() {
    if (options_.max_files == 0u) {
        return;
    }
    while (true) {
        struct Candidate {
            std::string path;
            int64_t mtime_sec = 0;
            int64_t mtime_nsec = 0;
            uint64_t sequence = UINT64_MAX;
            bool operator<(const Candidate& other) const {
                if (mtime_sec != other.mtime_sec) {
                    return mtime_sec < other.mtime_sec;
                }
                if (mtime_nsec != other.mtime_nsec) {
                    return mtime_nsec < other.mtime_nsec;
                }
                if (sequence != other.sequence) {
                    return sequence < other.sequence;
                }
                return path < other.path;
            }
        };
        DIR* dir = ::opendir(options_.out_dir.c_str());
        if (dir == nullptr) {
            return;
        }
        std::vector<Candidate> candidates;
        struct dirent* entry = nullptr;
        while ((entry = ::readdir(dir)) != nullptr) {
            const std::string name(entry->d_name);
            if (!ends_with(name, ".mcap") && !ends_with(name, ".mcap.part")) {
                continue;
            }
            const std::string path = options_.out_dir + "/" + name;
            struct stat st;
            if (::stat(path.c_str(), &st) != 0) {
                continue;
            }
            Candidate candidate;
            candidate.path = path;
            candidate.mtime_sec = static_cast<int64_t>(st.st_mtim.tv_sec);
            candidate.mtime_nsec = static_cast<int64_t>(st.st_mtim.tv_nsec);
            std::string stem = name;
            if (ends_with(stem, ".part")) {
                stem.resize(stem.size() - 5u);
            }
            if (ends_with(stem, ".mcap")) {
                stem.resize(stem.size() - 5u);
            }
            const size_t underscore = stem.find_last_of('_');
            if (underscore != std::string::npos && underscore + 1u < stem.size()) {
                const std::string digits = stem.substr(underscore + 1u);
                char* end = nullptr;
                errno = 0;
                const unsigned long long seq = std::strtoull(digits.c_str(), &end, 10);
                if (errno == 0 && end != nullptr && *end == '\0') {
                    candidate.sequence = static_cast<uint64_t>(seq);
                }
            }
            candidates.push_back(std::move(candidate));
        }
        ::closedir(dir);
        if (candidates.size() <= static_cast<size_t>(options_.max_files)) {
            return;
        }
        std::sort(candidates.begin(), candidates.end());
        bool removed = false;
        for (const Candidate& candidate : candidates) {
            if (candidate.path == final_path_ || candidate.path == part_path_) {
                continue;
            }
            if (keep_marker_exists(candidate.path)) {
                continue;
            }
            if (shard_file_locked(candidate.path)) {
                continue;
            }
            if (::unlink(candidate.path.c_str()) == 0) {
                removed = true;
                break;
            }
            /* 删除失败（如 EPERM/ENOENT）继续尝试下一个最老候选 */
        }
        if (!removed) {
            return;
        }
    }
}

bool Recorder::rotate_shard(std::string& out_error) {
    finalize_shard();
    if (!check_disk_space()) {
        out_error.clear();
        return false;
    }
    return open_shard(out_error);
}

void Recorder::finalize_shard() {
    if (!writer_open_) {
        return;
    }
    std::string err;
    const bool ok = writer_.finish_and_rename(final_path_, err);
    if (!ok) {
        std::fprintf(stderr, "cord-record: failed to finalize shard %s: %s\n", part_path_.c_str(),
                     err.c_str());
        writer_.abort();
        writer_open_ = false;
        return;
    }
    stats_.bytes_written += writer_.bytes_written();
    stats_.files_written += 1u;
    writer_open_ = false;
    cleanup_old_files();
}

bool Recorder::check_disk_space() const {
    struct statvfs vfs;
    if (::statvfs(options_.out_dir.c_str(), &vfs) != 0) {
        return false;
    }
    const uint64_t free_bytes = static_cast<uint64_t>(vfs.f_bavail) * static_cast<uint64_t>(vfs.f_frsize);
    const uint64_t free_inodes = static_cast<uint64_t>(vfs.f_favail);
    if (options_.min_free_mb > 0u && free_bytes / kMiB < options_.min_free_mb) {
        return false;
    }
    /* 部分文件系统（如 overlayfs）不报告 inode 上限，此时按无 inode 约束处理 */
    if (options_.min_free_inodes > 0u && vfs.f_files > 0u && free_inodes < options_.min_free_inodes) {
        return false;
    }
    return true;
}

void Recorder::reader_loop() {
    while (!reader_stop_.load(std::memory_order_acquire) && !g_record_stop.load(std::memory_order_acquire) &&
           !ring_.closed()) {
        bool read_any = false;
        for (size_t index = 0u; index < channels_.size(); ++index) {
            ChannelRuntime& channel = *channels_[index];
            if (channel.is_blob) {
                for (uint32_t burst = 0u; burst < 8u; ++burst) {
                    cord_blob_lease_t lease = CORD_BLOB_LEASE_INIT;
                    uint32_t missed = 0u;
                    int32_t rc = cord_blob_acquire_next(&channel.blob, &channel.cursor, &lease, &missed);
                    if (rc != CORD_OK) {
                        break;
                    }
                    if (missed > 0u) {
                        reader_missed_.fetch_add(missed, std::memory_order_relaxed);
                    }
                    const cord_blob_hdr_t* hdr = nullptr;
                    const void* payload = nullptr;
                    uint32_t bytes = 0u;
                    rc = cord_blob_view(&channel.blob, &lease, &hdr, &payload, &bytes);
                    if (rc == CORD_OK && hdr != nullptr) {
                        const size_t total = kBlobHeaderBytes + static_cast<size_t>(bytes);
                        if (kEnvelopeHeaderBytes + total <= channel.frame_buffer.size()) {
                            uint8_t* dst = channel.frame_buffer.data();
                            write_envelope(dst, static_cast<uint32_t>(index), hdr->frame_seq,
                                           hdr->stamp_mono_ns, hdr->stamp_mono_ns,
                                           static_cast<uint32_t>(total));
                            std::memcpy(dst + kEnvelopeHeaderBytes, hdr, kBlobHeaderBytes);
                            if (bytes > 0u && payload != nullptr) {
                                std::memcpy(dst + kEnvelopeHeaderBytes + kBlobHeaderBytes, payload,
                                            static_cast<size_t>(bytes));
                            }
                            (void)ring_.push(dst, kEnvelopeHeaderBytes + total);
                            read_any = true;
                        } else {
                            reader_dropped_.fetch_add(1u, std::memory_order_relaxed);
                        }
                    }
                    (void)cord_blob_release(&channel.blob, &lease);
                    if (rc != CORD_OK) {
                        break;
                    }
                }
            } else {
                for (uint32_t burst = 0u; burst < 16u; ++burst) {
                    cord_frame_meta_t meta = CORD_FRAME_META_INIT;
                    uint32_t missed = 0u;
                    const int32_t rc = cord_chan_read_next(&channel.chan, &channel.cursor,
                                                           channel.frame_buffer.data() + kEnvelopeHeaderBytes,
                                                           channel.max_payload, &meta, &missed);
                    if (rc != CORD_OK) {
                        break;
                    }
                    if (missed > 0u) {
                        reader_missed_.fetch_add(missed, std::memory_order_relaxed);
                    }
                    uint32_t payload_bytes = meta.payload_bytes;
                    if (payload_bytes > channel.max_payload) {
                        payload_bytes = channel.max_payload;
                    }
                    uint8_t* dst = channel.frame_buffer.data();
                    write_envelope(dst, static_cast<uint32_t>(index), meta.frame_seq, meta.write_mono_ns,
                                   meta.write_mono_ns, payload_bytes);
                    (void)ring_.push(dst, kEnvelopeHeaderBytes + payload_bytes);
                    read_any = true;
                }
            }
        }
        if (!read_any) {
            sleep_us(300u);
        }
    }
}

bool Recorder::encode_frame(const ChannelRuntime& channel, const uint8_t* data, size_t size,
                            uint64_t stamp_ns, std::vector<uint8_t>& out) const {
    std::string err;
    return encode_foxglove_payload(channel.kind, data, size, stamp_ns, out, err);
}

bool Recorder::process_frame(const std::vector<uint8_t>& frame, std::string& out_error) {
    if (frame.size() < kEnvelopeHeaderBytes) {
        return true;
    }
    const uint8_t* header = frame.data();
    const uint32_t channel_index = load_u32(header);
    const uint32_t sequence = load_u32(header + 4u);
    const uint64_t log_time = load_u64(header + 8u);
    const uint64_t publish_time = load_u64(header + 16u);
    const uint32_t payload_size = load_u32(header + 24u);
    if (channel_index >= channels_.size()) {
        return true;
    }
    if (static_cast<size_t>(payload_size) > frame.size() - kEnvelopeHeaderBytes) {
        return true;
    }
    const uint8_t* payload = frame.data() + kEnvelopeHeaderBytes;
    ChannelRuntime& channel = *channels_[channel_index];
    if (options_.mode == RecordMode::Raw) {
        if (!writer_.write_message(channel.out_channel_id, sequence, log_time, publish_time, payload,
                                   static_cast<size_t>(payload_size), out_error)) {
            return false;
        }
        stats_.messages_written += 1u;
        return true;
    }
    std::vector<uint8_t> encoded;
    if (!encode_frame(channel, payload, static_cast<size_t>(payload_size), log_time, encoded)) {
        stats_.disk_dropped += 1u;
        return true;
    }
    if (!writer_.write_message(channel.out_channel_id, sequence, log_time, publish_time, encoded.data(),
                               encoded.size(), out_error)) {
        return false;
    }
    stats_.messages_written += 1u;
    return true;
}

bool Recorder::run(RecordStats& out_stats, std::string& out_error) {
    stats_ = RecordStats{};
    reader_missed_.store(0u, std::memory_order_relaxed);
    reader_dropped_.store(0u, std::memory_order_relaxed);
    reader_stop_.store(false, std::memory_order_relaxed);

    if (!resolve_channels(out_error)) {
        return false;
    }
    if (!open_shard(out_error)) {
        return false;
    }
    if (!check_disk_space()) {
        stats_.stopped_by_space = true;
        finalize_shard();
        stats_.shm_missed = reader_missed_.load(std::memory_order_acquire);
        stats_.disk_dropped += reader_dropped_.load(std::memory_order_acquire) + ring_.dropped();
        out_stats = stats_;
        return true;
    }

    std::thread reader(&Recorder::reader_loop, this);
    const uint64_t start_ns = cord_now_mono_ns();
    uint64_t last_space_check_ns = start_ns;
    bool stop_requested = false;
    bool space_stop = false;
    out_error.clear();

    while (!stop_requested) {
        const uint64_t now_ns = cord_now_mono_ns();
        if (options_.duration_ms > 0u && (now_ns - start_ns) >= options_.duration_ms * 1000000ULL) {
            stats_.stopped_by_duration = true;
            stop_requested = true;
            break;
        }
        if (g_record_stop.load(std::memory_order_acquire)) {
            stats_.interrupted = true;
            stop_requested = true;
            break;
        }
        if ((now_ns - last_space_check_ns) >= 100000000ULL) {
            last_space_check_ns = now_ns;
            if (!check_disk_space()) {
                stats_.stopped_by_space = true;
                space_stop = true;
                stop_requested = true;
                break;
            }
        }
        if (options_.max_file_mb > 0u && (writer_.bytes_written() / kMiB) >= options_.max_file_mb) {
            if (!rotate_shard(out_error)) {
                stats_.stopped_by_space = true;
                stop_requested = true;
                space_stop = true;
                break;
            }
            last_space_check_ns = cord_now_mono_ns();
        }
        if (ring_.pop(pop_buffer_)) {
            if (!process_frame(pop_buffer_, out_error)) {
                stop_requested = true;
                space_stop = true;
                break;
            }
        } else {
            sleep_us(500u);
        }
    }

    reader_stop_.store(true, std::memory_order_release);
    if (reader.joinable()) {
        reader.join();
    }
    if (!space_stop) {
        while (ring_.pop(pop_buffer_)) {
            if (!process_frame(pop_buffer_, out_error)) {
                break;
            }
        }
    }
    finalize_shard();

    stats_.shm_missed = reader_missed_.load(std::memory_order_acquire);
    stats_.disk_dropped += reader_dropped_.load(std::memory_order_acquire) + ring_.dropped();
    out_stats = stats_;
    return out_error.empty();
}

bool convert_raw_to_foxglove(const std::string& input_path, const std::string& output_path,
                             std::string& out_error, uint64_t& out_messages) {
    out_messages = 0u;
    McapFileData input;
    if (!read_mcap_file(input_path, input, out_error)) {
        return false;
    }
    struct ChannelMap {
        uint16_t input_id = 0;
        uint16_t output_id = 0;
        bool is_raw = false;
        ChannelKind kind = ChannelKind::RawBytes;
    };
    std::vector<ChannelMap> channel_maps;
    std::vector<ConvSchema> out_schemas;
    std::vector<McapChannel> out_channels;

    for (size_t i = 0u; i < input.channels.size(); ++i) {
        const McapChannel& in_channel = input.channels[i];
        const McapSchema* schema = nullptr;
        for (const McapSchema& candidate : input.schemas) {
            if (candidate.id == in_channel.schema_id) {
                schema = &candidate;
                break;
            }
        }
        const std::string schema_name = (schema != nullptr) ? schema->name : std::string();
        ChannelMap mapping;
        mapping.input_id = in_channel.id;
        mapping.output_id = static_cast<uint16_t>(i + 1u);
        mapping.is_raw = (in_channel.message_encoding == "application/x-cord-pod");
        ConvSchema desired;
        if (mapping.is_raw) {
            mapping.kind = kind_from_raw_schema_name(schema_name, in_channel.topic);
            schema_for_kind(RecordMode::Foxglove, mapping.kind, 0u, desired);
        } else {
            mapping.kind = ChannelKind::RawBytes;
            desired.name = (schema != nullptr) ? schema->name : in_channel.topic;
            desired.encoding = (schema != nullptr) ? schema->encoding : std::string("ros2msg");
            desired.data = (schema != nullptr) ? schema->data : std::string();
        }
        uint16_t schema_id = 0u;
        for (const ConvSchema& existing : out_schemas) {
            if (existing.name == desired.name && existing.encoding == desired.encoding &&
                existing.data == desired.data) {
                schema_id = existing.id;
                break;
            }
        }
        if (schema_id == 0u) {
            desired.id = static_cast<uint16_t>(out_schemas.size() + 1u);
            schema_id = desired.id;
            out_schemas.push_back(desired);
        }
        McapChannel out_channel;
        out_channel.id = mapping.output_id;
        out_channel.schema_id = schema_id;
        out_channel.topic = in_channel.topic;
        out_channel.message_encoding = mapping.is_raw ? std::string("cdr") : in_channel.message_encoding;
        out_channel.metadata = in_channel.metadata;
        out_channels.push_back(out_channel);
        channel_maps.push_back(mapping);
    }

    /* 保留未在 channels 列表引用但存在的 schema（如有）无需处理，转换只针对 channel 消息 */
    McapWriter writer;
    if (!writer.open(output_path, false, out_error)) {
        return false;
    }
    for (const ConvSchema& schema : out_schemas) {
        if (!writer.add_schema(schema.id, schema.name, schema.encoding, schema.data, out_error)) {
            writer.abort();
            return false;
        }
    }
    for (const McapChannel& channel : out_channels) {
        if (!writer.add_channel(channel.id, channel.schema_id, channel.topic, channel.message_encoding,
                                channel.metadata, out_error)) {
            writer.abort();
            return false;
        }
    }
    for (const McapAttachment& attachment : input.attachments) {
        if (!writer.add_attachment(attachment.log_time, attachment.create_time, attachment.name,
                                   attachment.media_type, attachment.data.data(), attachment.data.size(),
                                   out_error)) {
            writer.abort();
            return false;
        }
    }
    for (const McapMessage& message : input.messages) {
        const ChannelMap* mapping = nullptr;
        for (const ChannelMap& candidate : channel_maps) {
            if (candidate.input_id == message.channel_id) {
                mapping = &candidate;
                break;
            }
        }
        if (mapping == nullptr) {
            continue;
        }
        if (!mapping->is_raw) {
            if (!writer.write_message(mapping->output_id, message.sequence, message.log_time,
                                      message.publish_time, message.data.data(), message.data.size(),
                                      out_error)) {
                writer.abort();
                return false;
            }
            out_messages += 1u;
            continue;
        }
        std::vector<uint8_t> encoded;
        if (!encode_foxglove_payload(mapping->kind, message.data.data(), message.data.size(),
                                     message.log_time, encoded, out_error)) {
            writer.abort();
            return false;
        }
        if (!writer.write_message(mapping->output_id, message.sequence, message.log_time,
                                  message.publish_time, encoded.data(), encoded.size(), out_error)) {
            writer.abort();
            return false;
        }
        out_messages += 1u;
    }
    if (!writer.finish(out_error)) {
        writer.abort();
        return false;
    }
    return true;
}

}  // namespace cord::tools
