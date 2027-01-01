/**
 * @file mcap_io.cpp
 * @brief 零外部依赖的标准 MCAP v0 读写器实现（无压缩 Chunk + Summary + CRC32）。
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "mcap_io.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

namespace cord::tools {
namespace {

/* MCAP 记录操作码 */
constexpr uint8_t kOpHeader = 0x01u;
constexpr uint8_t kOpFooter = 0x02u;
constexpr uint8_t kOpSchema = 0x03u;
constexpr uint8_t kOpChannel = 0x04u;
constexpr uint8_t kOpMessage = 0x05u;
constexpr uint8_t kOpChunk = 0x06u;
constexpr uint8_t kOpChunkIndex = 0x08u;
constexpr uint8_t kOpAttachment = 0x09u;
constexpr uint8_t kOpAttachmentIndex = 0x0Au;
constexpr uint8_t kOpStatistics = 0x0Bu;
constexpr uint8_t kOpSummaryOffset = 0x0Eu;
constexpr uint8_t kOpDataEnd = 0x0Fu;

constexpr size_t kChunkFlushThreshold = 512u * 1024u;
constexpr size_t kRecordHeaderBytes = 9u;

uint32_t* crc_table() {
    static uint32_t table[256];
    static bool initialized = false;
    if (!initialized) {
        for (uint32_t i = 0u; i < 256u; ++i) {
            uint32_t c = i;
            for (uint32_t k = 0u; k < 8u; ++k) {
                c = ((c & 1u) != 0u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
            }
            table[i] = c;
        }
        initialized = true;
    }
    return table;
}

uint32_t crc32_update_state(uint32_t state, const void* data, size_t length) {
    const uint32_t* table = crc_table();
    const uint8_t* bytes = static_cast<const uint8_t*>(data);
    for (size_t i = 0u; i < length; ++i) {
        state = table[(state ^ bytes[i]) & 0xFFu] ^ (state >> 8);
    }
    return state;
}

void append_u16(std::vector<uint8_t>& out, uint16_t value) {
    out.push_back(static_cast<uint8_t>(value & 0xFFu));
    out.push_back(static_cast<uint8_t>((value >> 8) & 0xFFu));
}

void append_u32(std::vector<uint8_t>& out, uint32_t value) {
    out.push_back(static_cast<uint8_t>(value & 0xFFu));
    out.push_back(static_cast<uint8_t>((value >> 8) & 0xFFu));
    out.push_back(static_cast<uint8_t>((value >> 16) & 0xFFu));
    out.push_back(static_cast<uint8_t>((value >> 24) & 0xFFu));
}

void append_u64(std::vector<uint8_t>& out, uint64_t value) {
    for (uint32_t i = 0u; i < 8u; ++i) {
        out.push_back(static_cast<uint8_t>((value >> (i * 8u)) & 0xFFu));
    }
}

void append_string(std::vector<uint8_t>& out, const std::string& text) {
    append_u32(out, static_cast<uint32_t>(text.size()));
    out.insert(out.end(), text.begin(), text.end());
}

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

uint16_t load_u16(const uint8_t* src) {
    return static_cast<uint16_t>(static_cast<uint16_t>(src[0]) | (static_cast<uint16_t>(src[1]) << 8));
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

struct Cursor {
    const uint8_t* data = nullptr;
    size_t size = 0;
    size_t pos = 0;

    [[nodiscard]] bool has(size_t bytes) const { return (pos <= size) && (bytes <= size - pos); }

    bool read_u8(uint8_t& out) {
        if (!has(1u)) {
            return false;
        }
        out = data[pos];
        pos += 1u;
        return true;
    }

    bool read_u16(uint16_t& out) {
        if (!has(2u)) {
            return false;
        }
        out = load_u16(data + pos);
        pos += 2u;
        return true;
    }

    bool read_u32(uint32_t& out) {
        if (!has(4u)) {
            return false;
        }
        out = load_u32(data + pos);
        pos += 4u;
        return true;
    }

    bool read_u64(uint64_t& out) {
        if (!has(8u)) {
            return false;
        }
        out = load_u64(data + pos);
        pos += 8u;
        return true;
    }

    bool read_string(std::string& out) {
        uint32_t length = 0u;
        if (!read_u32(length) || !has(static_cast<size_t>(length))) {
            return false;
        }
        out.assign(reinterpret_cast<const char*>(data + pos), static_cast<size_t>(length));
        pos += static_cast<size_t>(length);
        return true;
    }

    bool read_bytes32(std::vector<uint8_t>& out) {
        uint32_t length = 0u;
        if (!read_u32(length) || !has(static_cast<size_t>(length))) {
            return false;
        }
        out.assign(data + pos, data + pos + static_cast<size_t>(length));
        pos += static_cast<size_t>(length);
        return true;
    }

    bool read_string_map(std::map<std::string, std::string>& out) {
        uint32_t byte_length = 0u;
        if (!read_u32(byte_length) || !has(static_cast<size_t>(byte_length))) {
            return false;
        }
        size_t end = pos + static_cast<size_t>(byte_length);
        Cursor inner{data, end, pos};
        while (inner.pos < end) {
            std::string key;
            std::string value;
            if (!inner.read_string(key) || !inner.read_string(value)) {
                return false;
            }
            out[key] = value;
        }
        pos = end;
        return true;
    }
};

bool parse_schema(const uint8_t* payload, size_t size, McapSchema& schema) {
    Cursor cur{payload, size, 0u};
    if (!cur.read_u16(schema.id)) {
        return false;
    }
    if (!cur.read_string(schema.name) || !cur.read_string(schema.encoding)) {
        return false;
    }
    std::vector<uint8_t> data;
    if (!cur.read_bytes32(data)) {
        return false;
    }
    schema.data.assign(reinterpret_cast<const char*>(data.data()), data.size());
    return true;
}

bool parse_channel(const uint8_t* payload, size_t size, McapChannel& channel) {
    Cursor cur{payload, size, 0u};
    if (!cur.read_u16(channel.id) || !cur.read_u16(channel.schema_id)) {
        return false;
    }
    if (!cur.read_string(channel.topic) || !cur.read_string(channel.message_encoding)) {
        return false;
    }
    if (!cur.read_string_map(channel.metadata)) {
        return false;
    }
    return true;
}

bool parse_message(const uint8_t* payload, size_t size, McapMessage& message) {
    if (size < 22u) {
        return false;
    }
    Cursor cur{payload, size, 0u};
    if (!cur.read_u16(message.channel_id) || !cur.read_u32(message.sequence) ||
        !cur.read_u64(message.log_time) || !cur.read_u64(message.publish_time)) {
        return false;
    }
    message.data.assign(payload + 22u, payload + size);
    return true;
}

bool parse_attachment(const uint8_t* payload, size_t size, McapAttachment& attachment) {
    Cursor cur{payload, size, 0u};
    if (!cur.read_u64(attachment.log_time) || !cur.read_u64(attachment.create_time)) {
        return false;
    }
    if (!cur.read_string(attachment.name) || !cur.read_string(attachment.media_type)) {
        return false;
    }
    uint64_t data_len = 0u;
    if (!cur.read_u64(data_len) || data_len > static_cast<uint64_t>(size)) {
        return false;
    }
    if (!cur.has(static_cast<size_t>(data_len))) {
        return false;
    }
    attachment.data.assign(payload + cur.pos, payload + cur.pos + static_cast<size_t>(data_len));
    cur.pos += static_cast<size_t>(data_len);
    uint32_t crc = 0u;
    if (!cur.read_u32(crc)) {
        return false;
    }
    if (cur.pos != size) {
        return false;
    }
    const uint32_t expected = crc32_ieee(payload, cur.pos - 4u);
    if (crc != 0u && crc != expected) {
        return false;
    }
    return true;
}

bool parse_chunk_index(const uint8_t* payload, size_t size, McapChunkIndex& index) {
    Cursor cur{payload, size, 0u};
    if (!cur.read_u64(index.message_start_time) || !cur.read_u64(index.message_end_time) ||
        !cur.read_u64(index.chunk_start_offset) || !cur.read_u64(index.chunk_length)) {
        return false;
    }
    uint32_t map_bytes = 0u;
    if (!cur.read_u32(map_bytes) || !cur.has(static_cast<size_t>(map_bytes))) {
        return false;
    }
    const size_t map_end = cur.pos + static_cast<size_t>(map_bytes);
    Cursor inner{payload, map_end, cur.pos};
    while (inner.pos < map_end) {
        uint16_t key = 0u;
        uint64_t value = 0u;
        if (!inner.read_u16(key) || !inner.read_u64(value)) {
            return false;
        }
    }
    if (inner.pos != map_end) {
        return false;
    }
    cur.pos = map_end;
    if (!cur.read_u64(index.message_index_length) || !cur.read_string(index.compression) ||
        !cur.read_u64(index.compressed_size) || !cur.read_u64(index.uncompressed_size)) {
        return false;
    }
    return cur.pos == size;
}

bool parse_attachment_index(const uint8_t* payload, size_t size, McapAttachmentIndex& index) {
    Cursor cur{payload, size, 0u};
    if (!cur.read_u64(index.offset) || !cur.read_u64(index.length) || !cur.read_u64(index.log_time) ||
        !cur.read_u64(index.create_time) || !cur.read_u64(index.data_size) || !cur.read_string(index.name) ||
        !cur.read_string(index.media_type)) {
        return false;
    }
    return cur.pos == size;
}

bool parse_summary_offset(const uint8_t* payload, size_t size, McapSummaryOffset& offset) {
    if (size != 17u) {
        return false;
    }
    offset.group_opcode = payload[0];
    offset.group_start = load_u64(payload + 1u);
    offset.group_length = load_u64(payload + 9u);
    return true;
}

bool parse_statistics(const uint8_t* payload, size_t size, McapStatistics& stats) {
    Cursor cur{payload, size, 0u};
    if (!cur.read_u64(stats.message_count) || !cur.read_u16(stats.schema_count) ||
        !cur.read_u16(stats.channel_count) || !cur.read_u32(stats.attachment_count) ||
        !cur.read_u32(stats.metadata_count) || !cur.read_u32(stats.chunk_count) ||
        !cur.read_u64(stats.message_start_time) || !cur.read_u64(stats.message_end_time)) {
        return false;
    }
    uint32_t map_bytes = 0u;
    if (!cur.read_u32(map_bytes) || !cur.has(static_cast<size_t>(map_bytes))) {
        return false;
    }
    const size_t end = cur.pos + static_cast<size_t>(map_bytes);
    Cursor inner{payload, end, cur.pos};
    while (inner.pos < end) {
        uint16_t channel_id = 0u;
        uint64_t count = 0u;
        if (!inner.read_u16(channel_id) || !inner.read_u64(count)) {
            return false;
        }
        stats.channel_message_counts[channel_id] = count;
    }
    if (inner.pos != end) {
        return false;
    }
    cur.pos = end;
    return cur.pos == size;
}

bool parse_records_into(const uint8_t* data, size_t size, McapFileData& out, uint32_t& chunk_count,
                        std::string& error, const uint8_t* file_base, size_t file_shift, bool inside_chunk,
                        size_t depth);

bool parse_chunk(const uint8_t* payload, size_t size, McapFileData& out, uint32_t& chunk_count,
                 std::string& error, size_t depth) {
    if (depth > 4u) {
        error = "chunk nesting too deep";
        return false;
    }
    Cursor cur{payload, size, 0u};
    uint64_t start_time = 0u;
    uint64_t end_time = 0u;
    uint64_t uncompressed_size = 0u;
    uint32_t uncompressed_crc = 0u;
    std::string compression;
    uint64_t records_len = 0u;
    (void)start_time;
    (void)end_time;
    if (!cur.read_u64(start_time) || !cur.read_u64(end_time) || !cur.read_u64(uncompressed_size) ||
        !cur.read_u32(uncompressed_crc) || !cur.read_string(compression) || !cur.read_u64(records_len)) {
        error = "malformed chunk record";
        return false;
    }
    if (!compression.empty()) {
        error = "unsupported compressed chunk: " + compression;
        return false;
    }
    if (records_len > static_cast<uint64_t>(size) || !cur.has(static_cast<size_t>(records_len))) {
        error = "truncated chunk records";
        return false;
    }
    if (uncompressed_size != records_len) {
        error = "chunk uncompressed size mismatch";
        return false;
    }
    const uint8_t* records = payload + cur.pos;
    const uint32_t actual_crc = crc32_ieee(records, static_cast<size_t>(records_len));
    if (uncompressed_crc != 0u && uncompressed_crc != actual_crc) {
        error = "chunk crc mismatch";
        return false;
    }
    chunk_count += 1u;
    return parse_records_into(records, static_cast<size_t>(records_len), out, chunk_count, error, nullptr, 0u,
                              true, depth + 1u);
}

void upsert_schema(std::vector<McapSchema>& schemas, const McapSchema& schema) {
    for (McapSchema& existing : schemas) {
        if (existing.id == schema.id) {
            existing = schema;
            return;
        }
    }
    schemas.push_back(schema);
}

void upsert_channel(std::vector<McapChannel>& channels, const McapChannel& channel) {
    for (McapChannel& existing : channels) {
        if (existing.id == channel.id) {
            existing = channel;
            return;
        }
    }
    channels.push_back(channel);
}

bool parse_records_into(const uint8_t* data, size_t size, McapFileData& out, uint32_t& chunk_count,
                        std::string& error, const uint8_t* file_base, size_t file_shift, bool inside_chunk,
                        size_t depth) {
    size_t pos = 0u;
    while (pos + kRecordHeaderBytes <= size) {
        const uint8_t opcode = data[pos];
        const uint64_t record_len = load_u64(data + pos + 1u);
        const size_t payload_pos = pos + kRecordHeaderBytes;
        if (record_len > static_cast<uint64_t>(size - payload_pos)) {
            error = "truncated MCAP record";
            return false;
        }
        const uint8_t* payload = data + payload_pos;
        const size_t payload_size = static_cast<size_t>(record_len);
        if (!inside_chunk && opcode == kOpFooter) {
            if (payload_size < 20u) {
                error = "malformed footer record";
                return false;
            }
            out.has_footer = true;
            out.summary_start = load_u64(payload);
            out.summary_offset_start = load_u64(payload + 8u);
            const uint64_t footer_abs = static_cast<uint64_t>(file_shift) + static_cast<uint64_t>(pos);
            if (out.summary_start < sizeof(kMcapMagic) || out.summary_offset_start < out.summary_start ||
                out.summary_offset_start > footer_abs) {
                error = "invalid footer summary bounds";
                return false;
            }
            const uint32_t declared_crc = load_u32(payload + 16u);
            if (file_base != nullptr && declared_crc != 0u) {
                const uint64_t crc_end = footer_abs + kRecordHeaderBytes + 16u;
                if (out.summary_start > crc_end) {
                    error = "invalid footer summary crc range";
                    return false;
                }
                const uint32_t computed = crc32_ieee(file_base + static_cast<size_t>(out.summary_start),
                                                     static_cast<size_t>(crc_end - out.summary_start));
                if (computed != declared_crc) {
                    error = "footer summary crc mismatch";
                    return false;
                }
            }
        } else if (opcode == kOpDataEnd) {
            if (!inside_chunk) {
                out.has_data_end = true;
                if (payload_size >= 4u) {
                    out.data_end_crc = load_u32(payload);
                    if (file_base != nullptr && out.data_end_crc != 0u) {
                        const uint64_t data_end_abs =
                            static_cast<uint64_t>(file_shift) + static_cast<uint64_t>(pos);
                        if (data_end_abs < sizeof(kMcapMagic)) {
                            error = "invalid data section crc range";
                            return false;
                        }
                        const uint32_t computed =
                            crc32_ieee(file_base + sizeof(kMcapMagic),
                                       static_cast<size_t>(data_end_abs - sizeof(kMcapMagic)));
                        if (computed != out.data_end_crc) {
                            error = "data section crc mismatch";
                            return false;
                        }
                    }
                }
            }
        } else if (opcode == kOpSchema) {
            McapSchema schema;
            if (!parse_schema(payload, payload_size, schema)) {
                error = "malformed schema record";
                return false;
            }
            upsert_schema(out.schemas, schema);
        } else if (opcode == kOpChannel) {
            McapChannel channel;
            if (!parse_channel(payload, payload_size, channel)) {
                error = "malformed channel record";
                return false;
            }
            upsert_channel(out.channels, channel);
        } else if (opcode == kOpMessage) {
            McapMessage message;
            if (!parse_message(payload, payload_size, message)) {
                error = "malformed message record";
                return false;
            }
            out.messages.push_back(std::move(message));
        } else if (opcode == kOpChunk) {
            if (!parse_chunk(payload, payload_size, out, chunk_count, error, depth)) {
                return false;
            }
        } else if (opcode == kOpChunkIndex) {
            McapChunkIndex index;
            if (!parse_chunk_index(payload, payload_size, index)) {
                error = "malformed chunk index record";
                return false;
            }
            out.chunk_indexes.push_back(std::move(index));
        } else if (opcode == kOpAttachment) {
            McapAttachment attachment;
            if (!parse_attachment(payload, payload_size, attachment)) {
                error = "malformed attachment record";
                return false;
            }
            out.attachments.push_back(std::move(attachment));
        } else if (opcode == kOpAttachmentIndex) {
            McapAttachmentIndex index;
            if (!parse_attachment_index(payload, payload_size, index)) {
                error = "malformed attachment index record";
                return false;
            }
            out.attachment_indexes.push_back(std::move(index));
        } else if (opcode == kOpStatistics) {
            McapStatistics stats;
            if (!parse_statistics(payload, payload_size, stats)) {
                error = "malformed statistics record";
                return false;
            }
            out.statistics = stats;
            out.has_statistics = true;
        } else if (opcode == kOpSummaryOffset) {
            McapSummaryOffset offset;
            if (!parse_summary_offset(payload, payload_size, offset)) {
                error = "malformed summary offset record";
                return false;
            }
            out.summary_offsets.push_back(offset);
            out.summary_offset_count = static_cast<uint16_t>(out.summary_offset_count + 1u);
        } else if (opcode == kOpHeader) {
            /* 头部记录无额外语义需求 */
        }
        pos = payload_pos + payload_size;
    }
    if (pos != size) {
        error = "truncated MCAP record";
        return false;
    }
    if (!inside_chunk && file_base != nullptr && out.has_footer) {
        for (const McapSummaryOffset& offset : out.summary_offsets) {
            if (offset.group_start < out.summary_start || offset.group_start > out.summary_offset_start ||
                offset.group_length > out.summary_offset_start - offset.group_start) {
                error = "summary offset out of range";
                return false;
            }
        }
        for (size_t i = 0u; i < out.summary_offsets.size(); ++i) {
            const McapSummaryOffset& a = out.summary_offsets[i];
            if (a.group_length == 0u) {
                continue;
            }
            const uint64_t a_end = a.group_start + a.group_length;
            for (size_t j = i + 1u; j < out.summary_offsets.size(); ++j) {
                const McapSummaryOffset& b = out.summary_offsets[j];
                if (b.group_length == 0u) {
                    continue;
                }
                const uint64_t b_end = b.group_start + b.group_length;
                if (a.group_start < b_end && b.group_start < a_end) {
                    error = "overlapping summary offsets";
                    return false;
                }
            }
        }
    }
    return true;
}

bool stat_retry_write(int fd, const void* data, size_t size, std::string& out_error) {
    const uint8_t* ptr = static_cast<const uint8_t*>(data);
    size_t remaining = size;
    while (remaining > 0u) {
        ssize_t written = ::write(fd, ptr, remaining);
        if (written < 0) {
            if (errno == EINTR) {
                continue;
            }
            out_error = std::string("write failed: ") + std::strerror(errno);
            return false;
        }
        ptr += static_cast<size_t>(written);
        remaining -= static_cast<size_t>(written);
    }
    return true;
}

bool fsync_parent_dir(const std::string& path, std::string& out_error) {
    std::string dir = ".";
    const size_t slash = path.find_last_of('/');
    if (slash != std::string::npos) {
        dir = (slash == 0u) ? std::string("/") : path.substr(0u, slash);
    }
    const int dir_fd = ::open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (dir_fd < 0) {
        out_error = "cannot open parent directory " + dir + ": " + std::strerror(errno);
        return false;
    }
    int rc = 0;
    do {
        rc = ::fsync(dir_fd);
    } while (rc != 0 && errno == EINTR);
    const int saved = errno;
    ::close(dir_fd);
    if (rc != 0 && saved != EINVAL && saved != EROFS) {
        out_error = "parent directory fsync failed: " + std::string(std::strerror(saved));
        return false;
    }
    return true;
}

bool read_file_all(const std::string& path, std::vector<uint8_t>& out, std::string& out_error) {
    int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        out_error = "cannot open " + path + ": " + std::strerror(errno);
        return false;
    }
    struct stat st;
    if (::fstat(fd, &st) != 0) {
        out_error = "cannot stat " + path + ": " + std::strerror(errno);
        ::close(fd);
        return false;
    }
    if (st.st_size < 0) {
        out_error = "invalid file size";
        ::close(fd);
        return false;
    }
    out.resize(static_cast<size_t>(st.st_size));
    size_t pos = 0u;
    while (pos < out.size()) {
        ssize_t got = ::read(fd, out.data() + pos, out.size() - pos);
        if (got < 0) {
            if (errno == EINTR) {
                continue;
            }
            out_error = std::string("read failed: ") + std::strerror(errno);
            ::close(fd);
            return false;
        }
        if (got == 0) {
            break;
        }
        pos += static_cast<size_t>(got);
    }
    out.resize(pos);
    ::close(fd);
    return true;
}

}  // namespace

uint32_t crc32_ieee(const void* data, size_t length) {
    return crc32_update_state(0xFFFFFFFFu, data, length) ^ 0xFFFFFFFFu;
}

McapWriter::~McapWriter() {
    abort();
}

bool McapWriter::open(const std::string& path, bool exclusive_lock, std::string& out_error) {
    if (fd_ >= 0) {
        abort();
    }
    chunk_buffer_.clear();
    chunk_count_ = 0u;
    message_count_ = 0u;
    message_start_time_ = 0u;
    message_end_time_ = 0u;
    message_has_time_ = false;
    attachment_count_ = 0u;
    channel_counts_.clear();
    schemas_.clear();
    channels_.clear();
    chunk_indexes_.clear();
    attachment_indexes_.clear();
    chunk_has_message_ = false;
    chunk_start_time_ = 0u;
    chunk_end_time_ = 0u;
    offset_ = 0u;
    crc_running_ = 0xFFFFFFFFu;
    data_crc_running_ = 0xFFFFFFFFu;
    summary_phase_ = false;
    path_ = path;
    failed_ = false;
    finished_ = false;
    locked_ = false;

    fd_ = ::open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd_ < 0) {
        out_error = "cannot create " + path + ": " + std::strerror(errno);
        return false;
    }
    if (exclusive_lock) {
        struct flock lock;
        std::memset(&lock, 0, sizeof(lock));
        lock.l_type = F_WRLCK;
        lock.l_whence = SEEK_SET;
        lock.l_start = 0;
        lock.l_len = 0;
        if (::fcntl(fd_, F_OFD_SETLK, &lock) != 0) {
            out_error = std::string("cannot lock active shard: ") + std::strerror(errno);
            ::close(fd_);
            fd_ = -1;
            return false;
        }
        locked_ = true;
    }
    if (!write_bytes_crc(kMcapMagic, sizeof(kMcapMagic), out_error)) {
        abort();
        return false;
    }
    /* Data 段 CRC 从偏移 8（Header 记录起）独立累加，不含首 8B 魔数 */
    data_crc_running_ = 0xFFFFFFFFu;
    /* Header: profile, library */
    std::vector<uint8_t> header;
    append_string(header, "cord");
    append_string(header, "cord-record 0.1");
    if (!write_record(kOpHeader, header.data(), header.size(), out_error)) {
        abort();
        return false;
    }
    return true;
}

bool McapWriter::write_bytes(const void* data, size_t size, std::string& out_error) {
    if (!stat_retry_write(fd_, data, size, out_error)) {
        failed_ = true;
        return false;
    }
    offset_ += static_cast<uint64_t>(size);
    crc_running_ = crc32_update_state(crc_running_, data, size);
    if (!summary_phase_) {
        data_crc_running_ = crc32_update_state(data_crc_running_, data, size);
    }
    return true;
}

bool McapWriter::write_bytes_crc(const void* data, size_t size, std::string& out_error) {
    return write_bytes(data, size, out_error);
}

bool McapWriter::write_record(uint8_t opcode, const uint8_t* payload, size_t size, std::string& out_error) {
    uint8_t header[kRecordHeaderBytes];
    header[0] = opcode;
    put_u64(header + 1u, static_cast<uint64_t>(size));
    if (!write_bytes(header, sizeof(header), out_error)) {
        return false;
    }
    if (size > 0u && !write_bytes(payload, size, out_error)) {
        return false;
    }
    return true;
}

void McapWriter::append_chunk_record(uint8_t opcode, const uint8_t* payload, size_t size) {
    uint8_t header[kRecordHeaderBytes];
    header[0] = opcode;
    put_u64(header + 1u, static_cast<uint64_t>(size));
    chunk_buffer_.insert(chunk_buffer_.end(), header, header + sizeof(header));
    if (size > 0u) {
        chunk_buffer_.insert(chunk_buffer_.end(), payload, payload + size);
    }
}

bool McapWriter::flush_chunk(std::string& out_error) {
    if (chunk_buffer_.empty()) {
        return true;
    }
    const uint64_t uncompressed_size = static_cast<uint64_t>(chunk_buffer_.size());
    const uint32_t uncompressed_crc = crc32_ieee(chunk_buffer_.data(), chunk_buffer_.size());
    std::vector<uint8_t> payload;
    payload.reserve(64u + chunk_buffer_.size());
    append_u64(payload, chunk_start_time_);
    append_u64(payload, chunk_end_time_);
    append_u64(payload, uncompressed_size);
    append_u32(payload, uncompressed_crc);
    append_string(payload, "");
    append_u64(payload, uncompressed_size);
    payload.insert(payload.end(), chunk_buffer_.begin(), chunk_buffer_.end());
    const uint64_t chunk_start_offset = offset_;
    const uint64_t chunk_record_length = static_cast<uint64_t>(kRecordHeaderBytes + payload.size());
    if (!write_record(kOpChunk, payload.data(), payload.size(), out_error)) {
        return false;
    }
    McapChunkIndex index;
    index.message_start_time = chunk_start_time_;
    index.message_end_time = chunk_end_time_;
    index.chunk_start_offset = chunk_start_offset;
    index.chunk_length = chunk_record_length;
    index.message_index_length = 0u;
    index.compression.clear();
    index.compressed_size = uncompressed_size;
    index.uncompressed_size = uncompressed_size;
    chunk_indexes_.push_back(index);
    chunk_buffer_.clear();
    chunk_count_ += 1u;
    chunk_has_message_ = false;
    chunk_start_time_ = 0u;
    chunk_end_time_ = 0u;
    return true;
}

bool McapWriter::add_schema(uint16_t id, const std::string& name, const std::string& encoding,
                            const std::string& data, std::string& out_error) {
    McapSchema schema;
    schema.id = id;
    schema.name = name;
    schema.encoding = encoding;
    schema.data = data;
    std::vector<uint8_t> payload;
    append_u16(payload, schema.id);
    append_string(payload, schema.name);
    append_string(payload, schema.encoding);
    append_u32(payload, static_cast<uint32_t>(schema.data.size()));
    payload.insert(payload.end(), schema.data.begin(), schema.data.end());
    if (!write_record(kOpSchema, payload.data(), payload.size(), out_error)) {
        return false;
    }
    upsert_schema(schemas_, schema);
    return true;
}

bool McapWriter::add_channel(uint16_t id, uint16_t schema_id, const std::string& topic,
                             const std::string& message_encoding,
                             const std::map<std::string, std::string>& metadata, std::string& out_error) {
    McapChannel channel;
    channel.id = id;
    channel.schema_id = schema_id;
    channel.topic = topic;
    channel.message_encoding = message_encoding;
    channel.metadata = metadata;
    std::vector<uint8_t> payload;
    append_u16(payload, channel.id);
    append_u16(payload, channel.schema_id);
    append_string(payload, channel.topic);
    append_string(payload, channel.message_encoding);
    std::vector<uint8_t> map_bytes;
    for (const auto& entry : channel.metadata) {
        append_string(map_bytes, entry.first);
        append_string(map_bytes, entry.second);
    }
    append_u32(payload, static_cast<uint32_t>(map_bytes.size()));
    payload.insert(payload.end(), map_bytes.begin(), map_bytes.end());
    if (!write_record(kOpChannel, payload.data(), payload.size(), out_error)) {
        return false;
    }
    upsert_channel(channels_, channel);
    return true;
}

bool McapWriter::write_message(uint16_t channel_id, uint32_t sequence, uint64_t log_time,
                               uint64_t publish_time, const void* data, size_t size, std::string& out_error) {
    if (data == nullptr && size > 0u) {
        out_error = "null message data";
        return false;
    }
    std::vector<uint8_t> payload;
    payload.reserve(22u + size);
    append_u16(payload, channel_id);
    append_u32(payload, sequence);
    append_u64(payload, log_time);
    append_u64(payload, publish_time);
    const uint8_t* bytes = static_cast<const uint8_t*>(data);
    if (size > 0u) {
        payload.insert(payload.end(), bytes, bytes + size);
    }
    append_chunk_record(kOpMessage, payload.data(), payload.size());

    channel_counts_[channel_id] = channel_counts_[channel_id] + 1u;
    message_count_ += 1u;
    if (!message_has_time_) {
        message_start_time_ = log_time;
        message_end_time_ = log_time;
        message_has_time_ = true;
    } else {
        if (log_time < message_start_time_) {
            message_start_time_ = log_time;
        }
        if (log_time > message_end_time_) {
            message_end_time_ = log_time;
        }
    }
    if (!chunk_has_message_) {
        chunk_start_time_ = log_time;
        chunk_end_time_ = log_time;
        chunk_has_message_ = true;
    } else {
        if (log_time < chunk_start_time_) {
            chunk_start_time_ = log_time;
        }
        if (log_time > chunk_end_time_) {
            chunk_end_time_ = log_time;
        }
    }
    if (chunk_buffer_.size() >= kChunkFlushThreshold) {
        return flush_chunk(out_error);
    }
    return true;
}

bool McapWriter::add_attachment(uint64_t log_time, uint64_t create_time, const std::string& name,
                                const std::string& media_type, const void* data, size_t size,
                                std::string& out_error) {
    if (data == nullptr && size > 0u) {
        out_error = "null attachment data";
        return false;
    }
    std::vector<uint8_t> payload;
    append_u64(payload, log_time);
    append_u64(payload, create_time);
    append_string(payload, name);
    append_string(payload, media_type);
    append_u64(payload, static_cast<uint64_t>(size));
    const uint8_t* bytes = static_cast<const uint8_t*>(data);
    if (size > 0u) {
        payload.insert(payload.end(), bytes, bytes + size);
    }
    append_u32(payload, crc32_ieee(payload.data(), payload.size()));
    const uint64_t attachment_offset = offset_;
    const uint64_t attachment_length = static_cast<uint64_t>(kRecordHeaderBytes + payload.size());
    if (!write_record(kOpAttachment, payload.data(), payload.size(), out_error)) {
        return false;
    }
    McapAttachmentIndex index;
    index.offset = attachment_offset;
    index.length = attachment_length;
    index.log_time = log_time;
    index.create_time = create_time;
    index.data_size = static_cast<uint64_t>(size);
    index.name = name;
    index.media_type = media_type;
    attachment_indexes_.push_back(index);
    attachment_count_ += 1u;
    return true;
}

void McapWriter::release_fd() {
    if (fd_ >= 0) {
        if (locked_) {
            struct flock lock;
            std::memset(&lock, 0, sizeof(lock));
            lock.l_type = F_UNLCK;
            lock.l_whence = SEEK_SET;
            lock.l_start = 0;
            lock.l_len = 0;
            (void)::fcntl(fd_, F_OFD_SETLK, &lock);
            locked_ = false;
        }
        ::close(fd_);
        fd_ = -1;
    }
}

bool McapWriter::finish(std::string& out_error) {
    return finish_internal(nullptr, out_error);
}

bool McapWriter::finish_and_rename(const std::string& final_path, std::string& out_error) {
    if (final_path.empty()) {
        out_error = "empty final path";
        return false;
    }
    return finish_internal(&final_path, out_error);
}

bool McapWriter::finish_internal(const std::string* final_path, std::string& out_error) {
    if (fd_ < 0 || finished_) {
        out_error = "writer not open";
        return false;
    }
    if (!flush_chunk(out_error)) {
        abort();
        return false;
    }
    const uint32_t data_crc = data_crc_running_ ^ 0xFFFFFFFFu;
    uint8_t data_end[4];
    put_u32(data_end, data_crc);
    summary_phase_ = true;
    if (!write_record(kOpDataEnd, data_end, sizeof(data_end), out_error)) {
        abort();
        return false;
    }
    /* summary_start 紧接 DataEnd 记录；summary_crc 从此处起累加 */
    const uint64_t summary_start = offset_;
    crc_running_ = 0xFFFFFFFFu;

    /* 1. Schema 组 */
    const uint64_t schema_group_start = offset_;
    for (const McapSchema& schema : schemas_) {
        std::vector<uint8_t> payload;
        append_u16(payload, schema.id);
        append_string(payload, schema.name);
        append_string(payload, schema.encoding);
        append_u32(payload, static_cast<uint32_t>(schema.data.size()));
        payload.insert(payload.end(), schema.data.begin(), schema.data.end());
        if (!write_record(kOpSchema, payload.data(), payload.size(), out_error)) {
            abort();
            return false;
        }
    }
    const uint64_t schema_group_len = offset_ - schema_group_start;

    /* 2. Channel 组 */
    const uint64_t channel_group_start = offset_;
    for (const McapChannel& channel : channels_) {
        std::vector<uint8_t> payload;
        append_u16(payload, channel.id);
        append_u16(payload, channel.schema_id);
        append_string(payload, channel.topic);
        append_string(payload, channel.message_encoding);
        std::vector<uint8_t> map_bytes;
        for (const auto& entry : channel.metadata) {
            append_string(map_bytes, entry.first);
            append_string(map_bytes, entry.second);
        }
        append_u32(payload, static_cast<uint32_t>(map_bytes.size()));
        payload.insert(payload.end(), map_bytes.begin(), map_bytes.end());
        if (!write_record(kOpChannel, payload.data(), payload.size(), out_error)) {
            abort();
            return false;
        }
    }
    const uint64_t channel_group_len = offset_ - channel_group_start;

    /* 3. ChunkIndex {0x08} 组 */
    const uint64_t chunk_idx_group_start = offset_;
    for (const McapChunkIndex& index : chunk_indexes_) {
        std::vector<uint8_t> payload;
        append_u64(payload, index.message_start_time);
        append_u64(payload, index.message_end_time);
        append_u64(payload, index.chunk_start_offset);
        append_u64(payload, index.chunk_length);
        append_u32(payload, 0u); /* message_index_offsets map 为空 */
        append_u64(payload, index.message_index_length);
        append_string(payload, index.compression);
        append_u64(payload, index.compressed_size);
        append_u64(payload, index.uncompressed_size);
        if (!write_record(kOpChunkIndex, payload.data(), payload.size(), out_error)) {
            abort();
            return false;
        }
    }
    const uint64_t chunk_idx_group_len = offset_ - chunk_idx_group_start;

    /* 4. AttachmentIndex {0x0A} 组 */
    const uint64_t att_idx_group_start = offset_;
    for (const McapAttachmentIndex& index : attachment_indexes_) {
        std::vector<uint8_t> payload;
        append_u64(payload, index.offset);
        append_u64(payload, index.length);
        append_u64(payload, index.log_time);
        append_u64(payload, index.create_time);
        append_u64(payload, index.data_size);
        append_string(payload, index.name);
        append_string(payload, index.media_type);
        if (!write_record(kOpAttachmentIndex, payload.data(), payload.size(), out_error)) {
            abort();
            return false;
        }
    }
    const uint64_t att_idx_group_len = offset_ - att_idx_group_start;

    /* 5. Statistics {0x0B} 组 */
    const uint64_t stats_start = offset_;
    McapStatistics stats;
    stats.message_count = message_count_;
    stats.schema_count = static_cast<uint16_t>(schemas_.size());
    stats.channel_count = static_cast<uint16_t>(channels_.size());
    stats.attachment_count = attachment_count_;
    stats.metadata_count = 0u;
    stats.chunk_count = static_cast<uint32_t>(chunk_indexes_.size());
    stats.message_start_time = message_start_time_;
    stats.message_end_time = message_end_time_;
    stats.channel_message_counts = channel_counts_;
    {
        std::vector<uint8_t> payload;
        append_u64(payload, stats.message_count);
        append_u16(payload, stats.schema_count);
        append_u16(payload, stats.channel_count);
        append_u32(payload, stats.attachment_count);
        append_u32(payload, stats.metadata_count);
        append_u32(payload, stats.chunk_count);
        append_u64(payload, stats.message_start_time);
        append_u64(payload, stats.message_end_time);
        std::vector<uint8_t> map_bytes;
        for (const auto& entry : stats.channel_message_counts) {
            append_u16(map_bytes, entry.first);
            append_u64(map_bytes, entry.second);
        }
        append_u32(payload, static_cast<uint32_t>(map_bytes.size()));
        payload.insert(payload.end(), map_bytes.begin(), map_bytes.end());
        if (!write_record(kOpStatistics, payload.data(), payload.size(), out_error)) {
            abort();
            return false;
        }
    }
    const uint64_t stats_group_len = offset_ - stats_start;

    /* SummaryOffset 段 */
    const uint64_t summary_offset_start = offset_;
    {
        auto append_summary_offset = [&](uint8_t group_opcode, uint64_t group_start,
                                         uint64_t group_len) -> bool {
            uint8_t payload[17];
            payload[0] = group_opcode;
            put_u64(payload + 1u, group_start);
            put_u64(payload + 9u, group_len);
            return write_record(kOpSummaryOffset, payload, sizeof(payload), out_error);
        };
        if (schema_group_len > 0u &&
            !append_summary_offset(kOpSchema, schema_group_start, schema_group_len)) {
            abort();
            return false;
        }
        if (channel_group_len > 0u &&
            !append_summary_offset(kOpChannel, channel_group_start, channel_group_len)) {
            abort();
            return false;
        }
        if (chunk_idx_group_len > 0u &&
            !append_summary_offset(kOpChunkIndex, chunk_idx_group_start, chunk_idx_group_len)) {
            abort();
            return false;
        }
        if (att_idx_group_len > 0u &&
            !append_summary_offset(kOpAttachmentIndex, att_idx_group_start, att_idx_group_len)) {
            abort();
            return false;
        }
        if (stats_group_len > 0u && !append_summary_offset(kOpStatistics, stats_start, stats_group_len)) {
            abort();
            return false;
        }
    }

    uint8_t footer_header[kRecordHeaderBytes];
    footer_header[0] = kOpFooter;
    put_u64(footer_header + 1u, 20u);
    uint8_t footer_body[16];
    put_u64(footer_body, summary_start);
    put_u64(footer_body + 8u, summary_offset_start);
    if (!write_bytes_crc(footer_header, sizeof(footer_header), out_error) ||
        !write_bytes_crc(footer_body, sizeof(footer_body), out_error)) {
        abort();
        return false;
    }
    const uint32_t final_crc = crc_running_ ^ 0xFFFFFFFFu;
    uint8_t crc_bytes[4];
    put_u32(crc_bytes, final_crc);
    if (!write_bytes(crc_bytes, sizeof(crc_bytes), out_error)) {
        abort();
        return false;
    }
    if (!write_bytes(kMcapMagic, sizeof(kMcapMagic), out_error)) {
        abort();
        return false;
    }
    if (::fsync(fd_) != 0) {
        out_error = std::string("fsync failed: ") + std::strerror(errno);
        abort();
        return false;
    }
    if (final_path != nullptr) {
        if (::rename(path_.c_str(), final_path->c_str()) != 0) {
            out_error = std::string("rename to ") + *final_path + " failed: " + std::strerror(errno);
            abort();
            return false;
        }
        if (!fsync_parent_dir(*final_path, out_error)) {
            abort();
            return false;
        }
    }
    release_fd();
    finished_ = true;
    return true;
}

void McapWriter::abort() {
    if (fd_ >= 0) {
        if (locked_) {
            struct flock lock;
            std::memset(&lock, 0, sizeof(lock));
            lock.l_type = F_UNLCK;
            lock.l_whence = SEEK_SET;
            lock.l_start = 0;
            lock.l_len = 0;
            (void)::fcntl(fd_, F_OFD_SETLK, &lock);
            locked_ = false;
        }
        ::close(fd_);
        fd_ = -1;
    }
    finished_ = false;
    failed_ = false;
}

bool read_mcap_file(const std::string& path, McapFileData& out, std::string& out_error) {
    out = McapFileData{};
    std::vector<uint8_t> bytes;
    if (!read_file_all(path, bytes, out_error)) {
        return false;
    }
    if (bytes.size() < sizeof(kMcapMagic) * 2u) {
        out_error = "file too small to be MCAP";
        return false;
    }
    if (std::memcmp(bytes.data(), kMcapMagic, sizeof(kMcapMagic)) != 0) {
        out_error = "bad leading MCAP magic";
        return false;
    }
    if (std::memcmp(bytes.data() + bytes.size() - sizeof(kMcapMagic), kMcapMagic, sizeof(kMcapMagic)) != 0) {
        out_error = "bad trailing MCAP magic";
        return false;
    }
    const size_t body_end = bytes.size() - sizeof(kMcapMagic);
    if (body_end < sizeof(kMcapMagic)) {
        out_error = "missing MCAP header section";
        return false;
    }
    uint32_t chunk_count = 0u;
    if (!parse_records_into(bytes.data() + sizeof(kMcapMagic), body_end - sizeof(kMcapMagic), out,
                            chunk_count, out_error, bytes.data(), sizeof(kMcapMagic), false, 0u)) {
        return false;
    }
    if (!out.has_footer) {
        out_error = "missing MCAP footer record";
        return false;
    }
    return true;
}

}  // namespace cord::tools
