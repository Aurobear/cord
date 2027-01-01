/**
 * @file mcap_io.hpp
 * @brief 零外部依赖的标准 MCAP v0 读写器（内置 IEEE 802.3 CRC32）。
 *
 * 唯一职责：写入/读取 Header、Footer、Schema、Channel、Message（无压缩 Chunk）、
 * Attachment、Statistics、SummaryOffset、DataEnd 与首尾魔数，兼容 Foxglove Studio 直开。
 */

#ifndef CORD_TOOLS_MCAP_IO_HPP
#define CORD_TOOLS_MCAP_IO_HPP

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace cord::tools {

constexpr uint8_t kMcapMagic[8] = {0x89u, 'M', 'C', 'A', 'P', '0', '\r', '\n'};

struct McapSchema {
    uint16_t id = 0;
    std::string name;
    std::string encoding;
    std::string data;
};

struct McapChannel {
    uint16_t id = 0;
    uint16_t schema_id = 0;
    std::string topic;
    std::string message_encoding;
    std::map<std::string, std::string> metadata;
};

struct McapMessage {
    uint16_t channel_id = 0;
    uint32_t sequence = 0;
    uint64_t log_time = 0;
    uint64_t publish_time = 0;
    std::vector<uint8_t> data;
};

struct McapAttachment {
    uint64_t log_time = 0;
    uint64_t create_time = 0;
    std::string name;
    std::string media_type;
    std::vector<uint8_t> data;
};

struct McapStatistics {
    uint64_t message_count = 0;
    uint16_t schema_count = 0;
    uint16_t channel_count = 0;
    uint32_t attachment_count = 0;
    uint32_t metadata_count = 0;
    uint32_t chunk_count = 0;
    uint64_t message_start_time = 0;
    uint64_t message_end_time = 0;
    std::map<uint16_t, uint64_t> channel_message_counts;
};

struct McapChunkIndex {
    uint64_t message_start_time = 0;
    uint64_t message_end_time = 0;
    uint64_t chunk_start_offset = 0;
    uint64_t chunk_length = 0;
    uint64_t message_index_length = 0;
    std::string compression;
    uint64_t compressed_size = 0;
    uint64_t uncompressed_size = 0;
};

struct McapAttachmentIndex {
    uint64_t offset = 0;
    uint64_t length = 0;
    uint64_t log_time = 0;
    uint64_t create_time = 0;
    uint64_t data_size = 0;
    std::string name;
    std::string media_type;
};

struct McapSummaryOffset {
    uint8_t group_opcode = 0;
    uint64_t group_start = 0;
    uint64_t group_length = 0;
};

struct McapFileData {
    std::vector<McapSchema> schemas;
    std::vector<McapChannel> channels;
    std::vector<McapMessage> messages;
    std::vector<McapAttachment> attachments;
    std::vector<McapChunkIndex> chunk_indexes;
    std::vector<McapAttachmentIndex> attachment_indexes;
    std::vector<McapSummaryOffset> summary_offsets;
    McapStatistics statistics;
    bool has_statistics = false;
    bool has_data_end = false;
    uint32_t data_end_crc = 0;
    bool has_footer = false;
    uint16_t summary_offset_count = 0;
    uint64_t summary_start = 0;
    uint64_t summary_offset_start = 0;
};

uint32_t crc32_ieee(const void* data, size_t length);

class McapWriter final {
public:
    McapWriter() = default;
    ~McapWriter();

    McapWriter(const McapWriter&) = delete;
    McapWriter& operator=(const McapWriter&) = delete;

    [[nodiscard]] bool open(const std::string& path, bool exclusive_lock, std::string& out_error);
    [[nodiscard]] bool add_schema(uint16_t id, const std::string& name, const std::string& encoding,
                                  const std::string& data, std::string& out_error);
    [[nodiscard]] bool add_channel(uint16_t id, uint16_t schema_id, const std::string& topic,
                                   const std::string& message_encoding,
                                   const std::map<std::string, std::string>& metadata,
                                   std::string& out_error);
    [[nodiscard]] bool write_message(uint16_t channel_id, uint32_t sequence, uint64_t log_time,
                                     uint64_t publish_time, const void* data, size_t size,
                                     std::string& out_error);
    [[nodiscard]] bool add_attachment(uint64_t log_time, uint64_t create_time, const std::string& name,
                                      const std::string& media_type, const void* data, size_t size,
                                      std::string& out_error);
    [[nodiscard]] bool finish(std::string& out_error);
    [[nodiscard]] bool finish_and_rename(const std::string& final_path, std::string& out_error);
    void abort();
    [[nodiscard]] uint64_t bytes_written() const { return offset_; }
    [[nodiscard]] int fd() const { return fd_; }

private:
    [[nodiscard]] bool write_bytes(const void* data, size_t size, std::string& out_error);
    [[nodiscard]] bool write_bytes_crc(const void* data, size_t size, std::string& out_error);
    [[nodiscard]] bool write_record(uint8_t opcode, const uint8_t* payload, size_t size,
                                    std::string& out_error);
    [[nodiscard]] bool flush_chunk(std::string& out_error);
    void append_chunk_record(uint8_t opcode, const uint8_t* payload, size_t size);
    [[nodiscard]] bool finish_internal(const std::string* final_path, std::string& out_error);
    void release_fd();

    int fd_ = -1;
    bool locked_ = false;
    bool finished_ = false;
    bool failed_ = false;
    uint64_t offset_ = 0;
    uint32_t crc_running_ = 0xFFFFFFFFu;
    uint32_t data_crc_running_ = 0xFFFFFFFFu;
    bool summary_phase_ = false;
    std::string path_;
    std::vector<uint8_t> chunk_buffer_;
    uint64_t chunk_start_time_ = 0;
    uint64_t chunk_end_time_ = 0;
    bool chunk_has_message_ = false;
    uint32_t chunk_count_ = 0;
    uint64_t message_count_ = 0;
    uint64_t message_start_time_ = 0;
    uint64_t message_end_time_ = 0;
    bool message_has_time_ = false;
    uint32_t attachment_count_ = 0;
    std::map<uint16_t, uint64_t> channel_counts_;
    std::vector<McapSchema> schemas_;
    std::vector<McapChannel> channels_;
    std::vector<McapChunkIndex> chunk_indexes_;
    std::vector<McapAttachmentIndex> attachment_indexes_;
};

[[nodiscard]] bool read_mcap_file(const std::string& path, McapFileData& out, std::string& out_error);

}  // namespace cord::tools

#endif /* CORD_TOOLS_MCAP_IO_HPP */
