/**
 * @file recorder.hpp
 * @brief cord-record 录制器与 raw→Foxglove MCAP 离线转换接口。
 *
 * 唯一职责：声明录制选项、统计口径、录制器类与转换函数；实现见 recorder.cpp。
 */

#ifndef CORD_TOOLS_RECORDER_HPP
#define CORD_TOOLS_RECORDER_HPP

#include "mcap_io.hpp"
#include "spsc_ring.hpp"

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace cord::tools {

enum class RecordMode : uint32_t {
    Foxglove = 0u,
    Raw = 1u,
};

struct RecordOptions {
    RecordMode mode = RecordMode::Foxglove;
    std::vector<std::string> channels;
    std::string out_dir = "/var/log/cord/record";
    uint64_t max_file_mb = 500;
    uint32_t max_files = 8;
    uint64_t min_free_mb = 512;
    uint64_t min_free_inodes = 1024;
    uint64_t duration_ms = 0;
    uint32_t ring_mb = 64;
};

struct RecordStats {
    uint64_t shm_missed = 0;
    uint64_t disk_dropped = 0;
    uint64_t messages_written = 0;
    uint64_t files_written = 0;
    uint64_t bytes_written = 0;
    bool stopped_by_space = false;
    bool stopped_by_duration = false;
    bool interrupted = false;
};

void request_record_stop();
void reset_record_stop();

class Recorder final {
public:
    explicit Recorder(RecordOptions options);
    ~Recorder();

    Recorder(const Recorder&) = delete;
    Recorder& operator=(const Recorder&) = delete;

    [[nodiscard]] bool run(RecordStats& out_stats, std::string& out_error);

private:
    struct ChannelRuntime;
    struct SchemaDef;

    [[nodiscard]] bool resolve_channels(std::string& out_error);
    [[nodiscard]] bool open_shard(std::string& out_error);
    [[nodiscard]] bool rotate_shard(std::string& out_error);
    void finalize_shard();
    [[nodiscard]] bool check_disk_space() const;
    [[nodiscard]] bool append_attachments(std::string& out_error);
    void reader_loop();
    [[nodiscard]] bool process_frame(const std::vector<uint8_t>& frame, std::string& out_error);
    [[nodiscard]] bool encode_frame(const ChannelRuntime& channel, const uint8_t* data, size_t size,
                                    uint64_t stamp_ns, std::vector<uint8_t>& out) const;
    void cleanup_old_files();

    RecordOptions options_;
    RecordStats stats_;
    SpscByteRing ring_;
    std::vector<std::unique_ptr<ChannelRuntime>> channels_;
    std::vector<SchemaDef> schemas_;

    McapWriter writer_;
    bool writer_open_ = false;
    std::string part_path_;
    std::string final_path_;
    uint32_t shard_index_ = 0u;

    std::vector<uint8_t> pop_buffer_;
    std::atomic<uint64_t> reader_missed_;
    std::atomic<uint64_t> reader_dropped_;
    std::atomic<bool> reader_stop_;
};

[[nodiscard]] bool convert_raw_to_foxglove(const std::string& input_path, const std::string& output_path,
                                           std::string& out_error, uint64_t& out_messages);

}  // namespace cord::tools

#endif /* CORD_TOOLS_RECORDER_HPP */
