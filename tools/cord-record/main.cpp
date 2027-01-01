/**
 * @file main.cpp
 * @brief cord-record 命令行入口（录制、raw→Foxglove 转换与统计输出）。
 *
 * 唯一职责：解析命令行、安装优雅退出信号、调用 Recorder/convert 并输出
 * 单行 JSON 统计，非法参数返回退出码 2。
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "recorder.hpp"

#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace {

volatile std::sig_atomic_t g_signal_received = 0;

void handle_signal(int sig) {
    (void)sig;
    g_signal_received = 1;
    cord::tools::request_record_stop();
}

bool parse_u64(const char* text, uint64_t& out) {
    if (text == nullptr || text[0] == '\0' || text[0] == '-') {
        return false;
    }
    errno = 0;
    char* end = nullptr;
    const unsigned long long value = std::strtoull(text, &end, 10);
    if (errno != 0 || end == text || end == nullptr || *end != '\0') {
        return false;
    }
    out = static_cast<uint64_t>(value);
    return true;
}

std::vector<std::string> split_channels(const std::string& text) {
    std::vector<std::string> result;
    std::string current;
    for (size_t i = 0u; i < text.size(); ++i) {
        const char ch = text[i];
        if (ch == ',') {
            if (!current.empty()) {
                result.push_back(current);
                current.clear();
            }
        } else if (ch != ' ' && ch != '\t') {
            current.push_back(ch);
        }
    }
    if (!current.empty()) {
        result.push_back(current);
    }
    return result;
}

void print_usage(FILE* stream) {
    std::fprintf(stream,
                 "usage: cord-record [options]\n"
                 "       cord-record convert <raw.mcap> -o <foxglove.mcap>\n"
                 "options:\n"
                 "  --mode foxglove|raw        (default foxglove)\n"
                 "  --channels <a,b,...>       explicit channels (default scan manifest.d)\n"
                 "  --out-dir <dir>            output directory\n"
                 "  --max-file-mb <N>          shard size rotation limit\n"
                 "  --max-files <N>            retained shard count\n"
                 "  --min-free-mb <N>          disk free space lower bound\n"
                 "  --min-free-inodes <N>      disk free inode lower bound\n"
                 "  --duration-ms <N>          stop after N milliseconds (0 = unlimited)\n"
                 "  --ring-mb <N>              preallocated SPSC ring size in MiB\n");
}

std::string json_escape_text(const std::string& text) {
    std::string out;
    out.reserve(text.size() + 2u);
    out.push_back('"');
    for (char ch : text) {
        switch (ch) {
        case '"':
            out += "\\\"";
            break;
        case '\\':
            out += "\\\\";
            break;
        case '\n':
            out += "\\n";
            break;
        case '\r':
            out += "\\r";
            break;
        case '\t':
            out += "\\t";
            break;
        default:
            if (static_cast<unsigned char>(ch) < 0x20u) {
                char buf[8];
                std::snprintf(buf, sizeof(buf), "\\u%04x",
                              static_cast<unsigned int>(static_cast<unsigned char>(ch)));
                out += buf;
            } else {
                out.push_back(ch);
            }
            break;
        }
    }
    out.push_back('"');
    return out;
}

void print_stats(const cord::tools::RecordStats& stats) {
    std::printf(
        "{\"shm_missed\":%llu,\"disk_dropped\":%llu,\"messages_written\":%llu,"
        "\"files_written\":%llu,\"bytes_written\":%llu,\"stopped_by_space\":%s,"
        "\"stopped_by_duration\":%s,\"interrupted\":%s}\n",
        static_cast<unsigned long long>(stats.shm_missed),
        static_cast<unsigned long long>(stats.disk_dropped),
        static_cast<unsigned long long>(stats.messages_written),
        static_cast<unsigned long long>(stats.files_written),
        static_cast<unsigned long long>(stats.bytes_written), stats.stopped_by_space ? "true" : "false",
        stats.stopped_by_duration ? "true" : "false", stats.interrupted ? "true" : "false");
    std::fflush(stdout);
}

int run_convert(int argc, char** argv) {
    std::string input;
    std::string output;
    for (int i = 2; i < argc; ++i) {
        const std::string arg(argv[i]);
        if (arg == "--json") {
            continue;
        } else if (arg == "-o" || arg == "--output") {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "cord-record: %s requires a path\n", arg.c_str());
                return 2;
            }
            output = argv[++i];
        } else if (input.empty() && !arg.empty() && arg[0] != '-') {
            input = arg;
        } else {
            std::fprintf(stderr, "cord-record: unexpected convert argument: %s\n", arg.c_str());
            return 2;
        }
    }
    if (input.empty() || output.empty()) {
        std::fprintf(stderr, "cord-record: convert requires <input.mcap> and -o <output.mcap>\n");
        return 2;
    }
    std::string error;
    uint64_t messages = 0u;
    if (!cord::tools::convert_raw_to_foxglove(input, output, error, messages)) {
        std::fprintf(stderr, "cord-record: convert failed: %s\n", error.c_str());
        return 1;
    }
    std::printf("{\"converted\":true,\"messages\":%llu,\"input\":%s,\"output\":%s}\n",
                static_cast<unsigned long long>(messages), json_escape_text(input).c_str(),
                json_escape_text(output).c_str());
    std::fflush(stdout);
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    if (argc >= 2 && std::strcmp(argv[1], "convert") == 0) {
        return run_convert(argc, argv);
    }

    cord::tools::RecordOptions options;
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        if (arg == "--help" || arg == "-h") {
            print_usage(stdout);
            return 0;
        }
        if (arg == "--mode") {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "cord-record: --mode requires a value\n");
                return 2;
            }
            const std::string value(argv[++i]);
            if (value == "foxglove") {
                options.mode = cord::tools::RecordMode::Foxglove;
            } else if (value == "raw") {
                options.mode = cord::tools::RecordMode::Raw;
            } else {
                std::fprintf(stderr, "cord-record: invalid mode: %s\n", value.c_str());
                return 2;
            }
        } else if (arg == "--channels") {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "cord-record: --channels requires a value\n");
                return 2;
            }
            options.channels = split_channels(argv[++i]);
        } else if (arg == "--out-dir") {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "cord-record: --out-dir requires a value\n");
                return 2;
            }
            options.out_dir = argv[++i];
        } else if (arg == "--max-file-mb") {
            uint64_t value = 0u;
            if (i + 1 >= argc || !parse_u64(argv[++i], value)) {
                std::fprintf(stderr, "cord-record: invalid --max-file-mb\n");
                return 2;
            }
            options.max_file_mb = value;
        } else if (arg == "--max-files") {
            uint64_t value = 0u;
            if (i + 1 >= argc || !parse_u64(argv[++i], value) || value > 0xFFFFFFFFULL) {
                std::fprintf(stderr, "cord-record: invalid --max-files\n");
                return 2;
            }
            options.max_files = static_cast<uint32_t>(value);
        } else if (arg == "--min-free-mb") {
            uint64_t value = 0u;
            if (i + 1 >= argc || !parse_u64(argv[++i], value)) {
                std::fprintf(stderr, "cord-record: invalid --min-free-mb\n");
                return 2;
            }
            options.min_free_mb = value;
        } else if (arg == "--min-free-inodes") {
            uint64_t value = 0u;
            if (i + 1 >= argc || !parse_u64(argv[++i], value)) {
                std::fprintf(stderr, "cord-record: invalid --min-free-inodes\n");
                return 2;
            }
            options.min_free_inodes = value;
        } else if (arg == "--duration-ms") {
            uint64_t value = 0u;
            if (i + 1 >= argc || !parse_u64(argv[++i], value)) {
                std::fprintf(stderr, "cord-record: invalid --duration-ms\n");
                return 2;
            }
            options.duration_ms = value;
        } else if (arg == "--ring-mb") {
            uint64_t value = 0u;
            if (i + 1 >= argc || !parse_u64(argv[++i], value) || value == 0u || value > 1024u) {
                std::fprintf(stderr, "cord-record: invalid --ring-mb\n");
                return 2;
            }
            options.ring_mb = static_cast<uint32_t>(value);
        } else {
            std::fprintf(stderr, "cord-record: unknown argument: %s\n", arg.c_str());
            print_usage(stderr);
            return 2;
        }
    }

    cord::tools::Recorder recorder(options);
    cord::tools::RecordStats stats;
    std::string error;
    const bool ok = recorder.run(stats, error);
    print_stats(stats);
    if (!ok) {
        std::fprintf(stderr, "cord-record: %s\n", error.empty() ? "recording failed" : error.c_str());
        return 1;
    }
    if (g_signal_received != 0 && stats.interrupted) {
        return 0;
    }
    return 0;
}
