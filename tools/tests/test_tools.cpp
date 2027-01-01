// cord-record / cordctl 单测：CDR1 精确字节、MCAP 往返、端到端录制/转换、防爆盘与 CLI。
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "cdr1.h"
#include "manifest_client.hpp"
#include "mcap_io.hpp"
#include "recorder.hpp"
#include "rpc_client.hpp"

#include <cord/cord.h>

#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <iostream>
#include <limits>
#include <map>
#include <mutex>
#include <poll.h>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

#ifndef CORDCTL_BIN
#define CORDCTL_BIN "cordctl"
#endif
#ifndef CORD_RECORD_BIN
#define CORD_RECORD_BIN "cord-record"
#endif

namespace {

int g_failures = 0;

void check(bool condition, const std::string& name, const std::string& detail = std::string()) {
    if (!condition) {
        ++g_failures;
        std::cerr << "[FAIL] " << name;
        if (!detail.empty()) {
            std::cerr << ": " << detail;
        }
        std::cerr << "\n";
    }
}

void pass(const std::string& name) {
    std::cout << "[PASS] " << name << "\n";
}

void sleep_ms(uint64_t ms) {
    struct timespec ts;
    ts.tv_sec = static_cast<time_t>(ms / 1000u);
    ts.tv_nsec = static_cast<long>((ms % 1000u) * 1000000u);
    (void)::nanosleep(&ts, nullptr);
}

bool mkdir_p(const std::string& path) {
    if (path.empty()) {
        return false;
    }
    std::string current;
    for (size_t i = 0u; i < path.size(); ++i) {
        current.push_back(path[i]);
        if (path[i] == '/' && current.size() > 1u) {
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

void remove_tree(const std::string& path) {
    struct stat st;
    if (::lstat(path.c_str(), &st) != 0) {
        return;
    }
    if (S_ISDIR(st.st_mode)) {
        DIR* dir = ::opendir(path.c_str());
        if (dir != nullptr) {
            struct dirent* entry = nullptr;
            while ((entry = ::readdir(dir)) != nullptr) {
                const std::string name(entry->d_name);
                if (name == "." || name == "..") {
                    continue;
                }
                remove_tree(path + "/" + name);
            }
            ::closedir(dir);
        }
        (void)::rmdir(path.c_str());
    } else {
        (void)::unlink(path.c_str());
    }
}

bool file_exists(const std::string& path) {
    struct stat st;
    return ::stat(path.c_str(), &st) == 0;
}

void set_mtime_sec(const std::string& path, time_t sec) {
    struct timespec times[2];
    times[0].tv_sec = sec;
    times[0].tv_nsec = 0;
    times[1].tv_sec = sec;
    times[1].tv_nsec = 0;
    (void)::utimensat(AT_FDCWD, path.c_str(), times, 0);
}

bool write_file(const std::string& path, const std::string& content) {
    FILE* file = std::fopen(path.c_str(), "wb");
    if (file == nullptr) {
        return false;
    }
    const size_t written = std::fwrite(content.data(), 1u, content.size(), file);
    std::fclose(file);
    return written == content.size();
}

std::string read_file(const std::string& path) {
    std::string out;
    FILE* file = std::fopen(path.c_str(), "rb");
    if (file == nullptr) {
        return out;
    }
    char buffer[4096];
    size_t got = 0u;
    while ((got = std::fread(buffer, 1u, sizeof(buffer), file)) > 0u) {
        out.append(buffer, got);
    }
    std::fclose(file);
    return out;
}

void set_runtime_dir(const std::string& dir) {
    (void)::setenv("CORD_RUNTIME_DIR", dir.c_str(), 1);
    (void)::setenv("CORD_ALLOW_NON_TMPFS", "1", 1);
}

int create_manifest_shard(const std::string& runtime, const std::string& producer,
                          const std::string& content) {
    (void)mkdir_p(runtime + "/manifest.d");
    (void)mkdir_p(runtime + "/locks");
    const std::string lock_path = runtime + "/locks/manifest." + producer + ".lock";
    const int lock_fd = ::open(lock_path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (lock_fd < 0) {
        return -1;
    }
    struct flock lock;
    std::memset(&lock, 0, sizeof(lock));
    lock.l_type = F_WRLCK;
    lock.l_whence = SEEK_SET;
    lock.l_start = 0;
    lock.l_len = 1;
    if (::fcntl(lock_fd, F_OFD_SETLK, &lock) != 0) {
        ::close(lock_fd);
        return -1;
    }
    const std::string tmp_path = runtime + "/manifest.d/." + producer + ".json.tmp";
    const std::string final_path = runtime + "/manifest.d/" + producer + ".json";
    if (!write_file(tmp_path, content)) {
        ::close(lock_fd);
        return -1;
    }
    if (::rename(tmp_path.c_str(), final_path.c_str()) != 0) {
        ::close(lock_fd);
        return -1;
    }
    return lock_fd;
}

struct CmdResult {
    int exit_code = -1;
    std::string out;
    std::string err;
};

struct Spawned {
    pid_t pid = -1;
    int out_fd = -1;
    int err_fd = -1;
};

Spawned spawn_cmd(const std::vector<std::string>& argv) {
    Spawned result;
    int out_pipe[2];
    int err_pipe[2];
    if (::pipe(out_pipe) != 0 || ::pipe(err_pipe) != 0) {
        return result;
    }
    const pid_t pid = ::fork();
    if (pid < 0) {
        ::close(out_pipe[0]);
        ::close(out_pipe[1]);
        ::close(err_pipe[0]);
        ::close(err_pipe[1]);
        return result;
    }
    if (pid == 0) {
        ::dup2(out_pipe[1], STDOUT_FILENO);
        ::dup2(err_pipe[1], STDERR_FILENO);
        ::close(out_pipe[0]);
        ::close(out_pipe[1]);
        ::close(err_pipe[0]);
        ::close(err_pipe[1]);
        std::vector<char*> raw;
        raw.reserve(argv.size() + 1u);
        for (const std::string& arg : argv) {
            raw.push_back(const_cast<char*>(arg.c_str()));
        }
        raw.push_back(nullptr);
        ::execvp(raw[0], raw.data());
        std::fprintf(stderr, "exec failed: %s\n", raw[0]);
        ::_exit(127);
    }
    ::close(out_pipe[1]);
    ::close(err_pipe[1]);
    result.pid = pid;
    result.out_fd = out_pipe[0];
    result.err_fd = err_pipe[0];
    return result;
}

CmdResult finish_cmd(Spawned& spawned) {
    CmdResult result;
    struct pollfd fds[2];
    fds[0].fd = spawned.out_fd;
    fds[0].events = POLLIN;
    fds[1].fd = spawned.err_fd;
    fds[1].events = POLLIN;
    int open_count = 2;
    char buffer[4096];
    while (open_count > 0) {
        const int ready = ::poll(fds, 2u, 1000);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }
        if (ready == 0) {
            continue;
        }
        for (int i = 0; i < 2; ++i) {
            if (fds[i].fd < 0 || (fds[i].revents & (POLLIN | POLLHUP)) == 0) {
                continue;
            }
            const ssize_t got = ::read(fds[i].fd, buffer, sizeof(buffer));
            if (got > 0) {
                if (i == 0) {
                    result.out.append(buffer, static_cast<size_t>(got));
                } else {
                    result.err.append(buffer, static_cast<size_t>(got));
                }
            } else if (got == 0) {
                ::close(fds[i].fd);
                fds[i].fd = -1;
                --open_count;
            }
        }
    }
    if (spawned.out_fd >= 0 && fds[0].fd >= 0) {
        ::close(spawned.out_fd);
    }
    if (spawned.err_fd >= 0 && fds[1].fd >= 0) {
        ::close(spawned.err_fd);
    }
    int status = 0;
    while (::waitpid(spawned.pid, &status, 0) < 0) {
        if (errno != EINTR) {
            break;
        }
    }
    if (WIFEXITED(status)) {
        result.exit_code = WEXITSTATUS(status);
    } else if (WIFSIGNALED(status)) {
        result.exit_code = 128 + WTERMSIG(status);
    }
    return result;
}

CmdResult run_cmd(const std::vector<std::string>& argv) {
    Spawned spawned = spawn_cmd(argv);
    if (spawned.pid < 0) {
        CmdResult failed;
        failed.exit_code = -1;
        return failed;
    }
    return finish_cmd(spawned);
}

uint64_t extract_number(const std::string& text, const std::string& key, bool& found) {
    found = false;
    const std::string needle = "\"" + key + "\":";
    const size_t pos = text.find(needle);
    if (pos == std::string::npos) {
        return 0u;
    }
    size_t start = pos + needle.size();
    while (start < text.size() && (text[start] == ' ' || text[start] == '\t')) {
        ++start;
    }
    char* end = nullptr;
    const unsigned long long value = std::strtoull(text.c_str() + start, &end, 10);
    if (end == text.c_str() + start) {
        return 0u;
    }
    found = true;
    return static_cast<uint64_t>(value);
}

bool extract_bool(const std::string& text, const std::string& key) {
    return text.find("\"" + key + "\":true") != std::string::npos;
}

bool extract_double_field(const std::string& text, const std::string& key, double& out) {
    const std::string needle = "\"" + key + "\":";
    const size_t pos = text.find(needle);
    if (pos == std::string::npos) {
        return false;
    }
    const char* start = text.c_str() + pos + needle.size();
    char* end = nullptr;
    const double value = std::strtod(start, &end);
    if (end == start) {
        return false;
    }
    out = value;
    return true;
}

std::string trim_ws(const std::string& text) {
    size_t begin = 0u;
    size_t end = text.size();
    while (begin < end &&
           (text[begin] == ' ' || text[begin] == '\n' || text[begin] == '\r' || text[begin] == '\t')) {
        ++begin;
    }
    while (end > begin && (text[end - 1u] == ' ' || text[end - 1u] == '\n' || text[end - 1u] == '\r' ||
                           text[end - 1u] == '\t')) {
        --end;
    }
    return text.substr(begin, end - begin);
}

uint32_t read_u32_at(const std::string& bytes, size_t offset) {
    const uint8_t* src = reinterpret_cast<const uint8_t*>(bytes.data() + offset);
    return static_cast<uint32_t>(src[0]) | (static_cast<uint32_t>(src[1]) << 8) |
           (static_cast<uint32_t>(src[2]) << 16) | (static_cast<uint32_t>(src[3]) << 24);
}

uint64_t read_u64_at(const std::string& bytes, size_t offset) {
    uint64_t value = 0u;
    const uint8_t* src = reinterpret_cast<const uint8_t*>(bytes.data() + offset);
    for (uint32_t i = 0u; i < 8u; ++i) {
        value |= (static_cast<uint64_t>(src[i]) << (i * 8u));
    }
    return value;
}

std::vector<std::string> list_files_with_suffix(const std::string& dir_path, const std::string& suffix) {
    std::vector<std::string> files;
    DIR* dir = ::opendir(dir_path.c_str());
    if (dir == nullptr) {
        return files;
    }
    struct dirent* entry = nullptr;
    while ((entry = ::readdir(dir)) != nullptr) {
        const std::string name(entry->d_name);
        if (name.size() >= suffix.size() &&
            name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0) {
            files.push_back(dir_path + "/" + name);
        }
    }
    ::closedir(dir);
    return files;
}

/* 独立参考 CDR1 写入器（用于精确字节比对） */
struct RefWriter {
    std::vector<uint8_t> buf;

    void begin() { buf = {0x00u, 0x01u, 0x00u, 0x00u}; }
    void align_to(size_t alignment) {
        const size_t rel = buf.size() - 4u;
        const size_t pad = (alignment - (rel % alignment)) % alignment;
        buf.insert(buf.end(), pad, 0u);
    }
    void u8(uint8_t value) { buf.push_back(value); }
    void u32(uint32_t value) {
        align_to(4u);
        buf.push_back(static_cast<uint8_t>(value & 0xFFu));
        buf.push_back(static_cast<uint8_t>((value >> 8) & 0xFFu));
        buf.push_back(static_cast<uint8_t>((value >> 16) & 0xFFu));
        buf.push_back(static_cast<uint8_t>((value >> 24) & 0xFFu));
    }
    void i32(int32_t value) {
        uint32_t bits = 0u;
        std::memcpy(&bits, &value, sizeof(bits));
        u32(bits);
    }
    void u64(uint64_t value) {
        align_to(8u);
        for (uint32_t i = 0u; i < 8u; ++i) {
            buf.push_back(static_cast<uint8_t>((value >> (i * 8u)) & 0xFFu));
        }
    }
    void f64(double value) {
        uint64_t bits = 0u;
        std::memcpy(&bits, &value, sizeof(bits));
        u64(bits);
    }
    void str(const std::string& text) {
        align_to(4u);
        u32(static_cast<uint32_t>(text.size() + 1u));
        buf.insert(buf.end(), text.begin(), text.end());
        buf.push_back(0u);
    }
};

void test_cdr1() {
    cord_joint_state_t joints[2];
    std::memset(joints, 0, sizeof(joints));
    joints[0].joint_id = 3u;
    joints[0].q = 0.5;
    joints[0].dq = -0.25;
    joints[0].tau = 1.5;
    joints[1].joint_id = 7u;
    joints[1].q = -1.0;
    joints[1].dq = 0.125;
    joints[1].tau = -2.25;

    RefWriter ref;
    ref.begin();
    ref.i32(12);
    ref.u32(345u);
    ref.str("base_link");
    ref.u32(2u);
    ref.str("joint_3");
    ref.str("joint_7");
    ref.u32(2u);
    ref.f64(0.5);
    ref.f64(-1.0);
    ref.u32(2u);
    ref.f64(-0.25);
    ref.f64(0.125);
    ref.u32(2u);
    ref.f64(1.5);
    ref.f64(-2.25);

    std::vector<uint8_t> encoded(4096u);
    size_t written = 0u;
    const int32_t rc = cord_cdr1_encode_joint_state(encoded.data(), encoded.size(), &written, 12, 345u,
                                                    "base_link", joints, 2u);
    check(rc == CORD_OK, "cdr1 joint_state encode rc");
    check(written == ref.buf.size(), "cdr1 joint_state length",
          "got " + std::to_string(written) + " expected " + std::to_string(ref.buf.size()));
    check(cord_cdr1_header_valid(encoded.data(), written) == 1, "cdr1 header valid");
    check(
        std::memcmp(encoded.data(), ref.buf.data(), written < ref.buf.size() ? written : ref.buf.size()) == 0,
        "cdr1 joint_state exact bytes");

    cord_imu_t imu;
    std::memset(&imu, 0, sizeof(imu));
    imu.quat[0] = 1.0;
    imu.quat[1] = 0.0;
    imu.quat[2] = 0.0;
    imu.quat[3] = 0.0;
    imu.gyro[0] = 0.1;
    imu.gyro[1] = 0.2;
    imu.gyro[2] = 0.3;
    imu.accel[0] = 0.0;
    imu.accel[1] = 0.0;
    imu.accel[2] = 9.81;

    RefWriter ref_imu;
    ref_imu.begin();
    ref_imu.i32(99);
    ref_imu.u32(1u);
    ref_imu.str("imu_link");
    ref_imu.f64(0.0);
    ref_imu.f64(0.0);
    ref_imu.f64(0.0);
    ref_imu.f64(1.0);
    for (int i = 0; i < 9; ++i) {
        ref_imu.f64(0.0);
    }
    ref_imu.f64(0.1);
    ref_imu.f64(0.2);
    ref_imu.f64(0.3);
    for (int i = 0; i < 9; ++i) {
        ref_imu.f64(0.0);
    }
    ref_imu.f64(0.0);
    ref_imu.f64(0.0);
    ref_imu.f64(9.81);
    for (int i = 0; i < 9; ++i) {
        ref_imu.f64(0.0);
    }
    std::vector<uint8_t> encoded_imu(4096u, 0xAAu);
    size_t written_imu = 0u;
    const int32_t rc_imu =
        cord_cdr1_encode_imu(encoded_imu.data(), encoded_imu.size(), &written_imu, 99, 1u, "imu_link", &imu);
    check(rc_imu == CORD_OK, "cdr1 imu encode rc");
    check(written_imu == ref_imu.buf.size(), "cdr1 imu length");
    check(written_imu == 324u, "cdr1 imu expected 324 bytes");
    check(std::memcmp(encoded_imu.data(), ref_imu.buf.data(),
                      written_imu < ref_imu.buf.size() ? written_imu : ref_imu.buf.size()) == 0,
          "cdr1 imu exact bytes");
    check(encoded_imu[25] == 0u && encoded_imu[26] == 0u && encoded_imu[27] == 0u, "cdr1 imu padding zeroed");
    auto read_f64_at = [&](size_t offset) -> double {
        double value = 0.0;
        std::memcpy(&value, encoded_imu.data() + offset, sizeof(value));
        return value;
    };
    check(read_f64_at(132u) == 0.1 && read_f64_at(140u) == 0.2 && read_f64_at(148u) == 0.3,
          "cdr1 imu angular_velocity at interleaved offsets");
    check(read_f64_at(228u) == 0.0 && read_f64_at(236u) == 0.0 && read_f64_at(244u) == 9.81,
          "cdr1 imu linear_acceleration at interleaved offsets");
    check(
        (encoded_imu[4] == 99u) && (encoded_imu[5] == 0u) && (encoded_imu[6] == 0u) && (encoded_imu[7] == 0u),
        "cdr1 imu header sec aligned at 4");

    /* 未清零栈/复用缓冲必须产出确定字节（对齐填充清零） */
    std::vector<uint8_t> dirty_imu(4096u, 0xAAu);
    std::vector<uint8_t> clean_imu(4096u, 0x00u);
    size_t dirty_len = 0u;
    size_t clean_len = 0u;
    check(cord_cdr1_encode_imu(dirty_imu.data(), dirty_imu.size(), &dirty_len, 99, 1u, "imu_link", &imu) ==
              CORD_OK,
          "cdr1 dirty imu encode rc");
    check(cord_cdr1_encode_imu(clean_imu.data(), clean_imu.size(), &clean_len, 99, 1u, "imu_link", &imu) ==
              CORD_OK,
          "cdr1 clean imu encode rc");
    check(dirty_len == clean_len && dirty_len == written_imu, "cdr1 dirty/clean imu length deterministic");
    check(std::memcmp(dirty_imu.data(), clean_imu.data(), dirty_len) == 0,
          "cdr1 dirty/clean imu bytes deterministic");

    /* RawImage 包含 step 字段（encoding 之后） */
    const uint8_t image_data[2] = {0xAAu, 0xBBu};
    RefWriter ref_image;
    ref_image.begin();
    ref_image.i32(7);
    ref_image.u32(1234u);
    ref_image.str("camera");
    ref_image.u32(640u);
    ref_image.u32(480u);
    ref_image.str("rgb8");
    ref_image.u32(1920u);
    ref_image.u32(2u);
    ref_image.buf.insert(ref_image.buf.end(), image_data, image_data + 2);
    std::vector<uint8_t> encoded_image(2048u, 0xAAu);
    size_t written_image = 0u;
    const int32_t rc_image =
        cord_cdr1_encode_raw_image(encoded_image.data(), encoded_image.size(), &written_image, 7, 1234u,
                                   "camera", 640u, 480u, "rgb8", 1920u, image_data, 2u);
    check(rc_image == CORD_OK, "cdr1 raw_image encode rc");
    check(written_image == ref_image.buf.size(), "cdr1 raw_image length");
    check(std::memcmp(encoded_image.data(), ref_image.buf.data(),
                      written_image < ref_image.buf.size() ? written_image : ref_image.buf.size()) == 0,
          "cdr1 raw_image exact bytes with step");

    /* RawBytes：CDR1 封装头 + uint32 size + data */
    const uint8_t raw_data[5] = {1u, 2u, 3u, 4u, 5u};
    std::vector<uint8_t> encoded_raw(64u, 0xAAu);
    size_t written_raw = 0u;
    const int32_t rc_raw =
        cord_cdr1_encode_raw_bytes(raw_data, 5u, encoded_raw.data(), encoded_raw.size(), &written_raw);
    const uint8_t expected_raw[13] = {0x00u, 0x01u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u,
                                      0x00u, 1u,    2u,    3u,    4u,    5u};
    check(rc_raw == CORD_OK, "cdr1 raw_bytes encode rc");
    check(written_raw == sizeof(expected_raw), "cdr1 raw_bytes length");
    check(std::memcmp(encoded_raw.data(), expected_raw, sizeof(expected_raw)) == 0,
          "cdr1 raw_bytes exact bytes");
    pass("cdr1 exact bytes");
}

void test_mcap_roundtrip(const std::string& base) {
    const std::string path = base + "/roundtrip.mcap";
    cord::tools::McapWriter writer;
    std::string error;
    check(writer.open(path, true, error), "mcap open", error);
    check(writer.add_schema(1u, "test_msgs/msg/Thing", "ros2msg", "uint32 id\n", error), "mcap add schema",
          error);
    const std::map<std::string, std::string> metadata = {{"src", "unit"}};
    check(writer.add_channel(1u, 1u, "cord/test/thing", "cdr", metadata, error), "mcap add channel", error);
    for (uint32_t i = 0u; i < 3u; ++i) {
        const std::string payload = "payload-" + std::to_string(i);
        check(writer.write_message(1u, i + 1u, 1000u + i, 2000u + i, payload.data(), payload.size(), error),
              "mcap write message", error);
    }
    const std::string attachment = "attachment-content";
    check(writer.add_attachment(123u, 456u, "note.txt", "text/plain", attachment.data(), attachment.size(),
                                error),
          "mcap add attachment", error);
    check(writer.finish(error), "mcap finish", error);

    const std::string bytes = read_file(path);
    check(bytes.size() >= 16u, "mcap file size");
    check(static_cast<unsigned char>(bytes[0]) == 0x89u && bytes[1] == 'M' && bytes[2] == 'C' &&
              bytes[3] == 'A' && bytes[4] == 'P' && bytes[5] == '0' && bytes[6] == '\r' && bytes[7] == '\n',
          "mcap leading magic");
    check(bytes.compare(bytes.size() - 8u, 8u, std::string("\x89MCAP0\r\n", 8u)) == 0, "mcap trailing magic");

    cord::tools::McapFileData data;
    check(cord::tools::read_mcap_file(path, data, error), "mcap read", error);
    check(data.schemas.size() == 1u && data.schemas[0].name == "test_msgs/msg/Thing" &&
              data.schemas[0].encoding == "ros2msg" && data.schemas[0].data == "uint32 id\n",
          "mcap schema roundtrip");
    check(data.channels.size() == 1u && data.channels[0].topic == "cord/test/thing" &&
              data.channels[0].message_encoding == "cdr" && data.channels[0].metadata.count("src") == 1u,
          "mcap channel roundtrip");
    check(data.messages.size() == 3u, "mcap messages count");
    for (size_t i = 0u; i < data.messages.size() && i < 3u; ++i) {
        const std::string expected = "payload-" + std::to_string(i);
        check(data.messages[i].sequence == static_cast<uint32_t>(i + 1u), "mcap message seq");
        check(data.messages[i].log_time == 1000u + i, "mcap message log_time");
        check(std::string(reinterpret_cast<const char*>(data.messages[i].data.data()),
                          data.messages[i].data.size()) == expected,
              "mcap message data");
    }
    check(data.attachments.size() == 1u && data.attachments[0].name == "note.txt" &&
              data.attachments[0].media_type == "text/plain" &&
              std::string(reinterpret_cast<const char*>(data.attachments[0].data.data()),
                          data.attachments[0].data.size()) == attachment,
          "mcap attachment roundtrip");
    check(data.has_statistics && data.statistics.message_count == 3u && data.statistics.schema_count == 1u &&
              data.statistics.channel_count == 1u && data.statistics.attachment_count == 1u &&
              data.statistics.chunk_count >= 1u,
          "mcap statistics");
    check(data.has_footer && data.summary_start > 0u && data.summary_offset_start > data.summary_start &&
              data.summary_offset_count >= 1u,
          "mcap footer/summary offsets");

    /* 独立按 MCAP v0 规范校验 Footer summary_crc 覆盖 [summary_start, footer_crc_offset) */
    const size_t body_end = bytes.size() - 8u;
    size_t scan_pos = 8u;
    size_t footer_off = std::string::npos;
    size_t att_off = std::string::npos;
    bool scan_ok = true;
    while (scan_pos + 9u <= body_end) {
        const uint8_t opcode = static_cast<uint8_t>(bytes[scan_pos]);
        const uint64_t rec_len = read_u64_at(bytes, scan_pos + 1u);
        if (rec_len > static_cast<uint64_t>(body_end - scan_pos - 9u)) {
            scan_ok = false;
            break;
        }
        if (opcode == 0x02u) {
            footer_off = scan_pos;
        } else if (opcode == 0x09u) {
            att_off = scan_pos;
        }
        scan_pos += 9u + static_cast<size_t>(rec_len);
    }
    check(scan_ok && scan_pos == body_end, "mcap raw record scan exact end");
    check(footer_off != std::string::npos, "mcap raw footer found");
    if (footer_off != std::string::npos) {
        const uint64_t raw_summary_start = read_u64_at(bytes, footer_off + 9u);
        const uint64_t raw_summary_offset_start = read_u64_at(bytes, footer_off + 9u + 8u);
        const uint32_t declared_crc = read_u32_at(bytes, footer_off + 9u + 16u);
        const size_t crc_end = footer_off + 9u + 16u;
        check(
            raw_summary_start == data.summary_start && raw_summary_offset_start == data.summary_offset_start,
            "mcap footer offsets match parsed");
        check(raw_summary_start <= crc_end, "mcap footer crc range valid");
        const uint32_t computed_crc =
            cord::tools::crc32_ieee(bytes.data() + static_cast<size_t>(raw_summary_start),
                                    crc_end - static_cast<size_t>(raw_summary_start));
        check(declared_crc != 0u && declared_crc == computed_crc,
              "mcap footer summary_crc covers [summary_start, footer_crc_offset)");
    }

    /* Attachment CRC 独立覆盖除末尾 4B crc 外的整个记录体 */
    check(att_off != std::string::npos, "mcap raw attachment found");
    if (att_off != std::string::npos) {
        const uint64_t att_len = read_u64_at(bytes, att_off + 1u);
        check(att_len > 4u, "mcap attachment record length");
        if (att_len > 4u) {
            const size_t att_payload = att_off + 9u;
            const size_t att_crc_off = att_payload + static_cast<size_t>(att_len) - 4u;
            const uint32_t stored_crc = read_u32_at(bytes, att_crc_off);
            const uint32_t computed_att_crc =
                cord::tools::crc32_ieee(bytes.data() + att_payload, static_cast<size_t>(att_len) - 4u);
            check(stored_crc != 0u && stored_crc == computed_att_crc,
                  "mcap attachment crc covers log_time..data");
            const uint64_t log_time = read_u64_at(bytes, att_payload);
            check(log_time == 123u, "mcap attachment crc coverage includes log_time field");
        }
    }

    /* SummaryOffset 分组不重叠、范围在 [summary_start, summary_offset_start)，且指向正确 opcode */
    bool has_schema_group = false;
    bool has_channel_group = false;
    bool has_chunk_index_group = false;
    bool has_attachment_index_group = false;
    bool has_stats_group = false;
    for (size_t i = 0u; i < data.summary_offsets.size(); ++i) {
        const cord::tools::McapSummaryOffset& entry = data.summary_offsets[i];
        check(entry.group_length > 0u, "summary offset group non-empty");
        check(entry.group_start >= data.summary_start &&
                  entry.group_start + entry.group_length <= data.summary_offset_start,
              "summary offset group within summary range");
        if (entry.group_length > 0u && entry.group_start < bytes.size()) {
            check(static_cast<uint8_t>(bytes[static_cast<size_t>(entry.group_start)]) == entry.group_opcode,
                  "summary offset points at matching opcode");
        }
        if (entry.group_opcode == 0x03u) {
            has_schema_group = true;
        } else if (entry.group_opcode == 0x04u) {
            has_channel_group = true;
        } else if (entry.group_opcode == 0x08u) {
            has_chunk_index_group = true;
        } else if (entry.group_opcode == 0x0Au) {
            has_attachment_index_group = true;
        } else if (entry.group_opcode == 0x0Bu) {
            has_stats_group = true;
        }
        for (size_t j = i + 1u; j < data.summary_offsets.size(); ++j) {
            const cord::tools::McapSummaryOffset& other = data.summary_offsets[j];
            const bool overlap = entry.group_start < other.group_start + other.group_length &&
                                 other.group_start < entry.group_start + entry.group_length;
            check(!overlap, "summary offset groups do not overlap");
        }
    }
    check(has_schema_group && has_channel_group && has_chunk_index_group && has_attachment_index_group &&
              has_stats_group,
          "summary offset covers schema/channel/chunkindex/attachmentindex/statistics");

    /* ChunkIndex (0x08) 真实指向 Chunk 记录偏移与长度 */
    check(data.chunk_indexes.size() == 1u, "mcap chunk index count");
    if (!data.chunk_indexes.empty()) {
        const cord::tools::McapChunkIndex& idx = data.chunk_indexes[0];
        check(idx.chunk_start_offset < data.summary_start &&
                  static_cast<size_t>(idx.chunk_start_offset) + 9u <= bytes.size() &&
                  static_cast<uint8_t>(bytes[static_cast<size_t>(idx.chunk_start_offset)]) == 0x06u,
              "chunk index points to chunk record");
        const uint64_t chunk_payload_len =
            read_u64_at(bytes, static_cast<size_t>(idx.chunk_start_offset) + 1u);
        check(idx.chunk_length == 9u + chunk_payload_len, "chunk index length matches record");
        check(idx.message_start_time == 1000u && idx.message_end_time == 1002u, "chunk index time range");
        check(idx.compression.empty() && idx.compressed_size == idx.uncompressed_size &&
                  idx.message_index_length == 0u,
              "chunk index compression sizes");
    }

    /* AttachmentIndex (0x0A) 真实指向 Attachment 记录 */
    check(data.attachment_indexes.size() == 1u, "mcap attachment index count");
    if (!data.attachment_indexes.empty() && att_off != std::string::npos) {
        const cord::tools::McapAttachmentIndex& idx = data.attachment_indexes[0];
        const uint64_t att_len = read_u64_at(bytes, att_off + 1u);
        check(idx.offset == static_cast<uint64_t>(att_off), "attachment index offset points to attachment");
        check(idx.length == 9u + att_len, "attachment index length matches record");
        check(idx.log_time == 123u && idx.create_time == 456u && idx.data_size == attachment.size(),
              "attachment index metadata");
        check(idx.name == "note.txt" && idx.media_type == "text/plain", "attachment index strings");
    }
    check(data.statistics.chunk_count == 1u && data.statistics.message_count == 3u,
          "statistics chunk/message counts");
    check(data.data_end_crc != 0u, "data end crc is populated");

    /* 尾部 1..8B 残缺字节必须被拒绝 */
    for (size_t extra = 1u; extra <= 8u; ++extra) {
        const std::string bad =
            bytes.substr(0u, bytes.size() - 8u) + std::string(extra, 'Z') + bytes.substr(bytes.size() - 8u);
        const std::string bad_path = path + ".tail" + std::to_string(extra);
        check(write_file(bad_path, bad), "write truncated-tail mcap");
        cord::tools::McapFileData bad_data;
        std::string bad_error;
        check(!cord::tools::read_mcap_file(bad_path, bad_data, bad_error),
              "reject mcap with " + std::to_string(extra) + " trailing junk byte(s)");
    }
    /* finish_and_rename 在解锁前原子改名，不留 .part */
    const std::string rename_part = base + "/rename_part.mcap.part";
    const std::string rename_final = base + "/rename_final.mcap";
    {
        cord::tools::McapWriter rename_writer;
        std::string rename_error;
        check(rename_writer.open(rename_part, true, rename_error), "rename writer open", rename_error);
        cord::tools::McapWriter second_writer;
        std::string second_error;
        check(!second_writer.open(rename_part, true, second_error),
              "active .part lock rejects concurrent writer");
        check(rename_writer.finish_and_rename(rename_final, rename_error), "finish_and_rename ok",
              rename_error);
    }
    check(file_exists(rename_final) && !file_exists(rename_part),
          "finish_and_rename moves .part to final without leftover");
    pass("mcap roundtrip");
}

std::string manifest_json_with_origin(const char* producer, const char* origin) {
    return std::string("{\"schema_version\":\"1.0\",\"producer\":\"") + producer +
           "\",\"origin_node_id\":\"" + origin +
           "\",\"layout_hash\":\"0000000000000001\","
           "\"control_service\":\"cord/sys/control/rpc\","
           "\"domains\":[{\"name\":\"main\",\"domain_id\":0,\"domain_session_id\":777,"
           "\"global_session_id\":4242,\"state_revision\":3,"
           "\"control_service\":\"cord/sys/control/rpc\"},"
           "{\"name\":\"upper\",\"domain_id\":1,\"domain_session_id\":888,"
           "\"global_session_id\":4242,\"state_revision\":5,"
           "\"control_service\":\"cord/sys/control/rpc\"}],"
           "\"channels\":[{\"name\":\"cord/actuator/main/state\",\"domain\":\"main\","
           "\"kind\":\"snapshot_ring\",\"slot_type\":\"cord_joint_state_t\","
           "\"schema_hash\":12345,\"stride\":128,\"count\":1,\"ring_depth\":64}]}";
}

std::string manifest_json(const char* producer) {
    return manifest_json_with_origin(producer, "local");
}

void test_record_end_to_end(const std::string& base) {
    const std::string runtime = base + "/rt_record";
    const std::string out_dir = base + "/rec_out";
    set_runtime_dir(runtime);
    (void)mkdir_p(out_dir);

    cord_chan_t channel;
    std::memset(&channel, 0, sizeof(channel));
    cord_chan_opts_t opts = CORD_CHAN_OPTS_INIT;
    opts.struct_size = static_cast<uint32_t>(sizeof(opts));
    opts.flags = CORD_CHAN_F_HAS_FUTEX;
    opts.slot_stride_bytes = 128u;
    opts.slot_count = 1u;
    opts.ring_depth = 64u;
    int32_t rc = cord_chan_create(&channel, "cord/actuator/main/state", &opts);
    check(rc == CORD_OK, "record channel create", cord_err_str(rc));
    if (rc != CORD_OK) {
        return;
    }
    const int lock_fd = create_manifest_shard(runtime, "hal_main", manifest_json("hal_main"));
    check(lock_fd >= 0, "record manifest lock");

    Spawned proc = spawn_cmd({CORD_RECORD_BIN, "--mode", "raw", "--channels", "cord/actuator/main/state",
                              "--out-dir", out_dir, "--duration-ms", "700", "--ring-mb", "4", "--min-free-mb",
                              "1", "--min-free-inodes", "1"});
    check(proc.pid > 0, "spawn cord-record raw");
    sleep_ms(150u);
    bool write_ok = true;
    for (uint32_t i = 0u; i < 100u; ++i) {
        cord_joint_state_t state;
        std::memset(&state, 0, sizeof(state));
        state.stamp_mono_ns = cord_now_mono_ns();
        state.joint_id = 0u;
        state.q = static_cast<double>(i) * 0.01;
        state.dq = 0.1;
        state.tau = 0.2;
        state.update_seq = i + 1u;
        const int32_t wrc = cord_chan_write(&channel, &state, static_cast<uint32_t>(sizeof(state)), nullptr);
        if (wrc != CORD_OK) {
            write_ok = false;
            break;
        }
        sleep_ms(3u);
    }
    check(write_ok, "record produce 100 frames");
    const CmdResult rec = finish_cmd(proc);
    check(rec.exit_code == 0, "cord-record exit 0",
          "exit=" + std::to_string(rec.exit_code) + " err=" + rec.err);
    bool found = false;
    const uint64_t shm_missed = extract_number(rec.out, "shm_missed", found);
    check(found && shm_missed == 0u, "cord-record shm_missed == 0", rec.out);
    const uint64_t disk_dropped = extract_number(rec.out, "disk_dropped", found);
    check(found && disk_dropped == 0u, "cord-record disk_dropped == 0", rec.out);
    const uint64_t messages_written = extract_number(rec.out, "messages_written", found);
    check(found && messages_written == 100u, "cord-record messages_written == 100", rec.out);
    const uint64_t files_written = extract_number(rec.out, "files_written", found);
    check(found && files_written >= 1u, "cord-record files_written >= 1", rec.out);

    std::vector<std::string> mcap_files = list_files_with_suffix(out_dir, ".mcap");
    check(mcap_files.size() == 1u, "raw shard count == 1");
    const std::vector<std::string> part_files = list_files_with_suffix(out_dir, ".part");
    check(part_files.empty(), "no leftover .part file");
    if (mcap_files.empty()) {
        cord_chan_close(&channel);
        if (lock_fd >= 0) {
            ::close(lock_fd);
        }
        return;
    }
    const std::string raw_path = mcap_files[0];
    cord::tools::McapFileData raw_data;
    std::string error;
    check(cord::tools::read_mcap_file(raw_path, raw_data, error), "raw mcap readable", error);
    check(raw_data.messages.size() == 100u, "raw mcap message count 100");
    bool manifest_attached = false;
    for (const cord::tools::McapAttachment& attachment : raw_data.attachments) {
        if (attachment.name == "manifest.hal_main.json") {
            const std::string text(reinterpret_cast<const char*>(attachment.data.data()),
                                   attachment.data.size());
            manifest_attached = text.find("hal_main") != std::string::npos;
        }
    }
    check(manifest_attached, "raw shard has manifest attachment");
    check(raw_data.channels.size() == 1u && raw_data.channels[0].message_encoding == "application/x-cord-pod",
          "raw channel message_encoding");
    check(raw_data.schemas.size() == 1u && raw_data.schemas[0].name == "cord_pod/JointState",
          "raw schema name");

    const std::string fox_path = base + "/fox.mcap";
    const CmdResult conv = run_cmd({CORD_RECORD_BIN, "convert", raw_path, "-o", fox_path});
    check(conv.exit_code == 0, "cord-record convert exit 0",
          "exit=" + std::to_string(conv.exit_code) + " err=" + conv.err);
    cord::tools::McapFileData fox_data;
    check(cord::tools::read_mcap_file(fox_path, fox_data, error), "fox mcap readable", error);
    bool has_joint_schema = false;
    uint16_t joint_schema_id = 0u;
    for (const cord::tools::McapSchema& schema : fox_data.schemas) {
        if (schema.name == "sensor_msgs/msg/JointState" && schema.encoding == "ros2msg") {
            has_joint_schema = true;
            joint_schema_id = schema.id;
        }
    }
    check(has_joint_schema, "fox mcap has sensor_msgs/msg/JointState schema");
    bool has_cdr_channel = false;
    uint16_t joint_channel_id = 0u;
    for (const cord::tools::McapChannel& ch : fox_data.channels) {
        if (ch.schema_id == joint_schema_id && ch.message_encoding == "cdr") {
            has_cdr_channel = true;
            joint_channel_id = ch.id;
        }
    }
    check(has_cdr_channel, "fox mcap channel uses cdr encoding");
    check(fox_data.messages.size() == 100u, "fox mcap message count 100");
    bool channel_ok = !fox_data.messages.empty();
    for (const cord::tools::McapMessage& message : fox_data.messages) {
        if (message.channel_id != joint_channel_id) {
            channel_ok = false;
            break;
        }
    }
    check(channel_ok, "fox mcap messages map to joint channel");

    cord_chan_close(&channel);
    if (lock_fd >= 0) {
        ::close(lock_fd);
    }
    pass("record end-to-end");
}

void test_disk_firewall(const std::string& base) {
    const std::string runtime = base + "/rt_disk";
    const std::string out_dir = base + "/disk_out";
    set_runtime_dir(runtime);
    (void)mkdir_p(out_dir);

    cord_chan_t channel;
    std::memset(&channel, 0, sizeof(channel));
    cord_chan_opts_t opts = CORD_CHAN_OPTS_INIT;
    opts.struct_size = static_cast<uint32_t>(sizeof(opts));
    opts.slot_stride_bytes = 128u;
    opts.slot_count = 1u;
    opts.ring_depth = 64u;
    const int32_t rc = cord_chan_create(&channel, "cord/actuator/main/state", &opts);
    check(rc == CORD_OK, "disk test channel create", cord_err_str(rc));
    if (rc != CORD_OK) {
        return;
    }
    const CmdResult res = run_cmd({CORD_RECORD_BIN, "--mode", "raw", "--channels", "cord/actuator/main/state",
                                   "--out-dir", out_dir, "--duration-ms", "2000", "--ring-mb", "4",
                                   "--min-free-mb", "999999999", "--min-free-inodes", "999999999"});
    check(res.exit_code == 0, "disk firewall exit 0", res.err);
    check(extract_bool(res.out, "stopped_by_space"), "disk firewall stopped_by_space", res.out);
    bool found = false;
    const uint64_t files_written = extract_number(res.out, "files_written", found);
    check(found && files_written >= 1u, "disk firewall wrote safe shard", res.out);
    const std::vector<std::string> mcap_files = list_files_with_suffix(out_dir, ".mcap");
    check(mcap_files.size() == 1u, "disk firewall shard count");
    const std::vector<std::string> part_files = list_files_with_suffix(out_dir, ".part");
    check(part_files.empty(), "disk firewall no leftover .part");
    if (!mcap_files.empty()) {
        cord::tools::McapFileData data;
        std::string error;
        check(cord::tools::read_mcap_file(mcap_files[0], data, error), "disk firewall mcap safe close",
              error);
        check(data.has_footer, "disk firewall mcap footer present");
    }
    cord_chan_close(&channel);
    pass("disk firewall");
}

struct MockState {
    std::mutex mutex;
    bool saw_estop = false;
    bool saw_run = false;
    uint32_t estop_slot = 99u;
    bool estop_target_zero = false;
    uint32_t estop_target_session = 0u;
    std::string last_request;
};

class MockServer final {
public:
    MockServer() = default;
    MockServer(const MockServer&) = delete;
    MockServer& operator=(const MockServer&) = delete;

    bool start(std::string& error) {
        cord_svc_opts_t opts = CORD_SVC_OPTS_INIT;
        opts.struct_size = static_cast<uint32_t>(sizeof(opts));
        opts.max_payload_bytes = 65536u;
        const int32_t rc = cord_svc_create(&server_, "cord/sys/control/rpc", &opts);
        if (rc != CORD_OK) {
            error = cord_err_str(rc);
            return false;
        }
        thread_ = std::thread(&MockServer::loop, this);
        return true;
    }

    void stop() {
        stop_.store(true, std::memory_order_release);
        if (thread_.joinable()) {
            thread_.join();
        }
        cord_svc_close(&server_);
    }

    MockState state;

private:
    void loop() {
        std::vector<char> request_buffer(65536u);
        while (!stop_.load(std::memory_order_acquire)) {
            cord_svc_token_t token = CORD_SVC_TOKEN_INIT;
            uint32_t request_bytes = 0u;
            const int32_t rc =
                cord_svc_poll_req(&server_, &token, request_buffer.data(),
                                  static_cast<uint32_t>(request_buffer.size()), &request_bytes, 50u);
            if (rc != CORD_OK) {
                continue;
            }
            const std::string request(request_buffer.data(), static_cast<size_t>(request_bytes));
            std::string op;
            std::string state_string;
            (void)cord::tools::parse_json_string_field(request, "op", op);
            (void)cord::tools::parse_json_string_field(request, "state", state_string);
            uint32_t target_session = 0u;
            (void)cord::tools::parse_json_u32_field(request, "target_hal_session_id", target_session);
            std::string response;
            {
                std::lock_guard<std::mutex> guard(state.mutex);
                state.last_request = request;
                if (state_string == "estop") {
                    state.saw_estop = true;
                    state.estop_slot = token.slot_idx;
                    state.estop_target_zero = (target_session == 0u);
                    state.estop_target_session = target_session;
                    response =
                        "{\"accepted\":true,\"reason_code\":\"ok\",\"current_revision\":3,"
                        "\"message\":\"ok\"}";
                } else if (state_string == "run") {
                    state.saw_run = true;
                    response =
                        "{\"accepted\":false,\"reason_code\":\"state_rejected\","
                        "\"current_revision\":3,\"message\":\"rejected\"}";
                } else {
                    response =
                        "{\"accepted\":true,\"reason_code\":\"ok\",\"current_revision\":3,"
                        "\"message\":\"ok\"}";
                }
            }
            (void)cord_svc_reply(&server_, &token, CORD_OK, response.data(),
                                 static_cast<uint32_t>(response.size()));
        }
    }

    cord_svc_t server_;
    std::thread thread_;
    std::atomic<bool> stop_{false};
};

void test_cordctl_end_to_end(const std::string& base) {
    const std::string runtime = base + "/rt_ctl";
    set_runtime_dir(runtime);
    (void)mkdir_p(runtime);

    cord_safety_t safety;
    std::memset(&safety, 0, sizeof(safety));
    cord_safety_opts_t sopts = CORD_SAFETY_OPTS_INIT;
    sopts.struct_size = static_cast<uint32_t>(sizeof(sopts));
    sopts.flags = CORD_SAFETY_F_WRITER_PROXY;
    sopts.active_domain_mask = 3u;
    sopts.global_critical_mask = 1u;
    int32_t rc = cord_safety_create(&safety, "cord/sys/safety/state", &sopts);
    check(rc == CORD_OK, "safety page create", cord_err_str(rc));
    if (rc != CORD_OK) {
        return;
    }
    cord_global_safety_t global_state = CORD_GLOBAL_SAFETY_INIT;
    global_state.struct_size = static_cast<uint32_t>(sizeof(global_state));
    global_state.global_session_id = 4242u;
    global_state.state_revision = 3u;
    rc = cord_safety_write_global(&safety, &global_state);
    check(rc == CORD_OK, "safety write global", cord_err_str(rc));
    cord_domain_safety_t domain_state = CORD_DOMAIN_SAFETY_INIT;
    domain_state.struct_size = static_cast<uint32_t>(sizeof(domain_state));
    domain_state.domain_session_id = 777u;
    domain_state.domain_fsm_state = CORD_FSM_DISABLED;
    domain_state.domain_flags = CORD_DOM_F_CMD_INHIBIT;
    domain_state.fault_scope = CORD_FAULT_SCOPE_GLOBAL;
    domain_state.domain_revision = 11u;
    rc = cord_safety_write_domain(&safety, 0u, &domain_state);
    check(rc == CORD_OK, "safety write domain", cord_err_str(rc));
    cord_domain_safety_t domain_state_upper = CORD_DOMAIN_SAFETY_INIT;
    domain_state_upper.struct_size = static_cast<uint32_t>(sizeof(domain_state_upper));
    domain_state_upper.domain_session_id = 888u;
    domain_state_upper.domain_fsm_state = CORD_FSM_HOLDING;
    domain_state_upper.domain_revision = 5u;
    rc = cord_safety_write_domain(&safety, 1u, &domain_state_upper);
    check(rc == CORD_OK, "safety write domain upper", cord_err_str(rc));

    MockServer server;
    std::string error;
    check(server.start(error), "mock control server start", error);

    const int lock_fd = create_manifest_shard(runtime, "hal_main", manifest_json("hal_main"));
    check(lock_fd >= 0, "cordctl manifest lock");
    (void)write_file(runtime + "/manifest.d/ghost.json", manifest_json("ghost_old"));

    const CmdResult manifest_show = run_cmd({CORDCTL_BIN, "--json", "manifest", "show"});
    check(manifest_show.exit_code == 0, "cordctl manifest show exit 0", manifest_show.err);
    const std::string manifest_trimmed = trim_ws(manifest_show.out);
    check(!manifest_trimmed.empty() && manifest_trimmed.front() == '{' && manifest_trimmed.back() == '}',
          "cordctl manifest show stdout pure json", manifest_show.out);
    check(manifest_trimmed.find("\"producer\":\"hal_main\"") != std::string::npos,
          "cordctl manifest show includes live shard", manifest_show.out);
    check(manifest_trimmed.find("ghost_old") == std::string::npos, "cordctl manifest show skips dead shard",
          manifest_show.out);
    check(manifest_trimmed.find("\"name\":\"cord/actuator/main/state\"") != std::string::npos,
          "cordctl manifest show includes channel", manifest_show.out);

    const CmdResult state_get = run_cmd({CORDCTL_BIN, "--json", "state", "get"});
    check(state_get.exit_code == 0, "cordctl state get exit 0", state_get.err);
    check(state_get.out.find("\"state_revision\":3") != std::string::npos, "cordctl state get revision",
          state_get.out);
    check(state_get.out.find("\"global_session_id\":4242") != std::string::npos,
          "cordctl state get global session", state_get.out);
    check(state_get.out.find("\"name\":\"main\"") != std::string::npos, "cordctl state get domain main",
          state_get.out);
    check(state_get.out.find("\"fsm\":\"DISABLED\"") != std::string::npos, "cordctl state get fsm",
          state_get.out);

    const CmdResult state_get_main = run_cmd({CORDCTL_BIN, "--json", "state", "get", "--domain", "main"});
    check(state_get_main.exit_code == 0, "cordctl state get --domain main exit 0", state_get_main.err);
    check(state_get_main.out.find("\"name\":\"main\"") != std::string::npos &&
              state_get_main.out.find("\"name\":\"upper\"") == std::string::npos,
          "cordctl state get --domain main filters domains", state_get_main.out);
    const CmdResult state_get_upper = run_cmd({CORDCTL_BIN, "--json", "state", "get", "--domain", "upper"});
    check(state_get_upper.exit_code == 0, "cordctl state get --domain upper exit 0", state_get_upper.err);
    check(state_get_upper.out.find("\"name\":\"upper\"") != std::string::npos &&
              state_get_upper.out.find("\"name\":\"main\"") == std::string::npos,
          "cordctl state get --domain upper filters domains", state_get_upper.out);
    const CmdResult state_get_missing =
        run_cmd({CORDCTL_BIN, "--json", "state", "get", "--domain", "no_such_domain"});
    check(state_get_missing.exit_code == 2 || state_get_missing.exit_code == 3,
          "cordctl state get unknown domain nonzero", "exit=" + std::to_string(state_get_missing.exit_code));

    const CmdResult sdo_hex = run_cmd({CORDCTL_BIN, "--json", "sdo", "read", "axis0", "0x6040", "0x00"});
    check(sdo_hex.exit_code == 0, "cordctl sdo hex index exit 0", sdo_hex.err);
    {
        std::lock_guard<std::mutex> guard(server.state.mutex);
        check(server.state.last_request.find("\"index\":24640") != std::string::npos &&
                  server.state.last_request.find("\"subindex\":0") != std::string::npos,
              "cordctl sdo parses hex index/subindex", server.state.last_request);
    }

    const CmdResult state_estop = run_cmd({CORDCTL_BIN, "--json", "state", "set", "estop"});
    check(state_estop.exit_code == 0, "cordctl state set estop exit 0",
          "exit=" + std::to_string(state_estop.exit_code) + " out=" + state_estop.out +
              " err=" + state_estop.err);
    check(state_estop.out.find("\"accepted\":true") != std::string::npos, "cordctl state set estop accepted",
          state_estop.out);
    check(state_estop.out.find("\"reason_code\":\"ok\"") != std::string::npos,
          "cordctl state set estop reason ok", state_estop.out);
    {
        std::lock_guard<std::mutex> guard(server.state.mutex);
        check(server.state.saw_estop, "mock server saw estop");
        check(server.state.estop_slot == 0u, "estop used emergency slot 0",
              "slot=" + std::to_string(server.state.estop_slot));
        check(server.state.estop_target_zero, "estop used target_hal_session_id 0");
    }

    const CmdResult state_run = run_cmd({CORDCTL_BIN, "--json", "state", "set", "run"});
    check(state_run.exit_code == 5, "cordctl state set run exit 5",
          "exit=" + std::to_string(state_run.exit_code));
    check(state_run.out.find("\"accepted\":false") != std::string::npos, "cordctl state set run rejected",
          state_run.out);
    check(state_run.out.find("\"reason_code\":\"state_rejected\"") != std::string::npos,
          "cordctl state set run reason", state_run.out);
    {
        std::lock_guard<std::mutex> guard(server.state.mutex);
        check(server.state.saw_run, "mock server saw run");
    }

    const CmdResult bad_args = run_cmd({CORDCTL_BIN, "--json", "state", "set", "bogus_state"});
    check(bad_args.exit_code == 2, "cordctl invalid arg exit 2",
          "exit=" + std::to_string(bad_args.exit_code));
    check(bad_args.out.find("\"exit_code\":2") != std::string::npos, "cordctl invalid arg json error",
          bad_args.out);

    server.stop();
    cord_safety_close(&safety);
    if (lock_fd >= 0) {
        ::close(lock_fd);
    }
    pass("cordctl end-to-end");
}

void test_convert_formats(const std::string& base) {
    const std::string raw_path = base + "/formats_raw.mcap";
    const std::string out_path = base + "/formats_fox.mcap";
    cord::tools::McapWriter writer;
    std::string error;
    check(writer.open(raw_path, false, error), "formats open raw", error);
    check(writer.add_schema(1u, "cord_pod/RawImage", "cord-pod", "{}", error), "formats add image schema",
          error);
    check(writer.add_schema(2u, "cord_pod/RawBytes", "cord-pod", "{}", error), "formats add raw schema",
          error);
    const std::map<std::string, std::string> no_meta;
    check(writer.add_channel(1u, 1u, "cord/sensor/cam_head/color", "application/x-cord-pod", no_meta, error),
          "formats add image channel", error);
    check(writer.add_channel(2u, 2u, "cord/app/test/raw", "application/x-cord-pod", no_meta, error),
          "formats add raw bytes channel", error);

    cord_blob_hdr_t hdr;
    std::memset(&hdr, 0, sizeof(hdr));
    hdr.width = 4u;
    hdr.height = 2u;
    hdr.stride_bytes = 12u;
    hdr.payload_bytes = 24u;
    std::vector<uint8_t> blob(sizeof(hdr) + 24u);
    std::memcpy(blob.data(), &hdr, sizeof(hdr));
    for (size_t i = 0u; i < 24u; ++i) {
        blob[sizeof(hdr) + i] = static_cast<uint8_t>(i + 1u);
    }
    check(writer.write_message(1u, 1u, 1000u, 1000u, blob.data(), blob.size(), error),
          "formats write image message", error);
    const uint8_t raw_bytes[5] = {1u, 2u, 3u, 4u, 5u};
    check(writer.write_message(2u, 1u, 1001u, 1001u, raw_bytes, sizeof(raw_bytes), error),
          "formats write raw message", error);
    check(writer.finish(error), "formats finish raw", error);

    const CmdResult conv = run_cmd({CORD_RECORD_BIN, "convert", raw_path, "-o", out_path, "--json"});
    check(conv.exit_code == 0, "formats convert exit 0", conv.err);
    cord::tools::McapFileData fox;
    check(cord::tools::read_mcap_file(out_path, fox, error), "formats read converted", error);
    bool has_image_schema = false;
    for (const cord::tools::McapSchema& schema : fox.schemas) {
        if (schema.name == "foxglove_msgs/msg/RawImage") {
            has_image_schema = schema.data.find("uint32 step\n") != std::string::npos;
        }
    }
    check(has_image_schema, "foxglove RawImage schema includes uint32 step");
    uint16_t raw_channel_id = 0u;
    uint16_t image_channel_id = 0u;
    for (const cord::tools::McapChannel& channel : fox.channels) {
        if (channel.topic == "cord/app/test/raw") {
            raw_channel_id = channel.id;
            check(channel.message_encoding == "cdr", "raw bytes channel uses cdr encoding");
        }
        if (channel.topic == "cord/sensor/cam_head/color") {
            image_channel_id = channel.id;
        }
    }
    check(raw_channel_id != 0u && image_channel_id != 0u, "converted channels present");
    bool raw_checked = false;
    bool image_checked = false;
    for (const cord::tools::McapMessage& message : fox.messages) {
        if (message.channel_id == raw_channel_id) {
            const std::string bytes(reinterpret_cast<const char*>(message.data.data()), message.data.size());
            check(message.data.size() == 13u && bytes[0] == 0x00 && bytes[1] == 0x01 && bytes[2] == 0x00 &&
                      bytes[3] == 0x00,
                  "raw bytes message has CDR1 header");
            check(read_u32_at(bytes, 4u) == 5u && static_cast<uint8_t>(bytes[8]) == 1u &&
                      static_cast<uint8_t>(bytes[12]) == 5u,
                  "raw bytes message has length prefix and payload");
            raw_checked = true;
        } else if (message.channel_id == image_channel_id) {
            const std::string bytes(reinterpret_cast<const char*>(message.data.data()), message.data.size());
            check(bytes.size() > 52u && read_u32_at(bytes, 44u) == 12u && read_u32_at(bytes, 48u) == 24u,
                  "raw image CDR payload carries step=12");
            image_checked = true;
        }
    }
    check(raw_checked && image_checked, "converted both message formats");
    pass("convert formats");
}

void test_cleanup_parts(const std::string& base) {
    const std::string runtime = base + "/rt_cleanup";
    const std::string out_dir = base + "/cleanup_out";
    set_runtime_dir(runtime);
    (void)mkdir_p(runtime);
    (void)mkdir_p(out_dir);

    cord_chan_t channel;
    std::memset(&channel, 0, sizeof(channel));
    cord_chan_opts_t opts = CORD_CHAN_OPTS_INIT;
    opts.struct_size = static_cast<uint32_t>(sizeof(opts));
    opts.slot_stride_bytes = 128u;
    opts.slot_count = 1u;
    opts.ring_depth = 64u;
    int32_t rc = cord_chan_create(&channel, "cord/actuator/main/state", &opts);
    check(rc == CORD_OK, "cleanup channel create", cord_err_str(rc));
    if (rc != CORD_OK) {
        return;
    }

    const std::string blocked_dir = out_dir + "/aaa_blocked.mcap";
    check(::mkdir(blocked_dir.c_str(), 0755) == 0, "create undeletable directory candidate");
    const std::string keep_path = out_dir + "/cord_raw_keep.mcap";
    check(write_file(keep_path, "keep"), "write keep file");
    check(write_file(keep_path + ".keep", ""), "write keep marker");
    const std::string stale_part = out_dir + "/cord_raw_stale_.mcap.part";
    check(write_file(stale_part, "stale"), "write stale part");
    const std::string active_part = out_dir + "/cord_raw_active_.mcap.part";
    check(write_file(active_part, "active"), "write active part");
    const int active_fd = ::open(active_part.c_str(), O_RDWR | O_CLOEXEC);
    check(active_fd >= 0, "open active part");
    bool active_locked = false;
    if (active_fd >= 0) {
        struct flock lock;
        std::memset(&lock, 0, sizeof(lock));
        lock.l_type = F_WRLCK;
        lock.l_whence = SEEK_SET;
        lock.l_start = 0;
        lock.l_len = 0;
        active_locked = (::fcntl(active_fd, F_OFD_SETLK, &lock) == 0);
    }
    check(active_locked, "lock active part with F_OFD_SETLK");
    set_mtime_sec(blocked_dir, 1000);
    set_mtime_sec(keep_path, 1100);
    set_mtime_sec(stale_part, 1200);
    set_mtime_sec(active_part, 1300);

    const CmdResult res = run_cmd({CORD_RECORD_BIN, "--mode", "raw", "--channels", "cord/actuator/main/state",
                                   "--out-dir", out_dir, "--duration-ms", "400", "--ring-mb", "1",
                                   "--min-free-mb", "1", "--min-free-inodes", "1", "--max-files", "1"});
    check(res.exit_code == 0, "cleanup recorder exit 0", res.err);
    check(!file_exists(stale_part), "stale .mcap.part cleaned");
    check(file_exists(blocked_dir), "undeletable first candidate kept");
    check(file_exists(keep_path), "kept .mcap with .keep marker retained");
    check(file_exists(active_part), "active locked .mcap.part not deleted");
    std::vector<std::string> finals = list_files_with_suffix(out_dir, ".mcap");
    check(finals.size() >= 2u, "new shard final file present plus kept",
          "count=" + std::to_string(finals.size()));
    if (active_fd >= 0) {
        ::close(active_fd);
    }
    cord_chan_close(&channel);
    pass("cleanup parts");
}

void test_signal_window(const std::string& base) {
    const std::string runtime = base + "/rt_signal";
    const std::string out_dir = base + "/signal_out";
    set_runtime_dir(runtime);
    (void)mkdir_p(runtime);
    (void)mkdir_p(out_dir);

    cord_chan_t channel;
    std::memset(&channel, 0, sizeof(channel));
    cord_chan_opts_t opts = CORD_CHAN_OPTS_INIT;
    opts.struct_size = static_cast<uint32_t>(sizeof(opts));
    opts.slot_stride_bytes = 128u;
    opts.slot_count = 1u;
    opts.ring_depth = 64u;
    int32_t rc = cord_chan_create(&channel, "cord/actuator/main/state", &opts);
    check(rc == CORD_OK, "signal channel create", cord_err_str(rc));
    if (rc != CORD_OK) {
        return;
    }
    cord::tools::RecordOptions options;
    options.mode = cord::tools::RecordMode::Raw;
    options.channels = {"cord/actuator/main/state"};
    options.out_dir = out_dir;
    options.duration_ms = 1000u;
    options.ring_mb = 1u;
    options.min_free_mb = 1u;
    options.min_free_inodes = 1u;
    options.max_files = 8u;

    cord::tools::request_record_stop();
    {
        cord::tools::Recorder recorder(options);
        cord::tools::RecordStats stats;
        std::string error;
        const bool ok = recorder.run(stats, error);
        check(ok, "pre-stop recorder run ok", error);
        check(stats.interrupted, "stop requested before run is not swallowed");
        check(stats.files_written >= 1u, "pre-stop recorder still finalizes shard");
    }
    cord::tools::reset_record_stop();
    {
        cord::tools::RecordOptions short_options = options;
        short_options.duration_ms = 50u;
        cord::tools::Recorder recorder(short_options);
        cord::tools::RecordStats stats;
        std::string error;
        const bool ok = recorder.run(stats, error);
        check(ok, "post-reset recorder run ok", error);
        check(!stats.interrupted, "reset_record_stop allows clean run");
        check(stats.files_written >= 1u, "post-reset recorder finalizes shard");
    }
    cord_chan_close(&channel);
    pass("signal window");
}

void test_malformed_and_mapping(const std::string& base) {
    check(cord::tools::cord_error_to_exit(CORD_ERR_SCHEMA_MISMATCH) == 6, "map schema mismatch to 6");
    check(cord::tools::cord_error_to_exit(CORD_ERR_LAYOUT_MISMATCH) == 6, "map layout mismatch to 6");
    check(cord::tools::cord_error_to_exit(CORD_ERR_ABI_MISMATCH) == 6, "map abi mismatch to 6");
    check(cord::tools::cord_error_to_exit(CORD_ERR_PERM) == 8, "map perm to 8");
    check(cord::tools::cord_error_to_exit(CORD_ERR_CORRUPT) == 7, "map corrupt to 7");
    check(cord::tools::cord_error_to_exit(CORD_ERR_INVAL) == 2, "map inval to 2");
    check(cord::tools::reason_code_to_exit("schema_mismatch", false) == 6, "reason schema mismatch to 6");
    check(cord::tools::reason_code_to_exit("PERM", false) == 8, "reason PERM to 8");
    check(cord::tools::reason_code_to_exit("CORRUPT", false) == 7, "reason CORRUPT to 7");
    check(cord::tools::reason_code_to_exit("INVAL", false) == 2, "reason INVAL to 2");

    uint32_t value = 0u;
    check(cord::tools::parse_json_u32_field("{\"v\":4294967295}", "v", value) && value == 4294967295u,
          "parse_json_u32_field accepts uint32 max");
    check(!cord::tools::parse_json_u32_field("{\"v\":4294967296}", "v", value),
          "parse_json_u32_field rejects > UINT32_MAX");
    check(!cord::tools::parse_json_u32_field("{\"v\":12x}", "v", value),
          "parse_json_u32_field rejects bad delimiter");
    std::string deep = "{\"deep\":";
    deep.append(70u, '[');
    deep += "0";
    deep.append(70u, ']');
    deep += ",\"target\":\"ok\"}";
    std::string parsed;
    check(!cord::tools::parse_json_string_field(deep, "target", parsed), "rpc parser rejects depth > 64");
    check(cord::tools::parse_json_string_field("{\"target\":\"ok\"}", "target", parsed) && parsed == "ok",
          "rpc parser accepts shallow json");

    const std::string runtime = base + "/rt_manifest";
    const std::string rtdir = runtime;
    (void)mkdir_p(rtdir);
    const std::string strict_content =
        "{\"producer\":\"strict\",\"note\":\"\\\"producer\\\":\\\"evil\\\"\","
        "\"domains\":[{\"name\":\"d\",\"domain_id\":-1,\"domain_session_id\":\"-5\","
        "\"state_revision\":3}]}";
    const int strict_fd = create_manifest_shard(rtdir, "strict", strict_content);
    check(strict_fd >= 0, "create strict manifest shard");
    const std::string bad_content =
        "{\"producer\":\"badjson\",\"domains\":[{\"name\":\"x\",\"domain_id\":1+2}]}";
    const int bad_fd = create_manifest_shard(rtdir, "badjson", bad_content);
    check(bad_fd >= 0, "create badjson manifest shard");
    cord::tools::ManifestSnapshot snapshot = cord::tools::scan_manifest_dir_in(rtdir);
    bool saw_strict = false;
    bool saw_bad = false;
    for (const cord::tools::ManifestShard& shard : snapshot.shards) {
        if (shard.producer == "strict") {
            saw_strict = true;
        }
        if (shard.producer == "badjson") {
            saw_bad = true;
        }
    }
    check(saw_strict && !saw_bad, "manifest rejects malformed json number and decoy keys");
    bool strict_domain_ok = false;
    for (const cord::tools::ManifestDomain& domain : snapshot.domains) {
        if (domain.producer == "strict" && domain.name == "d") {
            strict_domain_ok =
                (domain.domain_id == 0u && domain.domain_session_id == 0u && domain.state_revision == 3u);
        }
    }
    check(strict_domain_ok, "manifest rejects negative uint fields");
    bool saw_manifest_diag = false;
    for (const std::string& diag : snapshot.diagnostics) {
        if (diag.find("invalid manifest json") != std::string::npos) {
            saw_manifest_diag = true;
        }
    }
    check(saw_manifest_diag, "manifest reports invalid json diagnostic");
    if (strict_fd >= 0) {
        ::close(strict_fd);
    }
    if (bad_fd >= 0) {
        ::close(bad_fd);
    }
    pass("malformed json and error mapping");
}

void test_power_and_up_and_convert_json(const std::string& base) {
    /* power status --json 非有限浮点输出 null */
    const std::string power_runtime = base + "/rt_power";
    set_runtime_dir(power_runtime);
    (void)mkdir_p(power_runtime);
    cord_chan_t power_chan;
    std::memset(&power_chan, 0, sizeof(power_chan));
    cord_chan_opts_t popts = CORD_CHAN_OPTS_INIT;
    popts.struct_size = static_cast<uint32_t>(sizeof(popts));
    popts.slot_stride_bytes = static_cast<uint32_t>(sizeof(cord_power_state_t));
    popts.slot_count = 1u;
    popts.ring_depth = 8u;
    int32_t rc = cord_chan_create(&power_chan, "cord/periph/power_main/state", &popts);
    check(rc == CORD_OK, "power channel create", cord_err_str(rc));
    if (rc == CORD_OK) {
        cord_power_state_t state;
        std::memset(&state, 0, sizeof(state));
        state.bus_v = std::numeric_limits<float>::quiet_NaN();
        state.bus_i = std::numeric_limits<float>::infinity();
        state.bus_w = -std::numeric_limits<float>::infinity();
        rc = cord_chan_write(&power_chan, &state, static_cast<uint32_t>(sizeof(state)), nullptr);
        check(rc == CORD_OK, "power channel write", cord_err_str(rc));
        const CmdResult power = run_cmd({CORDCTL_BIN, "--json", "power", "status"});
        check(power.exit_code == 0, "cordctl power status exit 0", power.err);
        check(power.out.find("\"bus_v\":null") != std::string::npos &&
                  power.out.find("\"bus_i\":null") != std::string::npos &&
                  power.out.find("\"bus_w\":null") != std::string::npos,
              "power status json encodes non-finite as null", power.out);
        cord_chan_close(&power_chan);
    }

    /* cord-record convert --json 路径转义 */
    const std::string src_roundtrip = base + "/roundtrip.mcap";
    const std::string quoted_in = base + "/conv\"in.mcap";
    const std::string quoted_out = base + "/conv\"out.mcap";
    check(write_file(quoted_in, read_file(src_roundtrip)), "copy quoted input mcap");
    const CmdResult conv = run_cmd({CORD_RECORD_BIN, "convert", quoted_in, "-o", quoted_out, "--json"});
    check(conv.exit_code == 0, "cord-record convert --json quoted exit 0", conv.err);
    check(conv.out.find("\\\"in.mcap") != std::string::npos &&
              conv.out.find("\\\"out.mcap") != std::string::npos,
          "cord-record convert --json escapes paths", conv.out);

    /* cordctl up 仅执行 cmd: 条目且不覆盖存活 PID 文件 */
    const std::string up_runtime = base + "/rt_up";
    set_runtime_dir(up_runtime);
    (void)mkdir_p(up_runtime + "/run");
    const pid_t sleeper = ::fork();
    check(sleeper >= 0, "fork live sleeper");
    if (sleeper == 0) {
        ::execl("/bin/sleep", "sleep", "30", static_cast<char*>(nullptr));
        ::_exit(127);
    }
    if (sleeper > 0) {
        const std::string pid_path = up_runtime + "/run/proc_0.pid";
        check(write_file(pid_path, std::to_string(static_cast<long>(sleeper)) + "\n"), "write live pid file");
    }
    const std::string bad_marker = base + "/up_bad_marker";
    const std::string first_marker = base + "/up_first_marker";
    const std::string second_marker = base + "/up_second_marker";
    const std::string config_path = base + "/up_config.yaml";
    const std::string config = "service: noop\nnote: touch " + bad_marker + "\n- cmd: \"touch " +
                               first_marker + "\"\ncmd: \"touch " + second_marker + "\"\n";
    check(write_file(config_path, config), "write up config");
    const CmdResult up = run_cmd({CORDCTL_BIN, "--json", "up", "-c", config_path});
    check(up.exit_code == 0, "cordctl up exit 0", up.err);
    sleep_ms(200u);
    check(!file_exists(bad_marker), "cordctl up does not execute non-cmd yaml keys");
    check(!file_exists(first_marker), "cordctl up skips command guarded by live pid file");
    check(file_exists(second_marker), "cordctl up executes cmd entry into next pid slot");
    check(file_exists(up_runtime + "/run/proc_1.pid"), "cordctl up writes proc_1 pid file");
    if (sleeper > 0) {
        const std::string original_pid = std::to_string(static_cast<long>(sleeper)) + "\n";
        check(read_file(up_runtime + "/run/proc_0.pid") == original_pid,
              "cordctl up does not overwrite live pid file");
        (void)::kill(sleeper, SIGTERM);
        int status = 0;
        (void)::waitpid(sleeper, &status, 0);
    }
    pass("power/up/convert json");
}

void test_crossboard_estop(const std::string& base) {
    const std::string runtime = base + "/rt_cross";
    set_runtime_dir(runtime);
    (void)mkdir_p(runtime);
    cord_safety_t safety;
    std::memset(&safety, 0, sizeof(safety));
    cord_safety_opts_t sopts = CORD_SAFETY_OPTS_INIT;
    sopts.struct_size = static_cast<uint32_t>(sizeof(sopts));
    sopts.flags = CORD_SAFETY_F_WRITER_PROXY;
    sopts.active_domain_mask = 1u;
    sopts.global_critical_mask = 1u;
    int32_t rc = cord_safety_create(&safety, "cord/sys/safety/state", &sopts);
    check(rc == CORD_OK, "cross safety create", cord_err_str(rc));
    if (rc != CORD_OK) {
        return;
    }
    cord_global_safety_t global_state = CORD_GLOBAL_SAFETY_INIT;
    global_state.struct_size = static_cast<uint32_t>(sizeof(global_state));
    global_state.global_session_id = 4242u;
    global_state.state_revision = 3u;
    rc = cord_safety_write_global(&safety, &global_state);
    check(rc == CORD_OK, "cross write global", cord_err_str(rc));
    cord_domain_safety_t domain_state = CORD_DOMAIN_SAFETY_INIT;
    domain_state.struct_size = static_cast<uint32_t>(sizeof(domain_state));
    domain_state.domain_session_id = 777u;
    domain_state.domain_revision = 11u;
    rc = cord_safety_write_domain(&safety, 0u, &domain_state);
    check(rc == CORD_OK, "cross write domain", cord_err_str(rc));

    MockServer server;
    std::string error;
    check(server.start(error), "cross mock server start", error);
    const int lock_fd =
        create_manifest_shard(runtime, "hal_main", manifest_json_with_origin("hal_main", "remote_node"));
    check(lock_fd >= 0, "cross manifest lock");
    const CmdResult estop = run_cmd({CORDCTL_BIN, "--json", "state", "set", "estop", "--domain", "main"});
    check(estop.exit_code == 0, "cross estop exit 0", estop.err);
    {
        std::lock_guard<std::mutex> guard(server.state.mutex);
        check(server.state.saw_estop, "cross estop saw server request");
        check(server.state.estop_slot == 0u, "cross estop uses emergency slot 0");
        check(server.state.estop_target_session == 777u, "cross estop carries non-zero target_hal_session_id",
              "target=" + std::to_string(server.state.estop_target_session));
    }
    server.stop();
    cord_safety_close(&safety);
    if (lock_fd >= 0) {
        ::close(lock_fd);
    }
    pass("cross-board estop");
}

void test_chan_inspect(const std::string& base) {
    const std::string runtime = base + "/rt_chan";
    set_runtime_dir(runtime);
    (void)mkdir_p(runtime);

    const std::string manifest =
        "{\"schema_version\":\"1.0\",\"producer\":\"hal_main\",\"origin_node_id\":\"local\","
        "\"layout_hash\":\"0000000000000001\",\"control_service\":\"cord/sys/control/rpc\","
        "\"domains\":[{\"name\":\"main\",\"domain_id\":0,\"domain_session_id\":777,"
        "\"global_session_id\":4242,\"state_revision\":3,\"control_service\":\"cord/sys/control/rpc\"}],"
        "\"channels\":["
        "{\"name\":\"cord/actuator/main/state\",\"domain\":\"main\",\"kind\":\"snapshot_ring\","
        "\"slot_type\":\"joint_state\",\"schema_hash\":111,\"stride\":128,\"count\":1,\"ring_depth\":8,"
        "\"slots\":[{\"name\":\"joint0\"}]},"
        "{\"name\":\"cord/sensor/imu_torso/state\",\"domain\":\"main\",\"kind\":\"snapshot_ring\","
        "\"slot_type\":\"imu\",\"schema_hash\":222,\"stride\":128,\"count\":1,\"ring_depth\":8,"
        "\"slots\":[{\"name\":\"imu0\"}]},"
        "{\"name\":\"cord/sensor/cam_front/color\",\"domain\":\"main\",\"kind\":\"blob_pool\","
        "\"slot_type\":\"image_blob\",\"schema_hash\":333,\"stride\":4096,\"count\":1,\"ring_depth\":4,"
        "\"slots\":[]},"
        "{\"name\":\"cord/actuator/hz/state\",\"domain\":\"main\",\"kind\":\"snapshot_ring\","
        "\"slot_type\":\"joint_state\",\"schema_hash\":444,\"stride\":128,\"count\":1,\"ring_depth\":32,"
        "\"slots\":[{\"name\":\"hz0\"}]}"
        "]}";
    const int lock_fd = create_manifest_shard(runtime, "hal_main", manifest);
    check(lock_fd >= 0, "chan manifest lock");

    cord_chan_t joint;
    std::memset(&joint, 0, sizeof(joint));
    cord_chan_opts_t jopts = CORD_CHAN_OPTS_INIT;
    jopts.struct_size = static_cast<uint32_t>(sizeof(jopts));
    jopts.slot_stride_bytes = static_cast<uint32_t>(sizeof(cord_joint_state_t));
    jopts.slot_count = 1u;
    jopts.ring_depth = 8u;
    jopts.expected_schema_hash = 111u;
    int32_t rc = cord_chan_create(&joint, "cord/actuator/main/state", &jopts);
    check(rc == CORD_OK, "chan joint create", cord_err_str(rc));
    if (rc == CORD_OK) {
        cord_joint_state_t frame;
        std::memset(&frame, 0, sizeof(frame));
        frame.q = std::numeric_limits<double>::quiet_NaN();
        frame.dq = 0.5;
        frame.tau = 1.25;
        frame.joint_id = 3u;
        frame.state_flags = CORD_JSTATE_F_ONLINE;
        rc = cord_chan_write(&joint, &frame, static_cast<uint32_t>(sizeof(frame)), nullptr);
        check(rc == CORD_OK, "chan joint write", cord_err_str(rc));
    }

    cord_chan_t imu;
    std::memset(&imu, 0, sizeof(imu));
    cord_chan_opts_t iopts = CORD_CHAN_OPTS_INIT;
    iopts.struct_size = static_cast<uint32_t>(sizeof(iopts));
    iopts.slot_stride_bytes = static_cast<uint32_t>(sizeof(cord_imu_t));
    iopts.slot_count = 1u;
    iopts.ring_depth = 8u;
    iopts.expected_schema_hash = 222u;
    rc = cord_chan_create(&imu, "cord/sensor/imu_torso/state", &iopts);
    check(rc == CORD_OK, "chan imu create", cord_err_str(rc));
    if (rc == CORD_OK) {
        cord_imu_t frame;
        std::memset(&frame, 0, sizeof(frame));
        frame.quat[0] = 1.0;
        frame.gyro[0] = 0.1;
        frame.accel[2] = 9.8;
        frame.temp_c = 36.5f;
        frame.status_flags = 3u;
        rc = cord_chan_write(&imu, &frame, static_cast<uint32_t>(sizeof(frame)), nullptr);
        check(rc == CORD_OK, "chan imu write", cord_err_str(rc));
    }

    cord_chan_t hz_chan;
    std::memset(&hz_chan, 0, sizeof(hz_chan));
    cord_chan_opts_t hopts = CORD_CHAN_OPTS_INIT;
    hopts.struct_size = static_cast<uint32_t>(sizeof(hopts));
    hopts.slot_stride_bytes = static_cast<uint32_t>(sizeof(cord_joint_state_t));
    hopts.slot_count = 1u;
    hopts.ring_depth = 32u;
    hopts.expected_schema_hash = 444u;
    rc = cord_chan_create(&hz_chan, "cord/actuator/hz/state", &hopts);
    check(rc == CORD_OK, "chan hz create", cord_err_str(rc));

    cord_blob_t blob;
    std::memset(&blob, 0, sizeof(blob));
    cord_blob_opts_t bopts = CORD_BLOB_OPTS_INIT;
    bopts.struct_size = static_cast<uint32_t>(sizeof(bopts));
    bopts.slot_bytes = 4096u;
    bopts.ring_depth = 4u;
    bopts.max_readers = 4u;
    bopts.lease_timeout_ms = 100u;
    bopts.expected_schema_hash = 333u;
    rc = cord_blob_create(&blob, "cord/sensor/cam_front/color", &bopts);
    check(rc == CORD_OK, "chan blob create", cord_err_str(rc));
    auto write_blob = [&blob]() -> int32_t {
        cord_blob_hdr_t* hdr = nullptr;
        void* payload = nullptr;
        uint32_t cap = 0u;
        int32_t wrc = cord_blob_begin_write(&blob, 16u, &hdr, &payload, &cap);
        if (wrc != CORD_OK) {
            return wrc;
        }
        hdr->stamp_mono_ns = cord_now_mono_ns();
        hdr->hal_session_id = 7u;
        hdr->media_kind = CORD_MEDIA_IMAGE;
        hdr->format = 7u;
        hdr->width = 640u;
        hdr->height = 480u;
        hdr->stride_bytes = 640u;
        hdr->sensor_id = 1u;
        if (payload != nullptr && cap >= 16u) {
            uint8_t* bytes = static_cast<uint8_t*>(payload);
            for (uint32_t i = 0u; i < 16u; ++i) {
                bytes[i] = static_cast<uint8_t>(0xABu);
            }
        }
        return cord_blob_commit_write(&blob, 16u, 0u);
    };
    if (rc == CORD_OK) {
        rc = write_blob();
        check(rc == CORD_OK, "chan blob write initial", cord_err_str(rc));
    }

    cord_chan_t stale;
    std::memset(&stale, 0, sizeof(stale));
    cord_chan_opts_t sopts = CORD_CHAN_OPTS_INIT;
    sopts.struct_size = static_cast<uint32_t>(sizeof(sopts));
    sopts.slot_stride_bytes = static_cast<uint32_t>(sizeof(cord_joint_state_t));
    sopts.slot_count = 1u;
    sopts.ring_depth = 4u;
    rc = cord_chan_create(&stale, "cord/actuator/stale/state", &sopts);
    check(rc == CORD_OK, "chan stale create", cord_err_str(rc));
    if (rc == CORD_OK) {
        cord_chan_close(&stale);
    }

    cord_svc_t svc;
    std::memset(&svc, 0, sizeof(svc));
    cord_svc_opts_t svopts = CORD_SVC_OPTS_INIT;
    svopts.struct_size = static_cast<uint32_t>(sizeof(svopts));
    svopts.max_payload_bytes = 1024u;
    rc = cord_svc_create(&svc, "cord/sys/control/rpc", &svopts);
    check(rc == CORD_OK, "chan svc create", cord_err_str(rc));

    const CmdResult list = run_cmd({CORDCTL_BIN, "--json", "chan", "list"});
    check(list.exit_code == 0, "chan list exit 0", list.err);
    const std::string list_trimmed = trim_ws(list.out);
    check(!list_trimmed.empty() && list_trimmed.front() == '{' && list_trimmed.back() == '}',
          "chan list pure json", list.out);
    check(list.out.find("\"name\":\"cord/actuator/main/state\"") != std::string::npos,
          "chan list includes joint", list.out);
    check(list.out.find("\"protocol\":\"SNAPSHOT_RING\"") != std::string::npos, "chan list snapshot protocol",
          list.out);
    check(list.out.find("\"name\":\"cord/sensor/cam_front/color\"") != std::string::npos,
          "chan list includes blob", list.out);
    check(list.out.find("\"protocol\":\"BLOB_POOL\"") != std::string::npos, "chan list blob protocol",
          list.out);
    check(list.out.find("\"name\":\"cord/sys/control/rpc\"") != std::string::npos, "chan list includes svc",
          list.out);
    check(list.out.find("\"protocol\":\"SVC_RING\"") != std::string::npos, "chan list svc protocol",
          list.out);
    check(
        list.out.find("\"writer_pid\":" + std::to_string(static_cast<long>(::getpid()))) != std::string::npos,
        "chan list writer pid", list.out);
    check(list.out.find("\"writer_comm\":\"stale\"") == std::string::npos, "chan list active comm not stale",
          list.out);
    check(list.out.find("\"name\":\"cord/actuator/stale/state\"") == std::string::npos,
          "chan list excludes stale", list.out);

    const CmdResult list_all = run_cmd({CORDCTL_BIN, "--json", "chan", "list", "--all"});
    check(list_all.exit_code == 0, "chan list --all exit 0", list_all.err);
    check(list_all.out.find("\"name\":\"cord/actuator/stale/state\"") != std::string::npos,
          "chan list --all includes stale", list_all.out);
    check(list_all.out.find("\"active\":false") != std::string::npos, "chan list --all marks stale inactive",
          list_all.out);
    check(list_all.out.find("\"writer_pid\":0") != std::string::npos, "chan list --all stale writer_pid 0",
          list_all.out);

    const CmdResult info_joint = run_cmd({CORDCTL_BIN, "--json", "chan", "info", "cord/actuator/main/state"});
    check(info_joint.exit_code == 0, "chan info joint exit 0", info_joint.err);
    check(info_joint.out.find("\"protocol\":\"SNAPSHOT_RING\"") != std::string::npos,
          "chan info joint protocol", info_joint.out);
    check(info_joint.out.find("\"abi_version\":1") != std::string::npos, "chan info joint abi_version",
          info_joint.out);
    check(info_joint.out.find("\"schema_hash\":\"000000000000006f\"") != std::string::npos,
          "chan info joint schema_hash", info_joint.out);
    check(info_joint.out.find("\"slot_names\":[\"joint0\"]") != std::string::npos,
          "chan info joint slot_names", info_joint.out);
    check(info_joint.out.find("\"latest\":{") != std::string::npos, "chan info joint latest", info_joint.out);
    check(info_joint.out.find("\"age_ms\":") != std::string::npos, "chan info joint age_ms", info_joint.out);

    const CmdResult info_blob =
        run_cmd({CORDCTL_BIN, "--json", "chan", "info", "cord/sensor/cam_front/color"});
    check(info_blob.exit_code == 0, "chan info blob exit 0", info_blob.err);
    check(info_blob.out.find("\"protocol\":\"BLOB_POOL\"") != std::string::npos, "chan info blob protocol",
          info_blob.out);
    check(info_blob.out.find("\"slot_bytes\":4096") != std::string::npos, "chan info blob slot_bytes",
          info_blob.out);
    check(info_blob.out.find("\"ring_depth\":4") != std::string::npos, "chan info blob ring_depth",
          info_blob.out);
    check(info_blob.out.find("\"latest\":{") != std::string::npos, "chan info blob latest", info_blob.out);
    check(info_blob.out.find("\"payload_bytes\":16") != std::string::npos, "chan info blob latest payload",
          info_blob.out);

    Spawned hz_proc = spawn_cmd(
        {CORDCTL_BIN, "--json", "chan", "hz", "cord/actuator/hz/state", "--window", "20", "--count", "1"});
    check(hz_proc.pid >= 0, "chan hz spawn");
    sleep_ms(50u);
    std::atomic<bool> hz_stop{false};
    std::thread hz_writer([&]() {
        while (!hz_stop.load()) {
            cord_joint_state_t frame;
            std::memset(&frame, 0, sizeof(frame));
            frame.q = 1.0;
            frame.dq = 0.1;
            (void)cord_chan_write(&hz_chan, &frame, static_cast<uint32_t>(sizeof(frame)), nullptr);
            sleep_ms(10u);
        }
    });
    const CmdResult hz_res = finish_cmd(hz_proc);
    hz_stop.store(true);
    hz_writer.join();
    check(hz_res.exit_code == 0, "chan hz exit 0", hz_res.err);
    double hz_value = 0.0;
    double p50_value = 0.0;
    double kbps_value = 0.0;
    check(extract_double_field(hz_res.out, "hz", hz_value), "chan hz has hz", hz_res.out);
    check(hz_value > 50.0 && hz_value < 200.0, "chan hz hz reasonable", hz_res.out);
    check(extract_double_field(hz_res.out, "p50_ms", p50_value), "chan hz has p50_ms", hz_res.out);
    check(p50_value > 5.0 && p50_value < 20.0, "chan hz p50_ms reasonable", hz_res.out);
    check(extract_double_field(hz_res.out, "kbps", kbps_value), "chan hz has kbps", hz_res.out);
    check(kbps_value > 0.0, "chan hz kbps positive", hz_res.out);
    check(hz_res.out.find("\"shm_missed\":") != std::string::npos &&
              hz_res.out.find("\"session_changes\":") != std::string::npos,
          "chan hz fields", hz_res.out);

    Spawned watch_joint_proc =
        spawn_cmd({CORDCTL_BIN, "--json", "watch", "cord/actuator/main/state", "--decode", "auto", "--slot",
                   "0", "--rate-hz", "0", "--count", "2"});
    check(watch_joint_proc.pid >= 0, "watch joint spawn");
    sleep_ms(50u);
    std::atomic<bool> joint_stop{false};
    std::thread joint_writer([&]() {
        while (!joint_stop.load()) {
            cord_joint_state_t frame;
            std::memset(&frame, 0, sizeof(frame));
            frame.q = std::numeric_limits<double>::quiet_NaN();
            frame.dq = 0.5;
            frame.tau = 1.25;
            frame.joint_id = 3u;
            (void)cord_chan_write(&joint, &frame, static_cast<uint32_t>(sizeof(frame)), nullptr);
            sleep_ms(20u);
        }
    });
    const CmdResult watch_joint = finish_cmd(watch_joint_proc);
    joint_stop.store(true);
    joint_writer.join();
    check(watch_joint.exit_code == 0, "watch joint exit 0", watch_joint.err);
    check(watch_joint.out.find("\"kind\":\"joint_state\"") != std::string::npos, "watch joint kind",
          watch_joint.out);
    check(watch_joint.out.find("\"q\":null") != std::string::npos, "watch joint NaN as null",
          watch_joint.out);
    check(watch_joint.out.find("\"slot_name\":\"joint0\"") != std::string::npos, "watch joint slot_name",
          watch_joint.out);
    check(
        watch_joint.out.find("nan") == std::string::npos && watch_joint.out.find("inf") == std::string::npos,
        "watch joint json no nan/inf", watch_joint.out);

    Spawned watch_imu_proc = spawn_cmd({CORDCTL_BIN, "--json", "watch", "cord/sensor/imu_torso/state",
                                        "--decode", "auto", "--slot", "0", "--rate-hz", "0", "--count", "2"});
    check(watch_imu_proc.pid >= 0, "watch imu spawn");
    sleep_ms(50u);
    std::atomic<bool> imu_stop{false};
    std::thread imu_writer([&]() {
        while (!imu_stop.load()) {
            cord_imu_t frame;
            std::memset(&frame, 0, sizeof(frame));
            frame.quat[0] = 1.0;
            frame.gyro[0] = 0.1;
            frame.accel[2] = 9.8;
            frame.temp_c = 36.5f;
            frame.status_flags = 3u;
            (void)cord_chan_write(&imu, &frame, static_cast<uint32_t>(sizeof(frame)), nullptr);
            sleep_ms(20u);
        }
    });
    const CmdResult watch_imu = finish_cmd(watch_imu_proc);
    imu_stop.store(true);
    imu_writer.join();
    check(watch_imu.exit_code == 0, "watch imu exit 0", watch_imu.err);
    check(watch_imu.out.find("\"kind\":\"imu\"") != std::string::npos, "watch imu kind", watch_imu.out);
    check(watch_imu.out.find("\"quat\":[1,0,0,0]") != std::string::npos, "watch imu quat", watch_imu.out);
    check(watch_imu.out.find("\"accel\":[0,0,9.8]") != std::string::npos, "watch imu accel", watch_imu.out);

    Spawned watch_blob_proc =
        spawn_cmd({CORDCTL_BIN, "--json", "watch", "cord/sensor/cam_front/color", "--decode", "auto",
                   "--slot", "0", "--rate-hz", "0", "--count", "2"});
    check(watch_blob_proc.pid >= 0, "watch blob spawn");
    sleep_ms(50u);
    std::atomic<bool> blob_stop{false};
    std::thread blob_writer([&]() {
        while (!blob_stop.load()) {
            (void)write_blob();
            sleep_ms(20u);
        }
    });
    const CmdResult watch_blob = finish_cmd(watch_blob_proc);
    blob_stop.store(true);
    blob_writer.join();
    check(watch_blob.exit_code == 0, "watch blob exit 0", watch_blob.err);
    check(watch_blob.out.find("\"kind\":\"blob\"") != std::string::npos, "watch blob kind", watch_blob.out);
    check(watch_blob.out.find("\"width\":640") != std::string::npos, "watch blob width", watch_blob.out);
    check(watch_blob.out.find("\"height\":480") != std::string::npos, "watch blob height", watch_blob.out);
    check(watch_blob.out.find("\"encoding\":\"image\"") != std::string::npos, "watch blob encoding",
          watch_blob.out);
    check(watch_blob.out.find("\"stride_bytes\":640") != std::string::npos, "watch blob stride_bytes",
          watch_blob.out);
    check(watch_blob.out.find("\"payload_bytes\":16") != std::string::npos, "watch blob payload_bytes",
          watch_blob.out);
    check(watch_blob.out.find("\"format\":7") != std::string::npos, "watch blob format", watch_blob.out);

    const CmdResult bad_slot =
        run_cmd({CORDCTL_BIN, "--json", "watch", "cord/actuator/main/state", "--slot", "9", "--count", "1"});
    check(bad_slot.exit_code == 2, "watch slot out of range exit 2",
          "exit=" + std::to_string(bad_slot.exit_code));

    cord_chan_close(&joint);
    cord_chan_close(&imu);
    cord_chan_close(&hz_chan);
    (void)cord_blob_close(&blob);
    cord_svc_close(&svc);
    if (lock_fd >= 0) {
        ::close(lock_fd);
    }
    pass("chan inspect");
}

}  // namespace

int main() {
    char dir_template[] = "/tmp/cord_tools_test_XXXXXX";
    char* created = ::mkdtemp(dir_template);
    if (created == nullptr) {
        std::cerr << "[FAIL] mkdtemp failed\n";
        return 1;
    }
    const std::string base(created);
    std::cout << "[INFO] test base dir: " << base << "\n";

    test_cdr1();
    test_mcap_roundtrip(base);
    test_convert_formats(base);
    test_record_end_to_end(base);
    test_disk_firewall(base);
    test_cordctl_end_to_end(base);
    test_cleanup_parts(base);
    test_signal_window(base);
    test_malformed_and_mapping(base);
    test_power_and_up_and_convert_json(base);
    test_crossboard_estop(base);
    test_chan_inspect(base);

    remove_tree(base);
    if (g_failures != 0) {
        std::cerr << "FAILED: " << g_failures << " check(s)\n";
        return 1;
    }
    std::cout << "ALL TESTS PASSED\n";
    return 0;
}
