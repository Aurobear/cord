/**
 * @file mock_backend.cpp
 * @brief Mock 后端动力学、故障注入与 raw MCAP v0 离线回放实现。
 *
 * 唯一职责：通过 <cord/hal/backend.h> 完整函数表提供确定性 SI 物理反馈/指令注入、
 * 回执推进（actual_sent_mode/tx_disable_seq/rx_seq）、总线元数据与离线回放重写。
 * 不直接访问安全页或控制通道业务状态；仅在回放注入点写 AppCmdPDI。
 */

#include "mock_backend.hpp"

#include <cord/channel.h>
#include <cord/pod/joint.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace cord::hald {

namespace {

constexpr double kDynamicsInertia = 0.05;
constexpr double kDisableDamping = 5.0;
constexpr uint32_t kReplayPodBytes = 128u;

uint64_t now_ns_of(const cord_clock_t* clock) {
    if (clock != nullptr && clock->now_mono_ns != nullptr) {
        return clock->now_mono_ns(clock->ctx);
    }
    return cord_now_mono_ns();
}

uint16_t read_u16(const uint8_t* p) {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

uint32_t read_u32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

uint64_t read_u64(const uint8_t* p) {
    uint64_t v = 0u;
    for (uint32_t i = 0u; i < 8u; ++i) {
        v |= (static_cast<uint64_t>(p[i]) << (8u * i));
    }
    return v;
}

bool read_string(const std::vector<uint8_t>& data, std::size_t& pos, std::string& out) {
    if (pos + 4u > data.size()) {
        return false;
    }
    const uint32_t len = read_u32(data.data() + pos);
    pos += 4u;
    if (pos + static_cast<std::size_t>(len) > data.size()) {
        return false;
    }
    out.assign(reinterpret_cast<const char*>(data.data() + pos), static_cast<std::size_t>(len));
    pos += static_cast<std::size_t>(len);
    return true;
}

struct ReplayMessage {
    uint64_t log_time = 0u;
    bool is_cmd = false;
    bool is_state = false;
    std::string topic;
    std::vector<uint8_t> data;
};

struct McapSchema {
    uint16_t id = 0u;
    std::string name;
    std::string encoding;
};

struct McapChannel {
    uint16_t id = 0u;
    uint16_t schema_id = 0u;
    std::string topic;
    std::string message_encoding;
};

bool parse_mcap_records(const std::vector<uint8_t>& buffer, std::size_t begin, std::size_t end,
                        std::vector<McapSchema>& schemas, std::vector<McapChannel>& channels,
                        std::vector<ReplayMessage>& messages, uint32_t depth) {
    if (depth > 4u) {
        return false;
    }
    std::size_t pos = begin;
    while (pos + 9u <= end) {
        const uint8_t opcode = buffer[pos];
        const uint64_t content_len = read_u64(buffer.data() + pos + 1u);
        pos += 9u;
        if (content_len > static_cast<uint64_t>(end - pos)) {
            return false;
        }
        const std::size_t content_end = pos + static_cast<std::size_t>(content_len);
        if (opcode == 0x03u) { /* Schema */
            if (content_len >= 2u) {
                McapSchema schema;
                schema.id = read_u16(buffer.data() + pos);
                std::vector<uint8_t> body(buffer.begin() + static_cast<std::ptrdiff_t>(pos + 2u),
                                          buffer.begin() + static_cast<std::ptrdiff_t>(content_end));
                std::size_t rel = 0u;
                if (read_string(body, rel, schema.name) && read_string(body, rel, schema.encoding)) {
                    schemas.push_back(std::move(schema));
                }
            }
        } else if (opcode == 0x04u) { /* Channel */
            if (content_len >= 4u) {
                McapChannel channel;
                channel.id = read_u16(buffer.data() + pos);
                channel.schema_id = read_u16(buffer.data() + pos + 2u);
                std::vector<uint8_t> body(buffer.begin() + static_cast<std::ptrdiff_t>(pos + 4u),
                                          buffer.begin() + static_cast<std::ptrdiff_t>(content_end));
                std::size_t rel = 0u;
                if (read_string(body, rel, channel.topic) &&
                    read_string(body, rel, channel.message_encoding)) {
                    /* metadata map: 紧随 u32 字节长度，忽略内容 */
                    if (rel + 4u <= body.size()) {
                        const uint32_t map_bytes = read_u32(body.data() + rel);
                        (void)map_bytes;
                    }
                    channels.push_back(std::move(channel));
                }
            }
        } else if (opcode == 0x05u) { /* Message */
            if (content_len >= 22u) {
                ReplayMessage msg;
                const uint16_t channel_id = read_u16(buffer.data() + pos);
                msg.log_time = read_u64(buffer.data() + pos + 6u);
                msg.data.assign(buffer.begin() + static_cast<std::ptrdiff_t>(pos + 22u),
                                buffer.begin() + static_cast<std::ptrdiff_t>(content_end));
                for (const McapChannel& ch : channels) {
                    if (ch.id == channel_id) {
                        msg.topic = ch.topic;
                        if (ch.message_encoding == "application/x-cord-pod" ||
                            ch.topic.find("/state") != std::string::npos ||
                            ch.topic.find("/cmd") != std::string::npos) {
                            if (ch.topic.find("/state") != std::string::npos ||
                                ch.topic.find("joint_state") != std::string::npos) {
                                msg.is_state = true;
                            } else if (ch.topic.find("/cmd") != std::string::npos ||
                                       ch.topic.find("joint_cmd") != std::string::npos) {
                                msg.is_cmd = true;
                            }
                        }
                        for (const McapSchema& sc : schemas) {
                            if (sc.id == ch.schema_id) {
                                if (sc.name.find("joint_state") != std::string::npos) {
                                    msg.is_state = true;
                                    msg.is_cmd = false;
                                } else if (sc.name.find("joint_cmd") != std::string::npos) {
                                    msg.is_cmd = true;
                                    msg.is_state = false;
                                }
                            }
                        }
                        break;
                    }
                }
                if (msg.is_cmd || msg.is_state) {
                    messages.push_back(std::move(msg));
                }
            }
        } else if (opcode == 0x06u) { /* Chunk：按 v0 布局解析未压缩内嵌记录 */
            if (content_len >= 28u) {
                std::vector<uint8_t> body(buffer.begin() + static_cast<std::ptrdiff_t>(pos),
                                          buffer.begin() + static_cast<std::ptrdiff_t>(content_end));
                /* Chunk 头部固定 28B：message_start(8)+end(8)+uncompressed_size(8)+crc(4) */
                std::size_t rel = 28u;
                std::string compression;
                if (read_string(body, rel, compression) && rel + 8u <= body.size()) {
                    const uint64_t records_len = read_u64(body.data() + rel);
                    rel += 8u;
                    if (compression.empty() && records_len > 0u &&
                        rel + static_cast<std::size_t>(records_len) <= body.size()) {
                        const std::size_t inner_begin = pos + rel;
                        const std::size_t inner_end = inner_begin + static_cast<std::size_t>(records_len);
                        if (!parse_mcap_records(buffer, inner_begin, inner_end, schemas, channels, messages,
                                                depth + 1u)) {
                            /* 损坏块不阻断其余顶层记录 */
                        }
                    }
                }
            }
        }
        pos = content_end;
    }
    return true;
}

bool load_raw_mcap(const std::string& path, std::vector<ReplayMessage>& out, std::string* error) {
    static const uint8_t kMagic[8] = {0x89u, 0x4Du, 0x43u, 0x41u, 0x50u, 0x30u, 0x0Du, 0x0Au};
    std::ifstream file(path, std::ios::binary);
    if (!file.is_open()) {
        if (error != nullptr) {
            *error = "无法打开 MCAP 回放文件: " + path;
        }
        return false;
    }
    std::vector<uint8_t> buffer;
    file.seekg(0, std::ios::end);
    const std::streamoff size_off = file.tellg();
    if (size_off <= 0) {
        if (error != nullptr) {
            *error = "MCAP 回放文件为空";
        }
        return false;
    }
    if (size_off > 64 * 1024 * 1024) {
        if (error != nullptr) {
            *error = "MCAP 回放文件超过 64MB 上限";
        }
        return false;
    }
    buffer.resize(static_cast<std::size_t>(size_off));
    file.seekg(0, std::ios::beg);
    file.read(reinterpret_cast<char*>(buffer.data()), size_off);
    if (!file.good() && !file.eof()) {
        if (error != nullptr) {
            *error = "读取 MCAP 回放文件失败";
        }
        return false;
    }
    if (buffer.size() < 16u || std::memcmp(buffer.data(), kMagic, 8u) != 0) {
        if (error != nullptr) {
            *error = "MCAP 魔数非法";
        }
        return false;
    }
    const std::size_t end = buffer.size() - 8u;
    if (std::memcmp(buffer.data() + end, kMagic, 8u) != 0) {
        /* 允许无尾魔数的未闭合文件，但按顶层记录长度截断 */
    }
    std::vector<McapSchema> schemas;
    std::vector<McapChannel> channels;
    out.clear();
    if (!parse_mcap_records(buffer, 8u, end, schemas, channels, out, 0u)) {
        if (error != nullptr) {
            *error = "MCAP 记录解析失败";
        }
        return false;
    }
    std::stable_sort(out.begin(), out.end(),
                     [](const ReplayMessage& a, const ReplayMessage& b) { return a.log_time < b.log_time; });
    return true;
}

cord_hal_mech_cmd_t make_disable_command() {
    cord_hal_mech_cmd_t cmd;
    std::memset(&cmd, 0, sizeof(cmd));
    cmd.mode = CORD_ACT_MODE_DISABLE;
    return cmd;
}

cord_hal_mech_cmd_t sanitize_command(const cord_hal_mech_cmd_t* input) {
    cord_hal_mech_cmd_t cmd = make_disable_command();
    if (input == nullptr) {
        return cmd;
    }
    cmd = *input;
    const bool finite = std::isfinite(cmd.q_des) && std::isfinite(cmd.dq_des) && std::isfinite(cmd.tau_ff) &&
                        std::isfinite(cmd.kp) && std::isfinite(cmd.kd) && std::isfinite(cmd.torque_limit);
    if (!finite) {
        return make_disable_command();
    }
    return cmd;
}

}  // namespace

struct MockBackend::Impl {
    MockBackendConfig cfg;
    const cord_clock_t* clock = nullptr;
    bool started = false;
    bool replay_started = false;
    uint64_t replay_start_ns = 0u;
    uint64_t replay_origin_ns = 0u;
    std::size_t replay_cursor = 0u;
    uint32_t replay_injected_commands = 0u;
    uint32_t replay_applied_states = 0u;
    std::vector<ReplayMessage> replay_messages;

    struct Axis {
        MockAxisConfig cfg;
        double q_mech = 0.0;
        double dq_mech = 0.0;
        double ddq_mech = 0.0;
        double tau_mech = 0.0;
        uint32_t actual_sent_mode = CORD_ACT_MODE_DISABLE;
        uint32_t actual_mode = CORD_ACT_MODE_DISABLE;
        uint32_t tx_disable_seq = 0u;
        uint32_t rx_seq = 0u;
        uint64_t last_rx_ns = 0u;
        bool offline = false;
        bool enable_stuck = false;
        bool feedback_override = false;
        double override_q = 0.0;
        double override_dq = 0.0;
        double override_tau = 0.0;
        uint32_t fault_code = 0u;
        uint32_t vendor_error = 0u;
        cord_hal_mech_cmd_t last_command{};
    };

    struct Bus {
        MockBusConfig cfg;
        bool wkc_mismatch = false;
        bool dead = false;
        bool quiesced = false;
        uint32_t quiesce_count = 0u;
        uint32_t heartbeat = 0u;
        uint64_t tx_frames = 0u;
        uint64_t rx_frames = 0u;
    };

    struct Imu {
        uint32_t update_seq = 0u;
        uint64_t last_valid_ns = 0u;
    };

    struct ReplayChannelHandle {
        std::string name;
        cord_chan_t chan{};
        bool opened = false;
        uint32_t max_payload_bytes = 0u;
    };

    std::vector<Axis> axes;
    std::vector<Bus> buses;
    std::vector<Imu> imus;
    std::vector<ReplayChannelHandle> replay_channels;
    bool hw_estop = false;
    bool sto_active = false;
    bool imu_dropout = false;
    uint64_t last_write_ns = 0u;
    bool has_last_write = false;

    void close_replay_channels() {
        for (ReplayChannelHandle& handle : replay_channels) {
            if (handle.opened) {
                cord_chan_close(&handle.chan);
                handle.opened = false;
            }
        }
    }

    int32_t write_replay_cmd(ReplayMessage& msg, uint64_t now_ns) {
        if (replay_channels.empty()) {
            return CORD_OK;
        }
        int found = -1;
        for (std::size_t i = 0u; i < replay_channels.size(); ++i) {
            if (replay_channels[i].name == msg.topic) {
                found = static_cast<int>(i);
                break;
            }
        }
        if (found < 0 && replay_channels.size() == 1u) {
            found = 0;
        }
        if (found < 0) {
            return CORD_OK;
        }
        ReplayChannelHandle& handle = replay_channels[static_cast<std::size_t>(found)];
        if (!handle.opened) {
            return CORD_OK;
        }
        if (cfg.replay_anchor != nullptr) {
            const uint32_t session = cfg.replay_anchor->session_id;
            const uint32_t epoch = cfg.replay_anchor->control_epoch;
            for (std::size_t off = 0u; off + kReplayPodBytes <= msg.data.size(); off += kReplayPodBytes) {
                cord_joint_cmd_t cmd;
                std::memcpy(&cmd, msg.data.data() + off, sizeof(cmd));
                cmd.hal_session_id = session;
                cmd.control_epoch = epoch;
                std::memcpy(msg.data.data() + off, &cmd, sizeof(cmd));
            }
        }
        if (handle.max_payload_bytes != 0u &&
            msg.data.size() > static_cast<std::size_t>(handle.max_payload_bytes)) {
            return CORD_OK;
        }
        cord_frame_meta_t meta = CORD_FRAME_META_INIT;
        meta.write_mono_ns = now_ns;
        const int32_t rc =
            cord_chan_write(&handle.chan, msg.data.data(), static_cast<uint32_t>(msg.data.size()), &meta);
        if (rc == CORD_OK) {
            ++replay_injected_commands;
        }
        return rc;
    }

    void apply_replay_state(const ReplayMessage& msg) {
        for (std::size_t off = 0u; off + kReplayPodBytes <= msg.data.size(); off += kReplayPodBytes) {
            cord_joint_state_t state;
            std::memcpy(&state, msg.data.data() + off, sizeof(state));
            std::size_t idx = off / kReplayPodBytes;
            if (state.joint_id < axes.size()) {
                idx = state.joint_id;
            }
            if (idx >= axes.size()) {
                continue;
            }
            Axis& axis = axes[idx];
            const double sign = (axis.cfg.sign >= 0.0) ? 1.0 : -1.0;
            axis.feedback_override = true;
            axis.override_q = sign * (state.q + axis.cfg.zero_offset);
            axis.override_dq = sign * state.dq;
            axis.override_tau = sign * state.tau;
            if (state.mode_actual != CORD_ACT_MODE_DISABLE) {
                axis.actual_sent_mode = state.mode_actual;
                axis.actual_mode = state.mode_actual;
            }
            if (state.fault_code != 0u) {
                axis.fault_code = state.fault_code;
            }
        }
        ++replay_applied_states;
    }

    void advance_replay(uint64_t now_ns) {
        if (replay_messages.empty()) {
            return;
        }
        if (!replay_started) {
            replay_started = true;
            replay_start_ns = now_ns;
            replay_origin_ns = replay_messages[0].log_time;
        }
        const uint64_t elapsed = (now_ns >= replay_start_ns) ? (now_ns - replay_start_ns) : 0u;
        while (replay_cursor < replay_messages.size()) {
            ReplayMessage& msg = replay_messages[replay_cursor];
            if (msg.log_time < replay_origin_ns) {
                replay_origin_ns = msg.log_time;
            }
            const uint64_t delta = msg.log_time - replay_origin_ns;
            if (delta > elapsed) {
                break;
            }
            if (msg.is_cmd) {
                (void)write_replay_cmd(msg, now_ns);
            } else if (msg.is_state) {
                apply_replay_state(msg);
            }
            ++replay_cursor;
        }
    }

    void fill_mech_state(const Axis& axis, uint64_t now_ns, cord_hal_mech_state_t& out) const {
        const double q = axis.feedback_override ? axis.override_q : axis.q_mech;
        const double dq = axis.feedback_override ? axis.override_dq : axis.dq_mech;
        const double tau = axis.feedback_override ? axis.override_tau : axis.tau_mech;
        std::memset(&out, 0, sizeof(out));
        out.stamp_mono_ns = now_ns;
        out.q_mech = q;
        out.dq_mech = dq;
        out.ddq_mech = axis.ddq_mech;
        out.tau_mech = tau;
        out.status_word = 0u;
        out.mode_actual = axis.offline ? CORD_ACT_MODE_DISABLE : axis.actual_mode;
        out.fault_code = axis.offline ? CORD_FAULT_DRV_OFFLINE : axis.fault_code;
        out.vendor_error = axis.vendor_error;
        out.motor_temp_c = 35.0f;
        out.driver_temp_c = 40.0f;
        out.bus_voltage_v = 48.0f;
        out.phase_current_a = 0.5f;
        out.flags = axis.offline ? 1u : 0u;
    }

    void write_axis_dynamics(uint32_t index, const cord_hal_mech_cmd_t& cmd, double dt, uint64_t now_ns) {
        Axis& axis = axes[index];
        Bus& bus = buses[axis.cfg.bus_index < buses.size() ? axis.cfg.bus_index : 0u];
        axis.last_command = cmd;
        if (bus.dead || axis.offline) {
            axis.actual_sent_mode = CORD_ACT_MODE_DISABLE;
            axis.actual_mode = CORD_ACT_MODE_DISABLE;
            return;
        }
        if (bus.quiesced) {
            axis.actual_sent_mode = CORD_ACT_MODE_DISABLE;
            axis.actual_mode = CORD_ACT_MODE_DISABLE;
            return;
        }
        if (axis.enable_stuck && cmd.mode != CORD_ACT_MODE_DISABLE) {
            axis.actual_sent_mode = CORD_ACT_MODE_DISABLE;
            axis.actual_mode = CORD_ACT_MODE_DISABLE;
            return;
        }
        uint32_t sent_mode = cmd.mode;
        switch (cmd.mode) {
        case CORD_ACT_MODE_DISABLE: {
            sent_mode = CORD_ACT_MODE_DISABLE;
            ++axis.tx_disable_seq;
            const double decay = std::exp(-kDisableDamping * dt);
            axis.dq_mech *= decay;
            axis.q_mech += axis.dq_mech * dt;
            axis.tau_mech = 0.0;
            axis.ddq_mech = 0.0;
            break;
        }
        case CORD_ACT_MODE_HOLD: {
            sent_mode = CORD_ACT_MODE_HOLD;
            axis.dq_mech = 0.0;
            axis.ddq_mech = 0.0;
            axis.tau_mech = 0.0;
            break;
        }
        case CORD_ACT_MODE_CSP: {
            sent_mode = CORD_ACT_MODE_CSP;
            const double err = cmd.q_des - axis.q_mech;
            double vel = err * 10.0;
            if (vel > axis.cfg.vel_limit) {
                vel = axis.cfg.vel_limit;
            }
            if (vel < -axis.cfg.vel_limit) {
                vel = -axis.cfg.vel_limit;
            }
            axis.ddq_mech = (vel - axis.dq_mech) / (dt > 1e-6 ? dt : 1e-3);
            axis.dq_mech = vel;
            axis.q_mech += axis.dq_mech * dt;
            axis.tau_mech = std::max(-axis.cfg.effort_limit, std::min(axis.cfg.effort_limit, err));
            break;
        }
        case CORD_ACT_MODE_CSV: {
            sent_mode = CORD_ACT_MODE_CSV;
            double vel = cmd.dq_des;
            if (vel > axis.cfg.vel_limit) {
                vel = axis.cfg.vel_limit;
            }
            if (vel < -axis.cfg.vel_limit) {
                vel = -axis.cfg.vel_limit;
            }
            axis.ddq_mech = (vel - axis.dq_mech) / (dt > 1e-6 ? dt : 1e-3);
            axis.dq_mech = vel;
            axis.q_mech += axis.dq_mech * dt;
            axis.tau_mech = 0.0;
            break;
        }
        case CORD_ACT_MODE_CST: {
            sent_mode = CORD_ACT_MODE_CST;
            const double limit = (cmd.torque_limit > 0.0) ? cmd.torque_limit : axis.cfg.effort_limit;
            double tau = cmd.tau_ff;
            if (tau > limit) {
                tau = limit;
            }
            if (tau < -limit) {
                tau = -limit;
            }
            const double prev_dq = axis.dq_mech;
            axis.tau_mech = tau;
            axis.ddq_mech = tau / kDynamicsInertia;
            axis.dq_mech += axis.ddq_mech * dt;
            axis.q_mech += axis.dq_mech * dt;
            axis.ddq_mech = (axis.dq_mech - prev_dq) / (dt > 1e-6 ? dt : 1e-3);
            break;
        }
        case CORD_ACT_MODE_MIT: {
            sent_mode = CORD_ACT_MODE_MIT;
            const double limit = (cmd.torque_limit > 0.0) ? cmd.torque_limit : axis.cfg.effort_limit;
            double tau =
                cmd.tau_ff + cmd.kp * (cmd.q_des - axis.q_mech) + cmd.kd * (cmd.dq_des - axis.dq_mech);
            if (tau > limit) {
                tau = limit;
            }
            if (tau < -limit) {
                tau = -limit;
            }
            const double prev_dq = axis.dq_mech;
            axis.tau_mech = tau;
            axis.ddq_mech = tau / kDynamicsInertia;
            axis.dq_mech += axis.ddq_mech * dt;
            axis.q_mech += axis.dq_mech * dt;
            axis.ddq_mech = (axis.dq_mech - prev_dq) / (dt > 1e-6 ? dt : 1e-3);
            break;
        }
        default:
            sent_mode = CORD_ACT_MODE_DISABLE;
            ++axis.tx_disable_seq;
            axis.dq_mech *= std::exp(-kDisableDamping * dt);
            axis.tau_mech = 0.0;
            break;
        }
        axis.actual_sent_mode = sent_mode;
        axis.actual_mode = sent_mode;
        (void)now_ns;
    }
};

MockBackend::MockBackend() : impl_(new Impl()) {
}

MockBackend::~MockBackend() {
    if (impl_ != nullptr) {
        impl_->close_replay_channels();
        delete impl_;
        impl_ = nullptr;
    }
}

int32_t MockBackend::init(const MockBackendConfig& config, std::string* error) {
    if (impl_ == nullptr) {
        return CORD_ERR_INVAL;
    }
    impl_->cfg = config;
    impl_->clock = config.clock;
    impl_->axes.clear();
    impl_->buses.clear();
    impl_->imus.clear();
    impl_->replay_messages.clear();
    impl_->replay_channels.clear();
    impl_->started = false;
    impl_->replay_started = false;
    impl_->replay_cursor = 0u;
    impl_->replay_injected_commands = 0u;
    impl_->replay_applied_states = 0u;
    impl_->last_write_ns = 0u;
    impl_->has_last_write = false;
    for (const MockBusConfig& bus_cfg : config.buses) {
        Impl::Bus bus;
        bus.cfg = bus_cfg;
        impl_->buses.push_back(bus);
    }
    if (impl_->buses.empty() && !config.axes.empty()) {
        MockBusConfig bus;
        bus.name = "main";
        Impl::Bus single;
        single.cfg = bus;
        impl_->buses.push_back(single);
    }
    for (const MockAxisConfig& axis_cfg : config.axes) {
        Impl::Axis axis;
        axis.cfg = axis_cfg;
        if (axis.cfg.bus_index >= impl_->buses.size()) {
            axis.cfg.bus_index = 0u;
        }
        axis.q_mech = axis_cfg.init_q;
        axis.last_command = make_disable_command();
        impl_->axes.push_back(axis);
    }
    impl_->imus.resize(config.imu_count);
    const uint64_t now_ns = now_ns_of(impl_->clock);
    for (Impl::Imu& imu : impl_->imus) {
        imu.last_valid_ns = now_ns;
    }
    if (!config.replay_path.empty()) {
        if (!load_raw_mcap(config.replay_path, impl_->replay_messages, error)) {
            return CORD_ERR_CORRUPT;
        }
        impl_->replay_channels.resize(config.replay_cmd_channels.size());
        for (std::size_t i = 0u; i < config.replay_cmd_channels.size(); ++i) {
            impl_->replay_channels[i].name = config.replay_cmd_channels[i];
            impl_->replay_channels[i].opened = false;
            impl_->replay_channels[i].max_payload_bytes = 0u;
        }
    }
    return CORD_OK;
}

int32_t MockBackend::start() {
    MockBackend::Impl* impl = impl_;
    impl->started = true;
    if (!impl->cfg.replay_path.empty()) {
        cord_chan_opts_t opts = CORD_CHAN_OPTS_INIT;
        opts.flags = CORD_CHAN_F_OPEN_WRITER | CORD_CHAN_F_RT_NO_SYSCALL;
        for (auto& handle : impl->replay_channels) {
            if (handle.opened) {
                continue;
            }
            const int32_t rc = cord_chan_open(&handle.chan, handle.name.c_str(), &opts);
            if (rc != CORD_OK) {
                return rc;
            }
            cord_chan_info_t info = CORD_CHAN_INFO_INIT;
            if (cord_chan_get_info(&handle.chan, &info) == CORD_OK) {
                handle.max_payload_bytes = info.slot_stride_bytes * info.slot_count;
            }
            handle.opened = true;
        }
    }
    return CORD_OK;
}

void MockBackend::stop() {
    if (impl_ == nullptr) {
        return;
    }
    impl_->started = false;
    impl_->close_replay_channels();
}

int32_t MockBackend::read_all(cord_hal_si_frame_t* out_frame, cord_hal_bus_rx_meta_t* out_bus_meta,
                              uint32_t bus_count) {
    if (out_frame == nullptr || impl_ == nullptr) {
        return CORD_ERR_INVAL;
    }
    MockBackend::Impl& impl = *impl_;
    const uint64_t now_ns = now_ns_of(impl.clock);
    impl.advance_replay(now_ns);

    const uint32_t bus_fill = std::min(bus_count, static_cast<uint32_t>(impl.buses.size()));
    if (out_bus_meta != nullptr) {
        for (uint32_t i = 0u; i < bus_fill; ++i) {
            Impl::Bus& bus = impl.buses[i];
            if (!bus.dead) {
                ++bus.heartbeat;
                ++bus.rx_frames;
            }
            cord_hal_bus_rx_meta_t meta;
            std::memset(&meta, 0, sizeof(meta));
            meta.stamp_mono_ns = now_ns;
            meta.dc_offset_ns = 0;
            meta.wkc_expected = bus.cfg.wkc_expected;
            meta.wkc_actual = (bus.dead || bus.wkc_mismatch) ? 0u : bus.cfg.wkc_expected;
            meta.slaves_responding = bus.dead ? 0u : 1u;
            meta.al_states = bus.dead ? 0u : 8u;
            meta.bus_heartbeat = bus.heartbeat;
            meta.flags = bus.dead ? 1u : 0u;
            out_bus_meta[i] = meta;
        }
    }

    const uint32_t imu_cap = out_frame->imu_count;
    const uint32_t imu_fill = std::min(imu_cap, static_cast<uint32_t>(impl.imus.size()));
    for (uint32_t i = 0u; i < imu_fill; ++i) {
        Impl::Imu& imu = impl.imus[i];
        cord_imu_t state;
        std::memset(&state, 0, sizeof(state));
        ++imu.update_seq;
        if (!impl.imu_dropout) {
            imu.last_valid_ns = now_ns;
        }
        state.stamp_mono_ns = imu.last_valid_ns;
        state.quat[0] = 1.0;
        state.quat[1] = 0.0;
        state.quat[2] = 0.0;
        state.quat[3] = 0.0;
        state.gyro[0] = 0.0;
        state.gyro[1] = 0.0;
        state.gyro[2] = 0.0;
        state.accel[0] = 0.0;
        state.accel[1] = 0.0;
        state.accel[2] = 9.81;
        state.update_seq = imu.update_seq;
        state.hal_session_id = impl.cfg.initial_session_id;
        state.sensor_id = i;
        state.status_flags =
            impl.imu_dropout ? CORD_SENSOR_F_STALE : (CORD_SENSOR_F_ONLINE | CORD_SENSOR_F_VALID);
        state.fault_code = 0u;
        state.temp_c = 30.0f;
        state.mag[0] = 0.0f;
        state.mag[1] = 0.0f;
        state.mag[2] = 0.0f;
        if (out_frame->imus != nullptr) {
            out_frame->imus[i] = state;
        }
    }
    out_frame->imu_count = imu_fill;

    const uint32_t axis_cap = out_frame->actuator_count;
    const uint32_t axis_fill = std::min(axis_cap, static_cast<uint32_t>(impl.axes.size()));
    for (uint32_t i = 0u; i < axis_fill; ++i) {
        Impl::Axis& axis = impl.axes[i];
        if (!axis.offline) {
            ++axis.rx_seq;
            axis.last_rx_ns = now_ns;
        }
        if (out_frame->actuators != nullptr) {
            impl.fill_mech_state(axis, now_ns, out_frame->actuators[i]);
        }
    }
    out_frame->actuator_count = axis_fill;
    out_frame->ft_count = 0u;
    out_frame->hand_count = 0u;
    return CORD_OK;
}

int32_t MockBackend::write_all(const cord_hal_si_cmd_t* cmd, int64_t* out_pll_delta_ns) {
    if (cmd == nullptr || impl_ == nullptr) {
        return CORD_ERR_INVAL;
    }
    MockBackend::Impl& impl = *impl_;
    const uint64_t now_ns = now_ns_of(impl.clock);
    double dt = 0.0;
    if (impl.has_last_write && now_ns > impl.last_write_ns) {
        dt = static_cast<double>(now_ns - impl.last_write_ns) * 1e-9;
        if (dt > 0.05) {
            dt = 0.05;
        }
    }
    impl.last_write_ns = now_ns;
    impl.has_last_write = true;
    const uint32_t count = std::min(cmd->actuator_count, static_cast<uint32_t>(impl.axes.size()));
    for (uint32_t i = 0u; i < impl.axes.size(); ++i) {
        const cord_hal_mech_cmd_t raw =
            (i < count && cmd->actuators != nullptr) ? cmd->actuators[i] : make_disable_command();
        const cord_hal_mech_cmd_t safe = sanitize_command(&raw);
        Impl::Bus& bus = impl.buses[impl.axes[i].cfg.bus_index];
        if (!bus.dead && !bus.quiesced) {
            ++bus.tx_frames;
        }
        impl.write_axis_dynamics(i, safe, dt, now_ns);
    }
    if (out_pll_delta_ns != nullptr) {
        *out_pll_delta_ns = 0;
    }
    return CORD_OK;
}

int32_t MockBackend::get_tx_receipts(cord_hal_tx_receipt_t* out_receipts, uint32_t count) const {
    if (out_receipts == nullptr || impl_ == nullptr) {
        return CORD_ERR_INVAL;
    }
    const MockBackend::Impl& impl = *impl_;
    const uint32_t fill = std::min(count, static_cast<uint32_t>(impl.axes.size()));
    const uint64_t now_ns = now_ns_of(impl.clock);
    for (uint32_t i = 0u; i < fill; ++i) {
        const Impl::Axis& axis = impl.axes[i];
        cord_hal_tx_receipt_t receipt;
        std::memset(&receipt, 0, sizeof(receipt));
        receipt.local_rx_mono_ns = (axis.last_rx_ns != 0u) ? axis.last_rx_ns : now_ns;
        receipt.actual_sent_mode = axis.offline ? CORD_ACT_MODE_DISABLE : axis.actual_sent_mode;
        receipt.tx_disable_seq = axis.tx_disable_seq;
        receipt.rx_seq = axis.rx_seq;
        receipt.online = axis.offline ? 0u : 1u;
        receipt.has_rx = axis.offline ? 0u : 1u;
        receipt.reserved = 0u;
        out_receipts[i] = receipt;
    }
    return CORD_OK;
}

int32_t MockBackend::read_safety_din(cord_hal_safety_din_t* out_din) const {
    if (out_din == nullptr || impl_ == nullptr) {
        return CORD_ERR_INVAL;
    }
    const MockBackend::Impl& impl = *impl_;
    std::memset(out_din, 0, sizeof(*out_din));
    out_din->stamp_mono_ns = now_ns_of(impl.clock);
    out_din->hw_estop_asserted = impl.hw_estop ? 1u : 0u;
    out_din->sto_active = impl.sto_active ? 1u : 0u;
    out_din->din_valid_mask = 3u;
    out_din->din_raw_bits = (impl.hw_estop ? 1u : 0u) | (impl.sto_active ? 2u : 0u);
    return CORD_OK;
}

int32_t MockBackend::get_bus_diag(cord_hal_bus_diag_t* out_diags, uint32_t bus_count) const {
    if (out_diags == nullptr || impl_ == nullptr) {
        return CORD_ERR_INVAL;
    }
    const MockBackend::Impl& impl = *impl_;
    const uint32_t fill = std::min(bus_count, static_cast<uint32_t>(impl.buses.size()));
    for (uint32_t i = 0u; i < fill; ++i) {
        const Impl::Bus& bus = impl.buses[i];
        cord_hal_bus_diag_t diag;
        std::memset(&diag, 0, sizeof(diag));
        diag.struct_size = static_cast<uint32_t>(sizeof(diag));
        if (bus.dead) {
            diag.bus_state = CORD_HAL_BUS_STATE_BUS_OFF;
        } else if (!impl.started || bus.quiesced) {
            diag.bus_state = CORD_HAL_BUS_STATE_STOPPED;
        } else {
            diag.bus_state = CORD_HAL_BUS_STATE_ERROR_ACTIVE;
        }
        diag.bus_heartbeat = bus.heartbeat;
        diag.cap_flags = CORD_HAL_BUS_CAP_HW_WATCHDOG | CORD_HAL_BUS_CAP_DC_PLL;
        diag.tx_frames = bus.tx_frames;
        diag.rx_frames = bus.rx_frames;
        diag.tx_errors = bus.dead ? 1u : 0u;
        diag.rx_errors = bus.wkc_mismatch ? 1u : 0u;
        diag.dropped_frames = 0u;
        diag.hw_watchdog_verified = 1u;
        out_diags[i] = diag;
    }
    return CORD_OK;
}

int32_t MockBackend::quiesce_tx(uint32_t bus_idx) {
    if (impl_ == nullptr) {
        return CORD_ERR_INVAL;
    }
    MockBackend::Impl& impl = *impl_;
    if (bus_idx >= impl.buses.size()) {
        return CORD_ERR_RANGE;
    }
    Impl::Bus& bus = impl.buses[bus_idx];
    if (!bus.quiesced) {
        bus.quiesced = true;
        ++bus.quiesce_count;
    }
    return CORD_OK;
}

static int32_t mock_ops_create(const void* cfg, void** out_ctx) {
    if (cfg == nullptr || out_ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    *out_ctx = nullptr;
    MockBackend* backend = new (std::nothrow) MockBackend();
    if (backend == nullptr) {
        return CORD_ERR_NOMEM;
    }
    std::string error;
    const int32_t rc = backend->init(*static_cast<const MockBackendConfig*>(cfg), &error);
    if (rc != CORD_OK) {
        delete backend;
        return rc;
    }
    *out_ctx = backend;
    return CORD_OK;
}

static void mock_ops_destroy(void* ctx) {
    delete static_cast<MockBackend*>(ctx);
}

static int32_t mock_ops_start(void* ctx) {
    if (ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<MockBackend*>(ctx)->start();
}

static void mock_ops_stop(void* ctx) {
    if (ctx != nullptr) {
        static_cast<MockBackend*>(ctx)->stop();
    }
}

static int32_t mock_ops_read_all(void* ctx, cord_hal_si_frame_t* out_frame,
                                 cord_hal_bus_rx_meta_t* out_bus_meta, uint32_t bus_count) {
    if (ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<MockBackend*>(ctx)->read_all(out_frame, out_bus_meta, bus_count);
}

static int32_t mock_ops_write_all(void* ctx, const cord_hal_si_cmd_t* cmd, int64_t* out_pll_delta_ns) {
    if (ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<MockBackend*>(ctx)->write_all(cmd, out_pll_delta_ns);
}

static int32_t mock_ops_get_tx_receipts(const void* ctx, cord_hal_tx_receipt_t* out_receipts,
                                        uint32_t count) {
    if (ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<const MockBackend*>(ctx)->get_tx_receipts(out_receipts, count);
}

static int32_t mock_ops_read_safety_din(const void* ctx, cord_hal_safety_din_t* out_din) {
    if (ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<const MockBackend*>(ctx)->read_safety_din(out_din);
}

static int32_t mock_ops_get_bus_diag(const void* ctx, cord_hal_bus_diag_t* out_diags, uint32_t bus_count) {
    if (ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<const MockBackend*>(ctx)->get_bus_diag(out_diags, bus_count);
}

static int32_t mock_ops_quiesce_tx(void* ctx, uint32_t bus_idx) {
    if (ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<MockBackend*>(ctx)->quiesce_tx(bus_idx);
}

}  // namespace cord::hald

namespace cord::hald {

/* 公开查询与注入方法（离线/测试/主程序共用） */
void MockBackend::set_wkc_mismatch(uint32_t bus_index, bool mismatch) {
    if (impl_ != nullptr && bus_index < impl_->buses.size()) {
        impl_->buses[bus_index].wkc_mismatch = mismatch;
    }
}

void MockBackend::set_axis_offline(uint32_t axis, bool offline) {
    if (impl_ != nullptr && axis < impl_->axes.size()) {
        impl_->axes[axis].offline = offline;
        if (offline) {
            impl_->axes[axis].actual_sent_mode = CORD_ACT_MODE_DISABLE;
            impl_->axes[axis].actual_mode = CORD_ACT_MODE_DISABLE;
        }
    }
}

void MockBackend::set_bus_dead(uint32_t bus_index, bool dead) {
    if (impl_ != nullptr && bus_index < impl_->buses.size()) {
        impl_->buses[bus_index].dead = dead;
    }
}

void MockBackend::set_feedback_override(uint32_t axis, bool enabled, double q, double dq, double tau) {
    if (impl_ != nullptr && axis < impl_->axes.size()) {
        impl_->axes[axis].feedback_override = enabled;
        impl_->axes[axis].override_q = q;
        impl_->axes[axis].override_dq = dq;
        impl_->axes[axis].override_tau = tau;
    }
}

void MockBackend::set_enable_timeout(uint32_t axis, bool stuck_disabled) {
    if (impl_ != nullptr && axis < impl_->axes.size()) {
        impl_->axes[axis].enable_stuck = stuck_disabled;
    }
}

void MockBackend::set_hw_estop(bool asserted) {
    if (impl_ != nullptr) {
        impl_->hw_estop = asserted;
    }
}

void MockBackend::set_sto_active(bool active) {
    if (impl_ != nullptr) {
        impl_->sto_active = active;
    }
}

void MockBackend::set_imu_dropout(bool dropout) {
    if (impl_ != nullptr) {
        impl_->imu_dropout = dropout;
    }
}

void MockBackend::set_axis_fault(uint32_t axis, uint32_t fault_code, uint32_t vendor_error) {
    if (impl_ != nullptr && axis < impl_->axes.size()) {
        impl_->axes[axis].fault_code = fault_code;
        impl_->axes[axis].vendor_error = vendor_error;
    }
}

bool MockBackend::is_started() const {
    return impl_ != nullptr && impl_->started;
}

bool MockBackend::is_quiesced(uint32_t bus_index) const {
    return impl_ != nullptr && bus_index < impl_->buses.size() && impl_->buses[bus_index].quiesced;
}

uint32_t MockBackend::quiesce_count(uint32_t bus_index) const {
    if (impl_ == nullptr || bus_index >= impl_->buses.size()) {
        return 0u;
    }
    return impl_->buses[bus_index].quiesce_count;
}

uint32_t MockBackend::axis_count() const {
    return impl_ == nullptr ? 0u : static_cast<uint32_t>(impl_->axes.size());
}

uint32_t MockBackend::bus_count() const {
    return impl_ == nullptr ? 0u : static_cast<uint32_t>(impl_->buses.size());
}

cord_hal_mech_cmd_t MockBackend::last_command(uint32_t axis) const {
    if (impl_ == nullptr || axis >= impl_->axes.size()) {
        return make_disable_command();
    }
    return impl_->axes[axis].last_command;
}

cord_hal_tx_receipt_t MockBackend::receipt(uint32_t axis) const {
    cord_hal_tx_receipt_t out;
    std::memset(&out, 0, sizeof(out));
    if (impl_ != nullptr && axis < impl_->axes.size()) {
        const Impl::Axis& ax = impl_->axes[axis];
        out.local_rx_mono_ns = ax.last_rx_ns;
        out.actual_sent_mode = ax.offline ? CORD_ACT_MODE_DISABLE : ax.actual_sent_mode;
        out.tx_disable_seq = ax.tx_disable_seq;
        out.rx_seq = ax.rx_seq;
        out.online = ax.offline ? 0u : 1u;
        out.has_rx = ax.offline ? 0u : 1u;
    }
    return out;
}

double MockBackend::axis_position_mech(uint32_t axis) const {
    if (impl_ == nullptr || axis >= impl_->axes.size()) {
        return 0.0;
    }
    const Impl::Axis& ax = impl_->axes[axis];
    return ax.feedback_override ? ax.override_q : ax.q_mech;
}

double MockBackend::axis_velocity_mech(uint32_t axis) const {
    if (impl_ == nullptr || axis >= impl_->axes.size()) {
        return 0.0;
    }
    const Impl::Axis& ax = impl_->axes[axis];
    return ax.feedback_override ? ax.override_dq : ax.dq_mech;
}

uint32_t MockBackend::replay_injected_commands() const {
    return impl_ == nullptr ? 0u : impl_->replay_injected_commands;
}

uint32_t MockBackend::replay_applied_states() const {
    return impl_ == nullptr ? 0u : impl_->replay_applied_states;
}

uint32_t MockBackend::initial_hal_session_id() const {
    return impl_ == nullptr ? 0u : impl_->cfg.initial_session_id;
}

uint32_t mock_backend_driver_caps() {
    return CORD_HAL_DRV_CAP_ENABLE_CONFIRM | CORD_HAL_DRV_CAP_MODE_READBACK |
           CORD_HAL_DRV_CAP_DRIVER_TORQUE_LIMIT | CORD_HAL_DRV_CAP_ASYNC_FAULT_CLEAR |
           CORD_HAL_DRV_CAP_FAULT_CLEAR_ON_ENABLE | CORD_HAL_DRV_CAP_SW_MIT_FALLBACK |
           CORD_HAL_DRV_CAP_SAFETY_DIN;
}

const cord_hal_backend_ops_t* mock_backend_ops() {
    static const cord_hal_backend_ops_t kOps = {
        CORD_ABI_VERSION,         static_cast<uint32_t>(sizeof(cord_hal_backend_ops_t)),
        mock_ops_create,          mock_ops_destroy,
        mock_ops_start,           mock_ops_stop,
        mock_ops_read_all,        mock_ops_write_all,
        mock_ops_get_tx_receipts, mock_ops_read_safety_din,
        mock_ops_get_bus_diag,    mock_ops_quiesce_tx,
    };
    return &kOps;
}

MockBackend* mock_backend_create(const MockBackendConfig& config, std::string* error) {
    MockBackend* backend = new (std::nothrow) MockBackend();
    if (backend == nullptr) {
        return nullptr;
    }
    if (backend->init(config, error) != CORD_OK) {
        delete backend;
        return nullptr;
    }
    return backend;
}

void mock_backend_destroy(MockBackend* backend) {
    delete backend;
}

int32_t fill_mock_config_from_rdt(const LoadedRdt& rdt, const LoadedCalibration& calibration,
                                  const std::string& domain_name, const cord_clock_t* clock,
                                  MockBackendConfig& out, std::string* error) {
    out = MockBackendConfig{};
    out.clock = clock;
    std::vector<AxisSpec> specs;
    std::vector<std::string> bus_names;
    const int32_t rc = build_domain_axes(rdt, domain_name, calibration, specs, &bus_names, error);
    if (rc != CORD_OK) {
        return rc;
    }
    for (const std::string& bus_name : bus_names) {
        MockBusConfig bus;
        bus.name = bus_name;
        bus.cycle_us = 1000u;
        bus.is_rt = true;
        for (const RdtBus& rdt_bus : rdt.buses) {
            if (rdt_bus.name == bus_name) {
                bus.cycle_us = rdt_bus.cycle_us;
                bus.is_rt = (rdt_bus.type != "serial_peripheral");
            }
        }
        out.buses.push_back(bus);
    }
    for (const AxisSpec& spec : specs) {
        MockAxisConfig axis;
        axis.name = spec.device_name;
        axis.bus_index = 0u;
        for (std::size_t i = 0u; i < bus_names.size(); ++i) {
            if (bus_names[i] == spec.bus_name) {
                axis.bus_index = static_cast<uint32_t>(i);
                break;
            }
        }
        axis.joint_type = spec.joint_type;
        axis.pos_min = spec.pos_min;
        axis.pos_max = spec.pos_max;
        axis.vel_limit = spec.vel_limit;
        axis.effort_limit = spec.effort_limit;
        axis.slow_drift_thresh = spec.slow_drift_thresh;
        axis.v_still = spec.v_still;
        axis.torque_trip_ms = spec.torque_trip_ms;
        axis.vel_trip_ms = spec.vel_trip_ms;
        axis.pos_trip_ms = spec.pos_trip_ms;
        axis.has_pos_limits = spec.has_pos_limits;
        axis.safety_critical = spec.safety_critical;
        axis.sign = spec.sign;
        axis.zero_offset = spec.zero_offset;
        axis.enable_confirm_timeout_ms = spec.enable_confirm_timeout_ms;
        out.axes.push_back(std::move(axis));
    }
    for (const RdtGroup& group : rdt.actuator_groups) {
        if (group.domain == domain_name) {
            out.replay_cmd_channels.push_back("cord/actuator/" + group.name + "/cmd");
        }
    }
    uint32_t imu_count = 0u;
    for (const RdtDevice& device : rdt.devices) {
        if (device.cls == "imu" && (device.domain.empty() || device.domain == domain_name)) {
            ++imu_count;
        }
    }
    out.imu_count = imu_count;
    const std::string producer_like = "hal_" + domain_name;
    if (!rdt.backend.empty()) {
        /* initial_session_id 由调用方在创建前覆盖 */
    }
    (void)producer_like;
    return CORD_OK;
}

}  // namespace cord::hald
