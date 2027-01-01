/**
 * @file main.cpp
 * @brief C++20 下游控制环示例：读取全局安全页与关节状态，携带有效会话与纪元下发保持指令。
 */

#include <cord/cord.h>

#include <array>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

namespace {

constexpr uint32_t kMaxJoints = 64u;
volatile std::sig_atomic_t g_stop = 0;

void handle_signal(int signo) {
    (void)signo;
    g_stop = 1;
}

}  // namespace

int main(int argc, char** argv) {
    std::string state_chan = "cord/actuator/main/state";
    std::string cmd_chan = "cord/actuator/main/cmd";
    uint32_t max_ticks = 20u;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--state" && (i + 1) < argc) {
            state_chan = argv[++i];
        } else if (arg == "--cmd" && (i + 1) < argc) {
            cmd_chan = argv[++i];
        } else if (arg == "--ticks" && (i + 1) < argc) {
            max_ticks = static_cast<uint32_t>(std::strtoul(argv[++i], nullptr, 10));
        } else {
            std::fprintf(stderr, "用法: %s [--state <chan>] [--cmd <chan>] [--ticks <N>]\n", argv[0]);
            return 2;
        }
    }

    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    cord_safety_t safety;
    int32_t rc = cord_safety_open(&safety, "cord/sys/safety/state", nullptr);
    if (rc != CORD_OK) {
        std::fprintf(stderr, "无法打开全局安全页: %s (%d)\n", cord_err_str(rc), rc);
        return 1;
    }

    cord_chan_t state_h;
    rc = cord_chan_open(&state_h, state_chan.c_str(), nullptr);
    if (rc != CORD_OK) {
        std::fprintf(stderr, "无法打开状态通道 %s: %s (%d)\n", state_chan.c_str(), cord_err_str(rc), rc);
        cord_safety_close(&safety);
        return 1;
    }

    cord_chan_info_t info = CORD_CHAN_INFO_INIT;
    rc = cord_chan_get_info(&state_h, &info);
    if (rc != CORD_OK || info.slot_stride_bytes != sizeof(cord_joint_state_t) ||
        info.slot_count == 0u || info.slot_count > kMaxJoints) {
        std::fprintf(stderr, "状态通道几何不匹配 (stride=%u count=%u)\n",
                     info.slot_stride_bytes, info.slot_count);
        cord_chan_close(&state_h);
        cord_safety_close(&safety);
        return 1;
    }

    cord_chan_opts_t cmd_opts = CORD_CHAN_OPTS_INIT;
    cmd_opts.flags = CORD_CHAN_F_OPEN_WRITER;
    cord_chan_t cmd_h;
    rc = cord_chan_open(&cmd_h, cmd_chan.c_str(), &cmd_opts);
    if (rc != CORD_OK) {
        std::fprintf(stderr, "无法以写者打开指令通道 %s: %s (%d)\n", cmd_chan.c_str(), cord_err_str(rc), rc);
        cord_chan_close(&state_h);
        cord_safety_close(&safety);
        return 1;
    }

    std::array<cord_joint_state_t, kMaxJoints> states{};
    std::array<cord_joint_cmd_t, kMaxJoints> cmds{};
    cord_cursor_t cur{};
    const uint32_t payload_bytes = info.slot_count * static_cast<uint32_t>(sizeof(cord_joint_state_t));
    uint32_t sent_ticks = 0u;

    while (!g_stop && (max_ticks == 0u || sent_ticks < max_ticks)) {
        cord_safety_snapshot_t snap{};
        snap.struct_size = static_cast<uint32_t>(sizeof(snap));
        rc = cord_safety_read(&safety, &snap);
        if (rc != CORD_OK || snap.cl1_valid == 0u || snap.global.global_estop_latch != 0u) {
            std::fprintf(stderr, "安全页未就绪或已急停锁存，停止下发指令 (rc=%d estop=%u)\n",
                         rc, snap.global.global_estop_latch);
            break;
        }

        cord_frame_meta_t in_meta{};
        uint32_t missed = 0u;
        rc = cord_chan_read_next(&state_h, &cur, states.data(), payload_bytes, &in_meta, &missed);
        if (rc == CORD_ERR_AGAIN || rc == CORD_ERR_BUSY) {
            std::this_thread::sleep_for(std::chrono::microseconds(250));
            continue;
        }
        if (rc != CORD_OK) {
            std::fprintf(stderr, "读状态失败: %s (%d)\n", cord_err_str(rc), rc);
            break;
        }

        const uint64_t now_ns = cord_now_mono_ns();
        for (uint32_t j = 0u; j < info.slot_count; ++j) {
            auto& c = cmds[j];
            std::memset(&c, 0, sizeof(c));
            c.stamp_mono_ns = now_ns;
            c.q_des = states[j].q; /* 示例：以当前实测位置作为保持目标 */
            c.dq_des = 0.0;
            c.kp = 40.0;
            c.kd = 2.0;
            c.torque_limit = 15.0;
            c.vel_limit = 5.0;
            c.update_seq = sent_ticks + 1u;
            c.hal_session_id = states[j].hal_session_id;
            c.control_epoch = states[j].control_epoch;
            c.joint_id = states[j].joint_id;
            c.mode = CORD_ACT_MODE_HOLD;
            c.cmd_flags = CORD_JCMD_F_VALID | CORD_JCMD_F_HOLD_CURRENT;
        }

        cord_frame_meta_t out_meta{};
        out_meta.write_mono_ns = now_ns;
        out_meta.payload_bytes = info.slot_count * static_cast<uint32_t>(sizeof(cord_joint_cmd_t));
        rc = cord_chan_write(&cmd_h, cmds.data(), out_meta.payload_bytes, &out_meta);
        if (rc != CORD_OK) {
            std::fprintf(stderr, "写指令失败: %s (%d)\n", cord_err_str(rc), rc);
            break;
        }
        sent_ticks++;
    }

    std::printf("minimal_pd_ctrl: 已安全下发 %u 拍保持指令（%u 关节）\n", sent_ticks, info.slot_count);
    cord_chan_close(&cmd_h);
    cord_chan_close(&state_h);
    cord_safety_close(&safety);
    return (sent_ticks > 0u) ? 0 : 1;
}
