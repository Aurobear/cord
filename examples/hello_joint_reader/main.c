/**
 * @file main.c
 * @brief 纯 C11 下游示例：通过 libcord 无锁读取关节状态通道。
 *
 * 同一份编译产物无需修改代码即可读取本机 Mock/真机（local_shm）、
 * 跨板影子通道（cord-linkd）或异构跨核通道（/dev/cord_ic_shm0）。
 */

#define _POSIX_C_SOURCE 200809L

#include <cord/cord.h>

#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define MAX_JOINTS 64u

static volatile sig_atomic_t g_stop = 0;

static void handle_signal(int signo) {
    (void)signo;
    g_stop = 1;
}

int main(int argc, char** argv) {
    const char* chan_name = "cord/actuator/main/state";
    uint32_t max_frames = 10u;
    int i;

    for (i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--channel") == 0 && (i + 1) < argc) {
            chan_name = argv[++i];
        } else if (strcmp(argv[i], "--count") == 0 && (i + 1) < argc) {
            max_frames = (uint32_t)strtoul(argv[++i], NULL, 10);
        } else {
            fprintf(stderr, "用法: %s [--channel <cord/...>] [--count <N>]\n", argv[0]);
            return 2;
        }
    }

    signal(SIGINT, handle_signal);
    signal(SIGTERM, handle_signal);

    cord_chan_t chan;
    int32_t rc = cord_chan_open(&chan, chan_name, NULL);
    if (rc != CORD_OK) {
        fprintf(stderr, "无法打开通道 %s: %s (%d)\n", chan_name, cord_err_str(rc), rc);
        return 1;
    }

    cord_chan_info_t info = CORD_CHAN_INFO_INIT;
    rc = cord_chan_get_info(&chan, &info);
    if (rc != CORD_OK || info.slot_stride_bytes != sizeof(cord_joint_state_t) ||
        info.slot_count == 0u || info.slot_count > MAX_JOINTS) {
        fprintf(stderr, "通道几何不匹配 cord_joint_state_t (stride=%u count=%u)\n",
                info.slot_stride_bytes, info.slot_count);
        cord_chan_close(&chan);
        return 1;
    }

    printf("已连接 %s（%u 关节，每槽 %uB）\n", chan_name, info.slot_count, info.slot_stride_bytes);

    cord_joint_state_t joints[MAX_JOINTS];
    cord_cursor_t cursor;
    memset(&cursor, 0, sizeof(cursor));
    cord_frame_meta_t meta;
    uint32_t printed = 0u;
    struct timespec poll_sleep = { 0, 500000L }; /* 500us */

    while (!g_stop && (max_frames == 0u || printed < max_frames)) {
        uint32_t missed = 0u;
        rc = cord_chan_read_next(&chan, &cursor, joints,
                                 info.slot_count * (uint32_t)sizeof(cord_joint_state_t),
                                 &meta, &missed);
        if (rc == CORD_OK) {
            printf("seq=%u missed=%u session=%u j0: q=%.4f dq=%.4f tau=%.3f temp=%.1fC vbus=%.1fV\n",
                   meta.frame_seq, missed, joints[0].hal_session_id,
                   joints[0].q, joints[0].dq, joints[0].tau,
                   (double)joints[0].motor_temp_c, (double)joints[0].bus_voltage_v);
            fflush(stdout);
            printed++;
        } else if (rc == CORD_ERR_AGAIN || rc == CORD_ERR_BUSY) {
            nanosleep(&poll_sleep, NULL);
        } else {
            fprintf(stderr, "读取失败: %s (%d)\n", cord_err_str(rc), rc);
            cord_chan_close(&chan);
            return 1;
        }
    }

    cord_chan_close(&chan);
    return 0;
}
