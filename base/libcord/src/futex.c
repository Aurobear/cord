/**
 * @file futex.c
 * @brief 共享内存 futex 轻量封装（禁止 _PRIVATE 变体）。
 *
 * 唯一职责：提供单地址等待/唤醒与多地址等待（Linux 5.16+ futex_waitv，
 * 旧内核降级 500us 轮询）。零堆分配、零可变全局单例。
 */

#include "internal.h"

#include <errno.h>
#include <linux/futex.h>
#include <stdint.h>
#include <string.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#define CORD_FUTEX_WAITV_MAX 8u

int32_t futex_wait_u32(const uint32_t* addr, uint32_t expected, uint32_t timeout_ms) {
    uint64_t deadline_ns;
    struct timespec ts;
    int32_t rc;

    if (addr == NULL) {
        return CORD_ERR_INVAL;
    }
    deadline_ns = cord_now_mono_ns() + ((uint64_t)timeout_ms * 1000000ull);
    ts.tv_sec = (time_t)(timeout_ms / 1000u);
    ts.tv_nsec = (long)((timeout_ms % 1000u) * 1000000u);

    for (;;) {
        long r = syscall(SYS_futex, (uintptr_t)addr, FUTEX_WAIT, expected, (uintptr_t)&ts, (uintptr_t)0,
                         (uint32_t)0);
        if (r == 0) {
            rc = CORD_OK;
            break;
        }
        if (errno == EAGAIN) {
            rc = CORD_OK;
            break;
        }
        if (errno == ETIMEDOUT) {
            rc = CORD_ERR_TIMEOUT;
            break;
        }
        if (errno == ENOSYS) {
            rc = CORD_ERR_UNSUPPORTED;
            break;
        }
        if (errno == EINTR) {
            uint64_t now = cord_now_mono_ns();
            uint64_t remain;
            if (now >= deadline_ns) {
                rc = CORD_ERR_TIMEOUT;
                break;
            }
            remain = deadline_ns - now;
            ts.tv_sec = (time_t)(remain / 1000000000ull);
            ts.tv_nsec = (long)(remain % 1000000000ull);
            continue;
        }
        rc = CORD_ERR_IO;
        break;
    }
    return rc;
}

void futex_wake_all_u32(uint32_t* addr) {
    if (addr == NULL) {
        return;
    }
    (void)syscall(SYS_futex, (uintptr_t)addr, FUTEX_WAKE, 0x7fffffff, (uintptr_t)0, (uintptr_t)0,
                  (uint32_t)0);
}

int32_t futex_waitv_u32(const uint32_t* const* addrs, const uint32_t* expected, uint32_t count,
                        uint32_t timeout_ms) {
    uint64_t deadline_ns;
    uint32_t i;

    if (addrs == NULL || expected == NULL || count == 0u || count > CORD_FUTEX_WAITV_MAX) {
        return CORD_ERR_INVAL;
    }
    for (i = 0u; i < count; ++i) {
        if (addrs[i] == NULL) {
            return CORD_ERR_INVAL;
        }
    }

#ifdef SYS_futex_waitv
    {
        struct futex_waitv waiters[CORD_FUTEX_WAITV_MAX];
        struct timespec ts;
        long r;

        memset(waiters, 0, sizeof(waiters));
        for (i = 0u; i < count; ++i) {
            waiters[i].val = (uint64_t)expected[i];
            waiters[i].uaddr = (uint64_t)(uintptr_t)addrs[i];
            waiters[i].flags = (uint32_t)FUTEX_32;
        }
        if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0) {
            ts.tv_sec += (time_t)(timeout_ms / 1000u);
            ts.tv_nsec += (long)((timeout_ms % 1000u) * 1000000u);
            if (ts.tv_nsec >= 1000000000L) {
                ts.tv_nsec -= 1000000000L;
                ts.tv_sec += (time_t)1;
            }
            for (;;) {
                r = syscall(SYS_futex_waitv, (uintptr_t)&waiters[0], count, (uint32_t)0, (uintptr_t)&ts,
                            (uint32_t)CLOCK_MONOTONIC);
                if (r >= 0) {
                    return CORD_OK;
                }
                if (errno == EINTR) {
                    continue;
                }
                if (errno == ETIMEDOUT) {
                    return CORD_ERR_TIMEOUT;
                }
                if (errno == EAGAIN) {
                    return CORD_OK;
                }
                break;
            }
        }
        /* ENOSYS / EINVAL / EPERM 等旧内核或受限环境统一降级轮询 */
    }
#endif

    deadline_ns = cord_now_mono_ns() + ((uint64_t)timeout_ms * 1000000ull);
    for (;;) {
        for (i = 0u; i < count; ++i) {
            if (cord_load_u32(addrs[i]) != expected[i]) {
                return CORD_OK;
            }
        }
        if (cord_now_mono_ns() >= deadline_ns) {
            return CORD_ERR_TIMEOUT;
        }
        {
            struct timespec poll_ts;
            poll_ts.tv_sec = 0;
            poll_ts.tv_nsec = 500000L;
            (void)nanosleep(&poll_ts, NULL);
        }
    }
}
