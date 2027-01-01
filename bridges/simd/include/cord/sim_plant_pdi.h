/**
 * @file cord/sim_plant_pdi.h
 * @brief SimBridgeBackend <-> cord-simd 私有 SimPlantPDI 共享内存契约（纯 C11/C++20 双编）。
 *
 * 私有 SHM 路径约定：
 *   - /run/cord/shm/sim_plant_<id>（受 CORD_RUNTIME_DIR 环境变量覆盖）
 *   - /run/cord/locks/sim_plant_<id>.lock
 * 以上属于 SimBridgeBackend 与 cord-simd 之间的内部私有 SHM，显式豁免
 * INV-17 公开四级命名（不占用 StatePDI / AppCmdPDI / 公开通道名空间）。
 *
 * 唯一职责：冻结头部握手字、布局哈希与双区负载精确字节偏移；严禁承载
 * 业务安全裁决或动态堆结构。
 *
 * 并发协议（P0 #1）：cmd_actuators / state_actuators / state_imus / safety_din
 * 全部通过下方 seqlock 辅助函数访问：
 *   - 写端：__atomic_exchange_n(seqlock, odd, __ATOMIC_ACQ_REL) 阻断后续写重排，
 *     经局部 uint32_t 缓冲区 memcpy 后逐字 __atomic_store_n(..., __ATOMIC_RELEASE)，
 *     最后 __atomic_store_n(seqlock, even, __ATOMIC_RELEASE)。
 *   - 读端：__atomic_load_n(seqlock, __ATOMIC_ACQUIRE) 判奇重试，逐字
 *     __atomic_load_n(..., __ATOMIC_ACQUIRE) 写入局部 uint32_t 缓冲区后 memcpy
 *     到输出对象，再以 __ATOMIC_ACQUIRE 复读 seqlock 校验。
 * 零 std::atomic_thread_fence、零严格别名 UB，ARM64 STLR/LDAR 语义严格成立。
 */

#ifndef CORD_SIM_PLANT_PDI_H
#define CORD_SIM_PLANT_PDI_H

#include "cord/barrier.h"
#include "cord/hal/driver.h"
#include "cord/version.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_SIM_PLANT_MAGIC 0x4D495343u /* "CSIM" little-endian */
#define CORD_SIM_PLANT_ABI_VERSION 1u
#define CORD_SIM_MAX_ACTUATORS 64u
#define CORD_SIM_MAX_IMUS 4u
#define CORD_SIM_PLANT_LAYOUT_HASH 0x53494D504C414E31ULL /* "SIMPLAN1" */

/* lockstep_mode 取值 */
#define CORD_SIM_LOCKSTEP_MODE_WALL_REALTIME 0u
#define CORD_SIM_LOCKSTEP_MODE_TICK 1u

#if defined(__GNUC__) || defined(__clang__)
#define CORD_SIM_PLANT_ALIGN64 __attribute__((aligned(64)))
#elif defined(__cplusplus)
#define CORD_SIM_PLANT_ALIGN64 alignas(64)
#else
#define CORD_SIM_PLANT_ALIGN64 _Alignas(64)
#endif

/* 64B 对齐头部（128B；所有字段显式排布，零隐式填充） */
typedef struct CORD_SIM_PLANT_ALIGN64 cord_sim_plant_hdr_s {
    uint32_t magic;          /* CORD_SIM_PLANT_MAGIC */
    uint32_t abi_version;    /* CORD_SIM_PLANT_ABI_VERSION */
    uint32_t struct_size;    /* sizeof(cord_sim_plant_hdr_t) */
    uint32_t lockstep_mode;  /* WALL_REALTIME / TICK */
    uint64_t layout_hash;    /* CORD_SIM_PLANT_LAYOUT_HASH */
    uint64_t step_dt_ns;     /* 固定仿真步长 */
    uint64_t sim_time_ns;    /* 确定性仿真时间（每步递增 step_dt_ns） */
    uint32_t actuator_count; /* 1..CORD_SIM_MAX_ACTUATORS */
    uint32_t imu_count;      /* 0..CORD_SIM_MAX_IMUS */
    uint32_t sim_tick_req;   /* futex 字：cord-hald 写 */
    uint32_t sim_tick_ack;   /* futex 字：cord-simd 写 */
    uint32_t plant_alive;    /* cord-simd 存活标志 */
    uint32_t hal_connected;  /* SimBridgeBackend 连接标志 */
    uint32_t reset_seq;      /* 复位序号（仅 cord-simd 递增） */
    uint32_t cmd_seqlock;    /* cmd_actuators 双写保护字 */
    uint32_t state_seqlock;  /* state_* + safety_din 双写保护字 */
    uint32_t reserved0;
    uint32_t reserved[12];
} cord_sim_plant_hdr_t;

/* 双区负载（头部之后：hald 写 cmd 区、simd 写 state/safety_din 区） */
typedef struct CORD_SIM_PLANT_ALIGN64 cord_sim_plant_s {
    cord_sim_plant_hdr_t hdr;
    cord_hal_mech_cmd_t cmd_actuators[CORD_SIM_MAX_ACTUATORS];
    cord_hal_mech_state_t state_actuators[CORD_SIM_MAX_ACTUATORS];
    cord_imu_t state_imus[CORD_SIM_MAX_IMUS];
    cord_hal_safety_din_t safety_din;
    uint32_t reserved_tail[8];
} cord_sim_plant_t;

CORD_STATIC_ASSERT(sizeof(cord_sim_plant_hdr_t) == 128u, "cord_sim_plant_hdr_t must be 128B");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_sim_plant_hdr_t) == 64u, "cord_sim_plant_hdr_t must be 64B aligned");
CORD_STATIC_ASSERT(sizeof(cord_sim_plant_t) == 9920u, "cord_sim_plant_t must be 9920B");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_sim_plant_t) == 64u, "cord_sim_plant_t must be 64B aligned");
CORD_STATIC_ASSERT(offsetof(cord_sim_plant_t, cmd_actuators) == 128u,
                   "cmd_actuators must start at offset 128");
CORD_STATIC_ASSERT(offsetof(cord_sim_plant_t, state_actuators) == 4224u,
                   "state_actuators must start at offset 4224");
CORD_STATIC_ASSERT(offsetof(cord_sim_plant_t, state_imus) == 9344u, "state_imus must start at offset 9344");
CORD_STATIC_ASSERT(offsetof(cord_sim_plant_t, safety_din) == 9856u, "safety_din must start at offset 9856");
CORD_STATIC_ASSERT(sizeof(cord_hal_mech_cmd_t) == 64u, "cord_hal_mech_cmd_t must be 64B");
CORD_STATIC_ASSERT(sizeof(cord_hal_mech_state_t) == 80u, "cord_hal_mech_state_t must be 80B");
CORD_STATIC_ASSERT(sizeof(cord_imu_t) == 128u, "cord_imu_t must be 128B");
CORD_STATIC_ASSERT(sizeof(cord_hal_safety_din_t) == 32u, "cord_hal_safety_din_t must be 32B");

/* 单次快照最大 32 位字数（state_actuators: 64 * 80B / 4 = 1280 words） */
#define CORD_SIM_SNAPSHOT_MAX_WORDS (CORD_SIM_MAX_ACTUATORS * sizeof(cord_hal_mech_state_t) / 4u)

/* ---------- 严格无撕裂 seqlock 读写辅助（复用 <cord/barrier.h>，避免逐字 STLR/LDAR） ---------- */

static inline uint32_t cord_sim_seqlock_begin_write(uint32_t* seqlock) {
    uint32_t prev = cord_load_u32(seqlock);
    uint32_t odd = (prev & ~1u) + 1u;
    if (odd == 0u) {
        odd = 1u;
    }
    cord_store_u32(seqlock, odd);
    cord_barrier_local_store();
    return odd;
}

static inline void cord_sim_seqlock_end_write(uint32_t* seqlock, uint32_t odd) {
    uint32_t even = odd + 1u;
    if (even == 0u) {
        even = 2u;
    }
    cord_barrier_local_store();
    cord_store_u32(seqlock, even);
}

static inline uint32_t cord_sim_seqlock_begin_read(const uint32_t* seqlock) {
    uint32_t s = cord_load_u32(seqlock);
    cord_barrier_local_load();
    return s;
}

static inline uint32_t cord_sim_seqlock_end_read(const uint32_t* seqlock) {
    cord_barrier_local_load();
    return cord_load_u32(seqlock);
}

static inline void cord_sim_words_store_release(uint32_t* dst, const uint32_t* words, size_t word_count) {
    size_t i;
    for (i = 0u; i < word_count; ++i) {
        cord_store_u32(dst + i, words[i]);
    }
}

static inline void cord_sim_words_load_acquire(uint32_t* words, const uint32_t* src, size_t word_count) {
    size_t i;
    for (i = 0u; i < word_count; ++i) {
        words[i] = cord_load_u32(src + i);
    }
}

#ifdef __cplusplus
}
#endif

#endif /* CORD_SIM_PLANT_PDI_H */
