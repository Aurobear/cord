/**
 * @file barrier.h
 * @brief 三端无 RMW 内存屏障与 32/64 位原子加载存储原语（x86_64 / ARM64 / Cortex-M）。
 *
 * 唯一职责：显式区分本机共享内存（local_*）与跨核 Non-Cacheable 共享内存（ic_*）屏障，
 * 严禁在 ic_shm 路径产生 LL/SC 或 LSE RMW 指令。
 */

#ifndef CORD_BARRIER_H
#define CORD_BARRIER_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

static inline void cord_compiler_barrier(void) {
    __asm__ __volatile__("" ::: "memory");
}

/* 非 TSan 走显式硬件屏障；TSan 下由 load(ACQUIRE)/store(RELEASE) 传递 happens-before */
#define CORD_TSAN_FENCE_ACQ() ((void)0)
#define CORD_TSAN_FENCE_REL() ((void)0)
#define CORD_TSAN_FENCE_FULL() ((void)0)

#if defined(__SANITIZE_THREAD__)
#define CORD_LOAD_ORDER __ATOMIC_ACQUIRE
#define CORD_STORE_ORDER __ATOMIC_RELEASE
#else
#define CORD_LOAD_ORDER __ATOMIC_RELAXED
#define CORD_STORE_ORDER __ATOMIC_RELAXED
#endif

#if defined(__aarch64__)
static inline void cord_barrier_local_load(void) {
    CORD_TSAN_FENCE_ACQ();
    __asm__ __volatile__("dmb ishld" ::: "memory");
}
static inline void cord_barrier_local_store(void) {
    CORD_TSAN_FENCE_REL();
    __asm__ __volatile__("dmb ishst" ::: "memory");
}
static inline void cord_barrier_local_full(void) {
    CORD_TSAN_FENCE_FULL();
    __asm__ __volatile__("dmb ish" ::: "memory");
}
static inline void cord_barrier_ic_load(void) {
    CORD_TSAN_FENCE_ACQ();
    __asm__ __volatile__("dmb sy" ::: "memory");
}
static inline void cord_barrier_ic_store(void) {
    CORD_TSAN_FENCE_REL();
    __asm__ __volatile__("dsb st" ::: "memory");
}
static inline void cord_barrier_ic_full(void) {
    CORD_TSAN_FENCE_FULL();
    __asm__ __volatile__("dsb sy" ::: "memory");
}
static inline void cord_cpu_relax(void) {
    __asm__ __volatile__("yield" ::: "memory");
}
#elif defined(__arm__)
static inline void cord_barrier_local_load(void) {
    __asm__ __volatile__("dmb sy" ::: "memory");
}
static inline void cord_barrier_local_store(void) {
    __asm__ __volatile__("dmb sy" ::: "memory");
}
static inline void cord_barrier_local_full(void) {
    __asm__ __volatile__("dmb sy" ::: "memory");
}
static inline void cord_barrier_ic_load(void) {
    __asm__ __volatile__("dmb sy" ::: "memory");
}
static inline void cord_barrier_ic_store(void) {
    __asm__ __volatile__("dmb sy" ::: "memory");
}
static inline void cord_barrier_ic_full(void) {
    __asm__ __volatile__("dmb sy" ::: "memory");
}
static inline void cord_cpu_relax(void) {
    __asm__ __volatile__("yield" ::: "memory");
}
#elif defined(__x86_64__) || defined(__i386__)
static inline void cord_barrier_local_load(void) {
    CORD_TSAN_FENCE_ACQ();
    __asm__ __volatile__("" ::: "memory");
}
static inline void cord_barrier_local_store(void) {
    CORD_TSAN_FENCE_REL();
    __asm__ __volatile__("" ::: "memory");
}
static inline void cord_barrier_local_full(void) {
    CORD_TSAN_FENCE_FULL();
    __asm__ __volatile__("mfence" ::: "memory");
}
static inline void cord_barrier_ic_load(void) {
    CORD_TSAN_FENCE_ACQ();
    __asm__ __volatile__("lfence" ::: "memory");
}
static inline void cord_barrier_ic_store(void) {
    CORD_TSAN_FENCE_REL();
    __asm__ __volatile__("sfence" ::: "memory");
}
static inline void cord_barrier_ic_full(void) {
    CORD_TSAN_FENCE_FULL();
    __asm__ __volatile__("mfence" ::: "memory");
}
static inline void cord_cpu_relax(void) {
    __asm__ __volatile__("pause" ::: "memory");
}
#else
static inline void cord_barrier_local_load(void) {
    __sync_synchronize();
}
static inline void cord_barrier_local_store(void) {
    __sync_synchronize();
}
static inline void cord_barrier_local_full(void) {
    __sync_synchronize();
}
static inline void cord_barrier_ic_load(void) {
    __sync_synchronize();
}
static inline void cord_barrier_ic_store(void) {
    __sync_synchronize();
}
static inline void cord_barrier_ic_full(void) {
    __sync_synchronize();
}
static inline void cord_cpu_relax(void) {
    cord_compiler_barrier();
}
#endif

/* 纯单次对齐 load/store（不产生任何 RMW 独占指令，且与 TSan 原子语义兼容） */
static inline uint32_t cord_load_u32(const uint32_t* ptr) {
#if defined(__GNUC__) || defined(__clang__)
    return __atomic_load_n(ptr, CORD_LOAD_ORDER);
#else
    return *(const volatile uint32_t*)ptr;
#endif
}

static inline void cord_store_u32(uint32_t* ptr, uint32_t val) {
#if defined(__GNUC__) || defined(__clang__)
    __atomic_store_n(ptr, val, CORD_STORE_ORDER);
#else
    *(volatile uint32_t*)ptr = val;
#endif
}

static inline uint64_t cord_load_u64(const uint64_t* ptr) {
#if defined(__x86_64__) || defined(__aarch64__)
#if defined(__GNUC__) || defined(__clang__)
    return __atomic_load_n(ptr, CORD_LOAD_ORDER);
#else
    return *(const volatile uint64_t*)ptr;
#endif
#else
    const volatile uint32_t* p = (const volatile uint32_t*)ptr;
    uint32_t lo = p[0];
    uint32_t hi = p[1];
    return ((uint64_t)hi << 32) | (uint64_t)lo;
#endif
}

static inline void cord_store_u64(uint64_t* ptr, uint64_t val) {
#if defined(__x86_64__) || defined(__aarch64__)
#if defined(__GNUC__) || defined(__clang__)
    __atomic_store_n(ptr, val, CORD_STORE_ORDER);
#else
    *(volatile uint64_t*)ptr = val;
#endif
#else
    volatile uint32_t* p = (volatile uint32_t*)ptr;
    p[0] = (uint32_t)(val & 0xFFFFFFFFu);
    p[1] = (uint32_t)(val >> 32);
#endif
}

#ifdef __cplusplus
}
#endif

#endif /* CORD_BARRIER_H */
