/**
 * @file version.h
 * @brief CordOS ABI 版本号与 C11 / C++20 跨标准兼容宏。
 *
 * 唯一职责：提供跨编译器、跨语言（C11/C++20/RTOS/FFI）一致的对齐、
 * 静态断言、返回码强制检查与符号可见性宏，以及 ABI 版本常量。
 */

#ifndef CORD_VERSION_H
#define CORD_VERSION_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_ABI_MAJOR 0u
#define CORD_ABI_MINOR 1u
#define CORD_ABI_VERSION ((CORD_ABI_MAJOR << 16) | CORD_ABI_MINOR)

#if defined(__cplusplus)
#define CORD_ALIGNAS(n) alignas(n)
#define CORD_ALIGNOF(t) alignof(t)
#define CORD_STATIC_ASSERT(cond, msg) static_assert((cond), msg)
#else
#define CORD_ALIGNAS(n) _Alignas(n)
#define CORD_ALIGNOF(t) _Alignof(t)
#define CORD_STATIC_ASSERT(cond, msg) _Static_assert((cond), msg)
#endif

#if defined(__cplusplus) && (__cplusplus >= 201703L)
#define CORD_NODISCARD [[nodiscard]]
#elif defined(__GNUC__) || defined(__clang__)
#define CORD_NODISCARD __attribute__((warn_unused_result))
#else
#define CORD_NODISCARD
#endif

#if defined(__GNUC__) || defined(__clang__)
#define CORD_ABI_EXPORT __attribute__((visibility("default")))
#else
#define CORD_ABI_EXPORT
#endif

/**
 * @brief 返回运行时 libcord 库的 ABI 版本编码 ((MAJOR << 16) | MINOR)。
 */
CORD_ABI_EXPORT uint32_t cord_abi_version(void);

#ifdef __cplusplus
}
#endif

#endif /* CORD_VERSION_H */
