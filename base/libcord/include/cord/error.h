/**
 * @file error.h
 * @brief CordOS 永久负返回码（cord_err_t）、32 位运行时故障码（cord_fault_code_t）与单调时钟接口。
 *
 * 唯一职责：冻结同步 API 返回码与平台分层故障码常量，不掺杂任何业务状态。
 */

#ifndef CORD_ERROR_H
#define CORD_ERROR_H

#include <stdint.h>

#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef int32_t cord_err_t;
typedef uint32_t cord_fault_code_t;

/* 成功 */
#define CORD_OK ((cord_err_t)0)

/* 通用 / 参数 / 系统错 (-1 .. -99) */
#define CORD_ERR_INVAL       ((cord_err_t)-1)
#define CORD_ERR_NOMEM       ((cord_err_t)-2)
#define CORD_ERR_NOENT       ((cord_err_t)-3)
#define CORD_ERR_PERM        ((cord_err_t)-4)
#define CORD_ERR_IO          ((cord_err_t)-5)
#define CORD_ERR_UNSUPPORTED ((cord_err_t)-6)
#define CORD_ERR_RANGE       ((cord_err_t)-7)

/* 并发 / 租约 / 会话 / 超时错 (-100 .. -199) */
#define CORD_ERR_BUSY            ((cord_err_t)-101)
#define CORD_ERR_AGAIN           ((cord_err_t)-102)
#define CORD_ERR_TIMEOUT         ((cord_err_t)-103)
#define CORD_ERR_SESSION_CHANGED ((cord_err_t)-104)
#define CORD_ERR_POOL_EXHAUSTED  ((cord_err_t)-105)
#define CORD_ERR_LEASE_EVICTED   ((cord_err_t)-106)
#define CORD_ERR_PEER_DEAD       ((cord_err_t)-107)
#define CORD_ERR_ACTIVE_LEASES   ((cord_err_t)-108)

/* ABI / 哈希 / 完整性错 (-200 .. -299) */
#define CORD_ERR_ABI_MISMATCH    ((cord_err_t)-201)
#define CORD_ERR_INCOMPAT_FLAGS  ((cord_err_t)-202)
#define CORD_ERR_LAYOUT_MISMATCH ((cord_err_t)-203)
#define CORD_ERR_SCHEMA_MISMATCH ((cord_err_t)-204)
#define CORD_ERR_CORRUPT         ((cord_err_t)-205)

/* 运行时分层 32 位故障码 (SEV[31:28] | SUBSYS[27:24] | GROUP[23:16] | CODE[15:0]) */
#define CORD_FAULT_NONE                  ((cord_fault_code_t)0x00000000u)
#define CORD_FAULT_RDT_CALIB_CORRUPT     ((cord_fault_code_t)0x42010001u)
#define CORD_FAULT_BUS_WKC_MISMATCH      ((cord_fault_code_t)0x43010001u)
#define CORD_FAULT_BUS_HEARTBEAT_LOST    ((cord_fault_code_t)0x43010002u)
#define CORD_FAULT_BUS_PERIPH_STALE      ((cord_fault_code_t)0x23020001u)
#define CORD_FAULT_DRV_OFFLINE           ((cord_fault_code_t)0x34010001u)
#define CORD_FAULT_DRV_OFFLINE_FATAL     ((cord_fault_code_t)0x44010001u)
#define CORD_FAULT_DRV_ENABLE_TIMEOUT    ((cord_fault_code_t)0x34010002u)
#define CORD_FAULT_DRV_VENDOR_UNMAPPED   ((cord_fault_code_t)0x34010004u)
#define CORD_FAULT_XFORM_SINGULARITY     ((cord_fault_code_t)0x35010001u)
#define CORD_FAULT_SAFETY_AXIS_TRIP      ((cord_fault_code_t)0x36010001u)
#define CORD_FAULT_SAFETY_CMD_STALE      ((cord_fault_code_t)0x36010002u)
#define CORD_FAULT_SAFETY_HW_ESTOP       ((cord_fault_code_t)0x46010001u)
#define CORD_FAULT_SAFETY_DOMAIN_LOST    ((cord_fault_code_t)0x46010002u)
#define CORD_FAULT_SAFETY_DEADLINE_WARN  ((cord_fault_code_t)0x26020001u)
#define CORD_FAULT_LINKD_PROXY_STALE     ((cord_fault_code_t)0x38010001u)
#define CORD_FAULT_SIM_LOCKSTEP_TIMEOUT  ((cord_fault_code_t)0x49010001u)

/**
 * @brief 将错误码转换为静态常量字符串描述（永不返回 NULL）。
 */
CORD_ABI_EXPORT const char* cord_err_str(int32_t err);

/**
 * @brief 返回单调时钟纳秒时间戳（Linux 侧唯一绑定 CLOCK_MONOTONIC）。
 */
CORD_ABI_EXPORT uint64_t cord_now_mono_ns(void);

#ifdef __cplusplus
}
#endif

#endif /* CORD_ERROR_H */
