/**
 * @file transport.h
 * @brief cord-linkd 抽象双车道（CTRL/BULK）传输插件接口与内置 socket 后端声明。
 *
 * 唯一职责：定义与具体网络库无关的发送/接收/关闭契约。CTRL 车道承载高频小包与 RPC，
 * BULK 车道承载低优大包（图像/点云）。发送采用 scatter-gather 零整帧拼接；
 * on_drop 回调在发送完成或传输关闭时恰好调用一次，用于归还 BLOB_POOL 租约。
 */

#ifndef CORD_LINKD_TRANSPORT_H
#define CORD_LINKD_TRANSPORT_H

#include "cord/wire.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_LINKD_LANE_CTRL 0u
#define CORD_LINKD_LANE_BULK 1u
#define CORD_LINKD_LANE_COUNT 2u

#define CORD_LINKD_NAPI_BUDGET 32u
#define CORD_LINKD_NAPI_BUDGET_BULK 4u
#define CORD_LINKD_KEY_MAX 128u

/* 微秒超时编码位：最高位为 1 时低 31 位表示微秒（供 ppoll 亚毫秒唤醒），否则表示毫秒（向后兼容） */
#define CORD_LINKD_TIMEOUT_US_FLAG 0x80000000u
#define CORD_LINKD_TIMEOUT_US(us) (CORD_LINKD_TIMEOUT_US_FLAG | ((uint32_t)(us) & 0x7FFFFFFFu))

typedef void (*cord_link_on_drop_fn)(void* arg);

/**
 * @brief 接收帧回调。payload 指针仅在本回调期间有效；返回非 0 表示接收方丢弃了该帧。
 */
typedef int32_t (*cord_link_frame_fn)(void* arg, uint32_t lane, const char* key, const cord_wire_hdr_t* hdr,
                                      const uint8_t* payload, uint32_t payload_bytes);

typedef struct cord_link_transport_cfg_s {
    const char* bind_addr;
    uint16_t ctrl_port;
    uint16_t bulk_port;
    const char* peer_addr;
    uint16_t peer_ctrl_port;
    uint16_t peer_bulk_port;
    uint32_t reconnect_interval_ms;
} cord_link_transport_cfg_t;

typedef struct cord_link_transport_ops_s {
    const char* name;
    /* 启动传输资源（内置 socket 后端在此创建监听套接字） */
    int32_t (*start)(void* ctx);
    /* 停止并强制触发全部在途 on_drop 回调（释放 BLOB_POOL 租约），随后断开连接 */
    void (*close)(void* ctx);
    /* 发送 96B 线头 + 多段载荷；无论成功、失败或关闭，on_drop 必被调用一次 */
    int32_t (*send_iov)(void* ctx, uint32_t lane, const char* key, const cord_wire_hdr_t* hdr,
                        const cord_wire_iov_t* payload_iov, uint32_t payload_iov_count,
                        cord_link_on_drop_fn on_drop, void* on_drop_arg);
    /* 单次轮询至多处理 budget 帧后立即让出（NAPI 有界预算） */
    int32_t (*recv_poll)(void* ctx, uint32_t lane, uint32_t budget, uint32_t timeout_ms,
                         cord_link_frame_fn on_frame, void* frame_arg);
    /* 当前在途（尚未触发 on_drop）的租约回调计数 */
    uint32_t (*active_leases)(const void* ctx);
    uint32_t (*is_connected)(const void* ctx, uint32_t lane);
} cord_link_transport_ops_t;

typedef struct cord_link_transport_s {
    const cord_link_transport_ops_t* ops;
    void* ctx;
} cord_link_transport_t;

/* 内置纯 C11 POSIX socket 双端口传输后端 */
int32_t cord_link_sock_create(cord_link_transport_t* out, const cord_link_transport_cfg_t* cfg);
void cord_link_sock_destroy(cord_link_transport_t* tr);

/* 可注入的伪传输（供单测验证关闭先触发 on_drop 的停机顺序） */
typedef struct cord_link_fake_transport_s cord_link_fake_transport_t;
cord_link_fake_transport_t* cord_link_fake_create(void);
void cord_link_fake_destroy(cord_link_fake_transport_t* fake);
cord_link_transport_t cord_link_fake_as_transport(cord_link_fake_transport_t* fake);
int32_t cord_link_fake_hold_lease(cord_link_fake_transport_t* fake, cord_link_on_drop_fn on_drop, void* arg);
uint32_t cord_link_fake_close_calls(const cord_link_fake_transport_t* fake);

#ifdef __cplusplus
}
#endif

#endif /* CORD_LINKD_TRANSPORT_H */
