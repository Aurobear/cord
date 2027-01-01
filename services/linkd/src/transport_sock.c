/**
 * @file transport_sock.c
 * @brief 纯 C11 POSIX socket 双端口传输后端（CTRL/BULK 独立套接字）与可注入伪传输。
 *
 * 唯一职责：实现抽象 cord_link_transport_ops_t：TCP 双端口独立连接、scatter-gather
 * sendmsg 零整帧拼接、显式非阻塞增量 RX 状态机、半帧超时保护、指数退避非阻塞建连、
 * NAPI 有界接收、以及发送完成/关闭时恰好一次的 on_drop。
 * 预留 #ifdef CORD_LINKD_HAS_ZENOH 条件编译接缝（无 zenoh-c 时本文件即可完整运行）。
 */

#include "cord/error.h"
#include "transport.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

#define SOCK_ADDR_MAX 64u
#define SOCK_MAX_PENDING 64u
#define SOCK_MAX_IOV 12u
#define SOCK_CONNECT_BACKOFF_MIN_MS 50u
#define SOCK_CONNECT_BACKOFF_MAX_MS 500u
#define SOCK_CTRL_SEND_TIMEOUT_MS 5
#define SOCK_BULK_TX_TIMEOUT_MS 1000u
#define SOCK_BULK_BUF_BYTES (512 * 1024)
#define SOCK_CTRL_DSCP_EF 0xB8 /* DSCP EF (46 << 2)，在共享链路/WiFi 上优先排队 */
#define SOCK_RX_TIMEOUT_CTRL_MS 100u
#define SOCK_RX_TIMEOUT_BULK_MS 1000u

typedef enum sock_rx_state_e {
    SOCK_RX_PREFIX = 0,
    SOCK_RX_KEY = 1,
    SOCK_RX_HDR = 2,
    SOCK_RX_PAYLOAD = 3
} sock_rx_state_t;

typedef struct sock_lane_s {
    uint16_t local_port;
    uint16_t peer_port;
    int listen_fd;
    int out_fd;
    int in_fd;
    int connecting_fd;
    uint32_t is_ctrl;
    uint32_t rx_state;
    uint32_t rx_off;
    uint32_t rx_key_len;
    uint64_t last_connect_ns;
    uint64_t connect_backoff_ns;
    uint64_t rx_start_ns;
    uint8_t rx_prefix[4];
    char rx_key[CORD_LINKD_KEY_MAX];
    cord_wire_hdr_t rx_hdr;
    uint8_t* rx_payload;
    uint8_t* tx_buf;
    size_t tx_cap;
    size_t tx_len;
    size_t tx_off;
    uint64_t tx_start_ns;
} sock_lane_t;

typedef struct sock_pending_s {
    uint32_t used;
    uint32_t done;
    cord_link_on_drop_fn cb;
    void* arg;
} sock_pending_t;

typedef struct sock_ctx_s {
    char bind_addr[SOCK_ADDR_MAX];
    char peer_addr[SOCK_ADDR_MAX];
    sock_lane_t lanes[CORD_LINKD_LANE_COUNT];
    pthread_mutex_t mu;
    uint64_t reconnect_interval_ns;
    uint32_t active_count;
    uint32_t closed;
    sock_pending_t pending[SOCK_MAX_PENDING];
} sock_ctx_t;

typedef struct sock_drop_list_s {
    cord_link_on_drop_fn cb[SOCK_MAX_PENDING];
    void* arg[SOCK_MAX_PENDING];
    uint32_t count;
} sock_drop_list_t;

static uint64_t now_ns(void) { return cord_now_mono_ns(); }

static uint64_t backoff_ms_to_ns(uint64_t ms) { return ms * 1000000ULL; }

static int set_nonblock(int fd) {
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0) {
        return -1;
    }
    return fcntl(fd, F_SETFL, flags | O_NONBLOCK);
}

static int set_cloexec(int fd) {
    int flags = fcntl(fd, F_GETFD, 0);
    if (flags < 0) {
        return -1;
    }
    return fcntl(fd, F_SETFD, flags | FD_CLOEXEC);
}

static void set_nodelay(int fd, uint32_t is_ctrl) {
    if (is_ctrl != 0u) {
        int one = 1;
        int tos = SOCK_CTRL_DSCP_EF;
        (void)setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, (socklen_t)sizeof(one));
#ifdef TCP_QUICKACK
        (void)setsockopt(fd, IPPROTO_TCP, TCP_QUICKACK, &one, (socklen_t)sizeof(one));
#endif
        (void)setsockopt(fd, IPPROTO_IP, IP_TOS, &tos, (socklen_t)sizeof(tos));
    }
}

static void set_keepalive(int fd) {
    int one = 1;
    int idle = 2;
    int intvl = 1;
    int cnt = 3;
    (void)setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, (socklen_t)sizeof(one));
    (void)setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, (socklen_t)sizeof(idle));
    (void)setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, (socklen_t)sizeof(intvl));
    (void)setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &cnt, (socklen_t)sizeof(cnt));
}

static void set_bulk_buffers(int fd, uint32_t is_ctrl) {
    if (is_ctrl == 0u) {
        int buf = SOCK_BULK_BUF_BYTES;
        (void)setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &buf, (socklen_t)sizeof(buf));
        (void)setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &buf, (socklen_t)sizeof(buf));
    }
}

static int configure_stream_fd(int fd, uint32_t is_ctrl) {
    if (set_cloexec(fd) != 0 || set_nonblock(fd) != 0) {
        return -1;
    }
    set_nodelay(fd, is_ctrl);
    set_bulk_buffers(fd, is_ctrl);
    set_keepalive(fd);
    return 0;
}

static int fill_addr(const char* ip, uint16_t port, struct sockaddr_in* out) {
    memset(out, 0, sizeof(*out));
    out->sin_family = AF_INET;
    out->sin_port = htons(port);
    return inet_pton(AF_INET, ip, &out->sin_addr) == 1 ? 0 : -1;
}

static int32_t open_listener(const char* bind_addr, uint16_t port, uint32_t is_ctrl) {
    int fd;
    int one = 1;
    struct sockaddr_in addr;

    if (fill_addr(bind_addr, port, &addr) != 0) {
        return -1;
    }
    fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        return -1;
    }
    if (set_cloexec(fd) != 0 || set_nonblock(fd) != 0) {
        (void)close(fd);
        return -1;
    }
    (void)setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, (socklen_t)sizeof(one));
    set_bulk_buffers(fd, is_ctrl);
    set_keepalive(fd);
    if (bind(fd, (const struct sockaddr*)&addr, (socklen_t)sizeof(addr)) != 0 || listen(fd, 4) != 0) {
        (void)close(fd);
        return -1;
    }
    return fd;
}

static void rx_reset(sock_lane_t* lane) {
    if (lane == NULL) {
        return;
    }
    free(lane->rx_payload);
    lane->rx_payload = NULL;
    lane->rx_state = (uint32_t)SOCK_RX_PREFIX;
    lane->rx_off = 0u;
    lane->rx_key_len = 0u;
    lane->rx_start_ns = 0u;
}

static void close_in_fd(sock_lane_t* lane) {
    if (lane == NULL) {
        return;
    }
    if (lane->in_fd >= 0) {
        (void)shutdown(lane->in_fd, SHUT_RDWR);
        (void)close(lane->in_fd);
        lane->in_fd = -1;
    }
    rx_reset(lane);
}

static void tx_reset(sock_lane_t* lane, int free_buf) {
    if (lane == NULL) {
        return;
    }
    lane->tx_len = 0u;
    lane->tx_off = 0u;
    lane->tx_start_ns = 0u;
    if (free_buf != 0) {
        free(lane->tx_buf);
        lane->tx_buf = NULL;
        lane->tx_cap = 0u;
    }
}

static void close_out_fd(sock_lane_t* lane) {
    if (lane == NULL) {
        return;
    }
    if (lane->out_fd >= 0) {
        (void)shutdown(lane->out_fd, SHUT_RDWR);
        (void)close(lane->out_fd);
        lane->out_fd = -1;
    }
    tx_reset(lane, 0);
}

static void fail_connect(sock_lane_t* lane, uint64_t now) {
    uint64_t next_ms;
    lane->last_connect_ns = now;
    if (lane->connect_backoff_ns < backoff_ms_to_ns(SOCK_CONNECT_BACKOFF_MIN_MS)) {
        lane->connect_backoff_ns = backoff_ms_to_ns(SOCK_CONNECT_BACKOFF_MIN_MS);
        return;
    }
    next_ms = lane->connect_backoff_ns / 1000000ULL;
    next_ms *= 2ULL;
    if (next_ms > SOCK_CONNECT_BACKOFF_MAX_MS) {
        next_ms = SOCK_CONNECT_BACKOFF_MAX_MS;
    }
    lane->connect_backoff_ns = backoff_ms_to_ns(next_ms);
}

static void connect_complete(sock_ctx_t* ctx, sock_lane_t* lane) {
    int fd;
    int err = 0;
    socklen_t err_len = (socklen_t)sizeof(err);
    uint64_t now;

    (void)ctx;
    if (lane->connecting_fd < 0) {
        return;
    }
    fd = lane->connecting_fd;
    if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &err_len) != 0 || err != 0) {
        (void)close(fd);
        lane->connecting_fd = -1;
        now = now_ns();
        fail_connect(lane, now);
        return;
    }
    lane->connecting_fd = -1;
    lane->out_fd = fd;
    lane->connect_backoff_ns = 0u;
}

static void ensure_connected(sock_ctx_t* ctx, uint32_t lane_idx) {
    sock_lane_t* lane = &ctx->lanes[lane_idx];
    uint64_t now = now_ns();
    int fd;
    struct sockaddr_in addr;

    if (lane->out_fd >= 0) {
        return;
    }
    if (lane->connecting_fd >= 0) {
        struct pollfd pfd;
        int pr;
        pfd.fd = lane->connecting_fd;
        pfd.events = POLLOUT;
        pfd.revents = 0;
        pr = poll(&pfd, 1, 0);
        if (pr > 0 && (pfd.revents & (POLLOUT | POLLERR | POLLHUP)) != 0) {
            connect_complete(ctx, lane);
        }
        if (lane->out_fd >= 0 || lane->connecting_fd >= 0) {
            return;
        }
    }
    {
        uint64_t backoff = lane->connect_backoff_ns;
        if (backoff < backoff_ms_to_ns(SOCK_CONNECT_BACKOFF_MIN_MS)) {
            backoff = backoff_ms_to_ns(SOCK_CONNECT_BACKOFF_MIN_MS);
        }
        if (lane->last_connect_ns != 0u && now < lane->last_connect_ns + backoff) {
            return;
        }
    }
    if (fill_addr(ctx->peer_addr, lane->peer_port, &addr) != 0) {
        fail_connect(lane, now);
        return;
    }
    fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        fail_connect(lane, now);
        return;
    }
    if (configure_stream_fd(fd, lane->is_ctrl) != 0) {
        (void)close(fd);
        fail_connect(lane, now);
        return;
    }
    if (connect(fd, (const struct sockaddr*)&addr, (socklen_t)sizeof(addr)) == 0) {
        lane->out_fd = fd;
        lane->connecting_fd = -1;
        lane->connect_backoff_ns = 0u;
        return;
    }
    if (errno == EINPROGRESS || errno == EINTR) {
        lane->connecting_fd = fd;
        return;
    }
    (void)close(fd);
    fail_connect(lane, now_ns());
}

static int ctx_is_closed(sock_ctx_t* ctx) {
    int closed;
    (void)pthread_mutex_lock(&ctx->mu);
    closed = (int)ctx->closed;
    (void)pthread_mutex_unlock(&ctx->mu);
    return closed;
}

static uint32_t read_be32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24u) | ((uint32_t)p[1] << 16u) | ((uint32_t)p[2] << 8u) | (uint32_t)p[3];
}

static void write_be32(uint8_t* p, uint32_t val) {
    p[0] = (uint8_t)((val >> 24u) & 0xFFu);
    p[1] = (uint8_t)((val >> 16u) & 0xFFu);
    p[2] = (uint8_t)((val >> 8u) & 0xFFu);
    p[3] = (uint8_t)(val & 0xFFu);
}

static int pending_register(sock_ctx_t* ctx, cord_link_on_drop_fn cb, void* arg) {
    uint32_t i;
    if (cb == NULL) {
        return -1;
    }
    (void)pthread_mutex_lock(&ctx->mu);
    for (i = 0u; i < SOCK_MAX_PENDING; ++i) {
        if (ctx->pending[i].used == 0u) {
            ctx->pending[i].used = 1u;
            ctx->pending[i].done = 0u;
            ctx->pending[i].cb = cb;
            ctx->pending[i].arg = arg;
            ctx->active_count += 1u;
            (void)pthread_mutex_unlock(&ctx->mu);
            return (int)i;
        }
    }
    (void)pthread_mutex_unlock(&ctx->mu);
    return -1;
}

static void pending_finish(sock_ctx_t* ctx, int idx) {
    cord_link_on_drop_fn cb = NULL;
    void* arg = NULL;

    if (idx < 0) {
        return;
    }
    (void)pthread_mutex_lock(&ctx->mu);
    if (ctx->pending[idx].used != 0u) {
        if (ctx->pending[idx].done == 0u) {
            ctx->pending[idx].done = 1u;
            ctx->active_count -= 1u;
            cb = ctx->pending[idx].cb;
            arg = ctx->pending[idx].arg;
        }
        ctx->pending[idx].used = 0u;
    }
    (void)pthread_mutex_unlock(&ctx->mu);
    if (cb != NULL) {
        cb(arg);
    }
}

/* 非阻塞推进 BULK 未写完的半帧尾缓冲；返回 0=空闲/已排空，1=仍在排空，-1=错误/超时已断链 */
static int bulk_tx_flush(sock_ctx_t* ctx, sock_lane_t* lane) {
    if (lane == NULL || lane->is_ctrl != 0u || lane->tx_len == 0u) {
        return 0;
    }
    if (lane->out_fd < 0 || ctx_is_closed(ctx) != 0) {
        tx_reset(lane, 0);
        return -1;
    }
    while (lane->tx_off < lane->tx_len) {
        ssize_t n = send(lane->out_fd, lane->tx_buf + lane->tx_off, lane->tx_len - lane->tx_off, MSG_NOSIGNAL);
        if (n > 0) {
            lane->tx_off += (size_t)n;
            continue;
        }
        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            uint64_t now = now_ns();
            if (lane->tx_start_ns != 0u &&
                now > lane->tx_start_ns + (uint64_t)SOCK_BULK_TX_TIMEOUT_MS * 1000000ULL) {
                close_out_fd(lane);
                return -1;
            }
            return 1;
        }
        close_out_fd(lane);
        return -1;
    }
    tx_reset(lane, 0);
    return 0;
}

static int bulk_tx_stash_tail(sock_lane_t* lane, const struct iovec* vec, uint32_t vec_count,
                              uint32_t first, size_t off, size_t remain) {
    size_t pos = 0u;
    uint32_t i;

    if (remain == 0u) {
        return 0;
    }
    if (remain > lane->tx_cap) {
        uint8_t* grown = (uint8_t*)realloc(lane->tx_buf, remain);
        if (grown == NULL) {
            return -1;
        }
        lane->tx_buf = grown;
        lane->tx_cap = remain;
    }
    for (i = first; i < vec_count; ++i) {
        size_t start = (i == first) ? off : 0u;
        if (vec[i].iov_len <= start) {
            continue;
        }
        {
            size_t chunk = vec[i].iov_len - start;
            memcpy(lane->tx_buf + pos, (const uint8_t*)vec[i].iov_base + start, chunk);
            pos += chunk;
        }
    }
    lane->tx_len = pos;
    lane->tx_off = 0u;
    lane->tx_start_ns = now_ns();
    return 0;
}

static int32_t send_all_vec(sock_ctx_t* ctx, uint32_t lane_idx, struct iovec* vec, uint32_t vec_count,
                            size_t total) {
    size_t sent = 0u;
    uint32_t first = 0u;
    size_t off = 0u;
    sock_lane_t* lane = &ctx->lanes[lane_idx];

    if (lane->is_ctrl == 0u) {
        int flush_rc = bulk_tx_flush(ctx, lane);
        if (flush_rc > 0) {
            /* 上一帧尾字节仍在内核异步排空，新 BULK 帧立即按背压丢弃，不阻塞 CTRL 也不拆链 */
            return CORD_ERR_AGAIN;
        }
        if (flush_rc < 0) {
            return CORD_ERR_IO;
        }
    }

    while (sent < total) {
        struct msghdr msg;
        struct iovec cur[SOCK_MAX_IOV];
        uint32_t count = 0u;
        uint32_t i;
        ssize_t n;
        int fd = lane->out_fd;

        if (fd < 0) {
            return CORD_ERR_IO;
        }
        if (ctx_is_closed(ctx) != 0) {
            return CORD_ERR_IO;
        }
        memset(&msg, 0, sizeof(msg));
        for (i = first; i < vec_count && count < SOCK_MAX_IOV; ++i) {
            size_t start = (i == first) ? off : 0u;
            if (vec[i].iov_len <= start) {
                continue;
            }
            cur[count].iov_base = (uint8_t*)vec[i].iov_base + start;
            cur[count].iov_len = vec[i].iov_len - start;
            count += 1u;
        }
        if (count == 0u) {
            return CORD_OK;
        }
        msg.msg_iov = cur;
        msg.msg_iovlen = (size_t)count;
        n = sendmsg(fd, &msg, MSG_NOSIGNAL);
        if (n > 0) {
            size_t consumed = (size_t)n;
            sent += consumed;
            while (consumed > 0u && first < vec_count) {
                size_t avail = vec[first].iov_len - off;
                if (consumed >= avail) {
                    consumed -= avail;
                    first += 1u;
                    off = 0u;
                } else {
                    off += consumed;
                    consumed = 0u;
                }
            }
            continue;
        }
        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            if (lane->is_ctrl == 0u) {
                /* 未写任何字节：直接丢弃本帧，连接完整保留 */
                if (sent == 0u) {
                    return CORD_ERR_AGAIN;
                }
                /* 已写出部分字节：仅暂存尾字节供后续循环非阻塞续写，立即释放 SHM 租约，绝不拆链也不阻塞 CTRL */
                if (bulk_tx_stash_tail(lane, vec, vec_count, first, off, total - sent) != 0) {
                    close_out_fd(lane);
                    return CORD_ERR_NOMEM;
                }
                return CORD_OK;
            }
            {
                struct pollfd pfd;
                uint64_t deadline = now_ns() + (uint64_t)SOCK_CTRL_SEND_TIMEOUT_MS * 1000000ULL;
                for (;;) {
                    uint64_t now = now_ns();
                    int remain_ms;
                    if (now >= deadline) {
                        close_out_fd(lane);
                        return CORD_ERR_TIMEOUT;
                    }
                    remain_ms = (int)((deadline - now) / 1000000ULL);
                    if (remain_ms <= 0) {
                        remain_ms = 1;
                    }
                    pfd.fd = fd;
                    pfd.events = POLLOUT;
                    pfd.revents = 0;
                    if (poll(&pfd, 1, remain_ms) <= 0) {
                        close_out_fd(lane);
                        return CORD_ERR_TIMEOUT;
                    }
                    if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
                        close_out_fd(lane);
                        return CORD_ERR_IO;
                    }
                    break;
                }
            }
            continue;
        }
        close_out_fd(lane);
        return CORD_ERR_IO;
    }
    return CORD_OK;
}

static int32_t sock_send_iov(void* vctx, uint32_t lane_idx, const char* key, const cord_wire_hdr_t* hdr,
                             const cord_wire_iov_t* payload_iov, uint32_t payload_iov_count,
                             cord_link_on_drop_fn on_drop, void* on_drop_arg) {
    sock_ctx_t* ctx = (sock_ctx_t*)vctx;
    uint8_t keybuf[4u + CORD_LINKD_KEY_MAX];
    struct iovec vec[2u + CORD_LINKD_KEY_MAX];
    uint32_t vec_count = 0u;
    uint32_t i;
    size_t key_len;
    size_t total = 0u;
    uint64_t payload_sum = 0u;
    int pending_idx = -1;
    int32_t rc;

    if (ctx == NULL || hdr == NULL || key == NULL || lane_idx >= CORD_LINKD_LANE_COUNT ||
        payload_iov_count > (SOCK_MAX_IOV - 2u) || (payload_iov == NULL && payload_iov_count != 0u)) {
        if (on_drop != NULL) {
            on_drop(on_drop_arg);
        }
        return CORD_ERR_INVAL;
    }
    if (ctx_is_closed(ctx) != 0) {
        if (on_drop != NULL) {
            on_drop(on_drop_arg);
        }
        return CORD_ERR_IO;
    }
    key_len = strlen(key);
    if (key_len == 0u || key_len >= CORD_LINKD_KEY_MAX) {
        if (on_drop != NULL) {
            on_drop(on_drop_arg);
        }
        return CORD_ERR_INVAL;
    }
    for (i = 0u; i < payload_iov_count; ++i) {
        if (payload_iov[i].base == NULL && payload_iov[i].len > 0u) {
            if (on_drop != NULL) {
                on_drop(on_drop_arg);
            }
            return CORD_ERR_INVAL;
        }
        payload_sum += (uint64_t)payload_iov[i].len;
    }
    if (payload_sum != (uint64_t)hdr->payload_bytes || hdr->payload_bytes > CORD_WIRE_MAX_PAYLOAD) {
        if (on_drop != NULL) {
            on_drop(on_drop_arg);
        }
        return CORD_ERR_INVAL;
    }
    ensure_connected(ctx, lane_idx);
    if (ctx->lanes[lane_idx].out_fd < 0) {
        if (on_drop != NULL) {
            on_drop(on_drop_arg);
        }
        return CORD_ERR_AGAIN;
    }
    if (on_drop != NULL) {
        pending_idx = pending_register(ctx, on_drop, on_drop_arg);
        if (pending_idx < 0) {
            on_drop(on_drop_arg);
            return CORD_ERR_BUSY;
        }
    }
    write_be32(keybuf, (uint32_t)key_len);
    memcpy(keybuf + 4u, key, key_len);
    vec[vec_count].iov_base = keybuf;
    vec[vec_count].iov_len = 4u + key_len;
    vec_count += 1u;
    total += 4u + key_len;
    vec[vec_count].iov_base = (void*)(uintptr_t)hdr;
    vec[vec_count].iov_len = sizeof(*hdr);
    vec_count += 1u;
    total += sizeof(*hdr);
    for (i = 0u; i < payload_iov_count; ++i) {
        if (payload_iov[i].base == NULL || payload_iov[i].len == 0u) {
            continue;
        }
        vec[vec_count].iov_base = (void*)(uintptr_t)payload_iov[i].base;
        vec[vec_count].iov_len = (size_t)payload_iov[i].len;
        vec_count += 1u;
        total += (size_t)payload_iov[i].len;
    }
    rc = send_all_vec(ctx, lane_idx, vec, vec_count, total);
    pending_finish(ctx, pending_idx);
    return rc;
}

static int32_t rx_dispatch(sock_lane_t* lane, cord_link_frame_fn on_frame, void* frame_arg) {
    uint32_t lane_id = (lane->is_ctrl != 0u) ? CORD_LINKD_LANE_CTRL : CORD_LINKD_LANE_BULK;
    int32_t cb_rc = on_frame(frame_arg, lane_id, lane->rx_key, &lane->rx_hdr, lane->rx_payload,
                             lane->rx_hdr.payload_bytes);
    (void)cb_rc;
    free(lane->rx_payload);
    lane->rx_payload = NULL;
    lane->rx_state = (uint32_t)SOCK_RX_PREFIX;
    lane->rx_off = 0u;
    lane->rx_key_len = 0u;
    lane->rx_start_ns = 0u;
    return 0;
}

/* 返回 0 继续，-1 连接错误/对端关闭，-2 协议损坏，-3 内存不足 */
static int rx_consume(sock_lane_t* lane, cord_link_frame_fn on_frame, void* frame_arg, uint32_t budget,
                      uint32_t* frames_io) {
    while (*frames_io < budget) {
        uint8_t* dst;
        size_t need;
        ssize_t n;

        switch ((sock_rx_state_t)lane->rx_state) {
        case SOCK_RX_PREFIX:
            need = sizeof(lane->rx_prefix);
            dst = lane->rx_prefix;
            break;
        case SOCK_RX_KEY:
            need = (size_t)lane->rx_key_len;
            dst = (uint8_t*)lane->rx_key;
            break;
        case SOCK_RX_HDR:
            need = sizeof(lane->rx_hdr);
            dst = (uint8_t*)&lane->rx_hdr;
            break;
        case SOCK_RX_PAYLOAD:
            need = (size_t)lane->rx_hdr.payload_bytes;
            dst = lane->rx_payload;
            break;
        default:
            return -2;
        }
        if (lane->rx_off < need) {
            n = recv(lane->in_fd, dst + lane->rx_off, need - lane->rx_off, 0);
            if (n > 0) {
                if (lane->rx_start_ns == 0u) {
                    lane->rx_start_ns = now_ns();
                }
                lane->rx_off += (uint32_t)n;
                if (lane->rx_off < need) {
                    continue;
                }
            } else if (n == 0) {
                return -1;
            } else {
                if (errno == EINTR) {
                    continue;
                }
                if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    return 0;
                }
                return -1;
            }
        }
        switch ((sock_rx_state_t)lane->rx_state) {
        case SOCK_RX_PREFIX:
            lane->rx_key_len = read_be32(lane->rx_prefix);
            if (lane->rx_key_len == 0u || lane->rx_key_len >= CORD_LINKD_KEY_MAX) {
                return -2;
            }
            lane->rx_state = (uint32_t)SOCK_RX_KEY;
            lane->rx_off = 0u;
            break;
        case SOCK_RX_KEY:
            lane->rx_key[lane->rx_key_len] = '\0';
            lane->rx_state = (uint32_t)SOCK_RX_HDR;
            lane->rx_off = 0u;
            break;
        case SOCK_RX_HDR:
            if (lane->rx_hdr.magic != CORD_WIRE_MAGIC || lane->rx_hdr.version != (uint8_t)CORD_WIRE_VERSION ||
                lane->rx_hdr.payload_bytes > CORD_WIRE_MAX_PAYLOAD) {
                return -2;
            }
            if (lane->rx_hdr.payload_bytes > 0u) {
                lane->rx_payload = (uint8_t*)malloc((size_t)lane->rx_hdr.payload_bytes);
                if (lane->rx_payload == NULL) {
                    return -3;
                }
                lane->rx_state = (uint32_t)SOCK_RX_PAYLOAD;
                lane->rx_off = 0u;
            } else {
                (void)rx_dispatch(lane, on_frame, frame_arg);
                *frames_io += 1u;
            }
            break;
        case SOCK_RX_PAYLOAD:
            (void)rx_dispatch(lane, on_frame, frame_arg);
            *frames_io += 1u;
            break;
        default:
            return -2;
        }
    }
    return 0;
}

static int rx_check_timeout(sock_lane_t* lane, uint64_t now) {
    uint64_t timeout_ns;
    if (lane->in_fd < 0 || lane->rx_start_ns == 0u ||
        (lane->rx_state == (uint32_t)SOCK_RX_PREFIX && lane->rx_off == 0u)) {
        return 0;
    }
    timeout_ns = (lane->is_ctrl != 0u ? SOCK_RX_TIMEOUT_CTRL_MS : SOCK_RX_TIMEOUT_BULK_MS) * 1000000ULL;
    if (now >= lane->rx_start_ns + timeout_ns) {
        close_in_fd(lane);
        return 1;
    }
    return 0;
}

static void accept_incoming(sock_lane_t* lane) {
    for (;;) {
        int fd = accept(lane->listen_fd, NULL, NULL);
        if (fd < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }
        if (configure_stream_fd(fd, lane->is_ctrl) != 0) {
            (void)close(fd);
            continue;
        }
        if (lane->in_fd >= 0) {
            close_in_fd(lane);
        }
        lane->in_fd = fd;
        rx_reset(lane);
    }
}

static int32_t sock_recv_poll(void* vctx, uint32_t lane_idx, uint32_t budget, uint32_t timeout_ms,
                              cord_link_frame_fn on_frame, void* frame_arg) {
    sock_ctx_t* ctx = (sock_ctx_t*)vctx;
    sock_lane_t* lane;
    uint32_t frames = 0u;

    if (ctx == NULL || on_frame == NULL || lane_idx >= CORD_LINKD_LANE_COUNT) {
        return CORD_ERR_INVAL;
    }
    lane = &ctx->lanes[lane_idx];
    if (budget == 0u) {
        budget = (lane->is_ctrl != 0u) ? CORD_LINKD_NAPI_BUDGET : CORD_LINKD_NAPI_BUDGET_BULK;
    }
    if (ctx_is_closed(ctx) != 0) {
        return CORD_ERR_IO;
    }
    ensure_connected(ctx, lane_idx);
    if (lane->is_ctrl == 0u) {
        (void)bulk_tx_flush(ctx, lane);
    }
    while (frames < budget) {
        struct pollfd pfds[3];
        uint32_t pcount = 0u;
        int listen_pos = -1;
        int in_pos = -1;
        int conn_pos = -1;
        uint32_t wait_spec = (frames == 0u) ? timeout_ms : 0u;
        int pr;
        int old_in_fd;

        if (ctx_is_closed(ctx) != 0) {
            return CORD_ERR_IO;
        }
        (void)rx_check_timeout(lane, now_ns());
        if (lane->in_fd < 0 && lane->listen_fd < 0 && lane->connecting_fd < 0) {
            return (frames == 0u) ? CORD_ERR_IO : (int32_t)frames;
        }
        if (lane->listen_fd >= 0) {
            listen_pos = (int)pcount;
            pfds[pcount].fd = lane->listen_fd;
            pfds[pcount].events = POLLIN;
            pfds[pcount].revents = 0;
            pcount += 1u;
        }
        old_in_fd = lane->in_fd;
        if (lane->in_fd >= 0) {
            in_pos = (int)pcount;
            pfds[pcount].fd = lane->in_fd;
            pfds[pcount].events = POLLIN;
            pfds[pcount].revents = 0;
            pcount += 1u;
        }
        if (lane->connecting_fd >= 0) {
            conn_pos = (int)pcount;
            pfds[pcount].fd = lane->connecting_fd;
            pfds[pcount].events = POLLOUT;
            pfds[pcount].revents = 0;
            pcount += 1u;
        }
        if (pcount == 0u) {
            return (frames == 0u) ? CORD_ERR_IO : (int32_t)frames;
        }
        if ((wait_spec & CORD_LINKD_TIMEOUT_US_FLAG) != 0u) {
            uint32_t wait_us = wait_spec & 0x7FFFFFFFu;
            struct timespec ts;
            ts.tv_sec = (time_t)(wait_us / 1000000u);
            ts.tv_nsec = (long)((wait_us % 1000000u) * 1000u);
            pr = ppoll(pfds, (nfds_t)pcount, &ts, NULL);
        } else {
            pr = poll(pfds, (nfds_t)pcount, (int)wait_spec);
        }
        if (pr < 0) {
            if (errno == EINTR) {
                continue;
            }
            return CORD_ERR_IO;
        }
        if (pr == 0) {
            (void)rx_check_timeout(lane, now_ns());
            break;
        }
        if (conn_pos >= 0 && (pfds[conn_pos].revents & (POLLOUT | POLLERR | POLLHUP | POLLNVAL)) != 0) {
            connect_complete(ctx, lane);
        }
        if (listen_pos >= 0 && (pfds[listen_pos].revents & POLLIN) != 0) {
            accept_incoming(lane);
            if (lane->in_fd != old_in_fd) {
                rx_reset(lane);
                continue;
            }
        }
        if (in_pos >= 0 && (pfds[in_pos].revents & (POLLIN | POLLHUP | POLLERR)) != 0) {
            int r = rx_consume(lane, on_frame, frame_arg, budget, &frames);
            if (r != 0) {
                close_in_fd(lane);
                return (int32_t)frames;
            }
            if (frames >= budget) {
                break;
            }
            if (frames == 0u) {
                break;
            }
            continue;
        }
        if (frames == 0u) {
            break;
        }
    }
    return (int32_t)frames;
}

static uint32_t sock_active_leases(const void* vctx) {
    sock_ctx_t* ctx = (sock_ctx_t*)vctx;
    uint32_t count;
    if (ctx == NULL) {
        return 0u;
    }
    (void)pthread_mutex_lock(&ctx->mu);
    count = ctx->active_count;
    (void)pthread_mutex_unlock(&ctx->mu);
    return count;
}

static uint32_t sock_is_connected(const void* vctx, uint32_t lane_idx) {
    const sock_ctx_t* ctx = (const sock_ctx_t*)vctx;
    if (ctx == NULL || lane_idx >= CORD_LINKD_LANE_COUNT) {
        return 0u;
    }
    return (ctx->lanes[lane_idx].out_fd >= 0 && ctx->lanes[lane_idx].in_fd >= 0) ? 1u : 0u;
}

static void sock_close(void* vctx) {
    sock_ctx_t* ctx = (sock_ctx_t*)vctx;
    sock_drop_list_t drops;
    uint32_t i;

    if (ctx == NULL) {
        return;
    }
    memset(&drops, 0, sizeof(drops));
    (void)pthread_mutex_lock(&ctx->mu);
    if (ctx->closed != 0u) {
        (void)pthread_mutex_unlock(&ctx->mu);
        return;
    }
    ctx->closed = 1u;
    for (i = 0u; i < SOCK_MAX_PENDING; ++i) {
        if (ctx->pending[i].used != 0u && ctx->pending[i].done == 0u) {
            ctx->pending[i].done = 1u;
            if (ctx->active_count > 0u) {
                ctx->active_count -= 1u;
            }
            if (drops.count < SOCK_MAX_PENDING) {
                drops.cb[drops.count] = ctx->pending[i].cb;
                drops.arg[drops.count] = ctx->pending[i].arg;
                drops.count += 1u;
            }
        }
    }
    for (i = 0u; i < CORD_LINKD_LANE_COUNT; ++i) {
        sock_lane_t* lane = &ctx->lanes[i];
        if (lane->listen_fd >= 0) {
            (void)shutdown(lane->listen_fd, SHUT_RDWR);
            (void)close(lane->listen_fd);
            lane->listen_fd = -1;
        }
        if (lane->out_fd >= 0) {
            (void)shutdown(lane->out_fd, SHUT_RDWR);
            (void)close(lane->out_fd);
            lane->out_fd = -1;
        }
        if (lane->connecting_fd >= 0) {
            (void)shutdown(lane->connecting_fd, SHUT_RDWR);
            (void)close(lane->connecting_fd);
            lane->connecting_fd = -1;
        }
        if (lane->in_fd >= 0) {
            (void)shutdown(lane->in_fd, SHUT_RDWR);
            (void)close(lane->in_fd);
            lane->in_fd = -1;
        }
        rx_reset(lane);
        tx_reset(lane, 1);
    }
    (void)pthread_mutex_unlock(&ctx->mu);
    for (i = 0u; i < drops.count; ++i) {
        if (drops.cb[i] != NULL) {
            drops.cb[i](drops.arg[i]);
        }
    }
}

static int32_t sock_start(void* vctx) {
    sock_ctx_t* ctx = (sock_ctx_t*)vctx;
    uint32_t i;
    if (ctx == NULL) {
        return CORD_ERR_INVAL;
    }
    for (i = 0u; i < CORD_LINKD_LANE_COUNT; ++i) {
        sock_lane_t* lane = &ctx->lanes[i];
        lane->listen_fd = open_listener(ctx->bind_addr, lane->local_port, lane->is_ctrl);
        if (lane->listen_fd < 0) {
            sock_close(ctx);
            return CORD_ERR_IO;
        }
    }
    for (i = 0u; i < CORD_LINKD_LANE_COUNT; ++i) {
        ensure_connected(ctx, i);
    }
    return CORD_OK;
}

static const cord_link_transport_ops_t g_sock_ops = {
    "socket-dual-port", sock_start,         sock_close,        sock_send_iov,
    sock_recv_poll,     sock_active_leases, sock_is_connected,
};

int32_t cord_link_sock_create(cord_link_transport_t* out, const cord_link_transport_cfg_t* cfg) {
    sock_ctx_t* ctx;
    size_t i;

    if (out == NULL || cfg == NULL || cfg->bind_addr == NULL || cfg->peer_addr == NULL) {
        return CORD_ERR_INVAL;
    }
    if (strlen(cfg->bind_addr) >= SOCK_ADDR_MAX || strlen(cfg->peer_addr) >= SOCK_ADDR_MAX) {
        return CORD_ERR_RANGE;
    }
    ctx = (sock_ctx_t*)calloc(1u, sizeof(*ctx));
    if (ctx == NULL) {
        return CORD_ERR_NOMEM;
    }
    if (pthread_mutex_init(&ctx->mu, NULL) != 0) {
        free(ctx);
        return CORD_ERR_IO;
    }
    memcpy(ctx->bind_addr, cfg->bind_addr, strlen(cfg->bind_addr) + 1u);
    memcpy(ctx->peer_addr, cfg->peer_addr, strlen(cfg->peer_addr) + 1u);
    ctx->reconnect_interval_ns =
        (uint64_t)(cfg->reconnect_interval_ms == 0u ? 20u : cfg->reconnect_interval_ms) * 1000000ULL;
    ctx->lanes[0].local_port = cfg->ctrl_port;
    ctx->lanes[0].peer_port = cfg->peer_ctrl_port;
    ctx->lanes[0].is_ctrl = 1u;
    ctx->lanes[0].listen_fd = -1;
    ctx->lanes[0].out_fd = -1;
    ctx->lanes[0].in_fd = -1;
    ctx->lanes[0].connecting_fd = -1;
    ctx->lanes[1].local_port = cfg->bulk_port;
    ctx->lanes[1].peer_port = cfg->peer_bulk_port;
    ctx->lanes[1].is_ctrl = 0u;
    ctx->lanes[1].listen_fd = -1;
    ctx->lanes[1].out_fd = -1;
    ctx->lanes[1].in_fd = -1;
    ctx->lanes[1].connecting_fd = -1;
    for (i = 0u; i < CORD_LINKD_LANE_COUNT; ++i) {
        ctx->lanes[i].connect_backoff_ns = 0u;
        ctx->lanes[i].rx_state = (uint32_t)SOCK_RX_PREFIX;
    }
    out->ops = &g_sock_ops;
    out->ctx = ctx;
    return CORD_OK;
}

void cord_link_sock_destroy(cord_link_transport_t* tr) {
    sock_ctx_t* ctx;
    if (tr == NULL || tr->ctx == NULL) {
        return;
    }
    ctx = (sock_ctx_t*)tr->ctx;
    sock_close(ctx);
    (void)pthread_mutex_destroy(&ctx->mu);
    free(ctx);
    tr->ctx = NULL;
    tr->ops = NULL;
}

#ifdef CORD_LINKD_HAS_ZENOH
/*
 * Zenoh 传输接缝：在启用 zenoh-c 的构建中，可在此实现第二组 cord_link_transport_ops_t
 * （CTRL/BULK 双 z_open 会话，96B 线头放 attachment，载荷经 z_bytes_from_buf 零拷贝），
 * 复用 linkd_core 的全部防环、代理安全页与 graceful shutdown 顺序。
 */
#endif

/* ------------------------------------------------------------------------- */
/* 可注入伪传输：验证优雅停机先 close 触发 on_drop，再等待 active_leases==0 */
/* ------------------------------------------------------------------------- */

#define FAKE_MAX_PENDING 8u

typedef struct fake_pending_s {
    uint32_t active;
    cord_link_on_drop_fn cb;
    void* arg;
} fake_pending_t;

struct cord_link_fake_transport_s {
    cord_link_transport_t tr;
    pthread_mutex_t mu;
    uint32_t started;
    uint32_t closed;
    uint32_t close_calls;
    uint32_t active_count;
    fake_pending_t pending[FAKE_MAX_PENDING];
};

static int32_t fake_start(void* vctx) {
    struct cord_link_fake_transport_s* f = (struct cord_link_fake_transport_s*)vctx;
    if (f == NULL) {
        return CORD_ERR_INVAL;
    }
    f->started = 1u;
    return CORD_OK;
}

static void fake_close(void* vctx) {
    struct cord_link_fake_transport_s* f = (struct cord_link_fake_transport_s*)vctx;
    cord_link_on_drop_fn cbs[FAKE_MAX_PENDING];
    void* args[FAKE_MAX_PENDING];
    uint32_t count = 0u;
    uint32_t i;

    if (f == NULL) {
        return;
    }
    memset(cbs, 0, sizeof(cbs));
    memset(args, 0, sizeof(args));
    (void)pthread_mutex_lock(&f->mu);
    f->close_calls += 1u;
    f->closed = 1u;
    for (i = 0u; i < FAKE_MAX_PENDING; ++i) {
        if (f->pending[i].active != 0u) {
            f->pending[i].active = 0u;
            cbs[count] = f->pending[i].cb;
            args[count] = f->pending[i].arg;
            count += 1u;
        }
    }
    f->active_count = 0u;
    (void)pthread_mutex_unlock(&f->mu);
    for (i = 0u; i < count; ++i) {
        if (cbs[i] != NULL) {
            cbs[i](args[i]);
        }
    }
}

static int32_t fake_send_iov(void* vctx, uint32_t lane_idx, const char* key, const cord_wire_hdr_t* hdr,
                             const cord_wire_iov_t* payload_iov, uint32_t payload_iov_count,
                             cord_link_on_drop_fn on_drop, void* on_drop_arg) {
    struct cord_link_fake_transport_s* f = (struct cord_link_fake_transport_s*)vctx;
    uint32_t i;
    (void)lane_idx;
    (void)key;
    (void)hdr;
    (void)payload_iov;
    (void)payload_iov_count;
    if (f == NULL) {
        if (on_drop != NULL) {
            on_drop(on_drop_arg);
        }
        return CORD_ERR_INVAL;
    }
    if (on_drop == NULL) {
        return CORD_OK;
    }
    (void)pthread_mutex_lock(&f->mu);
    for (i = 0u; i < FAKE_MAX_PENDING; ++i) {
        if (f->pending[i].active == 0u) {
            f->pending[i].active = 1u;
            f->pending[i].cb = on_drop;
            f->pending[i].arg = on_drop_arg;
            f->active_count += 1u;
            (void)pthread_mutex_unlock(&f->mu);
            return CORD_OK;
        }
    }
    (void)pthread_mutex_unlock(&f->mu);
    if (on_drop != NULL) {
        on_drop(on_drop_arg);
    }
    return CORD_ERR_BUSY;
}

static int32_t fake_recv_poll(void* vctx, uint32_t lane_idx, uint32_t budget, uint32_t timeout_ms,
                              cord_link_frame_fn on_frame, void* frame_arg) {
    (void)vctx;
    (void)lane_idx;
    (void)budget;
    (void)timeout_ms;
    (void)on_frame;
    (void)frame_arg;
    return 0;
}

static uint32_t fake_active_leases(const void* vctx) {
    const struct cord_link_fake_transport_s* f = (const struct cord_link_fake_transport_s*)vctx;
    uint32_t count;
    if (f == NULL) {
        return 0u;
    }
    (void)pthread_mutex_lock((pthread_mutex_t*)&f->mu);
    count = f->active_count;
    (void)pthread_mutex_unlock((pthread_mutex_t*)&f->mu);
    return count;
}

static uint32_t fake_is_connected(const void* vctx, uint32_t lane_idx) {
    (void)lane_idx;
    return vctx != NULL ? 1u : 0u;
}

static const cord_link_transport_ops_t g_fake_ops = {
    "fake-test", fake_start, fake_close, fake_send_iov, fake_recv_poll, fake_active_leases, fake_is_connected,
};

cord_link_fake_transport_t* cord_link_fake_create(void) {
    struct cord_link_fake_transport_s* f = (struct cord_link_fake_transport_s*)calloc(1u, sizeof(*f));
    if (f == NULL) {
        return NULL;
    }
    if (pthread_mutex_init(&f->mu, NULL) != 0) {
        free(f);
        return NULL;
    }
    f->tr.ops = &g_fake_ops;
    f->tr.ctx = f;
    return f;
}

void cord_link_fake_destroy(cord_link_fake_transport_t* fake) {
    if (fake == NULL) {
        return;
    }
    (void)pthread_mutex_destroy(&fake->mu);
    free(fake);
}

cord_link_transport_t cord_link_fake_as_transport(cord_link_fake_transport_t* fake) {
    cord_link_transport_t tr;
    tr.ops = (fake != NULL) ? &g_fake_ops : NULL;
    tr.ctx = fake;
    return tr;
}

int32_t cord_link_fake_hold_lease(cord_link_fake_transport_t* fake, cord_link_on_drop_fn on_drop, void* arg) {
    return fake_send_iov(fake, CORD_LINKD_LANE_CTRL, "fake", NULL, NULL, 0u, on_drop, arg);
}

uint32_t cord_link_fake_close_calls(const cord_link_fake_transport_t* fake) {
    return (fake != NULL) ? fake->close_calls : 0u;
}
