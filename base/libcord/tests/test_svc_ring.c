/**
 * @file test_svc_ring.c
 * @brief SVC_RING 并发 RPC、槽 0 急停优先、超时防串包、服务端 SIGKILL/重启单测。
 */

#include "cord/barrier.h"
#include "cord/service.h"

#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define CORD_TEST_CHECK(cond)                                                                 \
    do {                                                                                      \
        if (!(cond)) {                                                                        \
            fprintf(stderr, "CORD_TEST_CHECK FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            fflush(stderr);                                                                   \
            exit(1);                                                                          \
        }                                                                                     \
    } while (0)

#define TEST_SVC_NAME_RPC "cord/app/svc/rpc"
#define TEST_SVC_NAME_EMERG "cord/app/svc/emerg"
#define TEST_SVC_NAME_TIMEOUT "cord/app/svc/timeout"
#define TEST_SVC_NAME_KILL "cord/app/svc/kill"
#define TEST_SVC_NAME_IDLE "cord/app/svc/idle"
#define TEST_SVC_NAME_CANCEL "cord/app/svc/cancel"
#define TEST_SVC_NAME_FIFO "cord/app/svc/fifo"
#define TEST_SVC_MAX_PAYLOAD 512u
#define TEST_CLIENT_THREADS 16
#define TEST_CLIENT_ITERS 100

static void test_env_init(const char* tag) {
    char dir[128];
    snprintf(dir, sizeof(dir), "/tmp/cord_test_%s_%d", tag, (int)getpid());
    setenv("CORD_RUNTIME_DIR", dir, 1);
    setenv("CORD_ALLOW_NON_TMPFS", "1", 1);
}

static void test_sleep_ms(uint32_t ms) {
    struct timespec ts;
    ts.tv_sec = (time_t)(ms / 1000u);
    ts.tv_nsec = (long)((ms % 1000u) * 1000000u);
    (void)nanosleep(&ts, NULL);
}

static void test_env_cleanup(void) {
    const char* dir = getenv("CORD_RUNTIME_DIR");
    char cmd[192];
    if (dir == NULL) {
        return;
    }
    snprintf(cmd, sizeof(cmd), "rm -rf '%s'", dir);
    int rc = system(cmd);
    (void)rc;
}

/* ---------- 用例 1：16 客户端并发 RPC 回环 ---------- */

typedef struct echo_srv_s {
    cord_svc_t* srv;
    atomic_int stop;
    atomic_int handled;
    atomic_int fail;
} echo_srv_t;

static void* echo_server_thread(void* arg) {
    echo_srv_t* e = (echo_srv_t*)arg;
    uint8_t reqbuf[TEST_SVC_MAX_PAYLOAD];
    uint8_t respbuf[TEST_SVC_MAX_PAYLOAD];
    for (;;) {
        cord_svc_token_t tok;
        uint32_t rbytes = 0u;
        int32_t rc;
        memset(&tok, 0, sizeof(tok));
        tok.struct_size = (uint32_t)sizeof(tok);
        rc = cord_svc_poll_req(e->srv, &tok, reqbuf, sizeof(reqbuf), &rbytes, 50u);
        if (rc == CORD_OK) {
            CORD_TEST_CHECK(rbytes <= sizeof(respbuf));
            if (rbytes > 0u) {
                memcpy(respbuf, reqbuf, rbytes);
            }
            rc = cord_svc_reply(e->srv, &tok, CORD_OK, respbuf, rbytes);
            if (rc != CORD_OK) {
                atomic_store(&e->fail, 1);
                break;
            }
            atomic_fetch_add(&e->handled, 1);
            continue;
        }
        if (rc == CORD_ERR_TIMEOUT || rc == CORD_ERR_AGAIN) {
            if (atomic_load(&e->stop) != 0) {
                break;
            }
            continue;
        }
        atomic_store(&e->fail, 1);
        break;
    }
    return NULL;
}

typedef struct client_job_s {
    int id;
    atomic_int ok;
} client_job_t;

static void* client_worker(void* arg) {
    client_job_t* j = (client_job_t*)arg;
    cord_svc_t c;
    uint8_t req[128];
    uint8_t resp[128];
    int32_t rc;
    int it;
    int all_ok = 1;

    rc = cord_svc_open(&c, TEST_SVC_NAME_RPC, NULL);
    if (rc != CORD_OK) {
        atomic_store(&j->ok, 0);
        return NULL;
    }
    for (it = 0; it < TEST_CLIENT_ITERS && all_ok != 0; ++it) {
        uint32_t len = (uint32_t)(1 + ((j->id * 7 + it * 13) % 100));
        uint32_t out_bytes = 0u;
        uint32_t k;
        for (k = 0u; k < len; ++k) {
            req[k] = (uint8_t)((j->id * 31 + it * 17 + (int)k) & 0xFF);
        }
        memset(resp, 0xEE, sizeof(resp));
        {
            uint64_t deadline = cord_now_mono_ns() + 5000000000ULL;
            for (;;) {
                rc = cord_svc_call(&c, req, len, resp, sizeof(resp), &out_bytes, 5000u);
                if (rc != CORD_ERR_BUSY) {
                    break;
                }
                if (cord_now_mono_ns() >= deadline) {
                    break;
                }
                {
                    struct timespec ts;
                    ts.tv_sec = 0;
                    ts.tv_nsec = 200000L;
                    (void)nanosleep(&ts, NULL);
                }
            }
        }
        if (rc != CORD_OK || out_bytes != len || memcmp(req, resp, len) != 0) {
            all_ok = 0;
        }
    }
    cord_svc_close(&c);
    atomic_store(&j->ok, all_ok);
    return NULL;
}

static void test_concurrent_rpc(void) {
    cord_svc_t srv;
    cord_svc_opts_t sopts = CORD_SVC_OPTS_INIT;
    cord_svc_info_t info;
    echo_srv_t echo;
    pthread_t sth;
    pthread_t cth[TEST_CLIENT_THREADS];
    client_job_t jobs[TEST_CLIENT_THREADS];
    int i;
    int32_t rc;

    memset(&echo, 0, sizeof(echo));
    sopts.max_payload_bytes = TEST_SVC_MAX_PAYLOAD;
    rc = cord_svc_create(&srv, TEST_SVC_NAME_RPC, &sopts);
    CORD_TEST_CHECK(rc == CORD_OK);
    memset(&info, 0, sizeof(info));
    info.struct_size = (uint32_t)sizeof(info);
    rc = cord_svc_get_info(&srv, &info);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(info.slot_count == CORD_SVC_SLOT_COUNT);
    CORD_TEST_CHECK(info.max_payload_bytes == TEST_SVC_MAX_PAYLOAD);
    CORD_TEST_CHECK(strcmp(info.name, TEST_SVC_NAME_RPC) == 0);

    echo.srv = &srv;
    atomic_store(&echo.stop, 0);
    atomic_store(&echo.handled, 0);
    atomic_store(&echo.fail, 0);
    CORD_TEST_CHECK(pthread_create(&sth, NULL, echo_server_thread, &echo) == 0);
    for (i = 0; i < TEST_CLIENT_THREADS; ++i) {
        jobs[i].id = i;
        atomic_store(&jobs[i].ok, 0);
        CORD_TEST_CHECK(pthread_create(&cth[i], NULL, client_worker, &jobs[i]) == 0);
    }
    for (i = 0; i < TEST_CLIENT_THREADS; ++i) {
        CORD_TEST_CHECK(pthread_join(cth[i], NULL) == 0);
        CORD_TEST_CHECK(atomic_load(&jobs[i].ok) != 0);
    }
    atomic_store(&echo.stop, 1);
    CORD_TEST_CHECK(pthread_join(sth, NULL) == 0);
    CORD_TEST_CHECK(atomic_load(&echo.fail) == 0);
    CORD_TEST_CHECK((int)atomic_load(&echo.handled) == TEST_CLIENT_THREADS * TEST_CLIENT_ITERS);
    cord_svc_close(&srv);
}

/* ---------- 用例 2：7 槽占满时槽 0 急停优先 ---------- */

typedef struct slow_client_s {
    cord_svc_t* c;
    const char* req;
    uint32_t req_len;
    uint8_t resp[64];
    uint32_t out_bytes;
    int32_t rc;
    uint32_t timeout_ms;
} slow_client_t;

static void* slow_client_thread(void* arg) {
    slow_client_t* sc = (slow_client_t*)arg;
    memset(sc->resp, 0, sizeof(sc->resp));
    sc->out_bytes = 0u;
    sc->rc = cord_svc_call(sc->c, sc->req, sc->req_len, sc->resp, sizeof(sc->resp), &sc->out_bytes,
                           sc->timeout_ms);
    return NULL;
}

static void test_emergency_slot(void) {
    cord_svc_t srv;
    cord_svc_opts_t sopts = CORD_SVC_OPTS_INIT;
    cord_svc_opts_t eopts = CORD_SVC_OPTS_INIT;
    cord_svc_t clients[7];
    cord_svc_t emerg_client;
    static const char* reqs[7] = {"slow0", "slow1", "slow2", "slow3", "slow4", "slow5", "slow6"};
    slow_client_t sc[7];
    pthread_t th[7];
    cord_svc_token_t toks[7];
    uint8_t got_reqs[7][32];
    uint32_t got_lens[7];
    uint8_t reqbuf[128];
    int got = 0;
    int i;
    int32_t rc;
    uint64_t t0;
    uint64_t t1;

    sopts.max_payload_bytes = TEST_SVC_MAX_PAYLOAD;
    rc = cord_svc_create(&srv, TEST_SVC_NAME_EMERG, &sopts);
    CORD_TEST_CHECK(rc == CORD_OK);
    for (i = 0; i < 7; ++i) {
        rc = cord_svc_open(&clients[i], TEST_SVC_NAME_EMERG, NULL);
        CORD_TEST_CHECK(rc == CORD_OK);
        memset(&sc[i], 0, sizeof(sc[i]));
        sc[i].c = &clients[i];
        sc[i].req = reqs[i];
        sc[i].req_len = (uint32_t)strlen(reqs[i]);
        sc[i].timeout_ms = 3000u;
        CORD_TEST_CHECK(pthread_create(&th[i], NULL, slow_client_thread, &sc[i]) == 0);
    }
    eopts.flags = CORD_SVC_F_EMERGENCY_SLOT;
    rc = cord_svc_open(&emerg_client, TEST_SVC_NAME_EMERG, &eopts);
    CORD_TEST_CHECK(rc == CORD_OK);

    /* 收齐 7 个慢请求令牌，均不回复使槽 1..7 持续占用 */
    while (got < 7) {
        uint32_t rbytes = 0u;
        memset(&toks[got], 0, sizeof(toks[got]));
        toks[got].struct_size = (uint32_t)sizeof(toks[got]);
        rc = cord_svc_poll_req(&srv, &toks[got], reqbuf, sizeof(reqbuf), &rbytes, 1000u);
        CORD_TEST_CHECK(rc == CORD_OK);
        CORD_TEST_CHECK(toks[got].slot_idx >= 1u && toks[got].slot_idx <= 7u);
        CORD_TEST_CHECK(rbytes > 0u && rbytes <= sizeof(got_reqs[0]));
        memcpy(got_reqs[got], reqbuf, rbytes);
        got_lens[got] = rbytes;
        /* 7 个槽互不重复 */
        for (i = 0; i < got; ++i) {
            CORD_TEST_CHECK(toks[i].slot_idx != toks[got].slot_idx);
        }
        got++;
    }

    /* 7 槽全满时第 8 个普通客户端必须在 <20ms 内立即返 BUSY */
    {
        cord_svc_t c8;
        uint8_t resp8[16];
        uint32_t out8 = 0u;
        uint64_t b0;
        uint64_t b1;
        rc = cord_svc_open(&c8, TEST_SVC_NAME_EMERG, NULL);
        CORD_TEST_CHECK(rc == CORD_OK);
        b0 = cord_now_mono_ns();
        rc = cord_svc_call(&c8, "x", 1u, resp8, sizeof(resp8), &out8, 500u);
        b1 = cord_now_mono_ns();
        CORD_TEST_CHECK(rc == CORD_ERR_BUSY);
        CORD_TEST_CHECK(b1 - b0 < 20000000ULL);
        cord_svc_close(&c8);
    }

    /* 7 槽全满期间发起急停请求：必须走槽 0 并立即可达 */
    {
        slow_client_t esc;
        pthread_t eth;
        memset(&esc, 0, sizeof(esc));
        esc.c = &emerg_client;
        esc.req = "estop";
        esc.req_len = 5u;
        esc.timeout_ms = 2000u;
        t0 = cord_now_mono_ns();
        CORD_TEST_CHECK(pthread_create(&eth, NULL, slow_client_thread, &esc) == 0);
        {
            cord_svc_token_t etok;
            uint32_t rbytes = 0u;
            memset(&etok, 0, sizeof(etok));
            etok.struct_size = (uint32_t)sizeof(etok);
            rc = cord_svc_poll_req(&srv, &etok, reqbuf, sizeof(reqbuf), &rbytes, 500u);
            CORD_TEST_CHECK(rc == CORD_OK);
            CORD_TEST_CHECK(etok.slot_idx == 0u);
            CORD_TEST_CHECK(rbytes == 5u && memcmp(reqbuf, "estop", 5u) == 0);
            rc = cord_svc_reply(&srv, &etok, CORD_OK, "ok", 2u);
            CORD_TEST_CHECK(rc == CORD_OK);
        }
        CORD_TEST_CHECK(pthread_join(eth, NULL) == 0);
        t1 = cord_now_mono_ns();
        CORD_TEST_CHECK(esc.rc == CORD_OK);
        CORD_TEST_CHECK(esc.out_bytes == 2u && memcmp(esc.resp, "ok", 2u) == 0);
        CORD_TEST_CHECK(t1 - t0 < 500000000ULL); /* 急停 500ms 内送达 */
    }

    /* 逐一原样回显各槽实际收到的请求（token 顺序按槽/到达序，与客户端线程下标无关） */
    for (i = 0; i < 7; ++i) {
        rc = cord_svc_reply(&srv, &toks[i], CORD_OK, got_reqs[i], got_lens[i]);
        CORD_TEST_CHECK(rc == CORD_OK);
    }
    for (i = 0; i < 7; ++i) {
        CORD_TEST_CHECK(pthread_join(th[i], NULL) == 0);
        CORD_TEST_CHECK(sc[i].rc == CORD_OK);
        CORD_TEST_CHECK(sc[i].out_bytes == (uint32_t)strlen(reqs[i]));
        CORD_TEST_CHECK(memcmp(sc[i].resp, reqs[i], sc[i].out_bytes) == 0);
    }
    cord_svc_close(&emerg_client);
    for (i = 0; i < 7; ++i) {
        cord_svc_close(&clients[i]);
    }
    cord_svc_close(&srv);
}

/* ---------- 用例 3：客户端超时 + 晚到响应不串包 ---------- */

static void start_single_call(slow_client_t* sc, cord_svc_t* c, const char* req, uint32_t timeout_ms,
                              pthread_t* out_th) {
    memset(sc, 0, sizeof(*sc));
    sc->c = c;
    sc->req = req;
    sc->req_len = (uint32_t)strlen(req);
    sc->timeout_ms = timeout_ms;
    CORD_TEST_CHECK(pthread_create(out_th, NULL, slow_client_thread, sc) == 0);
}

static void test_timeout_cancel_unaccepted(void) {
    cord_svc_t srv;
    cord_svc_t c;
    cord_svc_opts_t sopts = CORD_SVC_OPTS_INIT;
    cord_svc_token_t tok;
    uint8_t reqbuf[128];
    uint8_t resp[64];
    uint32_t rbytes = 0u;
    uint32_t out_bytes = 0u;
    slow_client_t cl;
    pthread_t th;
    int32_t rc;

    sopts.max_payload_bytes = TEST_SVC_MAX_PAYLOAD;
    rc = cord_svc_create(&srv, TEST_SVC_NAME_CANCEL, &sopts);
    CORD_TEST_CHECK(rc == CORD_OK);
    rc = cord_svc_open(&c, TEST_SVC_NAME_CANCEL, NULL);
    CORD_TEST_CHECK(rc == CORD_OK);

    /* 服务端尚未 poll 接单，客户端超时必须置奇取消该槽 */
    memset(resp, 0, sizeof(resp));
    rc = cord_svc_call(&c, "stale-enable", 12u, resp, sizeof(resp), &out_bytes, 30u);
    CORD_TEST_CHECK(rc == CORD_ERR_TIMEOUT);

    /* 服务端后续扫描绝不能执行过期旧请求 */
    memset(&tok, 0, sizeof(tok));
    tok.struct_size = (uint32_t)sizeof(tok);
    memset(reqbuf, 0, sizeof(reqbuf));
    rc = cord_svc_poll_req(&srv, &tok, reqbuf, sizeof(reqbuf), &rbytes, 40u);
    CORD_TEST_CHECK(rc == CORD_ERR_TIMEOUT);

    /* 槽可被新请求正常复用 */
    start_single_call(&cl, &c, "fresh", 2000u, &th);
    memset(&tok, 0, sizeof(tok));
    tok.struct_size = (uint32_t)sizeof(tok);
    rc = cord_svc_poll_req(&srv, &tok, reqbuf, sizeof(reqbuf), &rbytes, 1000u);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(rbytes == 5u && memcmp(reqbuf, "fresh", 5u) == 0);
    rc = cord_svc_reply(&srv, &tok, CORD_OK, "ok", 2u);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(pthread_join(th, NULL) == 0);
    CORD_TEST_CHECK(cl.rc == CORD_OK);
    CORD_TEST_CHECK(cl.out_bytes == 2u && memcmp(cl.resp, "ok", 2u) == 0);

    cord_svc_close(&c);
    cord_svc_close(&srv);
}

static void test_fifo_and_emergency_preempt(void) {
    cord_svc_t srv;
    cord_svc_opts_t sopts = CORD_SVC_OPTS_INIT;
    cord_svc_opts_t eopts = CORD_SVC_OPTS_INIT;
    cord_svc_t clients[4];
    slow_client_t sc[4];
    pthread_t th[4];
    static const char* const reqs[4] = {"first", "second", "third", "estop"};
    cord_svc_token_t tok;
    uint8_t reqbuf[128];
    uint32_t rbytes = 0u;
    int i;
    int32_t rc;

    sopts.max_payload_bytes = TEST_SVC_MAX_PAYLOAD;
    rc = cord_svc_create(&srv, TEST_SVC_NAME_FIFO, &sopts);
    CORD_TEST_CHECK(rc == CORD_OK);
    for (i = 0; i < 3; ++i) {
        rc = cord_svc_open(&clients[i], TEST_SVC_NAME_FIFO, NULL);
        CORD_TEST_CHECK(rc == CORD_OK);
        memset(&sc[i], 0, sizeof(sc[i]));
        sc[i].c = &clients[i];
        sc[i].req = reqs[i];
        sc[i].req_len = (uint32_t)strlen(reqs[i]);
        sc[i].timeout_ms = 3000u;
        CORD_TEST_CHECK(pthread_create(&th[i], NULL, slow_client_thread, &sc[i]) == 0);
        test_sleep_ms(120u); /* 确定性错开提交时间戳 */
    }
    eopts.flags = CORD_SVC_F_EMERGENCY_SLOT;
    rc = cord_svc_open(&clients[3], TEST_SVC_NAME_FIFO, &eopts);
    CORD_TEST_CHECK(rc == CORD_OK);
    memset(&sc[3], 0, sizeof(sc[3]));
    sc[3].c = &clients[3];
    sc[3].req = reqs[3];
    sc[3].req_len = (uint32_t)strlen(reqs[3]);
    sc[3].timeout_ms = 3000u;
    CORD_TEST_CHECK(pthread_create(&th[3], NULL, slow_client_thread, &sc[3]) == 0);
    test_sleep_ms(60u);

    /* 槽 0 急停必须插队最先执行 */
    memset(&tok, 0, sizeof(tok));
    tok.struct_size = (uint32_t)sizeof(tok);
    rc = cord_svc_poll_req(&srv, &tok, reqbuf, sizeof(reqbuf), &rbytes, 1000u);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(tok.slot_idx == 0u);
    CORD_TEST_CHECK(rbytes == 5u && memcmp(reqbuf, "estop", 5u) == 0);
    rc = cord_svc_reply(&srv, &tok, CORD_OK, "E", 1u);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(pthread_join(th[3], NULL) == 0);
    CORD_TEST_CHECK(sc[3].rc == CORD_OK && sc[3].out_bytes == 1u && sc[3].resp[0] == 'E');

    /* 普通槽 1..7 必须按提交时间戳先进先出：first -> second -> third */
    for (i = 0; i < 3; ++i) {
        memset(&tok, 0, sizeof(tok));
        tok.struct_size = (uint32_t)sizeof(tok);
        memset(reqbuf, 0, sizeof(reqbuf));
        rc = cord_svc_poll_req(&srv, &tok, reqbuf, sizeof(reqbuf), &rbytes, 1000u);
        CORD_TEST_CHECK(rc == CORD_OK);
        CORD_TEST_CHECK(tok.slot_idx >= 1u && tok.slot_idx <= 7u);
        CORD_TEST_CHECK(rbytes == sc[i].req_len &&
                        memcmp(reqbuf, sc[i].req, sc[i].req_len) == 0);
        rc = cord_svc_reply(&srv, &tok, CORD_OK, "R", 1u);
        CORD_TEST_CHECK(rc == CORD_OK);
        CORD_TEST_CHECK(pthread_join(th[i], NULL) == 0);
        CORD_TEST_CHECK(sc[i].rc == CORD_OK && sc[i].out_bytes == 1u && sc[i].resp[0] == 'R');
    }
    for (i = 0; i < 4; ++i) {
        cord_svc_close(&clients[i]);
    }
    cord_svc_close(&srv);
}

static void test_timeout_no_misroute(void) {
    cord_svc_t srv;
    cord_svc_t c;
    cord_svc_opts_t sopts = CORD_SVC_OPTS_INIT;
    cord_svc_token_t tok_a;
    cord_svc_token_t tok_b;
    cord_svc_token_t tok_c;
    uint8_t reqbuf[128];
    uint32_t rbytes = 0u;
    slow_client_t cl;
    pthread_t th;
    int32_t rc;

    sopts.max_payload_bytes = TEST_SVC_MAX_PAYLOAD;
    rc = cord_svc_create(&srv, TEST_SVC_NAME_TIMEOUT, &sopts);
    CORD_TEST_CHECK(rc == CORD_OK);
    rc = cord_svc_open(&c, TEST_SVC_NAME_TIMEOUT, NULL);
    CORD_TEST_CHECK(rc == CORD_OK);

    /* A：超时（服务端收单但不及时回复） */
    memset(&tok_a, 0, sizeof(tok_a));
    tok_a.struct_size = (uint32_t)sizeof(tok_a);
    start_single_call(&cl, &c, "REQ-A", 80u, &th);
    rc = cord_svc_poll_req(&srv, &tok_a, reqbuf, sizeof(reqbuf), &rbytes, 1000u);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(rbytes == 5u && memcmp(reqbuf, "REQ-A", 5u) == 0);
    CORD_TEST_CHECK(pthread_join(th, NULL) == 0);
    CORD_TEST_CHECK(cl.rc == CORD_ERR_TIMEOUT);

    /* B：A 的槽 srv_busy=1 尚未清，客户端应自动跳到另一槽并正确完成 */
    memset(&tok_b, 0, sizeof(tok_b));
    tok_b.struct_size = (uint32_t)sizeof(tok_b);
    start_single_call(&cl, &c, "REQ-B", 2000u, &th);
    rc = cord_svc_poll_req(&srv, &tok_b, reqbuf, sizeof(reqbuf), &rbytes, 2000u);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(rbytes == 5u && memcmp(reqbuf, "REQ-B", 5u) == 0);
    CORD_TEST_CHECK(tok_b.slot_idx != tok_a.slot_idx);
    rc = cord_svc_reply(&srv, &tok_b, CORD_OK, "RESP-B", 6u);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(pthread_join(th, NULL) == 0);
    CORD_TEST_CHECK(cl.rc == CORD_OK);
    CORD_TEST_CHECK(cl.out_bytes == 6u && memcmp(cl.resp, "RESP-B", 6u) == 0);

    /* A 的晚到回复：清 srv_busy 并释放槽 1（不影响后续新 call_id） */
    rc = cord_svc_reply(&srv, &tok_a, CORD_OK, "RESP-A", 6u);
    CORD_TEST_CHECK(rc == CORD_OK);

    /* C：复用槽 1，必须按新 call_id 收到 RESP-C 而非旧 RESP-A */
    memset(&tok_c, 0, sizeof(tok_c));
    tok_c.struct_size = (uint32_t)sizeof(tok_c);
    start_single_call(&cl, &c, "REQ-C", 2000u, &th);
    rc = cord_svc_poll_req(&srv, &tok_c, reqbuf, sizeof(reqbuf), &rbytes, 2000u);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(rbytes == 5u && memcmp(reqbuf, "REQ-C", 5u) == 0);
    CORD_TEST_CHECK(tok_c.call_id != tok_a.call_id);
    CORD_TEST_CHECK(tok_c.call_id != tok_b.call_id);
    rc = cord_svc_reply(&srv, &tok_c, CORD_OK, "RESP-C", 6u);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(pthread_join(th, NULL) == 0);
    CORD_TEST_CHECK(cl.rc == CORD_OK);
    CORD_TEST_CHECK(cl.out_bytes == 6u && memcmp(cl.resp, "RESP-C", 6u) == 0);

    cord_svc_close(&c);
    cord_svc_close(&srv);
}

/* ---------- 用例 4：SIGKILL 服务端 -> PEER_DEAD，重启 -> SESSION_CHANGED ---------- */

static void child_server_loop(const char* name, int sig_fd) {
    cord_svc_t srv;
    cord_svc_opts_t sopts = CORD_SVC_OPTS_INIT;
    uint8_t reqbuf[128];
    uint8_t respbuf[128];
    sopts.max_payload_bytes = TEST_SVC_MAX_PAYLOAD;
    if (cord_svc_create(&srv, name, &sopts) != CORD_OK) {
        _exit(2);
    }
    if (write(sig_fd, "S", 1) != 1) {
        _exit(3);
    }
    (void)close(sig_fd);
    for (;;) {
        cord_svc_token_t tok;
        uint32_t rbytes = 0u;
        int32_t rc;
        memset(&tok, 0, sizeof(tok));
        tok.struct_size = (uint32_t)sizeof(tok);
        rc = cord_svc_poll_req(&srv, &tok, reqbuf, sizeof(reqbuf), &rbytes, 200u);
        if (rc != CORD_OK) {
            continue;
        }
        if (rbytes > 0u) {
            memcpy(respbuf, reqbuf, rbytes);
        }
        {
            int32_t rrc = cord_svc_reply(&srv, &tok, CORD_OK, respbuf, rbytes);
            (void)rrc;
        }
    }
}

static void test_kill_and_restart(void) {
    int pfd[2];
    pid_t pid;
    char ch = 0;
    ssize_t nread;
    int status = 0;
    cord_svc_t c;
    cord_svc_t newsrv;
    cord_svc_opts_t sopts = CORD_SVC_OPTS_INIT;
    uint8_t resp[64];
    uint32_t out_bytes = 0u;
    int32_t rc;
    uint64_t t0;
    uint64_t t1;

    CORD_TEST_CHECK(pipe(pfd) == 0);
    pid = fork();
    CORD_TEST_CHECK(pid >= 0);
    if (pid == 0) {
        (void)close(pfd[0]);
        child_server_loop(TEST_SVC_NAME_KILL, pfd[1]);
        _exit(0);
    }
    (void)close(pfd[1]);
    do {
        nread = read(pfd[0], &ch, 1);
    } while (nread < 0);
    (void)close(pfd[0]);
    CORD_TEST_CHECK(nread == 1 && ch == 'S');

    rc = cord_svc_open(&c, TEST_SVC_NAME_KILL, NULL);
    CORD_TEST_CHECK(rc == CORD_OK);
    /* 子进程服务端可能尚未进入 poll 循环，重试首拍 */
    {
        int tries = 0;
        for (;;) {
            memset(resp, 0, sizeof(resp));
            out_bytes = 0u;
            rc = cord_svc_call(&c, "ping", 4u, resp, sizeof(resp), &out_bytes, 1000u);
            if (rc == CORD_OK) {
                break;
            }
            CORD_TEST_CHECK(rc == CORD_ERR_TIMEOUT || rc == CORD_ERR_BUSY);
            tries++;
            CORD_TEST_CHECK(tries < 5);
        }
        CORD_TEST_CHECK(out_bytes == 4u && memcmp(resp, "ping", 4u) == 0);
    }

    CORD_TEST_CHECK(kill(pid, SIGKILL) == 0);
    CORD_TEST_CHECK(waitpid(pid, &status, 0) == pid);
    CORD_TEST_CHECK(WIFSIGNALED(status));

    t0 = cord_now_mono_ns();
    rc = cord_svc_call(&c, "ping2", 5u, resp, sizeof(resp), &out_bytes, 300u);
    t1 = cord_now_mono_ns();
    CORD_TEST_CHECK(rc == CORD_ERR_PEER_DEAD);
    CORD_TEST_CHECK(t1 - t0 < 200000000ULL);

    /* 服务端重启重建新 inode：旧客户端句柄必须立返 SESSION_CHANGED */
    sopts.max_payload_bytes = TEST_SVC_MAX_PAYLOAD;
    rc = cord_svc_create(&newsrv, TEST_SVC_NAME_KILL, &sopts);
    CORD_TEST_CHECK(rc == CORD_OK);
    rc = cord_svc_call(&c, "ping3", 5u, resp, sizeof(resp), &out_bytes, 300u);
    CORD_TEST_CHECK(rc == CORD_ERR_SESSION_CHANGED);

    cord_svc_close(&c);
    cord_svc_close(&newsrv);
}

static void test_idle_poll_cpu_and_opts(void) {
    cord_svc_t srv;
    cord_svc_opts_t sopts = CORD_SVC_OPTS_INIT;
    cord_svc_token_t tok;
    uint8_t reqbuf[64];
    uint32_t rbytes = 0u;
    struct timespec c0;
    struct timespec c1;
    int64_t dsec;
    int64_t dnsec;
    uint64_t cpu_ns;
    int32_t rc;

    sopts.max_payload_bytes = TEST_SVC_MAX_PAYLOAD;
    rc = cord_svc_create(&srv, TEST_SVC_NAME_IDLE, &sopts);
    CORD_TEST_CHECK(rc == CORD_OK);

    /* 空闲 150ms poll：futex_waitv 必须真休眠，线程 CPU 时间 < 30ms */
    memset(&tok, 0, sizeof(tok));
    tok.struct_size = (uint32_t)sizeof(tok);
    CORD_TEST_CHECK(clock_gettime(CLOCK_THREAD_CPUTIME_ID, &c0) == 0);
    rc = cord_svc_poll_req(&srv, &tok, reqbuf, sizeof(reqbuf), &rbytes, 150u);
    CORD_TEST_CHECK(clock_gettime(CLOCK_THREAD_CPUTIME_ID, &c1) == 0);
    CORD_TEST_CHECK(rc == CORD_ERR_TIMEOUT);
    dsec = (int64_t)(c1.tv_sec - c0.tv_sec);
    dnsec = (int64_t)(c1.tv_nsec - c0.tv_nsec);
    cpu_ns = (uint64_t)(dsec * 1000000000LL + dnsec);
    CORD_TEST_CHECK(cpu_ns < 30000000ULL);
    cord_svc_close(&srv);

    /* 小 struct_size 返 INVAL（不得越界读调用方栈） */
    sopts.struct_size = 16u;
    rc = cord_svc_create(&srv, TEST_SVC_NAME_IDLE, &sopts);
    CORD_TEST_CHECK(rc == CORD_ERR_INVAL);
    sopts.struct_size = 16u;
    rc = cord_svc_open(&srv, TEST_SVC_NAME_IDLE, &sopts);
    CORD_TEST_CHECK(rc == CORD_ERR_INVAL);
}

typedef struct race_srv_ctx_s {
    cord_svc_t* srv;
    uint32_t    stop;
    uint32_t    reply_inval;
    uint32_t    replied;
} race_srv_ctx_t;

static void* race_srv_thread(void* arg) {
    race_srv_ctx_t* ctx = (race_srv_ctx_t*)arg;
    uint32_t seed = 0x12345678u;
    while (cord_load_u32(&ctx->stop) == 0u) {
        cord_svc_token_t tok;
        uint8_t reqbuf[64];
        uint32_t rbytes = 0u;
        int32_t rc;
        memset(&tok, 0, sizeof(tok));
        tok.struct_size = (uint32_t)sizeof(tok);
        rc = cord_svc_poll_req(ctx->srv, &tok, reqbuf, sizeof(reqbuf), &rbytes, 5u);
        if (rc == CORD_OK) {
            seed = seed * 1664525u + 1013904223u;
            /* 0 ~ 1800 us 随机延迟，专门制造与客户端 1ms 超时取消的临界窗口撞车 */
            {
                struct timespec ts;
                uint32_t us = (seed >> 16) % 1800u;
                ts.tv_sec = 0;
                ts.tv_nsec = (long)us * 1000L;
                (void)nanosleep(&ts, NULL);
            }
            rc = cord_svc_reply(ctx->srv, &tok, CORD_OK, "ok", 2u);
            if (rc != CORD_OK) {
                cord_store_u32(&ctx->reply_inval, cord_load_u32(&ctx->reply_inval) + 1u);
            } else {
                cord_store_u32(&ctx->replied, cord_load_u32(&ctx->replied) + 1u);
            }
        }
    }
    return NULL;
}

static void test_slot0_timeout_race(void) {
    cord_svc_t srv;
    cord_svc_t emg;
    cord_svc_opts_t sopts = CORD_SVC_OPTS_INIT;
    cord_svc_opts_t eopts = CORD_SVC_OPTS_INIT;
    race_srv_ctx_t ctx;
    pthread_t th;
    uint8_t resp[32];
    uint32_t out_bytes = 0u;
    int i;
    int32_t rc;

    sopts.max_payload_bytes = TEST_SVC_MAX_PAYLOAD;
    rc = cord_svc_create(&srv, "cord/sys/svc_race/rpc", &sopts);
    CORD_TEST_CHECK(rc == CORD_OK);
    eopts.flags = CORD_SVC_F_EMERGENCY_SLOT;
    rc = cord_svc_open(&emg, "cord/sys/svc_race/rpc", &eopts);
    CORD_TEST_CHECK(rc == CORD_OK);

    memset(&ctx, 0, sizeof(ctx));
    ctx.srv = &srv;
    CORD_TEST_CHECK(pthread_create(&th, NULL, race_srv_thread, &ctx) == 0);

    for (i = 0; i < 120; ++i) {
        rc = cord_svc_call(&emg, "estop", 5u, resp, sizeof(resp), &out_bytes, 1u);
        CORD_TEST_CHECK(rc == CORD_OK || rc == CORD_ERR_TIMEOUT || rc == CORD_ERR_BUSY);
    }
    /* 高压超时撞车后，槽 0 必须保持完全可用，绝不得永久锁死报 BUSY */
    {
        struct timespec ts = {0, 10000000L};
        (void)nanosleep(&ts, NULL);
    }
    rc = cord_svc_call(&emg, "estop", 5u, resp, sizeof(resp), &out_bytes, 500u);
    CORD_TEST_CHECK(rc == CORD_OK);
    CORD_TEST_CHECK(out_bytes == 2u && memcmp(resp, "ok", 2u) == 0);

    cord_store_u32(&ctx.stop, 1u);
    CORD_TEST_CHECK(pthread_join(th, NULL) == 0);
    CORD_TEST_CHECK(cord_load_u32(&ctx.reply_inval) == 0u);

    cord_svc_close(&emg);
    cord_svc_close(&srv);
}

int main(void) {
    test_env_init("svc");
    test_concurrent_rpc();
    test_emergency_slot();
    test_timeout_cancel_unaccepted();
    test_slot0_timeout_race();
    test_timeout_no_misroute();
    test_fifo_and_emergency_preempt();
    test_kill_and_restart();
    test_idle_poll_cpu_and_opts();
    test_env_cleanup();
    printf("test_svc_ring: PASS\n");
    return 0;
}
