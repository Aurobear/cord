/**
 * @file wire.h
 * @brief cord-linkd 96B 固定线协议头、scatter-gather 只读视图与自包含 CRC32C。
 *
 * 唯一职责：冻结跨板 96B 小端线协议头 cord_wire_hdr_t 的精确偏移/对齐，
 * 提供零外部依赖的 CRC32C (Castagnoli) 增量校验接口与多段视图。
 * 本头必须同时通过 C11 与 C++20 的 -Wpadded -Werror 编译。
 */

#ifndef CORD_WIRE_H
#define CORD_WIRE_H

#include "cord/version.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__)
#if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "cord_wire_hdr_t requires a little-endian target"
#endif
#else
#error "cord_wire_hdr_t requires compiler byte-order macros"
#endif

#define CORD_WIRE_MAGIC 0x44525743u /* "CWRD" little-endian */
#define CORD_WIRE_VERSION 1u
#define CORD_WIRE_MAX_PAYLOAD (16u * 1024u * 1024u)

/* cord_wire_hdr_t.flags */
#define CORD_WIRE_F_POD (1u << 0)
#define CORD_WIRE_F_BLOB (1u << 1)
#define CORD_WIRE_F_CTRL_QOS (1u << 2)
#define CORD_WIRE_F_SVC_REQ (1u << 3)
#define CORD_WIRE_F_SVC_RESP (1u << 4)
#define CORD_WIRE_F_HAS_SAFETY (1u << 5)

#define CORD_WIRE_DOMAIN_GLOBAL 0xFFFFFFFFu

typedef struct cord_wire_hdr_s {
    uint32_t magic;              /* [0x00..0x03] 0x44525743 ('C','W','R','D') */
    uint8_t version;             /* [0x04]       = 1 */
    uint8_t hop_count;           /* [0x05]       源端=0，每转发一跳+1 */
    uint16_t flags;              /* [0x06..0x07] CORD_WIRE_F_* */
    uint32_t origin_node_id;     /* [0x08..0x0B] 源节点唯一非零 ID（防回声风暴） */
    uint32_t sender_session_id;  /* [0x0C..0x0F] 发端 cord-linkd 每次启动随机非零 ID */
    uint32_t source_seq;         /* [0x10..0x13] 源端帧号（半空间有符号差判乱序） */
    uint32_t domain_id;          /* [0x14..0x17] 归属域 0..11（全局通道填 0xFFFFFFFFu） */
    uint64_t schema_hash;        /* [0x18..0x1F] 64 位结构指纹 */
    uint64_t source_stamp_ns;    /* [0x20..0x27] 源端单调时间戳 */
    uint32_t payload_bytes;      /* [0x28..0x2B] 紧随载荷字节数 */
    uint32_t payload_crc32c;     /* [0x2C..0x2F] 大包强制启用 CRC32C（0=关闭） */
    uint32_t hal_session_id;     /* [0x30..0x33] 透传对应域或全局会话 ID */
    uint32_t active_epoch;       /* [0x34..0x37] 透传对应域当前控制纪元 */
    uint32_t rpc_timeout_ms;     /* [0x38..0x3B] SVC_REQ 透传客户端 timeout_ms */
    int32_t rpc_status;          /* [0x3C..0x3F] SVC_RESP 透传服务端 status */
    uint32_t domain_fsm_state;   /* [0x40..0x43] 透传对应域 6 态 FSM 镜像 */
    uint32_t domain_flags;       /* [0x44..0x47] 透传 CORD_DOM_F_* */
    uint32_t fault_summary_bits; /* [0x48..0x4B] 透传聚合故障位图 */
    /* [0x4C..0x5F] 20B 预留；reserved[0] 复用为跨板 RPC 请求关联 ID (rpc_req_id)，
     * 服务端在 SVC_RESP 中原样回填；reserved[1..4] 保持 0。 */
    uint32_t reserved[5];
} cord_wire_hdr_t;

CORD_STATIC_ASSERT(sizeof(cord_wire_hdr_t) == 96u, "cord_wire_hdr_t must be 96B");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_wire_hdr_t) == 8u, "cord_wire_hdr_t align must be 8");

CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, magic) == 0x00u, "magic offset");
CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, version) == 0x04u, "version offset");
CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, hop_count) == 0x05u, "hop_count offset");
CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, flags) == 0x06u, "flags offset");
CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, origin_node_id) == 0x08u, "origin_node_id offset");
CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, sender_session_id) == 0x0Cu, "sender_session_id offset");
CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, source_seq) == 0x10u, "source_seq offset");
CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, domain_id) == 0x14u, "domain_id offset");
CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, schema_hash) == 0x18u, "schema_hash offset");
CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, source_stamp_ns) == 0x20u, "source_stamp_ns offset");
CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, payload_bytes) == 0x28u, "payload_bytes offset");
CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, payload_crc32c) == 0x2Cu, "payload_crc32c offset");
CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, hal_session_id) == 0x30u, "hal_session_id offset");
CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, active_epoch) == 0x34u, "active_epoch offset");
CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, rpc_timeout_ms) == 0x38u, "rpc_timeout_ms offset");
CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, rpc_status) == 0x3Cu, "rpc_status offset");
CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, domain_fsm_state) == 0x40u, "domain_fsm_state offset");
CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, domain_flags) == 0x44u, "domain_flags offset");
CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, fault_summary_bits) == 0x48u, "fault_summary_bits offset");
CORD_STATIC_ASSERT(offsetof(cord_wire_hdr_t, reserved) == 0x4Cu, "reserved offset");

/* 只读 scatter-gather 段视图（reserved 显式补齐，避免隐式尾部填充） */
typedef struct cord_wire_iov_s {
    const void* base;
    uint32_t len;
    uint32_t reserved;
} cord_wire_iov_t;

CORD_STATIC_ASSERT(sizeof(cord_wire_iov_t) == 16u, "cord_wire_iov_t must be 16B on 64-bit");
CORD_STATIC_ASSERT(CORD_ALIGNOF(cord_wire_iov_t) == 8u, "cord_wire_iov_t align must be 8");

#define CORD_WIRE_IOV_INIT(ptr, nbytes) {(ptr), (nbytes), 0u}

static const uint32_t g_cord_wire_crc32c_table[256] = {
    0x00000000u, 0xF26B8303u, 0xE13B70F7u, 0x1350F3F4u, 0xC79A971Fu, 0x35F1141Cu, 0x26A1E7E8u, 0xD4CA64EBu,
    0x8AD958CFu, 0x78B2DBCCu, 0x6BE22838u, 0x9989AB3Bu, 0x4D43CFD0u, 0xBF284CD3u, 0xAC78BF27u, 0x5E133C24u,
    0x105EC76Fu, 0xE235446Cu, 0xF165B798u, 0x030E349Bu, 0xD7C45070u, 0x25AFD373u, 0x36FF2087u, 0xC494A384u,
    0x9A879FA0u, 0x68EC1CA3u, 0x7BBCEF57u, 0x89D76C54u, 0x5D1D08BFu, 0xAF768BBCu, 0xBC267848u, 0x4E4DFB4Bu,
    0x20BD8EDEu, 0xD2D60DDDu, 0xC186FE29u, 0x33ED7D2Au, 0xE72719C1u, 0x154C9AC2u, 0x061C6936u, 0xF477EA35u,
    0xAA64D611u, 0x580F5512u, 0x4B5FA6E6u, 0xB93425E5u, 0x6DFE410Eu, 0x9F95C20Du, 0x8CC531F9u, 0x7EAEB2FAu,
    0x30E349B1u, 0xC288CAB2u, 0xD1D83946u, 0x23B3BA45u, 0xF779DEAEu, 0x05125DADu, 0x1642AE59u, 0xE4292D5Au,
    0xBA3A117Eu, 0x4851927Du, 0x5B016189u, 0xA96AE28Au, 0x7DA08661u, 0x8FCB0562u, 0x9C9BF696u, 0x6EF07595u,
    0x417B1DBCu, 0xB3109EBFu, 0xA0406D4Bu, 0x522BEE48u, 0x86E18AA3u, 0x748A09A0u, 0x67DAFA54u, 0x95B17957u,
    0xCBA24573u, 0x39C9C670u, 0x2A993584u, 0xD8F2B687u, 0x0C38D26Cu, 0xFE53516Fu, 0xED03A29Bu, 0x1F682198u,
    0x5125DAD3u, 0xA34E59D0u, 0xB01EAA24u, 0x42752927u, 0x96BF4DCCu, 0x64D4CECFu, 0x77843D3Bu, 0x85EFBE38u,
    0xDBFC821Cu, 0x2997011Fu, 0x3AC7F2EBu, 0xC8AC71E8u, 0x1C661503u, 0xEE0D9600u, 0xFD5D65F4u, 0x0F36E6F7u,
    0x61C69362u, 0x93AD1061u, 0x80FDE395u, 0x72966096u, 0xA65C047Du, 0x5437877Eu, 0x4767748Au, 0xB50CF789u,
    0xEB1FCBADu, 0x197448AEu, 0x0A24BB5Au, 0xF84F3859u, 0x2C855CB2u, 0xDEEEDFB1u, 0xCDBE2C45u, 0x3FD5AF46u,
    0x7198540Du, 0x83F3D70Eu, 0x90A324FAu, 0x62C8A7F9u, 0xB602C312u, 0x44694011u, 0x5739B3E5u, 0xA55230E6u,
    0xFB410CC2u, 0x092A8FC1u, 0x1A7A7C35u, 0xE811FF36u, 0x3CDB9BDDu, 0xCEB018DEu, 0xDDE0EB2Au, 0x2F8B6829u,
    0x82F63B78u, 0x709DB87Bu, 0x63CD4B8Fu, 0x91A6C88Cu, 0x456CAC67u, 0xB7072F64u, 0xA457DC90u, 0x563C5F93u,
    0x082F63B7u, 0xFA44E0B4u, 0xE9141340u, 0x1B7F9043u, 0xCFB5F4A8u, 0x3DDE77ABu, 0x2E8E845Fu, 0xDCE5075Cu,
    0x92A8FC17u, 0x60C37F14u, 0x73938CE0u, 0x81F80FE3u, 0x55326B08u, 0xA759E80Bu, 0xB4091BFFu, 0x466298FCu,
    0x1871A4D8u, 0xEA1A27DBu, 0xF94AD42Fu, 0x0B21572Cu, 0xDFEB33C7u, 0x2D80B0C4u, 0x3ED04330u, 0xCCBBC033u,
    0xA24BB5A6u, 0x502036A5u, 0x4370C551u, 0xB11B4652u, 0x65D122B9u, 0x97BAA1BAu, 0x84EA524Eu, 0x7681D14Du,
    0x2892ED69u, 0xDAF96E6Au, 0xC9A99D9Eu, 0x3BC21E9Du, 0xEF087A76u, 0x1D63F975u, 0x0E330A81u, 0xFC588982u,
    0xB21572C9u, 0x407EF1CAu, 0x532E023Eu, 0xA145813Du, 0x758FE5D6u, 0x87E466D5u, 0x94B49521u, 0x66DF1622u,
    0x38CC2A06u, 0xCAA7A905u, 0xD9F75AF1u, 0x2B9CD9F2u, 0xFF56BD19u, 0x0D3D3E1Au, 0x1E6DCDEEu, 0xEC064EEDu,
    0xC38D26C4u, 0x31E6A5C7u, 0x22B65633u, 0xD0DDD530u, 0x0417B1DBu, 0xF67C32D8u, 0xE52CC12Cu, 0x1747422Fu,
    0x49547E0Bu, 0xBB3FFD08u, 0xA86F0EFCu, 0x5A048DFFu, 0x8ECEE914u, 0x7CA56A17u, 0x6FF599E3u, 0x9D9E1AE0u,
    0xD3D3E1ABu, 0x21B862A8u, 0x32E8915Cu, 0xC083125Fu, 0x144976B4u, 0xE622F5B7u, 0xF5720643u, 0x07198540u,
    0x590AB964u, 0xAB613A67u, 0xB831C993u, 0x4A5A4A90u, 0x9E902E7Bu, 0x6CFBAD78u, 0x7FAB5E8Cu, 0x8DC0DD8Fu,
    0xE330A81Au, 0x115B2B19u, 0x020BD8EDu, 0xF0605BEEu, 0x24AA3F05u, 0xD6C1BC06u, 0xC5914FF2u, 0x37FACCF1u,
    0x69E9F0D5u, 0x9B8273D6u, 0x88D28022u, 0x7AB90321u, 0xAE7367CAu, 0x5C18E4C9u, 0x4F48173Du, 0xBD23943Eu,
    0xF36E6F75u, 0x0105EC76u, 0x12551F82u, 0xE03E9C81u, 0x34F4F86Au, 0xC69F7B69u, 0xD5CF889Du, 0x27A40B9Eu,
    0x79B737BAu, 0x8BDCB4B9u, 0x988C474Du, 0x6AE7C44Eu, 0xBE2DA0A5u, 0x4C4623A6u, 0x5F16D052u, 0xAD7D5351u};

/**
 * @brief 增量计算 CRC32C (Castagnoli, 反射多项式 0x82F63B78)，256 项查表法。
 * @param crc 上一轮返回值（初次传 0u）。
 */
static inline uint32_t cord_wire_crc32c_update(uint32_t crc, const void* data, size_t len) {
    const uint8_t* bytes = (const uint8_t*)data;
    uint32_t acc = ~crc;
    size_t i;

    for (i = 0u; i < len; ++i) {
        acc = g_cord_wire_crc32c_table[(acc ^ (uint32_t)bytes[i]) & 0xFFu] ^ (acc >> 8u);
    }
    return ~acc;
}

static inline uint32_t cord_wire_crc32c(const void* data, size_t len) {
    return cord_wire_crc32c_update(0u, data, len);
}

static inline uint32_t cord_wire_crc32c_iov(const cord_wire_iov_t* iov, uint32_t count) {
    uint32_t crc = 0u;
    uint32_t i;

    if (iov == NULL) {
        return 0u;
    }
    for (i = 0u; i < count; ++i) {
        if (iov[i].base != NULL && iov[i].len != 0u) {
            crc = cord_wire_crc32c_update(crc, iov[i].base, (size_t)iov[i].len);
        }
    }
    return crc;
}

#ifdef __cplusplus
}
#endif

#endif /* CORD_WIRE_H */
