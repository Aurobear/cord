/**
 * @file pod/blob.h
 * @brief 大包零拷贝头 POD（精确 128B，后接 align64 原始字节流）。
 */

#ifndef CORD_POD_BLOB_H
#define CORD_POD_BLOB_H

#include <stdint.h>

#include "cord/version.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_MEDIA_UNKNOWN    0u
#define CORD_MEDIA_IMAGE      1u
#define CORD_MEDIA_DEPTH      2u
#define CORD_MEDIA_POINTCLOUD 3u
#define CORD_MEDIA_TACTILE    4u
#define CORD_MEDIA_AUDIO      5u

typedef struct cord_blob_hdr_s {
    uint64_t stamp_mono_ns;
    uint64_t hw_stamp_ns;
    uint32_t frame_seq;
    uint32_t hal_session_id;
    uint32_t payload_bytes;
    uint32_t payload_crc32c;
    uint32_t media_kind;
    uint32_t format;
    uint32_t width;
    uint32_t height;
    uint32_t stride_bytes;
    uint32_t sensor_id;
    uint32_t flags;
    uint32_t frame_id_hash_lo;
    uint32_t frame_id_hash_hi;
    uint32_t reserved[15];
} cord_blob_hdr_t;

CORD_STATIC_ASSERT(sizeof(cord_blob_hdr_t) == 128u, "cord_blob_hdr_t must be 128B");

#ifdef __cplusplus
}
#endif

#endif /* CORD_POD_BLOB_H */
