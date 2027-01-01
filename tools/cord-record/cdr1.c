/**
 * @file cdr1.c
 * @brief 纯 C11 OMG CDR1 小端编码器实现。
 *
 * 唯一职责：提供 4 字节 CDR1 封装头、相对封装起点对齐的基础类型/字符串/
 * 序列写入，并输出 JointState / Imu / RawImage / PointCloud2 标准消息字节流。
 */

#include "cdr1.h"

#include "cord/error.h"

#include <stdio.h>
#include <string.h>

static void cdr_set_failed(cord_cdr1_writer_t* w) { w->failed = 1; }

static int cdr_can_write(const cord_cdr1_writer_t* w, size_t bytes) {
    if (w->failed != 0) {
        return 0;
    }
    if (bytes > (size_t)w->cap || w->pos > (size_t)w->cap - bytes) {
        return 0;
    }
    return 1;
}

static void cdr_reserve(cord_cdr1_writer_t* w, size_t bytes) {
    if (cdr_can_write(w, bytes) == 0) {
        cdr_set_failed(w);
        return;
    }
    if (bytes > 0u) {
        memset(w->buf + w->pos, 0, bytes);
    }
    w->pos += bytes;
}

/* CDR1 对齐基准为 4 字节封装头之后，即相对 (pos - 4) 取模 */
static void cdr_align(cord_cdr1_writer_t* w, size_t alignment) {
    size_t rel;
    size_t pad;
    if (w->failed != 0) {
        return;
    }
    if (w->pos < CORD_CDR1_HEADER_BYTES) {
        cdr_set_failed(w);
        return;
    }
    rel = w->pos - (size_t)CORD_CDR1_HEADER_BYTES;
    pad = (alignment - (rel % alignment)) % alignment;
    cdr_reserve(w, pad);
}

static void cdr_put_bytes(cord_cdr1_writer_t* w, const void* src, size_t bytes) {
    if (cdr_can_write(w, bytes) == 0) {
        cdr_set_failed(w);
        return;
    }
    if (bytes > 0u) {
        memcpy(w->buf + w->pos, src, bytes);
    }
    w->pos += bytes;
}

static void cdr_put_u8(cord_cdr1_writer_t* w, uint8_t value) { cdr_put_bytes(w, &value, 1u); }

static void cdr_put_u32(cord_cdr1_writer_t* w, uint32_t value) {
    uint8_t raw[4];
    cdr_align(w, 4u);
    if (w->failed != 0) {
        return;
    }
    raw[0] = (uint8_t)(value & 0xFFu);
    raw[1] = (uint8_t)((value >> 8) & 0xFFu);
    raw[2] = (uint8_t)((value >> 16) & 0xFFu);
    raw[3] = (uint8_t)((value >> 24) & 0xFFu);
    cdr_put_bytes(w, raw, 4u);
}

static void cdr_put_i32(cord_cdr1_writer_t* w, int32_t value) {
    uint32_t bits = 0u;
    memcpy(&bits, &value, sizeof(bits));
    cdr_put_u32(w, bits);
}

static void cdr_put_u64(cord_cdr1_writer_t* w, uint64_t value) {
    uint8_t raw[8];
    size_t i;
    cdr_align(w, 8u);
    if (w->failed != 0) {
        return;
    }
    for (i = 0u; i < 8u; ++i) {
        raw[i] = (uint8_t)((value >> (i * 8u)) & 0xFFu);
    }
    cdr_put_bytes(w, raw, 8u);
}

static void cdr_put_f64(cord_cdr1_writer_t* w, double value) {
    uint64_t bits = 0u;
    memcpy(&bits, &value, sizeof(bits));
    cdr_put_u64(w, bits);
}

static void cdr_put_string(cord_cdr1_writer_t* w, const char* text) {
    size_t len;
    size_t with_nul;
    if (text == NULL) {
        text = "";
    }
    len = strlen(text);
    with_nul = len + 1u;
    if (with_nul > 0xFFFFFFFFu) {
        cdr_set_failed(w);
        return;
    }
    cdr_align(w, 4u);
    cdr_put_u32(w, (uint32_t)with_nul);
    if (w->failed != 0) {
        return;
    }
    cdr_put_bytes(w, text, len);
    cdr_put_u8(w, 0u);
}

static void cdr_put_header(cord_cdr1_writer_t* w, int32_t sec, uint32_t nanosec, const char* frame_id) {
    cdr_put_i32(w, sec);
    cdr_put_u32(w, nanosec);
    cdr_put_string(w, frame_id);
}

static void cdr_begin_session(cord_cdr1_writer_t* w, void* out, size_t cap) {
    uint8_t* bytes = (uint8_t*)out;
    memset(w, 0, sizeof(*w));
    w->buf = bytes;
    w->cap = cap;
    if (bytes == NULL || cap < (size_t)CORD_CDR1_HEADER_BYTES) {
        w->failed = 1;
        return;
    }
    bytes[0] = 0x00u;
    bytes[1] = 0x01u;
    bytes[2] = 0x00u;
    bytes[3] = 0x00u;
    w->pos = (size_t)CORD_CDR1_HEADER_BYTES;
}

static int32_t cdr_finish_session(cord_cdr1_writer_t* w, size_t* out_len) {
    if (w->failed != 0) {
        return CORD_ERR_RANGE;
    }
    if (out_len != NULL) {
        *out_len = w->pos;
    }
    return CORD_OK;
}

int cord_cdr1_header_valid(const uint8_t* data, size_t len) {
    if (data == NULL || len < (size_t)CORD_CDR1_HEADER_BYTES) {
        return 0;
    }
    if (data[0] == 0x00u && data[1] == 0x01u && data[2] == 0x00u && data[3] == 0x00u) {
        return 1;
    }
    return 0;
}

int32_t cord_cdr1_encode_joint_state(void* out, size_t cap, size_t* out_len, int32_t stamp_sec,
                                     uint32_t stamp_nanosec, const char* frame_id,
                                     const cord_joint_state_t* joints, uint32_t count) {
    cord_cdr1_writer_t w;
    uint32_t i;

    if (joints == NULL && count > 0u) {
        return CORD_ERR_INVAL;
    }
    cdr_begin_session(&w, out, cap);
    cdr_put_header(&w, stamp_sec, stamp_nanosec, frame_id);

    /* name[] */
    cdr_put_u32(&w, count);
    for (i = 0u; i < count; ++i) {
        char name[CORD_CDR1_JOINT_NAME_MAX];
        int written = snprintf(name, sizeof(name), "joint_%u", joints[i].joint_id);
        if (written < 0 || (size_t)written >= sizeof(name)) {
            return CORD_ERR_RANGE;
        }
        cdr_put_string(&w, name);
    }

    /* position[] */
    cdr_put_u32(&w, count);
    for (i = 0u; i < count; ++i) {
        cdr_put_f64(&w, joints[i].q);
    }

    /* velocity[] */
    cdr_put_u32(&w, count);
    for (i = 0u; i < count; ++i) {
        cdr_put_f64(&w, joints[i].dq);
    }

    /* effort[] */
    cdr_put_u32(&w, count);
    for (i = 0u; i < count; ++i) {
        cdr_put_f64(&w, joints[i].tau);
    }

    return cdr_finish_session(&w, out_len);
}

int32_t cord_cdr1_encode_imu(void* out, size_t cap, size_t* out_len, int32_t stamp_sec,
                             uint32_t stamp_nanosec, const char* frame_id, const cord_imu_t* imu) {
    cord_cdr1_writer_t w;
    uint32_t i;

    if (imu == NULL) {
        return CORD_ERR_INVAL;
    }
    cdr_begin_session(&w, out, cap);
    cdr_put_header(&w, stamp_sec, stamp_nanosec, frame_id);

    /* sensor_msgs/msg/Imu: header -> orientation -> covariance -> angular_velocity ->
     * covariance -> linear_acceleration -> covariance (字段严格交错) */
    /* geometry_msgs/Quaternion: x, y, z, w */
    cdr_put_f64(&w, imu->quat[1]);
    cdr_put_f64(&w, imu->quat[2]);
    cdr_put_f64(&w, imu->quat[3]);
    cdr_put_f64(&w, imu->quat[0]);
    /* float64[9] orientation_covariance */
    for (i = 0u; i < 9u; ++i) {
        cdr_put_f64(&w, 0.0);
    }
    /* geometry_msgs/Vector3 angular_velocity */
    for (i = 0u; i < 3u; ++i) {
        cdr_put_f64(&w, imu->gyro[i]);
    }
    /* float64[9] angular_velocity_covariance */
    for (i = 0u; i < 9u; ++i) {
        cdr_put_f64(&w, 0.0);
    }
    /* geometry_msgs/Vector3 linear_acceleration */
    for (i = 0u; i < 3u; ++i) {
        cdr_put_f64(&w, imu->accel[i]);
    }
    /* float64[9] linear_acceleration_covariance */
    for (i = 0u; i < 9u; ++i) {
        cdr_put_f64(&w, 0.0);
    }
    return cdr_finish_session(&w, out_len);
}

int32_t cord_cdr1_encode_raw_image(void* out, size_t cap, size_t* out_len, int32_t stamp_sec,
                                   uint32_t stamp_nanosec, const char* frame_id, uint32_t width,
                                   uint32_t height, const char* encoding, uint32_t step, const uint8_t* data,
                                   uint32_t data_len) {
    cord_cdr1_writer_t w;

    if (data == NULL && data_len > 0u) {
        return CORD_ERR_INVAL;
    }
    cdr_begin_session(&w, out, cap);
    /* builtin_interfaces/Time timestamp */
    cdr_put_i32(&w, stamp_sec);
    cdr_put_u32(&w, stamp_nanosec);
    cdr_put_string(&w, frame_id);
    cdr_put_u32(&w, width);
    cdr_put_u32(&w, height);
    cdr_put_string(&w, encoding);
    cdr_put_u32(&w, step);
    cdr_put_u32(&w, data_len);
    cdr_put_bytes(&w, data, (size_t)data_len);
    return cdr_finish_session(&w, out_len);
}

int32_t cord_cdr1_encode_raw_bytes(const uint8_t* data, uint32_t size, uint8_t* out, size_t cap,
                                   size_t* out_len) {
    cord_cdr1_writer_t w;

    if (data == NULL && size > 0u) {
        return CORD_ERR_INVAL;
    }
    cdr_begin_session(&w, out, cap);
    cdr_put_u32(&w, size);
    cdr_put_bytes(&w, data, (size_t)size);
    return cdr_finish_session(&w, out_len);
}

int32_t cord_cdr1_encode_pointcloud2(void* out, size_t cap, size_t* out_len, int32_t stamp_sec,
                                     uint32_t stamp_nanosec, const char* frame_id, uint32_t height,
                                     uint32_t width, const cord_cdr1_point_field_t* fields,
                                     uint32_t field_count, uint8_t is_bigendian, uint32_t point_step,
                                     uint32_t row_step, const uint8_t* data, uint32_t data_len,
                                     uint8_t is_dense) {
    cord_cdr1_writer_t w;
    uint32_t i;

    if (fields == NULL && field_count > 0u) {
        return CORD_ERR_INVAL;
    }
    if (data == NULL && data_len > 0u) {
        return CORD_ERR_INVAL;
    }
    cdr_begin_session(&w, out, cap);
    cdr_put_header(&w, stamp_sec, stamp_nanosec, frame_id);
    cdr_put_u32(&w, height);
    cdr_put_u32(&w, width);
    cdr_put_u32(&w, field_count);
    for (i = 0u; i < field_count; ++i) {
        cdr_put_string(&w, fields[i].name);
        cdr_put_u32(&w, fields[i].offset);
        cdr_put_u8(&w, fields[i].datatype);
        cdr_put_u32(&w, fields[i].count);
    }
    cdr_put_u8(&w, is_bigendian);
    cdr_put_u32(&w, point_step);
    cdr_put_u32(&w, row_step);
    cdr_put_u32(&w, data_len);
    cdr_put_bytes(&w, data, (size_t)data_len);
    cdr_put_u8(&w, is_dense);
    return cdr_finish_session(&w, out_len);
}
