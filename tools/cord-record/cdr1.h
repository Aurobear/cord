/**
 * @file cdr1.h
 * @brief 纯 C11 零 ROS 2 依赖的 OMG CDR1 小端编码器（JointState / Imu / RawImage / PointCloud2）。
 *
 * 唯一职责：按 OMG CDR1 对齐规则把 CordOS 定长 POD 与 Blob 帧编码为
 * 标准 4 字节封装头 + 对齐载荷字节流，零堆分配、零外部依赖。
 */

#ifndef CORD_TOOLS_CDR1_H
#define CORD_TOOLS_CDR1_H

#include "cord/pod/imu.h"
#include "cord/pod/joint.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CORD_CDR1_HEADER_BYTES 4u
#define CORD_CDR1_JOINT_NAME_MAX 32u

typedef struct cord_cdr1_writer_s {
    uint8_t* buf;
    size_t cap;
    size_t pos;
    int failed;
} cord_cdr1_writer_t;

typedef struct cord_cdr1_point_field_s {
    const char* name;
    uint32_t offset;
    uint8_t datatype;
    uint32_t count;
} cord_cdr1_point_field_t;

int32_t cord_cdr1_encode_joint_state(void* out, size_t cap, size_t* out_len, int32_t stamp_sec,
                                     uint32_t stamp_nanosec, const char* frame_id,
                                     const cord_joint_state_t* joints, uint32_t count);

int32_t cord_cdr1_encode_imu(void* out, size_t cap, size_t* out_len, int32_t stamp_sec,
                             uint32_t stamp_nanosec, const char* frame_id, const cord_imu_t* imu);

int32_t cord_cdr1_encode_raw_image(void* out, size_t cap, size_t* out_len, int32_t stamp_sec,
                                   uint32_t stamp_nanosec, const char* frame_id, uint32_t width,
                                   uint32_t height, const char* encoding, uint32_t step, const uint8_t* data,
                                   uint32_t data_len);

int32_t cord_cdr1_encode_raw_bytes(const uint8_t* data, uint32_t size, uint8_t* out, size_t cap,
                                   size_t* out_len);

int32_t cord_cdr1_encode_pointcloud2(void* out, size_t cap, size_t* out_len, int32_t stamp_sec,
                                     uint32_t stamp_nanosec, const char* frame_id, uint32_t height,
                                     uint32_t width, const cord_cdr1_point_field_t* fields,
                                     uint32_t field_count, uint8_t is_bigendian, uint32_t point_step,
                                     uint32_t row_step, const uint8_t* data, uint32_t data_len,
                                     uint8_t is_dense);

int cord_cdr1_header_valid(const uint8_t* data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* CORD_TOOLS_CDR1_H */
