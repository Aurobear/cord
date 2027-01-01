/**
 * @file pod_decode.hpp
 * @brief cordctl 冻结 POD 自动推断与只读文本/JSON 解码接口。
 *
 * 唯一职责：按四级通道路径 + slot_stride_bytes 双重校验推断 cord/pod 冻结
 * 结构类型，并提供零副作用的人类可读与严格合规 JSON 格式化。
 */

#ifndef CORD_TOOLS_POD_DECODE_HPP
#define CORD_TOOLS_POD_DECODE_HPP

#include <cord/cord.h>

#include <cstdint>
#include <string>
#include <vector>

namespace cord::tools {

enum class PodKind : uint32_t {
    Raw = 0,
    JointState,
    JointCmd,
    Imu,
    Ft,
    HandState,
    HandCmd,
    Power,
    Battery,
    IoBank,
    Twist,
    ActionChunk,
    Blob,
};

struct PodDecodeRequest {
    PodKind kind = PodKind::Raw;
    uint32_t slot_stride_bytes = 0u;
    uint32_t slot_count = 0u;
    int64_t slot_filter = -1;
    const std::vector<std::string>* slot_names = nullptr;
};

[[nodiscard]] PodKind detect_pod_kind(const std::string& channel_name, uint32_t slot_stride_bytes,
                                      const std::string& slot_type = std::string());
[[nodiscard]] const char* pod_kind_name(PodKind kind);
[[nodiscard]] bool parse_pod_kind(const std::string& text, PodKind& out);
[[nodiscard]] uint32_t pod_kind_min_bytes(PodKind kind);
[[nodiscard]] std::string format_pod_json(const PodDecodeRequest& request, const uint8_t* data,
                                          uint32_t bytes);
[[nodiscard]] std::string format_pod_text(const PodDecodeRequest& request, const uint8_t* data,
                                          uint32_t bytes);

}  // namespace cord::tools

#endif /* CORD_TOOLS_POD_DECODE_HPP */
