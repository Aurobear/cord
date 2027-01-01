/**
 * @file manifest_writer.hpp
 * @brief 只读拓扑自省分片 `/run/cord/manifest.d/<producer>.json` 与独立持久锁协议。
 *
 * 唯一职责：对 `<runtime>/locks/manifest.<producer>.lock` 字节 0 持有 F_OFD_SETLK 独占写锁，
 * 对 `<runtime>/manifest.d/<producer>.json` 执行同目录 tmp + fsync + rename 原子更新；
 * 锁文件永不 unlink，退出时仅解锁关闭。不承载配置校验或运行期状态。
 */

#pragma once

#include "rdt_loader.hpp"

#include <cord/error.h>

#include <string>

namespace cord::hald {

std::string build_manifest_json(const LoadedRdt& rdt, const LoadedCalibration& calibration,
                                const std::string& producer, const std::string& domain_name,
                                const std::string& control_service);

class ManifestWriter {
public:
    ManifestWriter() = default;
    ~ManifestWriter();
    ManifestWriter(const ManifestWriter&) = delete;
    ManifestWriter& operator=(const ManifestWriter&) = delete;

    /* 获取活体锁并原子落盘；失败不改动既有分片 */
    int32_t open_and_write(const LoadedRdt& rdt, const LoadedCalibration& calibration,
                           const std::string& producer, const std::string& domain_name,
                           const std::string& control_service, std::string* error);
    /* 已持锁时原子刷新分片 */
    int32_t rewrite(const std::string& json_text, std::string* error);
    /* 退出释放锁（不 unlink 锁文件）；幂等 */
    void release() noexcept;

    [[nodiscard]] bool active() const noexcept { return lock_fd_ >= 0; }
    [[nodiscard]] const std::string& lock_path() const noexcept { return lock_path_; }
    [[nodiscard]] const std::string& manifest_path() const noexcept { return manifest_path_; }

private:
    int lock_fd_ = -1;
    std::string lock_path_;
    std::string manifest_path_;
};

}  // namespace cord::hald
