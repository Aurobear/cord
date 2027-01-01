/**
 * @file manifest_writer.hpp
 * @brief cord-periphd 独占 manifest 分片原子写入器。
 *
 * 唯一职责：先持有持久锁 <runtime_dir>/locks/manifest.periphd.lock，
 * 再以同目录 .tmp + fsync + rename 原子替换 <runtime_dir>/manifest.d/periphd.json。
 */

#pragma once

#include "periphd_config.hpp"

#include <string>

namespace cord::periphd {

[[nodiscard]] std::string build_periphd_manifest_json(const PeriphdConfig& cfg);

[[nodiscard]] bool write_periphd_manifest_atomic(const PeriphdConfig& cfg, std::string* err_out) noexcept;

}  // namespace cord::periphd
