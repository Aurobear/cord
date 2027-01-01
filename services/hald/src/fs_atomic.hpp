/**
 * @file fs_atomic.hpp
 * @brief 守护进程共用的小型原生 POSIX 原子文件 I/O 工具（零 STL 流依赖）。
 *
 * 唯一职责：递归建目录、写全 fd、fsync 文件/目录、同目录 tmp+fsync+rename
 * 原子替换与可选 .bak 备份；不承载 JSON 序列化或业务校验。
 */

#pragma once

#include <cstddef>
#include <string>

namespace cord::hald::fs {

bool ensure_dir_recursive(const std::string& dir);
[[nodiscard]] std::string dirname_of(const std::string& path);
[[nodiscard]] bool path_exists(const std::string& path);

bool write_all_fd(int fd, const void* data, std::size_t bytes);
bool write_all_fd(int fd, const std::string& data);
bool fsync_dir(const std::string& dir);

/**
 * 原子写入 path：先写 path.tmp + fsync，若 backup_existing 且原文件存在则
 * 先构造 path.bak.tmp + fsync + rename(.bak)，始终保留原 path，最后单步
 * rename(tmp, path) 并 fsync 目录。
 */
bool write_file_atomic(const std::string& path, const std::string& content, bool backup_existing,
                       std::string* error);

}  // namespace cord::hald::fs
