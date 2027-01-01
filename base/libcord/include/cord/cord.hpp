/**
 * @file cord.hpp
 * @brief 可选纯头文件 C++20 RAII 薄包装（严禁进入 libcord.so 二进制符号表）。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "cord/cord.h"

namespace cord {

class SafetyHandle {
public:
    SafetyHandle() = default;
    ~SafetyHandle() { close(); }
    SafetyHandle(const SafetyHandle&) = delete;
    SafetyHandle& operator=(const SafetyHandle&) = delete;

    [[nodiscard]] cord_err_t open(const char* name, const cord_safety_opts_t* opts = nullptr) {
        close();
        const cord_err_t rc = cord_safety_open(&handle_, name, opts);
        open_ = (rc == CORD_OK) ? 1u : 0u;
        return rc;
    }

    [[nodiscard]] cord_err_t create(const char* name, const cord_safety_opts_t* opts) {
        close();
        const cord_err_t rc = cord_safety_create(&handle_, name, opts);
        open_ = (rc == CORD_OK) ? 1u : 0u;
        return rc;
    }

    void close() noexcept {
        if (open_ != 0u) {
            cord_safety_close(&handle_);
            open_ = 0u;
        }
    }

    [[nodiscard]] cord_err_t read(cord_safety_snapshot_t& out) const noexcept {
        return cord_safety_read(&handle_, &out);
    }

    [[nodiscard]] cord_safety_t* raw() noexcept { return &handle_; }
    [[nodiscard]] const cord_safety_t* raw() const noexcept { return &handle_; }

private:
    cord_safety_t handle_{};
    uint64_t open_ = 0u;
};

class BlobLeaseGuard {
public:
    BlobLeaseGuard(cord_blob_t* owner, cord_blob_lease_t lease) noexcept
        : owner_(owner), lease_(lease), active_(owner != nullptr ? 1u : 0u) {}
    ~BlobLeaseGuard() { release(); }
    BlobLeaseGuard(const BlobLeaseGuard&) = delete;
    BlobLeaseGuard& operator=(const BlobLeaseGuard&) = delete;

    [[nodiscard]] cord_err_t view(const cord_blob_hdr_t*& out_hdr,
                                  std::span<const std::byte>& out_payload) const noexcept {
        const void* ptr = nullptr;
        uint32_t bytes = 0u;
        const cord_err_t rc = cord_blob_view(owner_, &lease_, &out_hdr, &ptr, &bytes);
        if (rc == CORD_OK) {
            out_payload = std::span<const std::byte>(static_cast<const std::byte*>(ptr), bytes);
        }
        return rc;
    }

    cord_err_t release() noexcept {
        if (active_ == 0u) {
            return CORD_OK;
        }
        active_ = 0u;
        return cord_blob_release(owner_, &lease_);
    }

private:
    cord_blob_t* owner_ = nullptr;
    cord_blob_lease_t lease_{};
    uint64_t active_ = 0u;
};

}  // namespace cord
