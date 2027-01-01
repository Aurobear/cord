/**
 * @file hdr_check_cpp20.cpp
 * @brief C++20 严格模式 + -Wpadded -Werror 公共头（含 cord.hpp）校验编译单元。
 */
#include "cord/cord.hpp"

int cord_hdr_check_cpp20_anchor();
int cord_hdr_check_cpp20_anchor() {
    return static_cast<int>(CORD_ABI_VERSION);
}
