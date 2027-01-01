/* C++20 + -Wpadded -Werror 线协议头校验编译单元 */
#include "cord/wire.h"

int cord_linkd_wire_check_cpp20_anchor();
int cord_linkd_wire_check_cpp20_anchor() {
    cord_wire_hdr_t hdr{};
    cord_wire_iov_t iov{};
    hdr.magic = CORD_WIRE_MAGIC;
    iov.base = &hdr;
    iov.len = static_cast<uint32_t>(sizeof(hdr));
    iov.reserved = 0u;
    return static_cast<int>((iov.base != nullptr && iov.len == static_cast<uint32_t>(sizeof(hdr)) &&
                             cord_wire_crc32c("123456789", 9u) == 0xE3069283u)
                                ? 1
                                : 0);
}
