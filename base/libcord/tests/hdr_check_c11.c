/**
 * @file hdr_check_c11.c
 * @brief C11 严格模式 + -Wpadded -Werror 公共头校验编译单元。
 */
#include "cord/cord.h"

int cord_hdr_check_c11_anchor(void);
int cord_hdr_check_c11_anchor(void) {
    return (int)CORD_ABI_VERSION;
}
