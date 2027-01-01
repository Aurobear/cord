/* C++20 -Wpadded -Werror 公共头门禁对象：sim_plant_pdi.h + sim_backend.h */
#include "cord/sim_backend.h"
#include "cord/sim_plant_pdi.h"

int cord_simd_hdr_check_cpp20() {
    return static_cast<int>(sizeof(cord_sim_backend_cfg_t) + sizeof(cord_sim_plant_t));
}
