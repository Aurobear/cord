# bridges/simd/ — 通用仿真守护进程 cord-simd + 多物理引擎可插拔纯 C ABI 后端

cmake_minimum_required(VERSION 3.20)

get_filename_component(CORD_SIMD_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

set(CORD_SIMD_STANDALONE OFF)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(CORD_SIMD_STANDALONE ON)
    project(cord_simd_standalone VERSION 0.1.0 LANGUAGES C CXX)
    include("${CORD_SIMD_REPO_ROOT}/cmake/CordHardening.cmake")
    include("${CORD_SIMD_REPO_ROOT}/cmake/CordInstall.cmake")
    enable_testing()

    # 独立构建模式：仅拉起 simd 所需最小底座（libcord + transforms + hal_abi）
    set(CORD_SIMD_LIBCORD_SOURCES
        "${CORD_SIMD_REPO_ROOT}/base/libcord/src/copy_words32.c"
        "${CORD_SIMD_REPO_ROOT}/base/libcord/src/local_shm.c"
        "${CORD_SIMD_REPO_ROOT}/base/libcord/src/shm_path.c"
        "${CORD_SIMD_REPO_ROOT}/base/libcord/src/shm_lock.c"
        "${CORD_SIMD_REPO_ROOT}/base/libcord/src/futex.c"
        "${CORD_SIMD_REPO_ROOT}/base/libcord/src/safety_page.c"
        "${CORD_SIMD_REPO_ROOT}/base/libcord/src/snapshot_ring.c"
        "${CORD_SIMD_REPO_ROOT}/base/libcord/src/blob_pool.c"
        "${CORD_SIMD_REPO_ROOT}/base/libcord/src/svc_ring.c"
        "${CORD_SIMD_REPO_ROOT}/base/libcord/src/ic_shm.c"
    )
    add_library(cord SHARED ${CORD_SIMD_LIBCORD_SOURCES})
    add_library(cord::cord ALIAS cord)
    target_include_directories(cord
        PUBLIC "${CORD_SIMD_REPO_ROOT}/base/libcord/include"
        PRIVATE "${CORD_SIMD_REPO_ROOT}/base/libcord/src"
    )
    target_compile_definitions(cord PRIVATE _GNU_SOURCE CONFIG_CORD_IC_SHM=0)
    cord_apply_hardening(cord c11_abi)
    cord_set_lib_rpath(cord)
    set_target_properties(cord PROPERTIES VERSION 0.1.0 SOVERSION 0 LINKER_LANGUAGE C)
    target_link_options(cord PRIVATE
        "-Wl,--version-script=${CORD_SIMD_REPO_ROOT}/base/libcord/src/libcord.map"
    )
    target_link_libraries(cord PRIVATE pthread rt)

    add_library(cord_hal_abi INTERFACE)
    add_library(cord::hal_abi ALIAS cord_hal_abi)
    target_include_directories(cord_hal_abi INTERFACE
        "${CORD_SIMD_REPO_ROOT}/hal/include"
        "${CORD_SIMD_REPO_ROOT}/base/libcord/include"
    )
    target_link_libraries(cord_hal_abi INTERFACE cord::cord)

    add_library(cord_transforms STATIC
        "${CORD_SIMD_REPO_ROOT}/hal/core/transforms/parallel_ankle_2dof.cpp"
    )
    add_library(cord::transforms ALIAS cord_transforms)
    target_include_directories(cord_transforms PUBLIC "${CORD_SIMD_REPO_ROOT}/hal/include")
    target_link_libraries(cord_transforms PUBLIC cord::hal_abi)
    cord_apply_hardening(cord_transforms rt_pure_core)
endif()

# ---------- 公共头 C11/C++20 -Wpadded -Werror 静态检查目标 ----------
add_library(cord_simd_hdr_check_c11 OBJECT tests/hdr_check_c11.c)
target_include_directories(cord_simd_hdr_check_c11 PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${CORD_SIMD_REPO_ROOT}/hal/include"
    "${CORD_SIMD_REPO_ROOT}/base/libcord/include"
)
target_compile_features(cord_simd_hdr_check_c11 PRIVATE c_std_11)
set_target_properties(cord_simd_hdr_check_c11 PROPERTIES C_EXTENSIONS OFF)
if(COMMAND cord_apply_hardening)
    cord_apply_hardening(cord_simd_hdr_check_c11 c11_abi_headers)
endif()

add_library(cord_simd_hdr_check_cpp20 OBJECT tests/hdr_check_cpp20.cpp)
target_include_directories(cord_simd_hdr_check_cpp20 PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${CORD_SIMD_REPO_ROOT}/hal/include"
    "${CORD_SIMD_REPO_ROOT}/base/libcord/include"
)
target_compile_features(cord_simd_hdr_check_cpp20 PRIVATE cxx_std_20)
set_target_properties(cord_simd_hdr_check_cpp20 PROPERTIES CXX_EXTENSIONS OFF)
if(COMMAND cord_apply_hardening)
    cord_apply_hardening(cord_simd_hdr_check_cpp20 c11_abi_headers)
endif()

# ---------- 通用仿真核心库与 cord-simd 可执行文件 ----------
add_library(cord_simd_lib STATIC
    src/sim_runner.cpp
    backends/kinematic/kinematic_backend.cpp
)
target_include_directories(cord_simd_lib
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
        "${CORD_SIMD_REPO_ROOT}/hal/include"
        "${CORD_SIMD_REPO_ROOT}/base/libcord/include"
    PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/backends/kinematic"
)
target_link_libraries(cord_simd_lib
    PUBLIC
        cord::cord
        cord::transforms
        cord::hal_abi
    PRIVATE
        pthread rt m ${CMAKE_DL_LIBS}
)
target_compile_features(cord_simd_lib PUBLIC cxx_std_20)
set_target_properties(cord_simd_lib PROPERTIES CXX_EXTENSIONS OFF)
if(COMMAND cord_apply_hardening)
    cord_apply_hardening(cord_simd_lib non_rt_bridge)
endif()

add_executable(cord-simd src/main.cpp)
target_link_libraries(cord-simd PRIVATE cord_simd_lib pthread rt m ${CMAKE_DL_LIBS})
target_compile_features(cord-simd PRIVATE cxx_std_20)
set_target_properties(cord-simd PROPERTIES CXX_EXTENSIONS OFF)
if(COMMAND cord_apply_hardening)
    cord_apply_hardening(cord-simd non_rt_bridge)
endif()
if(COMMAND cord_set_bin_rpath)
    cord_set_bin_rpath(cord-simd)
endif()
if(DEFINED CMAKE_INSTALL_BINDIR AND NOT CMAKE_INSTALL_BINDIR STREQUAL "")
    install(TARGETS cord-simd RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
endif()

# ---------- 可选 MuJoCo 动态后端插件（提供 SDK 时构建，否则优雅跳过） ----------
set(CORD_MUJOCO_INCLUDE_DIR "" CACHE PATH "MuJoCo SDK include directory")
set(CORD_MUJOCO_LIBRARY "" CACHE FILEPATH "MuJoCo shared library path")
option(CORD_SIM_ENABLE_MUJOCO "Build libcord-sim-mujoco.so when MuJoCo SDK is provided" ON)
if(CORD_SIM_ENABLE_MUJOCO
   AND NOT CORD_MUJOCO_INCLUDE_DIR STREQUAL ""
   AND NOT CORD_MUJOCO_LIBRARY STREQUAL ""
   AND EXISTS "${CORD_MUJOCO_INCLUDE_DIR}"
   AND EXISTS "${CORD_MUJOCO_LIBRARY}")
    add_library(cord_sim_mujoco MODULE backends/mujoco/mujoco_plugin.cpp)
    target_include_directories(cord_sim_mujoco PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
        "${CORD_SIMD_REPO_ROOT}/hal/include"
        "${CORD_SIMD_REPO_ROOT}/base/libcord/include"
        "${CORD_MUJOCO_INCLUDE_DIR}"
    )
    target_link_libraries(cord_sim_mujoco PRIVATE "${CORD_MUJOCO_LIBRARY}" m)
    target_compile_features(cord_sim_mujoco PRIVATE cxx_std_20)
    set_target_properties(cord_sim_mujoco PROPERTIES
        CXX_EXTENSIONS OFF
        PREFIX "lib"
        OUTPUT_NAME "cord-sim-mujoco"
    )
    target_compile_options(cord_sim_mujoco PRIVATE
        -fvisibility=hidden -Wall -Wextra -Wshadow -Wconversion -Wundef -Wformat=2 -Werror
    )
    target_link_options(cord_sim_mujoco PRIVATE
        "-Wl,--version-script=${CMAKE_CURRENT_SOURCE_DIR}/backends/sim_plugin.map"
    )
    if(COMMAND cord_set_plugin_rpath)
        cord_set_plugin_rpath(cord_sim_mujoco)
    endif()
    if(DEFINED CMAKE_INSTALL_LIBDIR AND NOT CMAKE_INSTALL_LIBDIR STREQUAL "")
        install(TARGETS cord_sim_mujoco LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/cord/plugins")
    endif()
else()
    message(STATUS "cord-simd: MuJoCo SDK not provided; skipping libcord-sim-mujoco.so")
endif()

# ---------- 单测动态后端插件（验证 --backend-plugin 零改码接入） ----------
add_library(cord_sim_dummy_test MODULE tests/dummy_plugin.cpp)
target_include_directories(cord_sim_dummy_test PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${CORD_SIMD_REPO_ROOT}/hal/include"
    "${CORD_SIMD_REPO_ROOT}/base/libcord/include"
)
target_link_libraries(cord_sim_dummy_test PRIVATE m)
target_compile_features(cord_sim_dummy_test PRIVATE cxx_std_20)
set_target_properties(cord_sim_dummy_test PROPERTIES
    CXX_EXTENSIONS OFF
    PREFIX "lib"
    OUTPUT_NAME "cord-sim-dummy-test"
)
target_compile_options(cord_sim_dummy_test PRIVATE
    -fvisibility=hidden -Wall -Wextra -Wshadow -Wconversion -Wundef -Wformat=2 -Werror
)
target_link_options(cord_sim_dummy_test PRIVATE
    "-Wl,--version-script=${CMAKE_CURRENT_SOURCE_DIR}/backends/sim_plugin.map"
)

# ---------- 单测独立编译 SimBridgeBackend（不依赖主构建挂入 hald 的源列表） ----------
add_library(cord_sim_bridge_test_lib STATIC
    "${CORD_SIMD_REPO_ROOT}/services/hald/backends/sim_bridge.cpp"
)
target_include_directories(cord_sim_bridge_test_lib
    PUBLIC
        "${CORD_SIMD_REPO_ROOT}/services/hald/include"
        "${CORD_SIMD_REPO_ROOT}/services/hald/backends"
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
        "${CORD_SIMD_REPO_ROOT}/hal/include"
        "${CORD_SIMD_REPO_ROOT}/base/libcord/include"
)
target_link_libraries(cord_sim_bridge_test_lib PUBLIC cord::hal_abi cord::cord)
target_compile_features(cord_sim_bridge_test_lib PUBLIC cxx_std_20)
set_target_properties(cord_sim_bridge_test_lib PROPERTIES CXX_EXTENSIONS OFF)
if(COMMAND cord_apply_hardening)
    cord_apply_hardening(cord_sim_bridge_test_lib non_rt_bridge)
endif()

add_executable(test_simd_lockstep tests/test_simd_lockstep.cpp)
target_link_libraries(test_simd_lockstep PRIVATE
    cord_simd_lib
    cord_sim_bridge_test_lib
    cord::cord
    cord::transforms
    cord::hal_abi
    pthread rt m ${CMAKE_DL_LIBS}
)
target_compile_features(test_simd_lockstep PRIVATE cxx_std_20)
set_target_properties(test_simd_lockstep PROPERTIES CXX_EXTENSIONS OFF)
target_compile_definitions(test_simd_lockstep PRIVATE
    CORD_SIMD_BIN="$<TARGET_FILE:cord-simd>"
    CORD_SIM_DUMMY_PLUGIN="$<TARGET_FILE:cord_sim_dummy_test>"
)
add_dependencies(test_simd_lockstep cord-simd cord_sim_dummy_test)
if(COMMAND cord_apply_hardening)
    cord_apply_hardening(test_simd_lockstep non_rt_bridge)
endif()
if(NOT CMAKE_CROSSCOMPILING)
    add_test(NAME simd.test_simd_lockstep COMMAND test_simd_lockstep)
    set_tests_properties(simd.test_simd_lockstep PROPERTIES TIMEOUT 120)
endif()
