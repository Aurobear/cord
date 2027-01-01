cmake_minimum_required(VERSION 3.20)

# os/daemons/linkd/ — cord-linkd 跨板纯字节透传网桥（C11 核心 + C++20 入口）
set(CORD_LINKD_STANDALONE OFF)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(cord_linkd_standalone LANGUAGES C CXX)
    set(CORD_LINKD_STANDALONE ON)
    set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
    include(CTest)
    enable_testing()
endif()

get_filename_component(CORD_LINKD_OS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

if(CORD_LINKD_STANDALONE)
    include("${CORD_LINKD_OS_ROOT}/cmake/CordHardening.cmake")
    include("${CORD_LINKD_OS_ROOT}/cmake/CordInstall.cmake")
    if(NOT TARGET cord::cord)
        set(CONFIG_CORD_IC_SHM "n")
        add_subdirectory("${CORD_LINKD_OS_ROOT}/base/libcord" "${CMAKE_BINARY_DIR}/cord_libcord_build")
    endif()
endif()

set(CORD_LINKD_CORE_SOURCES
    src/transport_sock.c
    src/linkd_proto.c
    src/safety_proxy.c
    src/manifest_sync.c
    src/linkd_shm.c
    src/linkd_core.c
    src/cpu_affinity.c
)

add_library(cord_linkd_core STATIC ${CORD_LINKD_CORE_SOURCES})
target_include_directories(cord_linkd_core
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
)
target_compile_features(cord_linkd_core PRIVATE c_std_11)
set_target_properties(cord_linkd_core PROPERTIES
    C_STANDARD 11
    C_STANDARD_REQUIRED ON
    C_EXTENSIONS OFF
)
target_compile_definitions(cord_linkd_core PRIVATE _GNU_SOURCE)
target_compile_options(cord_linkd_core PRIVATE
    -Wall -Wextra -Wshadow -Wconversion -Wsign-conversion
    -Wundef -Wstrict-prototypes -Werror
)
target_link_libraries(cord_linkd_core PUBLIC cord::cord pthread rt)
cord_apply_hardening(cord_linkd_core non_rt_net)

# 线协议头 C11 / C++20 双编 -Wpadded -Werror 门禁
add_library(cord_linkd_wire_check_c11 OBJECT tests/wire_check_c11.c)
target_include_directories(cord_linkd_wire_check_c11 PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${CORD_LINKD_OS_ROOT}/base/libcord/include"
)
target_compile_features(cord_linkd_wire_check_c11 PRIVATE c_std_11)
set_target_properties(cord_linkd_wire_check_c11 PROPERTIES C_EXTENSIONS OFF)
cord_apply_hardening(cord_linkd_wire_check_c11 c11_abi_headers)

add_library(cord_linkd_wire_check_cpp20 OBJECT tests/wire_check_cpp20.cpp)
target_include_directories(cord_linkd_wire_check_cpp20 PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${CORD_LINKD_OS_ROOT}/base/libcord/include"
)
target_compile_features(cord_linkd_wire_check_cpp20 PRIVATE cxx_std_20)
set_target_properties(cord_linkd_wire_check_cpp20 PROPERTIES CXX_EXTENSIONS OFF)
cord_apply_hardening(cord_linkd_wire_check_cpp20 c11_abi_headers)

add_executable(cord-linkd src/main.cpp)
target_compile_features(cord-linkd PRIVATE cxx_std_20)
set_target_properties(cord-linkd PROPERTIES CXX_EXTENSIONS OFF)
target_compile_definitions(cord-linkd PRIVATE _GNU_SOURCE)
target_compile_options(cord-linkd PRIVATE
    -Wall -Wextra -Wshadow -Wconversion -Wsign-conversion -Wundef -Werror
)
target_link_libraries(cord-linkd PRIVATE cord_linkd_core cord::cord pthread rt)
cord_apply_hardening(cord-linkd non_rt_net)
if(COMMAND cord_set_bin_rpath)
    cord_set_bin_rpath(cord-linkd)
endif()
if(DEFINED CMAKE_INSTALL_BINDIR)
    install(TARGETS cord-linkd RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
endif()

if(NOT CMAKE_CROSSCOMPILING)
    add_executable(test_linkd tests/test_linkd.cpp)
    target_compile_features(test_linkd PRIVATE cxx_std_20)
    set_target_properties(test_linkd PROPERTIES CXX_EXTENSIONS OFF)
    target_compile_definitions(test_linkd PRIVATE _GNU_SOURCE)
    target_compile_options(test_linkd PRIVATE
        -Wall -Wextra -Wshadow -Wconversion -Wsign-conversion -Wundef -Werror
    )
    target_include_directories(test_linkd PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
        "${CORD_LINKD_OS_ROOT}/base/libcord/include"
    )
    target_link_libraries(test_linkd PRIVATE cord_linkd_core cord::cord pthread rt)
    cord_apply_hardening(test_linkd non_rt_net)
    add_test(NAME linkd.test_linkd COMMAND test_linkd)
    set_tests_properties(linkd.test_linkd PROPERTIES TIMEOUT 120)
endif()
