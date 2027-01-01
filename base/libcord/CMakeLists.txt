# os/libcord/ — 纯 C11 零重依赖统一通信底座 (target: cord::cord)

set(CORD_LIBCORD_SOURCES
    src/copy_words32.c
    src/local_shm.c
    src/shm_path.c
    src/shm_lock.c
    src/futex.c
    src/safety_page.c
    src/snapshot_ring.c
    src/blob_pool.c
    src/svc_ring.c
    src/ic_shm.c
)

add_library(cord SHARED ${CORD_LIBCORD_SOURCES})
add_library(cord::cord ALIAS cord)

target_include_directories(cord
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${CMAKE_BINARY_DIR}/generated
)

target_compile_definitions(cord PRIVATE
    _GNU_SOURCE
    $<$<STREQUAL:${CONFIG_CORD_IC_SHM},y>:CONFIG_CORD_IC_SHM=1>
    $<$<NOT:$<STREQUAL:${CONFIG_CORD_IC_SHM},y>>:CONFIG_CORD_IC_SHM=0>
)

cord_apply_hardening(cord c11_abi)
cord_set_lib_rpath(cord)

# ARM64 交叉编译开启 ic_shm 或公共无锁原语时强制禁用 outline atomics
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|ARM64)$")
    target_compile_options(cord PRIVATE -mno-outline-atomics)
endif()

set_target_properties(cord PROPERTIES
    VERSION 0.1.0
    SOVERSION 0
    LINKER_LANGUAGE C
)

target_link_options(cord PRIVATE
    "-Wl,--version-script=${CMAKE_CURRENT_SOURCE_DIR}/src/libcord.map"
)

target_link_libraries(cord PRIVATE pthread rt)

# 安装共享库与公开头
install(TARGETS cord
    EXPORT cordTargets
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
    ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
)
install(DIRECTORY include/cord
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}"
)

# 公共头 C11 / C++20 双编 -Wpadded -Werror 门禁对象目标
add_library(cord_hdr_check_c11 OBJECT tests/hdr_check_c11.c)
target_include_directories(cord_hdr_check_c11 PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(cord_hdr_check_c11 PRIVATE c_std_11)
set_target_properties(cord_hdr_check_c11 PROPERTIES C_EXTENSIONS OFF)
cord_apply_hardening(cord_hdr_check_c11 c11_abi_headers)

add_library(cord_hdr_check_cpp20 OBJECT tests/hdr_check_cpp20.cpp)
target_include_directories(cord_hdr_check_cpp20 PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(cord_hdr_check_cpp20 PRIVATE cxx_std_20)
set_target_properties(cord_hdr_check_cpp20 PROPERTIES CXX_EXTENSIONS OFF)
cord_apply_hardening(cord_hdr_check_cpp20 c11_abi_headers)

# 8 项核心并发与故障注入单测（仅在非交叉构建时注册 ctest 运行，交叉构建仍全量编译校验）
set(CORD_LIBCORD_TESTS
    test_abi_layout
    test_snapshot_tear
    test_snapshot_sigkill
    test_single_writer
    test_blob_dekker
    test_svc_ring
    test_copy32_barrier
    test_ic_shm_no_rmw
)

foreach(_t IN LISTS CORD_LIBCORD_TESTS)
    if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/${_t}.c")
        message(FATAL_ERROR "Missing required libcord test source: tests/${_t}.c")
    endif()
    add_executable(${_t} "tests/${_t}.c")
    target_link_libraries(${_t} PRIVATE cord::cord pthread rt)
    target_include_directories(${_t} PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
        "${CMAKE_BINARY_DIR}/generated"
    )
    target_compile_definitions(${_t} PRIVATE
        _GNU_SOURCE
        $<$<STREQUAL:${CONFIG_CORD_IC_SHM},y>:CONFIG_CORD_IC_SHM=1>
        $<$<NOT:$<STREQUAL:${CONFIG_CORD_IC_SHM},y>>:CONFIG_CORD_IC_SHM=0>
    )
    cord_apply_hardening(${_t} c11_abi)
    if(NOT CMAKE_CROSSCOMPILING)
        add_test(NAME "libcord.${_t}" COMMAND ${_t})
        set_tests_properties("libcord.${_t}" PROPERTIES TIMEOUT 30)
    endif()
endforeach()

# copy_words32 为内部隐藏符号（不进入 libcord.map），白盒单测直接编译该翻译单元
target_sources(test_copy32_barrier PRIVATE src/copy_words32.c)
