cmake_minimum_required(VERSION 3.20)

# tools/benchmarks/ — CordOS 纯 C++20 零 Python 性能基准压测套件（S1–S4 与 S1_100DOF）
# 双模式：支持独立目录（/tmp/cord-batch2-build-*）编译运行，也可由顶层 os/CMakeLists.txt 挂入。

set(CORD_BENCH_STANDALONE OFF)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(cord_benchmarks LANGUAGES C CXX)
    set(CORD_BENCH_STANDALONE ON)
    include(CTest)
    enable_testing()
endif()

get_filename_component(CORD_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

if(CORD_BENCH_STANDALONE)
    include("${CORD_REPO_ROOT}/cmake/CordHardening.cmake")
    include("${CORD_REPO_ROOT}/cmake/CordInstall.cmake")
    set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

    option(CORD_ENABLE_ASAN "Enable AddressSanitizer + UBSan" OFF)
    option(CORD_ENABLE_TSAN "Enable ThreadSanitizer" OFF)
    if(CORD_ENABLE_ASAN AND CORD_ENABLE_TSAN)
        message(FATAL_ERROR "CORD_ENABLE_ASAN and CORD_ENABLE_TSAN are mutually exclusive")
    endif()
    if(CORD_ENABLE_ASAN)
        add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
        add_link_options(-fsanitize=address,undefined)
    elseif(CORD_ENABLE_TSAN)
        add_compile_options(-fsanitize=thread -fno-omit-frame-pointer)
        add_link_options(-fsanitize=thread)
    endif()

    if(NOT TARGET cord::cord)
        add_subdirectory("${CORD_REPO_ROOT}/base/libcord" "${CMAKE_BINARY_DIR}/libcord")
    endif()
else()
    option(CORD_BUILD_BENCHMARKS "Build CordOS C++20 benchmark suite" ON)
    if(NOT CORD_BUILD_BENCHMARKS OR NOT TARGET cord::cord)
        return()
    endif()
endif()

set(CORD_BENCH_TARGETS
    bench_s1_local_ctrl
    bench_s1_100dof
    bench_s2_local_blob
    bench_s3_xboard_hol
    bench_s4_xboard_rpc
)

foreach(tgt IN LISTS CORD_BENCH_TARGETS)
    add_executable(${tgt} "${CMAKE_CURRENT_SOURCE_DIR}/${tgt}.cpp")
    target_compile_features(${tgt} PRIVATE cxx_std_20)
    set_target_properties(${tgt} PROPERTIES CXX_EXTENSIONS OFF)
    target_include_directories(${tgt} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/common")
    target_link_libraries(${tgt} PRIVATE cord::cord pthread rt m)
    cord_apply_hardening(${tgt} non_rt_tool)
    if(COMMAND cord_set_bin_rpath)
        cord_set_bin_rpath(${tgt})
    endif()
endforeach()

if((NOT DEFINED BUILD_TESTING OR BUILD_TESTING) AND NOT CMAKE_CROSSCOMPILING)
    add_test(NAME bench.smoke_s1_local_ctrl
        COMMAND bench_s1_local_ctrl --duration-ms 300 --warmup-ms 50)
    add_test(NAME bench.smoke_s1_100dof
        COMMAND bench_s1_100dof --duration-ms 300 --warmup-ms 50)
    add_test(NAME bench.smoke_s2_local_blob
        COMMAND bench_s2_local_blob --duration-ms 300 --warmup-ms 50)
    add_test(NAME bench.smoke_s3_xboard_hol
        COMMAND bench_s3_xboard_hol --duration-ms 300 --warmup-ms 50)
    add_test(NAME bench.smoke_s4_xboard_rpc
        COMMAND bench_s4_xboard_rpc --iters 100 --concurrency 7)
    set_tests_properties(
        bench.smoke_s1_local_ctrl
        bench.smoke_s1_100dof
        bench.smoke_s2_local_blob
        bench.smoke_s3_xboard_hol
        bench.smoke_s4_xboard_rpc
        PROPERTIES TIMEOUT 30
    )
endif()
