cmake_minimum_required(VERSION 3.20)

# os/daemons/periphd/ — L3 独立非 RT 本体外设守护进程（cord-periphd）
# 仅向下依赖 libcord、cord_device_core、os/core/drivers/periph 与 os/bus/serial；
# 严禁反向依赖 hald 或链接第三方网络/仿真/LGPL 库。

set(CORD_PERIPHD_STANDALONE OFF)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(cord_periphd_standalone LANGUAGES C CXX)
    set(CORD_PERIPHD_STANDALONE ON)
    include(CTest)
    enable_testing()
endif()

get_filename_component(CORD_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

if(CORD_PERIPHD_STANDALONE)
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

    if(NOT TARGET cord::hal_abi)
        add_library(cord_hal_abi_periphd_standalone INTERFACE)
        target_include_directories(cord_hal_abi_periphd_standalone INTERFACE
            "${CORD_REPO_ROOT}/hal/include"
        )
        target_link_libraries(cord_hal_abi_periphd_standalone INTERFACE cord::cord)
        add_library(cord::hal_abi ALIAS cord_hal_abi_periphd_standalone)
    endif()

    if(NOT TARGET cord::device_core)
        add_library(cord_device_core_periphd_standalone STATIC
            "${CORD_REPO_ROOT}/hal/core/device/device_core.c"
        )
        target_include_directories(cord_device_core_periphd_standalone PUBLIC
            "${CORD_REPO_ROOT}/hal/include"
        )
        target_link_libraries(cord_device_core_periphd_standalone PUBLIC cord::hal_abi)
        cord_apply_hardening(cord_device_core_periphd_standalone c11_abi)
        add_library(cord::device_core ALIAS cord_device_core_periphd_standalone)
    endif()

    if(NOT TARGET cord::drv_periph)
        add_subdirectory("${CORD_REPO_ROOT}/hal/drivers" "${CMAKE_BINARY_DIR}/cord_drivers_build")
    endif()

    if(NOT TARGET cord::bus_serial)
        add_subdirectory("${CORD_REPO_ROOT}/hal/bus" "${CMAKE_BINARY_DIR}/cord_bus_build")
    endif()
endif()

add_library(cord_periphd_lib STATIC
    src/periphd_config.cpp
    src/manifest_writer.cpp
    src/safety_client.cpp
    src/periphd_service.cpp
    src/periphd_runtime.cpp
)
target_compile_features(cord_periphd_lib PUBLIC cxx_std_20)
set_target_properties(cord_periphd_lib PROPERTIES CXX_EXTENSIONS OFF)
target_include_directories(cord_periphd_lib
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
)
target_link_libraries(cord_periphd_lib
    PUBLIC
        cord::cord
        cord::device_core
        cord::drv_periph
        cord::bus_serial
    PRIVATE
        pthread
        rt
        m
)
cord_apply_hardening(cord_periphd_lib non_rt_app)

add_executable(cord-periphd src/main.cpp)
target_compile_features(cord-periphd PRIVATE cxx_std_20)
set_target_properties(cord-periphd PROPERTIES CXX_EXTENSIONS OFF)
target_link_libraries(cord-periphd PRIVATE cord_periphd_lib pthread rt m)
cord_apply_hardening(cord-periphd non_rt_app)
if(COMMAND cord_set_bin_rpath)
    cord_set_bin_rpath(cord-periphd)
endif()
if(DEFINED CMAKE_INSTALL_BINDIR)
    install(TARGETS cord-periphd RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
endif()

if((NOT DEFINED BUILD_TESTING OR BUILD_TESTING) AND NOT CMAKE_CROSSCOMPILING)
    add_executable(test_periphd tests/test_periphd.cpp)
    target_compile_features(test_periphd PRIVATE cxx_std_20)
    set_target_properties(test_periphd PROPERTIES CXX_EXTENSIONS OFF)
    target_link_libraries(test_periphd PRIVATE cord_periphd_lib pthread rt m util)
    cord_apply_hardening(test_periphd non_rt_app)
    add_test(NAME periphd.test_periphd COMMAND test_periphd)
    set_tests_properties(periphd.test_periphd PROPERTIES TIMEOUT 30)
endif()
