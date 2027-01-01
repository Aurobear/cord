cmake_minimum_required(VERSION 3.20)

# os/core/drivers/ — L1 平台无关纯核心协议基库与非执行器设备驱动
# 双模式：既可被 os/core/CMakeLists.txt 通过 add_subdirectory(drivers) 挂入，
# 也可在独立构建目录（/tmp/cord-m2b-build-*）单独配置并运行单测。

set(CORD_DRV_STANDALONE OFF)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(cord_drivers LANGUAGES C CXX)
    set(CORD_DRV_STANDALONE ON)
    include(CTest)
    enable_testing()
endif()

get_filename_component(CORD_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
get_filename_component(CORD_HAL_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)

if(CORD_DRV_STANDALONE)
    include("${CORD_REPO_ROOT}/cmake/CordHardening.cmake")
    include("${CORD_REPO_ROOT}/cmake/CordInstall.cmake")
    set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

    option(CORD_ENABLE_ASAN "Enable AddressSanitizer + UBSan" OFF)
    option(CORD_ENABLE_TSAN "Enable ThreadSanitizer" OFF)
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
        add_library(cord_hal_abi_drv_standalone INTERFACE)
        target_include_directories(cord_hal_abi_drv_standalone INTERFACE
            "${CORD_HAL_ROOT}/include"
        )
        target_link_libraries(cord_hal_abi_drv_standalone INTERFACE cord::cord)
        add_library(cord::hal_abi ALIAS cord_hal_abi_drv_standalone)
    endif()

    if(NOT TARGET cord::device_core)
        add_library(cord_device_core_drv_standalone STATIC
            "${CORD_HAL_ROOT}/core/device/device_core.c"
        )
        target_include_directories(cord_device_core_drv_standalone PUBLIC
            "${CORD_HAL_ROOT}/include"
        )
        target_link_libraries(cord_device_core_drv_standalone PUBLIC cord::hal_abi)
        cord_apply_hardening(cord_device_core_drv_standalone c11_abi)
        add_library(cord::device_core ALIAS cord_device_core_drv_standalone)
    endif()
endif()

# ── 1. L1 通用协议编解码基库（纯 C11 c11_abi）──
add_library(cord_drv_common STATIC
    common/cia402_codec.c
    common/modbus_rtu.c
    common/mit_can_codec.c
)
add_library(cord::drv_common ALIAS cord_drv_common)
target_include_directories(cord_drv_common
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
        $<BUILD_INTERFACE:${CORD_HAL_ROOT}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(cord_drv_common PUBLIC cord::hal_abi)
cord_apply_hardening(cord_drv_common c11_abi)

# ── 2. L1 串口 IMU 协议驱动（纯 C11 c11_abi）──
add_library(cord_drv_imu STATIC
    imu/serial_imu.c
)
add_library(cord::drv_imu ALIAS cord_drv_imu)
target_include_directories(cord_drv_imu
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
        $<BUILD_INTERFACE:${CORD_HAL_ROOT}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(cord_drv_imu PUBLIC cord::drv_common cord::device_core)
cord_apply_hardening(cord_drv_imu c11_abi)

# ── 3. L1 串口六维力传感器协议驱动（纯 C11 c11_abi）──
add_library(cord_drv_ft STATIC
    ft/serial_ft.c
)
add_library(cord::drv_ft ALIAS cord_drv_ft)
target_include_directories(cord_drv_ft
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
        $<BUILD_INTERFACE:${CORD_HAL_ROOT}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(cord_drv_ft PUBLIC cord::drv_common cord::device_core)
cord_apply_hardening(cord_drv_ft c11_abi)

# ── 4. L1 串口 6–16 轴灵巧手协议驱动（纯 C11 c11_abi）──
add_library(cord_drv_hand STATIC
    hand/serial_hand.c
)
add_library(cord::drv_hand ALIAS cord_drv_hand)
target_include_directories(cord_drv_hand
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
        $<BUILD_INTERFACE:${CORD_HAL_ROOT}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(cord_drv_hand PUBLIC cord::drv_common cord::device_core)
cord_apply_hardening(cord_drv_hand c11_abi)

# ── 5. L1 本体外设（电源板/BMS/IO Bank）Modbus-RTU 协议驱动（纯 C11 c11_abi）──
add_library(cord_drv_periph STATIC
    periph/power_bms_io.c
)
add_library(cord::drv_periph ALIAS cord_drv_periph)
target_include_directories(cord_drv_periph
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
        $<BUILD_INTERFACE:${CORD_HAL_ROOT}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(cord_drv_periph PUBLIC cord::drv_common cord::device_core)
cord_apply_hardening(cord_drv_periph c11_abi)

if(NOT CORD_DRV_STANDALONE)
    install(TARGETS cord_drv_common cord_drv_imu cord_drv_ft cord_drv_hand cord_drv_periph
        EXPORT cordTargets
        ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
    )
    install(FILES
        common/byte_order.h
        common/cia402_codec.h
        common/modbus_rtu.h
        common/mit_can_codec.h
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/cord/drivers/common"
    )
    install(FILES imu/serial_imu.h DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/cord/drivers/imu")
    install(FILES ft/serial_ft.h DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/cord/drivers/ft")
    install(FILES hand/serial_hand.h DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/cord/drivers/hand")
    install(FILES periph/power_bms_io.h DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/cord/drivers/periph")
endif()

# ── 6. 纯核心驱动单测（rt_pure_core，非交叉编译时注册 CTest；兼容顶层未 include(CTest) 场景）──
if((NOT DEFINED BUILD_TESTING OR BUILD_TESTING) AND NOT CMAKE_CROSSCOMPILING)
    add_executable(test_drivers_common "${CORD_HAL_ROOT}/tests/test_drivers_common.cpp")
    cord_apply_hardening(test_drivers_common rt_pure_core)
    target_link_libraries(test_drivers_common PRIVATE cord::drv_common)
    add_test(NAME core.test_drivers_common COMMAND test_drivers_common)

    add_executable(test_drivers_sensors_hand "${CORD_HAL_ROOT}/tests/test_drivers_sensors_hand.cpp")
    cord_apply_hardening(test_drivers_sensors_hand rt_pure_core)
    target_link_libraries(test_drivers_sensors_hand PRIVATE
        cord::drv_imu cord::drv_ft cord::drv_hand cord::device_core
    )
    add_test(NAME core.test_drivers_sensors_hand COMMAND test_drivers_sensors_hand)

    add_executable(test_drivers_periph "${CORD_HAL_ROOT}/tests/test_drivers_periph.cpp")
    cord_apply_hardening(test_drivers_periph rt_pure_core)
    target_link_libraries(test_drivers_periph PRIVATE cord::drv_periph cord::device_core)
    add_test(NAME core.test_drivers_periph COMMAND test_drivers_periph)
endif()
