# hal/ — 统一硬件抽象与设备模型层（纯核心 + 协议驱动 + OS 物理总线）

# 公共 HAL ABI 头（严格单向：bus.h -> driver.h -> device.h / transform.h；C11/C++20 -Wpadded -Werror）
add_library(cord_hal_abi INTERFACE)
add_library(cord::hal_abi ALIAS cord_hal_abi)
target_include_directories(cord_hal_abi
    INTERFACE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(cord_hal_abi INTERFACE cord::cord)

# 统一设备驱动模型、运行时设备实例与静态拓扑核心（L1 纯 C11，零 POSIX/堆分配）
add_library(cord_device_core STATIC
    core/device/device_core.c
)
add_library(cord::device_core ALIAS cord_device_core)
target_include_directories(cord_device_core
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(cord_device_core PUBLIC cord::hal_abi)
cord_apply_hardening(cord_device_core c11_abi)

# SafetyCage 纯核心（rt_pure_core：零 POSIX/异常/RTTI/堆分配）
add_library(cord_hal_safety STATIC
    core/safety/safety_interlock.cpp
    core/safety/fault_journal.cpp
    core/safety/system_fsm.cpp
    core/safety/axis_guard.cpp
    core/safety/mech_group_guard.cpp
    core/safety/watchdog_hub.cpp
    core/safety/calibration_tx.cpp
)
add_library(cord::hal_safety ALIAS cord_hal_safety)
target_include_directories(cord_hal_safety
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(cord_hal_safety PUBLIC cord::hal_abi)
cord_apply_hardening(cord_hal_safety rt_pure_core)

# 同步并联机构变换纯核心（rt_pure_core）
add_library(cord_transforms STATIC
    core/transforms/parallel_ankle_2dof.cpp
)
add_library(cord::transforms ALIAS cord_transforms)
target_include_directories(cord_transforms
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(cord_transforms PUBLIC cord::hal_abi)
cord_apply_hardening(cord_transforms rt_pure_core)

# L1 纯核心设备协议驱动（执行器 + 通用编解码/IMU/六维力/灵巧手/外设）
add_subdirectory(drivers/actuator)
add_subdirectory(drivers)

# L2 OS 物理总线实现（CAN / Serial / EtherCAT）
add_subdirectory(bus)

# 交叉编译引导：使用宿主机原生 cord-rdtc 生成 HAL ABI 静态断言
if(CMAKE_CROSSCOMPILING)
    if(NOT CORD_RDTC_HOST_BIN)
        message(FATAL_ERROR "交叉编译 HAL ABI 检查需要 -DCORD_RDTC_HOST_BIN=<宿主机原生 cord-rdtc 路径>")
    endif()
    if(NOT EXISTS "${CORD_RDTC_HOST_BIN}")
        message(FATAL_ERROR "CORD_RDTC_HOST_BIN 指向的宿主机原生 cord-rdtc 不存在: ${CORD_RDTC_HOST_BIN}")
    endif()
    set(CORD_HAL_RDTC_EMIT_BIN "${CORD_RDTC_HOST_BIN}")
    set(CORD_HAL_RDTC_EMIT_DEPENDS "${CORD_RDTC_HOST_BIN}")
else()
    set(CORD_HAL_RDTC_EMIT_BIN "$<TARGET_FILE:cord-rdtc>")
    set(CORD_HAL_RDTC_EMIT_DEPENDS cord-rdtc)
endif()

set(CORD_HAL_ABI_CHECK_C "${CMAKE_CURRENT_BINARY_DIR}/hal_abi_check_gen.c")
set(CORD_HAL_ABI_CHECK_CPP "${CMAKE_CURRENT_BINARY_DIR}/hal_abi_check_gen.cpp")

add_custom_command(
    OUTPUT "${CORD_HAL_ABI_CHECK_C}" "${CORD_HAL_ABI_CHECK_CPP}"
    COMMAND "${CORD_HAL_RDTC_EMIT_BIN}" --emit-abi-check
            --abi-slots "${CORD_HAL_ABI_SLOTS_JSON}"
            --out-c "${CORD_HAL_ABI_CHECK_C}"
            --out-cpp "${CORD_HAL_ABI_CHECK_CPP}"
    DEPENDS ${CORD_HAL_RDTC_EMIT_DEPENDS} "${CORD_HAL_ABI_SLOTS_JSON}"
    COMMENT "Generating HAL ABI static assert checks via cord-rdtc"
    VERBATIM
)

add_executable(cord_hal_abi_check_c11 "${CORD_HAL_ABI_CHECK_C}")
target_include_directories(cord_hal_abi_check_c11 PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${CMAKE_SOURCE_DIR}/base/libcord/include"
)
target_compile_features(cord_hal_abi_check_c11 PRIVATE c_std_11)
set_target_properties(cord_hal_abi_check_c11 PROPERTIES C_EXTENSIONS OFF)
cord_apply_hardening(cord_hal_abi_check_c11 c11_abi_headers)

add_executable(cord_hal_abi_check_cpp20 "${CORD_HAL_ABI_CHECK_CPP}")
target_include_directories(cord_hal_abi_check_cpp20 PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${CMAKE_SOURCE_DIR}/base/libcord/include"
)
target_compile_features(cord_hal_abi_check_cpp20 PRIVATE cxx_std_20)
set_target_properties(cord_hal_abi_check_cpp20 PROPERTIES CXX_EXTENSIONS OFF)
cord_apply_hardening(cord_hal_abi_check_cpp20 c11_abi_headers)

if(NOT CMAKE_CROSSCOMPILING)
    add_test(NAME hal.abi_check_c11 COMMAND cord_hal_abi_check_c11)
    add_test(NAME hal.abi_check_cpp20 COMMAND cord_hal_abi_check_cpp20)
endif()

# 纯核心单测（rt_pure_core，仅非交叉构建注册 ctest 运行）
add_executable(test_safety_core tests/test_safety_core.cpp)
target_compile_features(test_safety_core PRIVATE cxx_std_20)
set_target_properties(test_safety_core PROPERTIES CXX_EXTENSIONS OFF)
cord_apply_hardening(test_safety_core rt_pure_core)
target_link_libraries(test_safety_core PRIVATE cord::hal_safety m)

add_executable(test_transforms tests/test_transforms.cpp)
target_compile_features(test_transforms PRIVATE cxx_std_20)
set_target_properties(test_transforms PROPERTIES CXX_EXTENSIONS OFF)
cord_apply_hardening(test_transforms rt_pure_core)
target_link_libraries(test_transforms PRIVATE cord::transforms m)

add_executable(test_device_core tests/test_device_core.cpp)
target_compile_features(test_device_core PRIVATE cxx_std_20)
set_target_properties(test_device_core PROPERTIES CXX_EXTENSIONS OFF)
cord_apply_hardening(test_device_core rt_pure_core)
target_link_libraries(test_device_core PRIVATE cord::device_core)

add_executable(test_actuator_drivers tests/test_actuator_drivers.cpp)
target_compile_features(test_actuator_drivers PRIVATE cxx_std_20)
set_target_properties(test_actuator_drivers PROPERTIES CXX_EXTENSIONS OFF)
cord_apply_hardening(test_actuator_drivers rt_pure_core)
target_link_libraries(test_actuator_drivers PRIVATE cord::drv_actuator m)

if(NOT CMAKE_CROSSCOMPILING)
    add_test(NAME hal.test_safety_core COMMAND test_safety_core)
    add_test(NAME hal.test_transforms COMMAND test_transforms)
    add_test(NAME hal.test_device_core COMMAND test_device_core)
    add_test(NAME hal.test_actuator_drivers COMMAND test_actuator_drivers)
endif()

# 安装公共头与静态/接口目标到 cordTargets 导出集
install(TARGETS cord_hal_abi EXPORT cordTargets)
install(TARGETS cord_device_core cord_hal_safety cord_transforms cord_drv_actuator
    EXPORT cordTargets
    ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
)
install(DIRECTORY include/cord/hal DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/cord")
install(DIRECTORY include/cord/core DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/cord")
