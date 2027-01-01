# CordOS 芯片无关 RTOS 导出模块（ports/rtos：通用纯 C/C++ 核心，支持 Zephyr / FreeRTOS 等）
# 零修改导出 base/libcord 跨核纯 C11 子集与 hal/core + hal/drivers 纯核心给任意 RTOS 目标；
# 不硬编码任何处理器架构或厂商名称（适用于 ARM Cortex-M / Cortex-R / RISC-V 等）。

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    cmake_minimum_required(VERSION 3.22)
    project(cord_rtos_standalone VERSION 0.1.0 LANGUAGES C CXX)
endif()

get_filename_component(CORD_RTOS_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

set(CORD_RTOS_LIBCORD_INCLUDE "${CORD_RTOS_REPO_ROOT}/base/libcord/include")
set(CORD_RTOS_HAL_INCLUDE "${CORD_RTOS_REPO_ROOT}/hal/include")

# RTOS 侧仅消费 base/libcord/include/ 纯头与 copy_words32.c（由板级 SRAM 驱动绑定），
# 严禁混入含 <sys/mman.h>/<unistd.h> 的 Linux 共享内存源。
set(CORD_RTOS_LIBCORD_SOURCES
    "${CORD_RTOS_REPO_ROOT}/base/libcord/src/copy_words32.c"
)

# hal/ 平台无关纯核心与全套协议驱动（零 POSIX 头文件，零修改导出）
# 纯 C11 核心（device_core + 全套协议驱动 + copy_words32）在 minimal-libc / 无 libstdc++ 环境可直接启用；
# C++20 安全与变换子模块默认开启，目标工具链无完整 libstdc++ 时可传 -DCORD_RTOS_ENABLE_CXX=OFF 仅导出 C11 子集。
option(CORD_RTOS_ENABLE_CXX "Include C++20 safety/transforms sources in cord_rtos" ON)
option(CORD_RTOS_ENABLE_DRIVERS "Include HAL protocol drivers in cord_rtos" ON)

set(CORD_RTOS_BASE_CORE_SOURCES
    "${CORD_RTOS_REPO_ROOT}/hal/core/device/device_core.c"
)

set(CORD_RTOS_DRIVER_SOURCES
    "${CORD_RTOS_REPO_ROOT}/hal/drivers/actuator/cia402_actuator.c"
    "${CORD_RTOS_REPO_ROOT}/hal/drivers/actuator/mit_can_actuator.c"
    "${CORD_RTOS_REPO_ROOT}/hal/drivers/actuator/actuator_registry.c"
    "${CORD_RTOS_REPO_ROOT}/hal/drivers/common/cia402_codec.c"
    "${CORD_RTOS_REPO_ROOT}/hal/drivers/common/modbus_rtu.c"
    "${CORD_RTOS_REPO_ROOT}/hal/drivers/common/mit_can_codec.c"
    "${CORD_RTOS_REPO_ROOT}/hal/drivers/imu/serial_imu.c"
    "${CORD_RTOS_REPO_ROOT}/hal/drivers/ft/serial_ft.c"
    "${CORD_RTOS_REPO_ROOT}/hal/drivers/hand/serial_hand.c"
    "${CORD_RTOS_REPO_ROOT}/hal/drivers/periph/power_bms_io.c"
)

set(CORD_RTOS_CXX_CORE_SOURCES
    "${CORD_RTOS_REPO_ROOT}/hal/core/safety/safety_interlock.cpp"
    "${CORD_RTOS_REPO_ROOT}/hal/core/safety/fault_journal.cpp"
    "${CORD_RTOS_REPO_ROOT}/hal/core/safety/system_fsm.cpp"
    "${CORD_RTOS_REPO_ROOT}/hal/core/safety/axis_guard.cpp"
    "${CORD_RTOS_REPO_ROOT}/hal/core/safety/mech_group_guard.cpp"
    "${CORD_RTOS_REPO_ROOT}/hal/core/safety/watchdog_hub.cpp"
    "${CORD_RTOS_REPO_ROOT}/hal/core/safety/calibration_tx.cpp"
    "${CORD_RTOS_REPO_ROOT}/hal/core/transforms/parallel_ankle_2dof.cpp"
)

set(CORD_RTOS_ALL_SOURCES ${CORD_RTOS_LIBCORD_SOURCES} ${CORD_RTOS_BASE_CORE_SOURCES})
if(CORD_RTOS_ENABLE_DRIVERS)
    list(APPEND CORD_RTOS_ALL_SOURCES ${CORD_RTOS_DRIVER_SOURCES})
endif()
if(CORD_RTOS_ENABLE_CXX)
    list(APPEND CORD_RTOS_ALL_SOURCES ${CORD_RTOS_CXX_CORE_SOURCES})
endif()
# 绝不导出私有 base/libcord/src 到 PUBLIC include 路径
set(CORD_RTOS_PUBLIC_INCLUDES
    "${CORD_RTOS_LIBCORD_INCLUDE}"
    "${CORD_RTOS_HAL_INCLUDE}"
    "${CORD_RTOS_REPO_ROOT}/hal/drivers"
    "${CORD_RTOS_REPO_ROOT}/hal/drivers/actuator"
)

# 仅当 CONFIG_CORD_IC_SHM 明确为 "y" 或 "1" 时启用，其余一律 0
if(DEFINED CONFIG_CORD_IC_SHM AND
   (CONFIG_CORD_IC_SHM STREQUAL "y" OR CONFIG_CORD_IC_SHM STREQUAL "1"))
    set(CORD_RTOS_IC_SHM 1)
else()
    set(CORD_RTOS_IC_SHM 0)
endif()

if(COMMAND zephyr_library_named)
    zephyr_library_named(cord_rtos)
    zephyr_library_sources(${CORD_RTOS_ALL_SOURCES})
    zephyr_include_directories(${CORD_RTOS_PUBLIC_INCLUDES})
else()
    add_library(cord_rtos STATIC ${CORD_RTOS_ALL_SOURCES})
    target_include_directories(cord_rtos PUBLIC ${CORD_RTOS_PUBLIC_INCLUDES})
endif()

target_compile_definitions(cord_rtos PUBLIC CONFIG_CORD_IC_SHM=${CORD_RTOS_IC_SHM})
if(TARGET cord_rtos)
    if(CORD_RTOS_ENABLE_CXX)
        target_compile_features(cord_rtos PUBLIC c_std_11 cxx_std_20)
        target_compile_options(cord_rtos PRIVATE
            $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti>
        )
    else()
        target_compile_features(cord_rtos PUBLIC c_std_11)
    endif()
endif()
