# os/core/drivers/actuator/ — L1 纯核心执行器协议驱动（CiA-402 / MIT-CAN / 静态注册表）
# 由 os/core/CMakeLists.txt 通过 add_subdirectory(drivers/actuator) 挂入。

add_library(cord_drv_actuator STATIC
    cia402_actuator.c
    mit_can_actuator.c
    actuator_registry.c
)
add_library(cord::drv_actuator ALIAS cord_drv_actuator)

target_include_directories(cord_drv_actuator
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../../include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)

target_link_libraries(cord_drv_actuator
    PUBLIC
        cord::cord
        cord::hal_abi
        cord::device_core
)

cord_apply_hardening(cord_drv_actuator c11_abi)
