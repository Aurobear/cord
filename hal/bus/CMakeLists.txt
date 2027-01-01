# os/bus/ — CordOS L2 Linux 物理总线层（CAN / Serial / EtherCAT 三族通用架构）
# 目录对称划分：<总线族>/<具体传输或主站后端>/
# 支持双模式：顶层 os/CMakeLists.txt 通过 add_subdirectory(bus) 挂载，或在独立临时目录单独验证。

cmake_minimum_required(VERSION 3.22)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(cordos_bus_standalone VERSION 0.1.0 LANGUAGES C CXX)
    set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
    enable_testing()

    get_filename_component(CORD_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
    get_filename_component(CORD_HAL_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
    list(APPEND CMAKE_MODULE_PATH "${CORD_REPO_ROOT}/cmake")
    include(CordHardening)
    include(CordInstall)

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

    set(CORD_BUS_STANDALONE ON)
    if(NOT TARGET cord::cord)
        add_subdirectory("${CORD_REPO_ROOT}/base/libcord" "${CMAKE_BINARY_DIR}/libcord")
    endif()

    add_library(cord_standalone_hal_abi INTERFACE)
    add_library(cord::hal_abi ALIAS cord_standalone_hal_abi)
    target_include_directories(cord_standalone_hal_abi INTERFACE "${CORD_HAL_ROOT}/include")
    target_link_libraries(cord_standalone_hal_abi INTERFACE cord::cord)
else()
    set(CORD_BUS_STANDALONE OFF)
    set(CORD_REPO_ROOT "${CMAKE_SOURCE_DIR}")
endif()

# ---------- L2 总线公共支撑库（RT 线程辅助 + 通用头） ----------
add_library(cord_bus_common STATIC
    common/thread_rt.cpp
)
add_library(cord::bus_common ALIAS cord_bus_common)
target_include_directories(cord_bus_common
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/common>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(cord_bus_common PUBLIC cord::hal_abi PRIVATE pthread rt)
cord_apply_hardening(cord_bus_common rt_os_shell)
set_target_properties(cord_bus_common PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ---------- 1. CAN 总线族（can/can_bus_base + can/socketcan/） ----------
add_library(cord_bus_can STATIC
    can/can_bus_base.cpp
    can/socketcan/socketcan_transport.cpp
)
add_library(cord::bus_can ALIAS cord_bus_can)
target_include_directories(cord_bus_can
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/common>
)
target_link_libraries(cord_bus_can PUBLIC cord::bus_common PRIVATE pthread rt)
cord_apply_hardening(cord_bus_can rt_os_shell)

# ---------- 2. Serial 总线族（serial/serial_bus_base + serial/posix_serial/） ----------
add_library(cord_bus_serial STATIC
    serial/serial_bus_base.cpp
    serial/posix_serial/posix_serial_transport.cpp
)
add_library(cord::bus_serial ALIAS cord_bus_serial)
target_include_directories(cord_bus_serial
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/common>
)
target_link_libraries(cord_bus_serial PUBLIC cord::bus_common PRIVATE pthread rt)
cord_apply_hardening(cord_bus_serial rt_os_shell)

# ---------- 3. EtherCAT 主站族（ethercat/ec_bus_base + ethercat/igh/ 动态插件） ----------
add_library(cord_bus_ec_base STATIC
    ethercat/ec_bus_base.cpp
)
add_library(cord::bus_ec_base ALIAS cord_bus_ec_base)
target_include_directories(cord_bus_ec_base
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/common>
)
target_link_libraries(cord_bus_ec_base PUBLIC cord::bus_common PRIVATE pthread rt)
cord_apply_hardening(cord_bus_ec_base rt_os_shell)
set_target_properties(cord_bus_ec_base PROPERTIES POSITION_INDEPENDENT_CODE ON)

# 发现 IgH EtherCAT 头文件与动态库（LGPLv2.1 隔离：严禁静态链接 libethercat.a 或编入 =y）
set(CORD_IGH_INCLUDE_DIR "" CACHE PATH "Path containing IgH ecrt.h")
set(CORD_IGH_LIBRARY "" CACHE FILEPATH "Path to shared libethercat.so")
option(CORD_BUILD_BUS_IGH "Build dynamic plugin libcord-bus-igh.so (standalone mode)" ON)

set(_CORD_ENABLE_BUS_IGH OFF)
if(CORD_BUS_STANDALONE)
    if(CORD_BUILD_BUS_IGH)
        set(_CORD_ENABLE_BUS_IGH ON)
    endif()
else()
    if(DEFINED CONFIG_CORD_BUS_IGH)
        if(CONFIG_CORD_BUS_IGH STREQUAL "y" OR CONFIG_CORD_BUS_IGH STREQUAL "Y" OR CONFIG_CORD_BUS_IGH STREQUAL "1")
            message(FATAL_ERROR "LGPLv2.1 防火墙禁止 CONFIG_CORD_BUS_IGH=y 静态编入，仅允许 =m 动态插件或 =n 禁用")
        elseif(CONFIG_CORD_BUS_IGH STREQUAL "m" OR CONFIG_CORD_BUS_IGH STREQUAL "M")
            set(_CORD_ENABLE_BUS_IGH ON)
        endif()
    endif()
endif()

if(_CORD_ENABLE_BUS_IGH)
    if(NOT CORD_IGH_INCLUDE_DIR)
        find_path(_CORD_AUTO_IGH_INC ecrt.h
            HINTS
                /usr/include
                /usr/local/include
        )
        if(_CORD_AUTO_IGH_INC)
            set(CORD_IGH_INCLUDE_DIR "${_CORD_AUTO_IGH_INC}")
        endif()
    endif()
    if(NOT CORD_IGH_LIBRARY)
        find_library(_CORD_AUTO_IGH_LIB NAMES ethercat
            HINTS
                /usr/lib
                /usr/local/lib
        )
        if(_CORD_AUTO_IGH_LIB)
            set(CORD_IGH_LIBRARY "${_CORD_AUTO_IGH_LIB}")
        endif()
    endif()

    if(CORD_IGH_INCLUDE_DIR AND CORD_IGH_LIBRARY)
        if(CORD_IGH_LIBRARY MATCHES "\\.a$")
            message(FATAL_ERROR "LGPLv2.1 防火墙禁止静态链接 libethercat: ${CORD_IGH_LIBRARY}")
        endif()
        add_library(cord_bus_igh MODULE ethercat/igh/igh_plugin.cpp)
        set_target_properties(cord_bus_igh PROPERTIES
            PREFIX "lib"
            OUTPUT_NAME "cord-bus-igh"
            CXX_VISIBILITY_PRESET hidden
            VISIBILITY_INLINES_HIDDEN ON
        )
        target_include_directories(cord_bus_igh PRIVATE "${CORD_IGH_INCLUDE_DIR}")
        target_link_libraries(cord_bus_igh PRIVATE cord::bus_ec_base "${CORD_IGH_LIBRARY}" pthread rt)
        target_link_options(cord_bus_igh PRIVATE "-Wl,--exclude-libs,ALL")
        cord_apply_hardening(cord_bus_igh rt_os_shell)
        cord_set_plugin_rpath(cord_bus_igh)
        install(TARGETS cord_bus_igh LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}/cord/plugins")
    else()
        message(STATUS "os/bus: IgH real plugin skipped (CORD_IGH_INCLUDE_DIR='${CORD_IGH_INCLUDE_DIR}', CORD_IGH_LIBRARY='${CORD_IGH_LIBRARY}')")
    endif()
endif()

# ---------- 离线单元测试（非交叉构建） ----------
if(NOT CMAKE_CROSSCOMPILING)
    add_executable(test_can_bus tests/test_can_bus.cpp)
    target_link_libraries(test_can_bus PRIVATE cord::bus_can pthread rt)
    cord_apply_hardening(test_can_bus rt_os_shell)
    add_test(NAME bus.test_can_bus COMMAND test_can_bus)
    set_tests_properties(bus.test_can_bus PROPERTIES TIMEOUT 30)

    add_executable(test_serial_bus tests/test_serial_bus.cpp)
    target_link_libraries(test_serial_bus PRIVATE cord::bus_serial pthread rt)
    cord_apply_hardening(test_serial_bus rt_os_shell)
    add_test(NAME bus.test_serial_bus COMMAND test_serial_bus)
    set_tests_properties(bus.test_serial_bus PROPERTIES TIMEOUT 30)

    # 不依赖 <ecrt.h> 的 EtherCAT 通用基类核心单测（含并发邮箱无撕裂压测）
    add_executable(test_ec_bus tests/test_ec_bus.cpp)
    target_link_libraries(test_ec_bus PRIVATE cord::bus_ec_base pthread rt)
    cord_apply_hardening(test_ec_bus rt_os_shell)
    add_test(NAME bus.test_ec_bus COMMAND test_ec_bus)
    set_tests_properties(bus.test_ec_bus PROPERTIES TIMEOUT 30)

    # 使用仅限测试的 libmock_ecrt.so 编译真动态插件并用 dlopen 全链路验证
    if(CORD_IGH_INCLUDE_DIR)
        add_library(mock_ecrt SHARED tests/mock_ecrt.c)
        target_include_directories(mock_ecrt PUBLIC "${CORD_IGH_INCLUDE_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}/tests")
        cord_apply_hardening(mock_ecrt c11_abi)

        add_library(cord_bus_igh_test_plugin MODULE ethercat/igh/igh_plugin.cpp)
        set_target_properties(cord_bus_igh_test_plugin PROPERTIES
            PREFIX "lib"
            OUTPUT_NAME "cord-bus-igh-test"
            CXX_VISIBILITY_PRESET hidden
            VISIBILITY_INLINES_HIDDEN ON
        )
        target_include_directories(cord_bus_igh_test_plugin PRIVATE "${CORD_IGH_INCLUDE_DIR}")
        target_link_libraries(cord_bus_igh_test_plugin PRIVATE cord::bus_ec_base mock_ecrt pthread rt)
        target_link_options(cord_bus_igh_test_plugin PRIVATE "-Wl,--exclude-libs,ALL")
        cord_apply_hardening(cord_bus_igh_test_plugin rt_os_shell)

        add_executable(test_ec_igh_bus tests/test_ec_igh_bus.cpp)
        target_include_directories(test_ec_igh_bus PRIVATE "${CORD_IGH_INCLUDE_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}/tests")
        target_compile_definitions(test_ec_igh_bus PRIVATE
            CORD_IGH_TEST_PLUGIN_PATH="$<TARGET_FILE:cord_bus_igh_test_plugin>"
        )
        target_link_libraries(test_ec_igh_bus PRIVATE cord::bus_ec_base mock_ecrt dl pthread rt)
        cord_apply_hardening(test_ec_igh_bus rt_os_shell)
        add_dependencies(test_ec_igh_bus cord_bus_igh_test_plugin)
        add_test(NAME bus.test_ec_igh_bus COMMAND test_ec_igh_bus)
        set_tests_properties(bus.test_ec_igh_bus PROPERTIES TIMEOUT 30)
    endif()
endif()
