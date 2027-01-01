cmake_minimum_required(VERSION 3.22)
project(cordos VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
enable_testing()

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(CordHardening)
include(CordKconfig)
include(CordInstall)
include(CordPlugin)

# 读取 .config（显式传入 CORD_CONFIG_FILE 时缺失即 FATAL_ERROR；未指定时按 .config -> x86_dev_defconfig 回退）
set(CORD_CONFIG_FILE "" CACHE FILEPATH "CordOS Kconfig file")
if(CORD_CONFIG_FILE STREQUAL "")
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/.config")
        set(_CORD_EFFECTIVE_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/.config")
    else()
        set(_CORD_EFFECTIVE_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/configs/x86_dev_defconfig")
    endif()
else()
    if(IS_ABSOLUTE "${CORD_CONFIG_FILE}")
        set(_CORD_EFFECTIVE_CONFIG "${CORD_CONFIG_FILE}")
    else()
        set(_CORD_EFFECTIVE_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/${CORD_CONFIG_FILE}")
    endif()
    if(NOT EXISTS "${_CORD_EFFECTIVE_CONFIG}")
        message(FATAL_ERROR "Explicitly specified CORD_CONFIG_FILE does not exist: ${_CORD_EFFECTIVE_CONFIG}")
    endif()
endif()
cord_load_kconfig("${_CORD_EFFECTIVE_CONFIG}" "${CMAKE_BINARY_DIR}/generated/cord_autoconf.h")

# 可选 Sanitizer 与压测开关（仅用于容器测试/压测构建）
option(CORD_ENABLE_ASAN "Enable AddressSanitizer + UBSan" OFF)
option(CORD_ENABLE_TSAN "Enable ThreadSanitizer" OFF)
option(CORD_BUILD_BENCHMARKS "Build CordOS C++20 benchmark suite" OFF)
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

# 交叉编译时由宿主机原生 cord-rdtc 执行代码生成
set(CORD_RDTC_HOST_BIN "" CACHE FILEPATH "Host native cord-rdtc binary for cross-compilation")
set(CORD_ABI_SLOTS_JSON "${CMAKE_CURRENT_SOURCE_DIR}/base/contracts/abi_slots.json")
set(CORD_HAL_ABI_SLOTS_JSON "${CMAKE_CURRENT_SOURCE_DIR}/base/contracts/hal_abi_slots.json")

add_subdirectory(third_party)

# 1. 底座与契约层（base/）
if(CONFIG_CORD_LIBCORD STREQUAL "y")
    add_subdirectory(base/libcord)
endif()

if(CONFIG_CORD_RDT STREQUAL "y")
    add_subdirectory(base/rdt)
endif()

# 2. 统一硬件抽象与设备模型层（hal/：core + drivers + bus）
if(CONFIG_CORD_HALD STREQUAL "y" OR CONFIG_CORD_PERIPHD STREQUAL "y" OR
   CONFIG_CORD_SIMD STREQUAL "y" OR CONFIG_CORD_SIM_MUJOCO STREQUAL "y")
    add_subdirectory(hal)
endif()

# 3. 核心运行守护进程（services/）
if(CONFIG_CORD_HALD STREQUAL "y")
    add_subdirectory(services/hald)
endif()

if(CONFIG_CORD_PERIPHD STREQUAL "y")
    add_subdirectory(services/periphd)
endif()

if(CONFIG_CORD_LINKD STREQUAL "y")
    add_subdirectory(services/linkd)
endif()

# 4. 可选外围生态桥接（bridges/）
if(CONFIG_CORD_SIMD STREQUAL "y" OR CONFIG_CORD_SIM_MUJOCO STREQUAL "y")
    add_subdirectory(bridges/simd)
endif()

if(CONFIG_CORD_BRIDGE_ROS2 STREQUAL "y")
    add_subdirectory(bridges/ros2d)
endif()

# 5. 工具与压测（tools/）
if(CONFIG_CORD_TOOLS STREQUAL "y")
    add_subdirectory(tools)
endif()

if(CORD_BUILD_BENCHMARKS)
    add_subdirectory(tools/benchmarks)
endif()

cord_load_extra_modules()

# 导出 CMake 下游包配置（find_package(cord CONFIG REQUIRED)）
configure_package_config_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/cordConfig.cmake.in"
    "${CMAKE_BINARY_DIR}/cordConfig.cmake"
    INSTALL_DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/cord"
)
write_basic_package_version_file(
    "${CMAKE_BINARY_DIR}/cordConfigVersion.cmake"
    VERSION "${PROJECT_VERSION}"
    COMPATIBILITY SameMajorVersion
)
install(FILES
    "${CMAKE_BINARY_DIR}/cordConfig.cmake"
    "${CMAKE_BINARY_DIR}/cordConfigVersion.cmake"
    DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/cord"
)
install(EXPORT cordTargets
    FILE cordTargets.cmake
    NAMESPACE cord::
    DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/cord"
)

# 导出 pkg-config 文件（pkg-config --cflags --libs libcord）
configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/libcord.pc.in"
    "${CMAKE_BINARY_DIR}/libcord.pc"
    @ONLY
)
install(FILES
    "${CMAKE_BINARY_DIR}/libcord.pc"
    DESTINATION "${CMAKE_INSTALL_LIBDIR}/pkgconfig"
)

# 随安装树附带 systemd / tmpfiles.d / udev 部署模板
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/packaging")
    install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/packaging/"
        DESTINATION "${CMAKE_INSTALL_DATADIR}/cord/packaging"
    )
endif()

include(CordPackage)
