cmake_minimum_required(VERSION 3.22)

set(_CORD_ROS2D_STANDALONE FALSE)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(_CORD_ROS2D_STANDALONE TRUE)
    project(cord_ros2d VERSION 0.1.0 LANGUAGES C CXX)
    enable_testing()
    list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../../cmake")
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

    if(NOT TARGET cord::cord)
        add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../base/libcord" "${CMAKE_BINARY_DIR}/libcord")
    endif()
else()
    # 非独立构建时严格受 CONFIG_CORD_BRIDGE_ROS2=y（默认 n）门控，保持核心零 ROS 2 依赖
    if(NOT CONFIG_CORD_BRIDGE_ROS2 STREQUAL "y")
        return()
    endif()
    if(NOT TARGET cord::cord)
        message(FATAL_ERROR "CONFIG_CORD_BRIDGE_ROS2=y requires CONFIG_CORD_LIBCORD=y (cord::cord)")
    endif()
endif()

option(CORD_ROS2D_BUILD_NODE "当 ROS 2 可用时编译 cord-ros2d 节点可执行文件" ON)
if(_CORD_ROS2D_STANDALONE)
    option(CORD_ROS2D_REQUIRE_ROS2 "若未找到 ROS 2 (rclcpp) 则报错退出" OFF)
else()
    option(CORD_ROS2D_REQUIRE_ROS2 "若未找到 ROS 2 (rclcpp) 则报错退出" ON)
endif()

find_package(Threads REQUIRED)

# 纯 C++20 + libcord 桥接核心库（零 ROS 2 依赖，供单测与 cord-ros2d 复用）
add_library(cord_ros2d_core STATIC
    src/ros2_bridge_core.cpp
)
target_include_directories(cord_ros2d_core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
)
target_link_libraries(cord_ros2d_core PUBLIC
    cord::cord
    Threads::Threads
)
target_compile_features(cord_ros2d_core PUBLIC cxx_std_20)
set_target_properties(cord_ros2d_core PROPERTIES CXX_EXTENSIONS OFF)
cord_apply_hardening(cord_ros2d_core non_rt_bridge)

if((NOT DEFINED BUILD_TESTING OR BUILD_TESTING) AND NOT CMAKE_CROSSCOMPILING)
    add_executable(test_ros2d_core
        tests/test_ros2d_core.cpp
    )
    target_link_libraries(test_ros2d_core PRIVATE cord_ros2d_core)
    target_compile_features(test_ros2d_core PRIVATE cxx_std_20)
    set_target_properties(test_ros2d_core PROPERTIES CXX_EXTENSIONS OFF)
    cord_apply_hardening(test_ros2d_core non_rt_bridge)
    add_test(NAME test_ros2d_core COMMAND test_ros2d_core)
endif()

# 可选 ROS 2 节点壳（两模式统一尊重 CORD_ROS2D_BUILD_NODE 与 CORD_ROS2D_REQUIRE_ROS2）
if(CORD_ROS2D_BUILD_NODE)
    if(CORD_ROS2D_REQUIRE_ROS2)
        find_package(rclcpp REQUIRED)
        find_package(sensor_msgs REQUIRED)
        find_package(geometry_msgs REQUIRED)
        find_package(tf2_msgs REQUIRED)
        set(_CORD_ROS2D_HAS_ROS2 TRUE)
    else()
        find_package(rclcpp QUIET)
        find_package(sensor_msgs QUIET)
        find_package(geometry_msgs QUIET)
        find_package(tf2_msgs QUIET)
        if(rclcpp_FOUND AND sensor_msgs_FOUND AND geometry_msgs_FOUND AND tf2_msgs_FOUND)
            set(_CORD_ROS2D_HAS_ROS2 TRUE)
        else()
            set(_CORD_ROS2D_HAS_ROS2 FALSE)
            message(STATUS "cord-ros2d: ROS 2 (rclcpp/sensor_msgs/geometry_msgs/tf2_msgs) 未找到，仅构建无 ROS 2 依赖的 cord_ros2d_core 与单测")
        endif()
    endif()

    if(_CORD_ROS2D_HAS_ROS2)
        add_executable(cord-ros2d
            src/ros2_node_main.cpp
        )
        target_link_libraries(cord-ros2d PRIVATE
            cord_ros2d_core
            rclcpp::rclcpp
            ${sensor_msgs_TARGETS}
            ${geometry_msgs_TARGETS}
            ${tf2_msgs_TARGETS}
        )
        target_compile_features(cord-ros2d PRIVATE cxx_std_20)
        set_target_properties(cord-ros2d PROPERTIES CXX_EXTENSIONS OFF)
        cord_apply_hardening(cord-ros2d non_rt_bridge)
        cord_set_bin_rpath(cord-ros2d)

        install(TARGETS cord-ros2d
            RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
        )

        configure_file(
            "${CMAKE_CURRENT_SOURCE_DIR}/systemd/cord-ros2d.service"
            "${CMAKE_CURRENT_BINARY_DIR}/cord-ros2d.service"
            @ONLY
        )
        install(FILES "${CMAKE_CURRENT_BINARY_DIR}/cord-ros2d.service"
            DESTINATION "lib/systemd/system"
        )
    endif()
endif()
