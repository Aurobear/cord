# os/daemons/hald/ — L3 Linux 守护进程壳、MockBackend 与保护故障注入单测

set(CORD_HALD_LIB_SOURCES
    src/fs_atomic.cpp
    src/rdt_loader.cpp
    src/manifest_writer.cpp
    src/master_loop_assembly.cpp
    src/master_loop_step.cpp
    src/master_loop_ctrl.cpp
    src/master_loop_teardown.cpp
    src/control_service_host.cpp
    backends/mock_backend.cpp
    backends/real_backend.cpp
    backends/sim_bridge.cpp
)

add_library(cord_hald_lib STATIC ${CORD_HALD_LIB_SOURCES})
target_include_directories(cord_hald_lib
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
        "${CMAKE_CURRENT_SOURCE_DIR}/backends"
        "${CMAKE_SOURCE_DIR}/bridges/simd/include"
        "${CMAKE_SOURCE_DIR}/hal/include"
        "${CMAKE_SOURCE_DIR}/base/libcord/include"
        "${CMAKE_SOURCE_DIR}/hal/bus/include"
)
target_link_libraries(cord_hald_lib
    PUBLIC
        cord::cord
        cord::device_core
        cord::drv_actuator
        cord::drv_imu
        cord::drv_ft
        cord::drv_hand
        cord::drv_periph
        cord::hal_safety
        cord::transforms
        cord::bus_can
        cord::bus_serial
        cord::bus_ec_base
)
target_link_libraries(cord_hald_lib PRIVATE pthread rt m ${CMAKE_DL_LIBS})
cord_apply_hardening(cord_hald_lib rt_os_shell)

add_executable(cord-hald src/main.cpp)
target_link_libraries(cord-hald PRIVATE cord_hald_lib pthread rt m)
cord_apply_hardening(cord-hald rt_os_shell)
cord_set_bin_rpath(cord-hald)
install(TARGETS cord-hald RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")

add_executable(test_hald_protections tests/test_hald_protections.cpp)
target_link_libraries(test_hald_protections PRIVATE cord_hald_lib pthread rt m)
cord_apply_hardening(test_hald_protections rt_os_shell)
if(NOT CMAKE_CROSSCOMPILING)
    add_test(NAME hald.test_hald_protections COMMAND test_hald_protections)
    set_tests_properties(hald.test_hald_protections PROPERTIES TIMEOUT 60)
endif()

add_executable(test_real_backend tests/test_real_backend.cpp)
target_link_libraries(test_real_backend PRIVATE cord_hald_lib pthread rt m ${CMAKE_DL_LIBS})
cord_apply_hardening(test_real_backend rt_os_shell)
if(NOT CMAKE_CROSSCOMPILING)
    add_test(NAME hald.test_real_backend COMMAND test_real_backend)
    set_tests_properties(hald.test_real_backend PROPERTIES TIMEOUT 60)
endif()
