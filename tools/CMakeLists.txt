# os/tools/ — cordctl 统一运维 CLI 与 cord-record 零依赖防爆盘 MCAP 录包工具

# 纯 C11 CDR1 编码静态库（c11_abi 严格档位）
add_library(cord_cdr1 STATIC cord-record/cdr1.c)
target_include_directories(cord_cdr1 PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/cord-record"
)
target_link_libraries(cord_cdr1 PUBLIC cord::cord)
cord_apply_hardening(cord_cdr1 c11_abi)

# cordctl：统一运维命令行
add_executable(cordctl
    cordctl/main.cpp
    cordctl/manifest_client.cpp
    cordctl/rpc_client.cpp
    cordctl/pod_decode.cpp
    cordctl/chan_inspect.cpp
)
target_include_directories(cordctl PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/cordctl"
)
target_compile_features(cordctl PRIVATE cxx_std_20)
set_target_properties(cordctl PROPERTIES CXX_EXTENSIONS OFF)
target_compile_definitions(cordctl PRIVATE _GNU_SOURCE)
cord_apply_hardening(cordctl non_rt_tool)
cord_set_bin_rpath(cordctl)
target_link_libraries(cordctl PRIVATE cord::cord pthread rt)
install(TARGETS cordctl RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")

# cord-record：纯 C11 CDR1 + 零依赖 MCAP 防爆盘录包
add_executable(cord-record
    cord-record/main.cpp
    cord-record/mcap_io.cpp
    cord-record/recorder.cpp
    cordctl/manifest_client.cpp
)
target_include_directories(cord-record PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/cord-record"
    "${CMAKE_CURRENT_SOURCE_DIR}/cordctl"
)
target_compile_features(cord-record PRIVATE cxx_std_20)
set_target_properties(cord-record PROPERTIES CXX_EXTENSIONS OFF)
target_compile_definitions(cord-record PRIVATE _GNU_SOURCE)
cord_apply_hardening(cord-record non_rt_tool)
cord_set_bin_rpath(cord-record)
target_link_libraries(cord-record PRIVATE cord_cdr1 cord::cord pthread rt)
install(TARGETS cord-record RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")

# 单测：仅非交叉构建时编译并注册 ctest
if(NOT CMAKE_CROSSCOMPILING)
    add_executable(test_tools
        tests/test_tools.cpp
        cord-record/mcap_io.cpp
        cord-record/recorder.cpp
        cordctl/manifest_client.cpp
        cordctl/rpc_client.cpp
        cordctl/pod_decode.cpp
        cordctl/chan_inspect.cpp
    )
    target_include_directories(test_tools PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/cordctl"
        "${CMAKE_CURRENT_SOURCE_DIR}/cord-record"
    )
    target_compile_features(test_tools PRIVATE cxx_std_20)
    set_target_properties(test_tools PROPERTIES CXX_EXTENSIONS OFF)
    target_compile_definitions(test_tools PRIVATE
        _GNU_SOURCE
        CORDCTL_BIN="$<TARGET_FILE:cordctl>"
        CORD_RECORD_BIN="$<TARGET_FILE:cord-record>"
    )
    cord_apply_hardening(test_tools non_rt_tool)
    target_link_libraries(test_tools PRIVATE cord_cdr1 cord::cord pthread rt)
    add_dependencies(test_tools cordctl cord-record)
    add_test(NAME tools.test_tools COMMAND test_tools)
    set_tests_properties(tools.test_tools PROPERTIES TIMEOUT 60)
endif()
