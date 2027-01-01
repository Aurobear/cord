# os/rdt/ — 原生零依赖 C++20 配置编译器 cord-rdtc、ABI 静态断言生成与不变量单测

set(CORD_RDTC_SOURCES
    compiler/main.cpp
    compiler/sha256.cpp
    compiler/yaml_parser.cpp
    compiler/json_io.cpp
    compiler/abi_codegen.cpp
    compiler/schema_check.cpp
    compiler/profile_expand.cpp
    compiler/layout_hash.cpp
    compiler/invariants_bus.cpp
    compiler/invariants_topology.cpp
    compiler/emit.cpp
    compiler/pipeline.cpp
)

add_executable(cord-rdtc ${CORD_RDTC_SOURCES})
target_include_directories(cord-rdtc PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/compiler")
target_compile_features(cord-rdtc PRIVATE cxx_std_20)
set_target_properties(cord-rdtc PROPERTIES CXX_EXTENSIONS OFF)
cord_apply_hardening(cord-rdtc non_rt_tool)
cord_set_bin_rpath(cord-rdtc)
install(TARGETS cord-rdtc RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")

# 交叉编译引导：禁止在 x86 容器内直接执行 ARM64 ELF，强制使用宿主机原生 cord-rdtc
if(CMAKE_CROSSCOMPILING)
    if(NOT CORD_RDTC_HOST_BIN)
        message(FATAL_ERROR "交叉编译 RDT 需要 -DCORD_RDTC_HOST_BIN=<宿主机原生 cord-rdtc 路径>")
    endif()
    if(NOT EXISTS "${CORD_RDTC_HOST_BIN}")
        message(FATAL_ERROR "CORD_RDTC_HOST_BIN 指向的宿主机原生 cord-rdtc 不存在: ${CORD_RDTC_HOST_BIN}")
    endif()
    set(CORD_RDTC_EMIT_BIN "${CORD_RDTC_HOST_BIN}")
    set(CORD_RDTC_EMIT_DEPENDS "${CORD_RDTC_HOST_BIN}")
else()
    set(CORD_RDTC_EMIT_BIN "$<TARGET_FILE:cord-rdtc>")
    set(CORD_RDTC_EMIT_DEPENDS cord-rdtc)
endif()

set(CORD_ABI_CHECK_C "${CMAKE_CURRENT_BINARY_DIR}/abi_check_gen.c")
set(CORD_ABI_CHECK_CPP "${CMAKE_CURRENT_BINARY_DIR}/abi_check_gen.cpp")

add_custom_command(
    OUTPUT "${CORD_ABI_CHECK_C}" "${CORD_ABI_CHECK_CPP}"
    COMMAND "${CORD_RDTC_EMIT_BIN}" --emit-abi-check
            --abi-slots "${CORD_ABI_SLOTS_JSON}"
            --out-c "${CORD_ABI_CHECK_C}"
            --out-cpp "${CORD_ABI_CHECK_CPP}"
    DEPENDS ${CORD_RDTC_EMIT_DEPENDS} "${CORD_ABI_SLOTS_JSON}"
    COMMENT "Generating ABI static assert checks via cord-rdtc"
    VERBATIM
)

add_executable(cord_abi_check_c11 "${CORD_ABI_CHECK_C}")
target_include_directories(cord_abi_check_c11 PRIVATE "${CMAKE_SOURCE_DIR}/base/libcord/include")
target_compile_features(cord_abi_check_c11 PRIVATE c_std_11)
set_target_properties(cord_abi_check_c11 PROPERTIES C_EXTENSIONS OFF)
cord_apply_hardening(cord_abi_check_c11 c11_abi_headers)

add_executable(cord_abi_check_cpp20 "${CORD_ABI_CHECK_CPP}")
target_include_directories(cord_abi_check_cpp20 PRIVATE "${CMAKE_SOURCE_DIR}/base/libcord/include")
target_compile_features(cord_abi_check_cpp20 PRIVATE cxx_std_20)
set_target_properties(cord_abi_check_cpp20 PROPERTIES CXX_EXTENSIONS OFF)
cord_apply_hardening(cord_abi_check_cpp20 c11_abi_headers)

if(NOT CMAKE_CROSSCOMPILING)
    add_test(NAME cord_abi_check_c11 COMMAND cord_abi_check_c11)
    add_test(NAME cord_abi_check_cpp20 COMMAND cord_abi_check_cpp20)
endif()

add_executable(test_rdt_invariants tests/test_rdt_invariants.cpp)
target_include_directories(test_rdt_invariants PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/compiler")
target_compile_features(test_rdt_invariants PRIVATE cxx_std_20)
set_target_properties(test_rdt_invariants PROPERTIES CXX_EXTENSIONS OFF)
cord_apply_hardening(test_rdt_invariants non_rt_tool)
target_compile_definitions(test_rdt_invariants PRIVATE
    CORD_RDTC_BIN="$<TARGET_FILE:cord-rdtc>"
    CORD_EXAMPLES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/examples"
    CORD_ABI_SLOTS_PATH="${CORD_ABI_SLOTS_JSON}"
)
add_dependencies(test_rdt_invariants cord-rdtc)

if(NOT CMAKE_CROSSCOMPILING)
    add_test(NAME test_rdt_invariants COMMAND test_rdt_invariants)
endif()
