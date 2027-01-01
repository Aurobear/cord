# CordOS 编译器硬化档位（唯一规范依据：docs/04-standards/engineering-gates.md §2.1）

function(cord_apply_hardening target profile)
    if(profile STREQUAL "c11_abi")
        target_compile_features(${target} PRIVATE c_std_11)
        set_target_properties(${target} PROPERTIES
            C_STANDARD 11
            C_STANDARD_REQUIRED ON
            C_EXTENSIONS OFF
        )
        target_compile_options(${target} PRIVATE
            -fvisibility=hidden
            -Wall -Wextra -Wshadow -Wconversion -Wsign-conversion
            -Wundef -Wformat=2 -Wstrict-prototypes -Werror
        )
    elseif(profile STREQUAL "c11_abi_headers")
        target_compile_options(${target} PRIVATE
            -Wall -Wextra -Wshadow -Wconversion -Wsign-conversion
            -Wundef -Wformat=2 -Wpadded -Werror
            $<$<COMPILE_LANGUAGE:C>:-Wstrict-prototypes>
        )
    elseif(profile STREQUAL "rt_pure_core")
        target_compile_features(${target} PRIVATE cxx_std_20)
        set_target_properties(${target} PROPERTIES CXX_EXTENSIONS OFF)
        target_compile_options(${target} PRIVATE
            -fno-exceptions -fno-rtti
            -Wall -Wextra -Wshadow -Wconversion -Wsign-conversion
            -Wdouble-promotion -Wundef -Wformat=2 -Werror
        )
    elseif(profile STREQUAL "rt_os_shell")
        target_compile_features(${target} PRIVATE cxx_std_20)
        set_target_properties(${target} PROPERTIES CXX_EXTENSIONS OFF)
        target_compile_options(${target} PRIVATE
            -Wall -Wextra -Wshadow -Wconversion -Wsign-conversion
            -Wundef -Wformat=2 -Werror
        )
    elseif(profile STREQUAL "non_rt_tool" OR profile STREQUAL "non_rt_app"
           OR profile STREQUAL "non_rt_net" OR profile STREQUAL "non_rt_bridge")
        target_compile_options(${target} PRIVATE
            -Wall -Wextra -Wshadow -Wconversion -Wundef -Wformat=2 -Werror
        )
    else()
        message(FATAL_ERROR "Unknown CordOS hardening profile: ${profile}")
    endif()
endfunction()
