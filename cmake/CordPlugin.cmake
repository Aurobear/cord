# CordOS 树外扩展与插件辅助（CORD_EXTRA_MODULES）

function(cord_load_extra_modules)
    if(DEFINED CORD_EXTRA_MODULES AND NOT "${CORD_EXTRA_MODULES}" STREQUAL "")
        foreach(_mod_dir IN LISTS CORD_EXTRA_MODULES)
            if(EXISTS "${_mod_dir}/CMakeLists.txt")
                get_filename_component(_mod_name "${_mod_dir}" NAME)
                add_subdirectory("${_mod_dir}" "${CMAKE_BINARY_DIR}/extra_modules/${_mod_name}")
            else()
                message(FATAL_ERROR "CORD_EXTRA_MODULES entry missing CMakeLists.txt: ${_mod_dir}")
            endif()
        endforeach()
    endif()
endfunction()
