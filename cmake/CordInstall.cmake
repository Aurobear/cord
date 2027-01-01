# CordOS FHS 安装与精确 DT_RUNPATH 配置（严禁 DT_RPATH 或构建机路径残留）
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

set(CMAKE_SKIP_BUILD_RPATH FALSE)
set(CMAKE_BUILD_WITH_INSTALL_RPATH FALSE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH FALSE)

function(cord_set_bin_rpath target)
    set_target_properties(${target} PROPERTIES
        INSTALL_RPATH "\$ORIGIN:\$ORIGIN/../lib:\$ORIGIN/../lib/cord"
    )
    target_link_options(${target} PRIVATE "-Wl,--enable-new-dtags")
endfunction()

function(cord_set_lib_rpath target)
    set_target_properties(${target} PROPERTIES
        INSTALL_RPATH "\$ORIGIN:\$ORIGIN/cord"
    )
    target_link_options(${target} PRIVATE "-Wl,--enable-new-dtags")
endfunction()

function(cord_set_plugin_rpath target)
    set_target_properties(${target} PROPERTIES
        INSTALL_RPATH "\$ORIGIN:\$ORIGIN/..:\$ORIGIN/../.."
    )
    target_link_options(${target} PRIVATE "-Wl,--enable-new-dtags")
endfunction()
