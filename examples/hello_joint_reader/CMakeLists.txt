cmake_minimum_required(VERSION 3.22)
project(cord_hello_joint_reader VERSION 0.1.0 LANGUAGES C)

find_package(cord CONFIG REQUIRED)

add_executable(hello_joint_reader main.c)
target_compile_features(hello_joint_reader PRIVATE c_std_11)
target_compile_options(hello_joint_reader PRIVATE -Wall -Wextra -Werror)
target_link_libraries(hello_joint_reader PRIVATE cord::cord)
