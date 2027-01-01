cmake_minimum_required(VERSION 3.22)
project(cord_minimal_pd_ctrl VERSION 0.1.0 LANGUAGES CXX)

find_package(cord CONFIG REQUIRED)

add_executable(minimal_pd_ctrl main.cpp)
target_compile_features(minimal_pd_ctrl PRIVATE cxx_std_20)
target_compile_options(minimal_pd_ctrl PRIVATE -Wall -Wextra -Werror)
target_link_libraries(minimal_pd_ctrl PRIVATE cord::cord)
