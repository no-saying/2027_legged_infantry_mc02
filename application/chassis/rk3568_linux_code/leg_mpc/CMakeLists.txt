cmake_minimum_required(VERSION 3.10)
project(leg_mpc LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

add_library(leg_mpc STATIC leg_mpc.cpp)
target_include_directories(leg_mpc PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_options(leg_mpc PRIVATE -Wall -Wextra -Wpedantic)

enable_testing()
add_executable(test_leg_mpc test_leg_mpc.cpp)
target_link_libraries(test_leg_mpc PRIVATE leg_mpc)
target_compile_options(test_leg_mpc PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME leg_mpc_tests COMMAND test_leg_mpc)
