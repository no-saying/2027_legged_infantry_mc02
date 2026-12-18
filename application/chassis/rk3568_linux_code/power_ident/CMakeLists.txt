cmake_minimum_required(VERSION 3.10)
project(power_ident LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

add_library(power_ident STATIC
    power_model.cpp
    rls_estimator.cpp
    model_store.cpp
    power_ident_service.cpp)
target_include_directories(power_ident PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_options(power_ident PRIVATE -Wall -Wextra -Wpedantic)

enable_testing()
add_executable(test_power_ident test_power_ident.cpp)
target_link_libraries(test_power_ident PRIVATE power_ident)
target_compile_options(test_power_ident PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME power_ident_tests COMMAND test_power_ident)
