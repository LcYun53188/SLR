cmake_minimum_required(VERSION 3.16)
project(slr_control LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

add_library(slr_control STATIC
    src/kinematics.c
    src/lqr.c
    src/estimator.c
    src/controller.c
)

target_include_directories(slr_control
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

if(MSVC)
    target_compile_options(slr_control PRIVATE /W4)
else()
    target_compile_options(slr_control PRIVATE -Wall -Wextra -Wpedantic)
endif()
