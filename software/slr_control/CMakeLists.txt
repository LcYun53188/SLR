cmake_minimum_required(VERSION 3.16)
project(slr_control LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

add_library(slr_control STATIC
    src/core/kinematics.c
    src/core/lqr.c
    src/core/controller.c
    src/estimation/estimator.c
    src/estimation/leso.c
    src/controllers/gimbal_ctrl.c
    src/controllers/jump_ctrl.c
    src/controllers/balance_ctrl.c
    src/controllers/recovery_ctrl.c
    src/controllers/climb_ctrl.c
    src/safety/power_limiter.c
)

target_include_directories(slr_control
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)

if(MSVC)
    target_compile_options(slr_control PRIVATE /W4)
else()
    target_compile_options(slr_control PRIVATE -Wall -Wextra -Wpedantic)
endif()
