cmake_minimum_required(VERSION 3.20)
project(slr_control LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(slr_control STATIC
    src/core/kinematics.cpp
    src/core/lqr.cpp
    src/core/controller.cpp
    src/estimation/estimator.cpp
    src/estimation/leso.cpp
    src/controllers/gimbal_ctrl.cpp
    src/controllers/jump_ctrl.cpp
    src/controllers/balance_ctrl.cpp
    src/controllers/recovery_ctrl.cpp
    src/controllers/climb_ctrl.cpp
    src/safety/power_limiter.cpp
)

target_compile_features(slr_control PUBLIC cxx_std_20)

target_include_directories(slr_control
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)

if(MSVC)
    target_compile_options(slr_control PRIVATE /W4 /GR-)
else()
    target_compile_options(slr_control PRIVATE
        -Wall
        -Wextra
        -Wpedantic
        -fno-exceptions
        -fno-rtti
        -fno-threadsafe-statics
    )
    target_link_libraries(slr_control PUBLIC m)
endif()
