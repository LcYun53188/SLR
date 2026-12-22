cmake_minimum_required(VERSION 3.22)

project(slr_firmware LANGUAGES C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Reuse the Sim2Real-isomorphic C++20 control core (zero simulation dependencies)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../slr_control ${CMAKE_CURRENT_BINARY_DIR}/slr_control)

# Firmware application & hardware abstraction bridge (C++20)
add_library(slr_firmware_app STATIC
    app/src/hal_bridge.cpp
    app/src/app_entry.cpp
)

target_compile_features(slr_firmware_app PUBLIC cxx_std_20)
target_include_directories(slr_firmware_app PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/app/include
)
target_link_libraries(slr_firmware_app PUBLIC slr_control)

if(NOT MSVC)
    target_compile_options(slr_firmware_app PRIVATE
        -Wall
        -Wextra
        -Wpedantic
        -fno-exceptions
        -fno-rtti
        -fno-threadsafe-statics
    )
endif()

# Integrate STM32CubeMX CMake output when generated into software/slr_firmware/
set(CUBEMX_CMAKE "${CMAKE_CURRENT_SOURCE_DIR}/cmake/stm32cubemx/CMakeLists.txt")
set(LINKER_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/STM32H723VGTX_FLASH.ld")

if(EXISTS "${CUBEMX_CMAKE}")
    add_executable(${PROJECT_NAME})

    add_subdirectory(cmake/stm32cubemx)
    target_link_libraries(${PROJECT_NAME} PRIVATE
        stm32cubemx
        slr_firmware_app
    )

    if(EXISTS "${LINKER_SCRIPT}")
        target_link_options(${PROJECT_NAME} PRIVATE
            -T${LINKER_SCRIPT}
            -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.map,--cref
            -Wl,--print-memory-usage
        )
    endif()

    # Post-build artifacts: .hex, .bin, and section size summary
    add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${PROJECT_NAME}> ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.hex
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${PROJECT_NAME}> ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.bin
        COMMAND ${CMAKE_SIZE} --format=berkeley $<TARGET_FILE:${PROJECT_NAME}>
        COMMENT "Generating ${PROJECT_NAME}.hex/.bin and reporting Flash/RAM usage"
    )
else()
    message(STATUS
        "[slr_firmware] STM32CubeMX CMake BSP not found at cmake/stm32cubemx/CMakeLists.txt. "
        "Building slr_control + slr_firmware_app static libraries only. "
        "Export your DM-MC02 .ioc with Toolchain=CMake into software/slr_firmware/ to build slr_firmware.elf."
    )
endif()
