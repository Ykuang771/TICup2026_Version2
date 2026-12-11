cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME Followline)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/Src/stepper.c
    Core/Src/stepper_position.c
    Core/Src/absolute_reference.c
    Core/Src/absolute_reference_hal.c
    Core/Src/ball_beam.c
    Core/Src/ball_observer.c
    Core/Src/wheel_test.c
    Core/Src/gray_mux.c
    Core/Src/vision_i2c.c
    Core/Src/line_follow.c
    Core/Src/race_display.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
option(OLED_SH1106 "Use an SH1106 instead of SSD1306 OLED controller" OFF)
option(BALL_BENCH_ONLY "RUN operates the beam with both wheels released" OFF)
if(BALL_BENCH_ONLY)
    set(BALL_FIRMWARE_VERSION 2026121103)
else()
    set(BALL_FIRMWARE_VERSION 2026121102)
endif()
set(LINE_RACE_LAP_REFERENCE_COUNTS "46935" CACHE STRING "Measured lap encoder counts, or 0 to estimate")
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    OLED_SH1106=$<BOOL:${OLED_SH1106}>
    BALL_BENCH_ONLY=$<BOOL:${BALL_BENCH_ONLY}>
    BALL_FIRMWARE_VERSION=${BALL_FIRMWARE_VERSION}U
    LINE_RACE_LAP_REFERENCE_COUNTS=${LINE_RACE_LAP_REFERENCE_COUNTS}U
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
