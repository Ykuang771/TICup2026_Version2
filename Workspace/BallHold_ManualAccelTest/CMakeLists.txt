cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

set(CMAKE_PROJECT_NAME BallHold_ManualAccelTest)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

enable_language(C ASM)

add_executable(${CMAKE_PROJECT_NAME})
add_subdirectory(cmake/stm32cubemx)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Core/Src/stepper.c
    Core/Src/stepper_position.c
    Core/Src/absolute_reference.c
    Core/Src/absolute_reference_hal.c
    Core/Src/ball_beam.c
    Core/Src/vision_i2c.c
    Core/Src/race_display.c
)

option(OLED_SH1106 "Use an SH1106 instead of SSD1306 OLED controller" OFF)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    OLED_SH1106=$<BOOL:${OLED_SH1106}>
)

list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
)
