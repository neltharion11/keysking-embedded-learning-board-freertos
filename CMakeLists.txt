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
set(CMAKE_PROJECT_NAME keysking_project_freertos)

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
    App/Src/app_common.c
    App/Src/task_sensor_motor.c
    App/Src/task_cmd.c
    App/Src/task_display.c
    BSP/AHT20/Src/aht20.c
    BSP/BT24/Src/dx_bt24.c
    BSP/DRV8833/Src/drv8833.c
    BSP/HCSR04/Src/hcsr04.c
    BSP/NTC/Src/ntc.c
    BSP/OLED/Src/ch1116.c
    BSP/OLED/Src/oled_font_6x8.c
    BSP/SG90/Src/sg90.c
    BSP/WS2812/Src/ws2812.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    App/Inc
    BSP/AHT20/Inc
    BSP/BT24/Inc
    BSP/DRV8833/Inc
    BSP/HCSR04/Inc
    BSP/NTC/Inc
    BSP/OLED/Inc
    BSP/SG90/Inc
    BSP/WS2812/Inc
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# WS2812 requires timing precision, compile with -O3 optimization
set_source_files_properties(BSP/WS2812/Src/ws2812.c PROPERTIES COMPILE_OPTIONS "-O3")

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
