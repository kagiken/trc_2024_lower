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
set(CMAKE_PROJECT_NAME odrive-test-ver2)

# Include toolchain file
include("cmake/gcc-arm-none-eabi.cmake")

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -u _printf_float")

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
# enable_language(C ASM)
enable_language(C CXX ASM)  # CXX = C++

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
    Core/Src/modules_init.cpp
    Core/Src/box.cpp
    common/Core/Src/odrive_can.cpp
    common/Core/Src/can_comm.cpp
    
    common/Core/Src/dc_motor.cpp
    common/Core/Src/pid_velocity.cpp
    common/Core/Src/gpio_manager.cpp
    common/Core/Src/can_controller.cpp
    common/Core/Src/ros_controller.cpp
    common/Core/Src/robomaster_motor.cpp
    common/Core/Src/robomaster_motor_group.cpp
    common/Core/Src/pid_position.cpp 
    common/Core/Src/incremental_encoder.cpp 
    common/Core/Src/steer_controller.cpp
    common/Core/Src/uart_controller.cpp
    common/Core/Src/BNO055.cpp
    common/Core/Src/odometry_calculator.cpp
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    common/Core/Inc
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
