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
set(CMAKE_PROJECT_NAME park_car)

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

# ---------------------------------------------------------------------------
# 用户代码(非 CubeMX 生成), 分层如下:
#   Core/User/    业务层: key.c 按键 / mode.c 六模式状态机 / parking.c 组合停车动作
#   Core/Tian's fictions/algorithm/  算法层(控制环/编码器/IMU/OLED/调度/循迹等)
# ---------------------------------------------------------------------------
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    "Core/User/key.c"
    "Core/User/mode.c"
    "Core/User/parking.c"
    "Core/Tian's fictions/algorithm/control_loop.c"
    "Core/Tian's fictions/algorithm/encoder_speed.c"
    "Core/Tian's fictions/algorithm/imu_ahrs.c"
    "Core/Tian's fictions/algorithm/loop_registry.c"
    "Core/Tian's fictions/algorithm/mixer.c"
    "Core/Tian's fictions/algorithm/oled_ssd1306.c"
    "Core/Tian's fictions/algorithm/pid_comms.c"
    "Core/Tian's fictions/algorithm/scheduler.c"
    "Core/Tian's fictions/algorithm/track_follow.c"
    "Core/Tian's fictions/algorithm/wheel_dist.c"
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    "Core/User"
    "Core/Tian's fictions/algorithm"
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)