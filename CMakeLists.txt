# 中文说明：STM32 底盘固件顶层构建入口，负责配置语言标准、工具链和 User 业务源文件。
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
set(CMAKE_PROJECT_NAME stm32_chassis_ctrl_ros2control)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})
option(ROBOT_BUILD_DUCT "四轮涵道底盘、扫描轴和 YDMTMCA 辅助轴" OFF)
if(ROBOT_BUILD_DUCT)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE ROBOT_BUILD_DUCT=1)
endif()
option(CAN3_RAW_DIAG "CAN3 全收经典数据帧并通过 USART1 输出原始采样" OFF)
if(CAN3_RAW_DIAG)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE CAN3_RAW_DIAG=1)
endif()

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# User业务层的源文件清单独立管理；Core/HAL继续由stm32cubemx管理。
add_subdirectory(User)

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
