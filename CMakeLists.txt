cmake_minimum_required(VERSION 3.16.3)
project(LASER_AIM)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release)
message(STATUS "--------------------CMAKE_BUILD_TYPE: ${CMAKE_BUILD_TYPE}--------------------")

# 查找依赖
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

# === 添加 HikRobot SDK 库路径 ===
if(CMAKE_SYSTEM_PROCESSOR STREQUAL "x86_64")
    set(HIK_LIB_DIR ${PROJECT_SOURCE_DIR}/io/hikrobot/lib/amd64)
elseif(CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64")
    set(HIK_LIB_DIR ${PROJECT_SOURCE_DIR}/io/hikrobot/lib/arm64)
else()
    message(FATAL_ERROR "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}")
endif()

# 👇 关键：让链接器知道去哪里找 .so 文件
link_directories(${HIK_LIB_DIR})

# 包含头文件路径
include_directories(
    ${PROJECT_SOURCE_DIR}
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
)

# 子模块
add_subdirectory(io)
add_subdirectory(tools)
add_subdirectory(auto_aim)

# 主程序
add_executable(LASER_AIM main.cpp)

# 链接所有依赖，包括 HikRobot 的 .so
target_link_libraries(LASER_AIM
    io
    auto_aim
    tools
    ${OpenCV_LIBS}
    Eigen3::Eigen
    yaml-cpp
    usb-1.0
    MvCameraControl
    pthread
    dl
)
