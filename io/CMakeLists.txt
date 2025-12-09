cmake_minimum_required(VERSION 3.16)

# 只保留必要的依赖（如果 camera.cpp 用到了 YAML 配置）
find_package(yaml-cpp REQUIRED)
find_package(OpenCV REQUIRED)  # 如果你的 hikrobot.cpp 或 camera.cpp 用了 cv::Mat 等

# 定义 io 库：仅 HikRobot 相关源文件
add_library(io STATIC
    hikrobot/hikrobot.cpp
    camera.cpp   # 假设这是对外统一接口，内部调用 hikrobot
)

# 公共头文件路径（供主程序使用）
target_include_directories(io PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}           # 使得 #include "camera.hpp" 可用
    ${CMAKE_CURRENT_SOURCE_DIR}/hikrobot/include
)

# === 架构判断：x86_64 或 aarch64 ===
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
    set(HIK_LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/hikrobot/lib/amd64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
    set(HIK_LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/hikrobot/lib/arm64)
else()
    message(FATAL_ERROR "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}")
endif()

# 设置 SDK 库路径
target_link_directories(io PRIVATE ${HIK_LIB_DIR})

# 链接 HikRobot SDK 和系统依赖
target_link_libraries(io PRIVATE
    MvCameraControl   # ← 对应 libMvCameraControl.so
    # 系统库
    pthread
    dl
    
    # 第三方库（按需保留）
    yaml-cpp
    ${OpenCV_LIBS}
)