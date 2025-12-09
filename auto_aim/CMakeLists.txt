# auto_aim/CMakeLists.txt
add_library(auto_aim
    detector.cpp
)

target_include_directories(auto_aim PUBLIC
    ${PROJECT_SOURCE_DIR}
)