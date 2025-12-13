# auto_aim/CMakeLists.txt
add_library(auto_aim
    detector.cpp
    solve_pnp.cpp
)

target_include_directories(auto_aim PUBLIC
    ${PROJECT_SOURCE_DIR}
)