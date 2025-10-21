cmake_minimum_required(VERSION 3.16)
project(qr_tool LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(qr_tool
    src/main.cpp
)

target_include_directories(qr_tool PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)

# Allow rpath to find shared libs at runtime if needed
set_target_properties(qr_tool PROPERTIES
    BUILD_RPATH "$ORIGIN"
)
