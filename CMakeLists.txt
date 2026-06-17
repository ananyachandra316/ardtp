cmake_minimum_required(VERSION 3.16)
project(ardtp VERSION 1.0)

# Use C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Help CMake find Homebrew SFML on Apple Silicon
set(CMAKE_PREFIX_PATH /opt/homebrew)

# Find SFML 3 - we need Graphics, Window, and System components
find_package(SFML 3 REQUIRED COMPONENTS Graphics Window System)

# Collect all source files
file(GLOB_RECURSE SOURCES "src/*.cpp")

# Define the executable
add_executable(ardtp ${SOURCES})

# Tell compiler where our headers live
target_include_directories(ardtp PRIVATE include)

# Link SFML
target_link_libraries(ardtp PRIVATE
    SFML::Graphics
    SFML::Window
    SFML::System
)