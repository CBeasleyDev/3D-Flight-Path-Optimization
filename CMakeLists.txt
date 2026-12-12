cmake_minimum_required(VERSION 3.16)
project(FlightPath C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Console test harness (no graphics needed)
add_executable(FlightPathTests Main.cpp)

# OpenGL visualizer: GLFW for the window, GLAD (bundled) to load OpenGL, GLM for math
find_package(glfw3 3.3 REQUIRED)
find_package(glm CONFIG REQUIRED)

add_executable(FlightPathViz visualizer/Visualizer.cpp src/glad.c)
target_include_directories(FlightPathViz PRIVATE ${CMAKE_SOURCE_DIR} ${CMAKE_SOURCE_DIR}/include)
target_link_libraries(FlightPathViz PRIVATE glfw glm::glm)
