cmake_minimum_required(VERSION 3.16)
project(pellet_counter1 CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV REQUIRED)
message(STATUS "OpenCV version: ${OpenCV_VERSION}")

add_executable(pellet_counter src/main.cpp)
target_include_directories(pellet_counter PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(pellet_counter PRIVATE ${OpenCV_LIBS})

add_executable(pellet_v1 src/main1.cpp)
target_include_directories(pellet_v1 PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${OpenCV_INCLUDE_DIRS})
target_link_libraries(pellet_v1 PRIVATE ${OpenCV_LIBS})
