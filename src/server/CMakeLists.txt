cmake_minimum_required(VERSION 3.10.0)
project(Laser-Turret-Tracker VERSION 0.1.0 LANGUAGES C CXX)


find_package(OpenCV REQUIRED)

include_directories(${OpenCV_INCLUDE_DIRS})

add_executable(Laser-Turret-Tracker main.cpp)

target_link_libraries(Laser-Turret-Tracker ${OpenCV_LIBS})