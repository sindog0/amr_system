cmake_minimum_required(VERSION 3.16)
project(robot_bringup)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
ament_package()
