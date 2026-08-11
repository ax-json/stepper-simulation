cmake_minimum_required(VERSION 3.16)
project(stepper_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf config launch DESTINATION share/${PROJECT_NAME})

ament_package()
