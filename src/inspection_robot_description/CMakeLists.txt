cmake_minimum_required(VERSION 3.16)
project(inspection_robot_description)

find_package(ament_cmake REQUIRED)
install(DIRECTORY mjcf meshes DESTINATION share/${PROJECT_NAME})
ament_package()
