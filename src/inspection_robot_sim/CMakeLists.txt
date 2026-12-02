cmake_minimum_required(VERSION 3.16)
project(inspection_robot_sim)

find_package(ament_cmake REQUIRED)
install(DIRECTORY worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/inspection_sim DESTINATION lib/${PROJECT_NAME})
ament_package()
