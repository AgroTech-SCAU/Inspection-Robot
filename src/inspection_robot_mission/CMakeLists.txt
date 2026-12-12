cmake_minimum_required(VERSION 3.16)
project(inspection_robot_mission)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(inspection_interfaces REQUIRED)
find_package(std_srvs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(mission_node src/mission_node.cpp)
target_include_directories(mission_node PRIVATE ${nav2_behavior_tree_INCLUDE_DIRS})
ament_target_dependencies(mission_node
  rclcpp
  rclcpp_action
  nav2_msgs
  nav2_util
  action_msgs
  std_msgs
  sensor_msgs
  nav_msgs
  geometry_msgs
  inspection_interfaces
  std_srvs
  ament_index_cpp
  behaviortree_cpp_v3
  tf2
  tf2_ros
)
target_link_libraries(mission_node yaml-cpp)

install(TARGETS mission_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/coverage_driver scripts/three_view_inspector scripts/manual_inspect scripts/replay_poses DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY behavior_trees config launch DESTINATION share/${PROJECT_NAME})

ament_package()
