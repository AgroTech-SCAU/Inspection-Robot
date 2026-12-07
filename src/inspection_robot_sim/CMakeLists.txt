cmake_minimum_required(VERSION 3.16)
project(inspection_robot_sim)

find_package(ament_cmake REQUIRED)
install(DIRECTORY worlds launch config maps DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/inspection_sim scripts/inspection_bridge
        scripts/generate_static_map.py scripts/generate_pointcloud_map.py
        scripts/pointcloud_localizer DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/scene_loader.py scripts/lidar3d.py
        DESTINATION lib/${PROJECT_NAME})
ament_package()
