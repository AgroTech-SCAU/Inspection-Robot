cmake_minimum_required(VERSION 3.16)
project(inspection_robot_sim)

find_package(ament_cmake REQUIRED)

set(SERIAL_ARM_CORE_PREFIX "" CACHE PATH "Standalone SerialArm-Core install prefix for the contact demo")
if(SERIAL_ARM_CORE_PREFIX)
  set(core_headers "${SERIAL_ARM_CORE_PREFIX}/include")
  set(core_library "${SERIAL_ARM_CORE_PREFIX}/lib/libserial_arm_core.so")
  if(NOT EXISTS "${core_headers}/serial_arm/core/joints_ctrller.hpp" OR NOT EXISTS "${core_library}")
    message(FATAL_ERROR "SERIAL_ARM_CORE_PREFIX must point to an installed standalone SerialArm-Core SDK")
  endif()
  add_library(inspection_serial_arm SHARED src/serial_arm_mujoco.cpp)
  target_compile_features(inspection_serial_arm PRIVATE cxx_std_17)
  target_include_directories(inspection_serial_arm PRIVATE "${core_headers}")
  target_link_libraries(inspection_serial_arm PRIVATE "${core_library}")
  set_target_properties(inspection_serial_arm PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
  install(TARGETS inspection_serial_arm LIBRARY DESTINATION lib/${PROJECT_NAME})
endif()
install(DIRECTORY worlds launch config maps DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/inspection_sim scripts/inspection_bridge
        scripts/generate_static_map.py scripts/generate_pointcloud_map.py
        scripts/pointcloud_localizer DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/scene_loader.py scripts/lidar3d.py scripts/arm_contact_demo.py
        DESTINATION lib/${PROJECT_NAME})
ament_package()
