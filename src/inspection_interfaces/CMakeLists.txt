cmake_minimum_required(VERSION 3.16)
project(inspection_interfaces)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/RunStep.action"
  "srv/SetArmPose.srv"
  "srv/CaptureWrist.srv"
  "srv/InspectThreeViews.srv"
  "srv/InspectRunViews.srv"
  "srv/CaptureRunWrist.srv"
  DEPENDENCIES geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
