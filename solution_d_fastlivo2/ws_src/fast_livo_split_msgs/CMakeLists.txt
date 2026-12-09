cmake_minimum_required(VERSION 3.16)
project(fast_livo_split_msgs)

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LioPoint.msg"
  "msg/LioState.msg"
  "msg/LioFrame.msg"
  "msg/VisualObservation.msg"
  "msg/VisualFactor.msg"
  "msg/VioParityVoxel.msg"
  "srv/ProcessVioFrame.srv"
  DEPENDENCIES std_msgs geometry_msgs nav_msgs sensor_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
