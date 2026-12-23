cmake_minimum_required(VERSION 3.16)
project(pick_place_msgs)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/Part.msg msg/PartArray.msg msg/TaskEvent.msg msg/TaskReport.msg srv/DetectParts.srv
  DEPENDENCIES geometry_msgs)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
