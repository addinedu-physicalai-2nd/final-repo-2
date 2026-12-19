cmake_minimum_required(VERSION 3.8)
project(mobile_robot_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PersonTarget.msg"
  "msg/ArmWaypoint.msg"
  "msg/ActionChunk.msg"
  "action/ArmRun.action"
  "action/RunPolicy.action"
  "action/PolicyExec.action"
  "action/GoArea.action"
  DEPENDENCIES std_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
