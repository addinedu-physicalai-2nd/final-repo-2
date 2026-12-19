cmake_minimum_required(VERSION 3.8)
project(openarm_robot_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/LoadTool.action"
  "action/PolicyRun.action"
  "action/ArmMove.action"
  "action/RunTask.action"
  DEPENDENCIES action_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
