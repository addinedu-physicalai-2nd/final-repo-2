cmake_minimum_required(VERSION 3.8)
project(factory_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ModuleState.msg"
  "msg/TaskCommand.msg"
  "msg/TaskEvent.msg"
  "msg/AssemblyTrayState.msg"
  "msg/MobileSlotState.msg"
  DEPENDENCIES builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
