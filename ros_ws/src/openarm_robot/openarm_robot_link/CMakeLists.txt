cmake_minimum_required(VERSION 3.8)
project(openarm_robot_link)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(factory_interfaces REQUIRED)
find_package(openarm_robot_interfaces REQUIRED)

add_executable(link_node src/link_node.cpp)
ament_target_dependencies(link_node rclcpp rclcpp_action factory_interfaces openarm_robot_interfaces)

install(TARGETS link_node DESTINATION lib/${PROJECT_NAME})

ament_package()
