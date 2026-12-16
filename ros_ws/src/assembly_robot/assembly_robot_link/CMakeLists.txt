cmake_minimum_required(VERSION 3.8)
project(assembly_robot_link)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(assembly_robot_interfaces REQUIRED)
find_package(factory_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Threads REQUIRED)

add_executable(link_node src/link_node.cpp)
target_include_directories(link_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(link_node
  rclcpp
  rclcpp_action
  std_msgs
  sensor_msgs
  ament_index_cpp
  assembly_robot_interfaces
  factory_interfaces)
target_link_libraries(link_node Threads::Threads)
# cpp-httplib (MIT, 헤더 하나) 경고는 끔
set_source_files_properties(src/link_node.cpp PROPERTIES COMPILE_OPTIONS "-Wno-pedantic")

install(TARGETS link_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/
  DESTINATION include)
install(DIRECTORY web
  DESTINATION share/${PROJECT_NAME})

ament_package()
