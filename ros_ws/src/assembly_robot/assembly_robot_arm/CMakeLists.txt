cmake_minimum_required(VERSION 3.8)
project(assembly_robot_arm)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(assembly_robot_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

# 계산 코어 (ROS 없음): 기구학·IK·경로·영역·셀 계획·집기 스킬
add_library(arm_core STATIC
  src/core/kinematics.cpp
  src/core/paths.cpp
  src/core/zones.cpp
  src/core/cell.cpp)
target_include_directories(arm_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(arm_core PUBLIC Eigen3::Eigen yaml-cpp)
set_target_properties(arm_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(arm_node src/arm_node.cpp src/arm_io.cpp)
target_link_libraries(arm_node arm_core)
ament_target_dependencies(arm_node
  rclcpp
  rclcpp_action
  std_msgs
  sensor_msgs
  trajectory_msgs
  control_msgs
  assembly_robot_interfaces)

# Python 원본과 숫자 비교 (tests/parity/README.md)
add_executable(arm_parity_test test/parity_test.cpp)
target_link_libraries(arm_parity_test arm_core)

install(TARGETS arm_node arm_parity_test
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/
  DESTINATION include)

ament_package()
