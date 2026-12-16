cmake_minimum_required(VERSION 3.8)
project(mobile_robot_policy_executor)
# 12-10 C++ 전환 ②: ACT 잡기 실행 루프를 C++ 로 (파이썬은 추론만, D70 (A)).
# 판단 로직(grasp_core)은 ROS 없는 라이브러리 → gtest 로 파이썬 il_grasp 정답과 비교.

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(mobile_robot_interfaces REQUIRED)

add_library(grasp_core src/grasp_core.cpp)
target_include_directories(grasp_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(policy_executor src/policy_executor_node.cpp)
target_link_libraries(policy_executor grasp_core)
ament_target_dependencies(policy_executor rclcpp rclcpp_action std_msgs sensor_msgs trajectory_msgs
  builtin_interfaces mobile_robot_interfaces)

install(TARGETS grasp_core policy_executor
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(yaml-cpp REQUIRED)
  if(TARGET yaml-cpp::yaml-cpp)
    set(YAML_TARGET yaml-cpp::yaml-cpp)
  else()
    set(YAML_TARGET yaml-cpp)
  endif()
  ament_add_gtest(test_grasp_core test/test_grasp_core.cpp)
  target_compile_definitions(test_grasp_core PRIVATE
    GOLDEN_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/grasp_golden.json")
  target_link_libraries(test_grasp_core grasp_core ${YAML_TARGET})
endif()

ament_package()
