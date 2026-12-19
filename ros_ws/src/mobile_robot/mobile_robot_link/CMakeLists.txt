cmake_minimum_required(VERSION 3.8)
project(mobile_robot_link)
# 12-14: 팀 서버(main_service) ↔ 모바일 안쪽 통역. 판단(link_core)은 ROS 없는 라이브러리 → gtest.
# 팀 공용 메시지 factory_interfaces 가 작업 공간에 있어야 빌드됨 (팀 저장소 ros_ws/src/factory_interfaces).

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(factory_interfaces REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(mobile_robot_interfaces REQUIRED)   # GoArea 액션 (12-17)
find_package(mobile_robot_mission REQUIRED)     # Json (mission_core)

add_library(link_core src/link_core.cpp)
target_include_directories(link_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(link_core mobile_robot_mission::mission_core)

add_executable(link_node src/link_node.cpp)
target_link_libraries(link_node link_core)
ament_target_dependencies(link_node rclcpp rclcpp_action std_msgs std_srvs factory_interfaces mobile_robot_interfaces)

install(TARGETS link_core ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS link_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_link_core test/test_link_core.cpp)
  target_link_libraries(test_link_core link_core)
endif()

ament_package()
