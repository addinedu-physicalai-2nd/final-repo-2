cmake_minimum_required(VERSION 3.8)
project(mobile_robot_navigation)
# 파이썬: route_core (go_area), openarm_route·map_icp (길 파일 만들기, 노트북에서 한 번).
# C++ (12-16 밤): 오픈암 도킹 = 판단 openarm_core (ROS 없음, gtest) + 얇은 노드 openarm_dock.
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)   # ICP 를 15 Hz 로 돌림
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

ament_python_install_package(${PROJECT_NAME})

add_library(openarm_core src/openarm_core.cpp)
target_include_directories(openarm_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(openarm_dock src/openarm_dock_node.cpp)
target_link_libraries(openarm_dock openarm_core)
ament_target_dependencies(openarm_dock rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs tf2 tf2_ros)

install(TARGETS openarm_core ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS openarm_dock RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY maps launch params config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/go_area scripts/save_area scripts/localize scripts/survey_snaps scripts/drive_route scripts/marker_watch
  scripts/station_snap scripts/openarm_teach scripts/build_openarm_route DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_openarm test/test_openarm.cpp TIMEOUT 600)
  target_link_libraries(test_openarm openarm_core)
  target_compile_definitions(test_openarm PRIVATE TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
endif()

ament_package()
