cmake_minimum_required(VERSION 3.8)
project(mobile_robot_navigation)
# 로봇에서 도는 것은 모두 C++ (판단 = ROS 없는 라이브러리 + gtest, 노드는 받기·보내기만):
#   오픈암 도킹 openarm_core + openarm_dock (12-16 밤), go_area 액션 서버 go_area_core + go_area_server · save_area · localize (12-17).
# 파이썬은 오프라인 도구만: openarm_route·map_icp (길 파일 만들기, 노트북에서 한 번), station_snap (최종 자리 30장 기록).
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
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(mobile_robot_interfaces REQUIRED)
find_package(std_srvs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
  set(YAML_TARGET yaml-cpp::yaml-cpp)
else()
  set(YAML_TARGET yaml-cpp)
endif()

ament_python_install_package(${PROJECT_NAME})

add_library(openarm_core src/openarm_core.cpp)
target_include_directories(openarm_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(openarm_dock src/openarm_dock_node.cpp)
target_link_libraries(openarm_dock openarm_core)
ament_target_dependencies(openarm_dock rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs tf2 tf2_ros ament_index_cpp)

add_library(go_area_core src/go_area_core.cpp)
target_include_directories(go_area_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(go_area_core ${YAML_TARGET})

add_executable(go_area_server src/go_area_server.cpp)
target_link_libraries(go_area_server go_area_core)
ament_target_dependencies(go_area_server rclcpp rclcpp_action geometry_msgs sensor_msgs nav2_msgs tf2 tf2_ros ament_index_cpp mobile_robot_interfaces std_srvs)

add_executable(save_area src/save_area_node.cpp)
target_link_libraries(save_area go_area_core)
ament_target_dependencies(save_area rclcpp tf2 tf2_ros geometry_msgs)

add_executable(localize src/localize_node.cpp)
target_link_libraries(localize go_area_core)       # 판단 (모였나) = go_area_core
ament_target_dependencies(localize rclcpp rclcpp_action geometry_msgs nav2_msgs)

install(TARGETS openarm_core go_area_core ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS openarm_dock go_area_server save_area localize RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY maps launch params config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/station_snap scripts/build_openarm_route DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_openarm test/test_openarm.cpp TIMEOUT 600)
  target_link_libraries(test_openarm openarm_core)
  target_compile_definitions(test_openarm PRIVATE TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")   # 길 파일 = 저장소 config (12-17)
  ament_add_gtest(test_go_area test/test_go_area.cpp)
  target_link_libraries(test_go_area go_area_core)
  target_compile_definitions(test_go_area PRIVATE CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
    MAPS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/maps")
endif()

ament_package()
