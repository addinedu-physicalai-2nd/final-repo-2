cmake_minimum_required(VERSION 3.8)
project(mobile_robot_hmi)
# 12-17 밤: 모바일 로봇 현장 화면 (조립 셀 assembly_robot_link 현장 화면·main_service 관제와 같은 틀, C++ httplib).
# 판단(hmi_core: 상태 모으기·화면 명령 → TaskCommand)은 ROS 없는 라이브러리 → gtest. 노드는 ROS ↔ HTTP 만.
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
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(factory_interfaces REQUIRED)        # 팀 공용 메시지 (팀 저장소 ros_ws/src/factory_interfaces)
find_package(mobile_robot_interfaces REQUIRED)   # GoArea (서버가 켜졌는지만 봄)
find_package(mobile_robot_mission REQUIRED)      # Json (mission_core)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
  set(YAML_TARGET yaml-cpp::yaml-cpp)
else()
  set(YAML_TARGET yaml-cpp)
endif()

add_library(hmi_core src/hmi_core.cpp)
target_include_directories(hmi_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(hmi_core mobile_robot_mission::mission_core)

add_executable(hmi_node src/hmi_node.cpp)
target_link_libraries(hmi_node hmi_core ${YAML_TARGET} Threads::Threads)
ament_target_dependencies(hmi_node rclcpp rclcpp_action std_msgs sensor_msgs tf2 tf2_ros ament_index_cpp
  factory_interfaces mobile_robot_interfaces)
set_source_files_properties(src/hmi_node.cpp PROPERTIES COMPILE_OPTIONS "-Wno-pedantic")   # httplib.h

install(TARGETS hmi_core ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS hmi_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY web DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_hmi_core test/test_hmi_core.cpp)
  target_link_libraries(test_hmi_core hmi_core)
endif()

ament_package()
