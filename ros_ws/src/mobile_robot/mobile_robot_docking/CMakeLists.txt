cmake_minimum_required(VERSION 3.8)
project(mobile_robot_docking)
# 12-15 C++ 전환 (D107): 가르치기·도킹·odom TF 를 C++ 로. 판단(dock_core·dock_machine·dock_io)은 ROS 없는 라이브러리 →
# gtest 로 파이썬 정답과 비교 (test_dock_core) + 가짜 로봇으로 처음부터 끝까지 (test_dock_machine) + 기록 파일 (test_dock_io).
# 파이썬 패키지(dock_core.py 등)도 그대로 설치: 정답 만들기·dock_make_config·되돌리기(dock_teach_py·dock_assembly_py·odom_tf_relay_py)용.

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
  set(YAML_TARGET yaml-cpp::yaml-cpp)
else()
  set(YAML_TARGET yaml-cpp)
endif()

# ROS 없는 판단 로직 (계산 + 라이다 ICP(D108) + 상태 머신 + 기록 파일; JSON 은 yaml-cpp 로 읽음)
add_library(dock_core src/dock_core.cpp src/scan_match.cpp src/dock_machine.cpp src/dock_io.cpp)
target_include_directories(dock_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(dock_core ${YAML_TARGET})

# 노드 (exec 이름 = 예전 파이썬과 같음 → launch·명령 그대로)
foreach(n dock_teach dock_assembly)
  add_executable(${n} src/${n}_node.cpp)
  target_include_directories(${n} PRIVATE src)
  target_link_libraries(${n} dock_core ${YAML_TARGET})
  ament_target_dependencies(${n} rclcpp rclcpp_action geometry_msgs nav_msgs std_msgs nav2_msgs sensor_msgs tf2_ros
    ament_index_cpp)
endforeach()
add_executable(odom_tf_relay src/odom_tf_relay.cpp)
ament_target_dependencies(odom_tf_relay rclcpp geometry_msgs nav_msgs tf2_ros)

install(TARGETS dock_core dock_teach dock_assembly odom_tf_relay
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config data DESTINATION share/${PROJECT_NAME})

# 파이썬 (도구 dock_make_config + 되돌리기: dock_teach_py·dock_assembly_py·odom_tf_relay_py)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/dock_make_config scripts/dock_teach_py scripts/dock_assembly_py scripts/odom_tf_relay_py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_dock_core test/test_dock_core.cpp)
  target_compile_definitions(test_dock_core PRIVATE GOLDEN_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/dock_golden.json")
  target_link_libraries(test_dock_core dock_core ${YAML_TARGET})
  ament_add_gtest(test_dock_machine test/test_dock_machine.cpp)
  target_compile_definitions(test_dock_machine PRIVATE DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data")
  target_link_libraries(test_dock_machine dock_core ${YAML_TARGET})
  ament_add_gtest(test_dock_io test/test_dock_io.cpp)
  target_compile_definitions(test_dock_io PRIVATE TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test"
    TEST_OUT_DIR="${CMAKE_CURRENT_BINARY_DIR}/test_io")
  target_link_libraries(test_dock_io dock_core ${YAML_TARGET})
endif()

ament_package()
