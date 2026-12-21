cmake_minimum_required(VERSION 3.8)
project(mobile_robot_arm)
# 12-14 C++ 전환 ④: 팔 노드를 C++ 로. 판단(arm_core)은 ROS 없는 라이브러리 → gtest 로 파이썬 정답과 비교.
# 파이썬 패키지(arm_core.py·arm_node.py·il_core.py 등)도 그대로 설치: 정답 만들기·다른 노드가 import용 (되돌리기 arm_node_py 는 12-17 지움).

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(dynamixel_interfaces REQUIRED)
find_package(mobile_robot_interfaces REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
  set(YAML_TARGET yaml-cpp::yaml-cpp)
else()
  set(YAML_TARGET yaml-cpp)
endif()

# ROS 없는 판단 로직 (~/tray_seq.json 은 yaml-cpp 로 읽음: JSON 은 YAML 의 일부)
add_library(arm_core src/arm_core.cpp)
target_include_directories(arm_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(arm_core ${YAML_TARGET})

# 노드 (exec 이름 = 예전과 같은 arm_node → launch 그대로)
add_executable(arm_node src/arm_node.cpp)
target_link_libraries(arm_node arm_core)
ament_target_dependencies(arm_node rclcpp rclcpp_action std_msgs std_srvs sensor_msgs trajectory_msgs control_msgs
  controller_manager_msgs lifecycle_msgs
  dynamixel_interfaces mobile_robot_interfaces)

install(TARGETS arm_core arm_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})   # config/tray_seq.json = 팔 경로 (12-17 저장소로)
# arm_server.py 등을 launch 에서 LeRobot venv 파이썬으로 실행하려고 share 에 같이 설치 (예전 setup.py 와 같음)
file(GLOB ARM_SCRIPTS scripts/*.py)
install(FILES ${ARM_SCRIPTS} DESTINATION share/${PROJECT_NAME}/scripts)

# 파이썬 (도구들: arm_bridge 는 예전 lerobot 연결·보정 도구용). 되돌리기 arm_node_py 는 12-17 지움
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/arm_bridge scripts/arm_torque scripts/arm_move DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_arm_core test/test_arm_core.cpp)
  target_compile_definitions(test_arm_core PRIVATE
    GOLDEN_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/arm_golden.json")
  target_link_libraries(test_arm_core arm_core ${YAML_TARGET})
endif()

ament_package()
