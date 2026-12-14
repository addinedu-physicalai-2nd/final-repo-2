cmake_minimum_required(VERSION 3.8)
project(mobile_robot_safety)
# 12-10 C++ 전환 ①: wheel_guard 를 C++ 로. 판단 로직(mux_core)은 ROS 없는 라이브러리 → gtest 로 파이썬 정답과 비교.
# 파이썬 패키지(mux_core.py·wheel_guard.py)도 그대로 설치: 정답 만들기·다른 테스트·되돌리기(wheel_guard_py)용.

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
  set(YAML_TARGET yaml-cpp::yaml-cpp)
else()
  set(YAML_TARGET yaml-cpp)
endif()

# ROS 없는 판단 로직
add_library(mux_core src/mux_core.cpp)
target_include_directories(mux_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(mux_core ${YAML_TARGET})

# 노드 (exec 이름 = 예전과 같은 wheel_guard → launch 그대로)
add_executable(wheel_guard src/wheel_guard_node.cpp)
target_link_libraries(wheel_guard mux_core)
ament_target_dependencies(wheel_guard rclcpp std_msgs geometry_msgs ament_index_cpp)

install(TARGETS mux_core wheel_guard
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

# 파이썬 (되돌리기: ros2 run mobile_robot_safety wheel_guard_py)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/wheel_guard_py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mux_core test/test_mux_core.cpp)
  target_compile_definitions(test_mux_core PRIVATE
    GOLDEN_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/mux_golden.json"
    CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/config/twist_mux.yaml")
  target_link_libraries(test_mux_core mux_core)
endif()

ament_package()
