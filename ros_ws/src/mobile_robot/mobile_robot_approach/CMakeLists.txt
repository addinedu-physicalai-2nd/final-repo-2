cmake_minimum_required(VERSION 3.8)
project(mobile_robot_approach)
# 12-10 C++ 전환 ③: 이리 와 다가가기를 C++ 로. 판단(approach_core)은 ROS 없는 라이브러리 → gtest 로 파이썬 정답과 비교.
# 파이썬 패키지(approach_node.py·smooth.py)도 그대로 설치: 정답 만들기·다른 테스트·되돌리기(approach_node_py)용.

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(mobile_robot_interfaces REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
  set(YAML_TARGET yaml-cpp::yaml-cpp)
else()
  set(YAML_TARGET yaml-cpp)
endif()

# ROS 없는 판단 로직
add_library(approach_core src/approach_core.cpp)
target_include_directories(approach_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# 노드 (exec 이름 = 예전과 같은 approach_node → launch 그대로)
add_executable(approach_node src/approach_node.cpp)
target_link_libraries(approach_node approach_core ${YAML_TARGET})
ament_target_dependencies(approach_node rclcpp std_msgs std_srvs geometry_msgs sensor_msgs tf2_ros
  mobile_robot_interfaces)

install(TARGETS approach_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})
# approach_core 는 임무 노드(C++ mission_node, 12-14)도 씀 (라이다 점·사람 찾기·앞 통로) → 다른 패키지가 찾게 내보냄
install(TARGETS approach_core EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

# 파이썬 (되돌리기: robot approach:=approach_node_py)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/approach_node_py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_approach_core test/test_approach_core.cpp)
  target_compile_definitions(test_approach_core PRIVATE
    GOLDEN_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/approach_golden.json")
  target_link_libraries(test_approach_core approach_core ${YAML_TARGET})
endif()

ament_package()
