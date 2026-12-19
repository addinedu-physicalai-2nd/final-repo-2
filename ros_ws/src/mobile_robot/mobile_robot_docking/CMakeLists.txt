cmake_minimum_required(VERSION 3.8)
project(mobile_robot_docking)
# 12-15 C++ 전환 (D107): 가르치기·도킹·odom TF 를 C++ 로. 판단(dock_core·dock_machine·dock_io)은 ROS 없는 라이브러리 →
# gtest 로 파이썬 정답과 비교 (test_dock_core) + 가짜 로봇으로 처음부터 끝까지 (test_dock_machine) + 기록 파일 (test_dock_io).
# 12-17: 되돌리기용 파이썬(*_py) 지움 (C++ 실기 확인 끝, 같은 판단 두 벌 안 둠 §58). marker_watch 도 C++ 컴포넌트로 (카메라와 한 프로세스).
# 파이썬은 오프라인 도구만: dock_make_config (+ 그 계산 dock_core.py, 정답 만들기 tests/dock_golden.py 가 씀).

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
find_package(rclcpp_components REQUIRED)
find_package(OpenCV REQUIRED)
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

# 마커 보기 (12-17): 판단 marker_core (ROS·OpenCV 없음) + 컴포넌트 (docking.launch 의 dock_cam 에 같이) + 혼자 켜는 실행 파일
add_library(marker_core src/marker_core.cpp)
target_include_directories(marker_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(marker_core PROPERTIES POSITION_INDEPENDENT_CODE ON)   # 공유 라이브러리(컴포넌트)에 들어감
add_library(marker_watch_component SHARED src/marker_watch_node.cpp)
target_link_libraries(marker_watch_component marker_core ${OpenCV_LIBS})
target_include_directories(marker_watch_component PRIVATE ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(marker_watch_component rclcpp rclcpp_components sensor_msgs std_msgs)
rclcpp_components_register_node(marker_watch_component
  PLUGIN "mobile_robot_docking::MarkerWatch" EXECUTABLE marker_watch)

install(TARGETS dock_core marker_core marker_watch_component dock_teach dock_assembly odom_tf_relay
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config data DESTINATION share/${PROJECT_NAME})

# 파이썬 = 오프라인 도구 dock_make_config 만
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/dock_make_config DESTINATION lib/${PROJECT_NAME})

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
  ament_add_gtest(test_marker_core test/test_marker_core.cpp)
  target_link_libraries(test_marker_core marker_core)
endif()

ament_package()
