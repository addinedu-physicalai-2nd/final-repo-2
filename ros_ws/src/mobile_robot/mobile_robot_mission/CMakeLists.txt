cmake_minimum_required(VERSION 3.8)
project(mobile_robot_mission)
# 12-14 C++ 전환 ⑤: 임무 노드를 C++ 로. 판단(mission_core: 임무 상태 머신·손 건네기 계산·당김·요청)은 ROS 없는 라이브러리
# → gtest 로 파이썬 정답(호출 기록)과 비교. 파이썬 패키지도 그대로 설치: 정답 만들기용 (되돌리기 mission_node_py 는 12-17 지움).

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(mobile_robot_interfaces REQUIRED)
find_package(mobile_robot_approach REQUIRED)    # 라이다 점·사람 찾기·앞 통로 (approach_core, 파이썬 geometry.py 와 같음 확인됨)

# ROS 없는 판단 로직
add_library(mission_core src/json.cpp src/handover.cpp src/fetch_mission.cpp src/mission_logic.cpp)
target_include_directories(mission_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# 노드 (exec 이름 = 예전과 같은 mission_node → launch 그대로)
add_executable(mission_node src/mission_node.cpp)
target_link_libraries(mission_node mission_core mobile_robot_approach::approach_core)
ament_target_dependencies(mission_node rclcpp rclcpp_action rcl_interfaces std_msgs std_srvs sensor_msgs geometry_msgs
  nav_msgs control_msgs tf2 tf2_ros mobile_robot_interfaces)

install(TARGETS mission_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})
# mission_core 의 Json 을 팀 통역 노드(mobile_robot_link)도 씀 → 내보냄
install(TARGETS mission_core EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

# 파이썬 모듈 (fetch_mission·handover 등): 정답 만들기(tests/mission_golden.py)·pytest 용. 되돌리기 실행 파일 mission_node_py 는 12-17 지움
ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mission_core test/test_mission_core.cpp)
  target_compile_definitions(test_mission_core PRIVATE
    GOLDEN_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/mission_golden.json")
  target_link_libraries(test_mission_core mission_core)
  # 칸 → 칸 옮기기 (12-17): 저장소의 실제 팔 경로로 가짜 팔
  ament_add_gtest(test_move_mission test/test_move_mission.cpp)
  target_compile_definitions(test_move_mission PRIVATE
    TRAY_SEQ="${CMAKE_CURRENT_SOURCE_DIR}/../mobile_robot_arm/config/tray_seq.json")
  ament_add_gtest(test_take_mission test/test_take_mission.cpp)
  target_compile_definitions(test_take_mission PRIVATE
    TRAY_SEQ="${CMAKE_CURRENT_SOURCE_DIR}/../mobile_robot_arm/config/tray_seq.json")
  target_link_libraries(test_move_mission mission_core)
  # 오픈암 트레이에서 받기 (12-19)
  target_link_libraries(test_take_mission mission_core)
endif()

ament_package()
