cmake_minimum_required(VERSION 3.8)
project(main_service)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(factory_interfaces REQUIRED)
find_package(Threads REQUIRED)

# ROS 없는 부분: 작업 순서(JobManager) + 기록 자리(DBManager) → gtest
add_library(job_manager STATIC src/job_manager.cpp src/db_manager.cpp)
target_include_directories(job_manager PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(job_manager PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(main_node
  src/main_node.cpp
  src/client_link_manager.cpp
  src/fleet_link_manager.cpp)
target_link_libraries(main_node job_manager Threads::Threads)
ament_target_dependencies(main_node rclcpp factory_interfaces)
# cpp-httplib (MIT, 헤더 하나) 경고는 끔
set_source_files_properties(src/client_link_manager.cpp PROPERTIES COMPILE_OPTIONS "-Wno-pedantic")

install(TARGETS main_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS tools/fake_modules.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_job_manager test/test_job_manager.cpp)
  target_link_libraries(test_job_manager job_manager)
endif()

ament_package()
