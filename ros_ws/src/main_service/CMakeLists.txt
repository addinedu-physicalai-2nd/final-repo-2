cmake_minimum_required(VERSION 3.8)
project(main_service)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(factory_interfaces REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Threads REQUIRED)
# MySQL 클라이언트 (5090: sudo apt install libmysqlclient-dev). 없으면 DB 기록 없이 빌드됨
find_package(PkgConfig)
if(PkgConfig_FOUND)
  pkg_check_modules(MYSQL mysqlclient)
endif()

# ROS 없는 부분: 작업 순서(JobManager) + 기록 자리(DBManager) → gtest
add_library(job_manager STATIC src/job_manager.cpp src/db_manager.cpp)
target_include_directories(job_manager PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(job_manager PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(job_manager Threads::Threads)
if(MYSQL_FOUND)
  target_compile_definitions(job_manager PUBLIC MAIN_HAVE_MYSQL)
  target_include_directories(job_manager PRIVATE ${MYSQL_INCLUDE_DIRS})
  target_link_directories(job_manager PUBLIC ${MYSQL_LIBRARY_DIRS})
  target_link_libraries(job_manager ${MYSQL_LIBRARIES})
  message(STATUS "main_service: MySQL 기록 켬 (${MYSQL_VERSION})")
else()
  message(WARNING "main_service: libmysqlclient 없음 → DB 기록 없이 빌드 (sudo apt install libmysqlclient-dev)")
endif()

add_executable(main_node
  src/main_node.cpp
  src/client_link_manager.cpp
  src/fleet_link_manager.cpp)
target_link_libraries(main_node job_manager Threads::Threads)
ament_target_dependencies(main_node rclcpp std_msgs factory_interfaces ament_index_cpp)
# cpp-httplib (MIT, 헤더 하나) 경고는 끔
set_source_files_properties(src/client_link_manager.cpp PROPERTIES COMPILE_OPTIONS "-Wno-pedantic")

install(TARGETS main_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS tools/fake_modules.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config db web DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_job_manager test/test_job_manager.cpp)
  target_link_libraries(test_job_manager job_manager)
endif()

ament_package()
