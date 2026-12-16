cmake_minimum_required(VERSION 3.8)
project(openarm_robot_perception)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs videoio)

add_executable(perception_node src/perception_node.cpp)
ament_target_dependencies(perception_node rclcpp sensor_msgs)
target_include_directories(perception_node PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(perception_node ${OpenCV_LIBS})
install(TARGETS perception_node DESTINATION lib/${PROJECT_NAME})

ament_package()
