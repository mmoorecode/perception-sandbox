cmake_minimum_required(VERSION 3.16)
project(pointcloud_perception)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(perception_node src/main.cpp)
ament_target_dependencies(perception_node rclcpp)

install(TARGETS perception_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()