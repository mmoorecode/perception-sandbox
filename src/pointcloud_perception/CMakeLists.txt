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
find_package(Eigen3 REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(perception_core src/perception_core.cpp)
add_executable(perception_node src/main.cpp src/perception_node.cpp)
target_link_libraries(perception_node PRIVATE rclcpp::rclcpp perception_core ${sensor_msgs_TARGETS})
target_link_libraries(perception_core PUBLIC Eigen3::Eigen)
target_include_directories(perception_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

install(TARGETS perception_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_filters test/test_filters.cpp)
  ament_add_gtest(test_ransac test/test_ransac.cpp)
  target_link_libraries(test_filters perception_core)
  target_link_libraries(test_ransac perception_core)
endif()

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
ament_package()