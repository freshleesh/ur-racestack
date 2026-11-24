cmake_minimum_required(VERSION 3.16)
project(p2_carto_runner CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
find_package(absl REQUIRED)
find_package(cartographer REQUIRED)
find_package(cartographer_ros REQUIRED)
find_package(gflags REQUIRED)
find_package(glog REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
add_executable(carto_runner carto_runner.cpp)
target_link_libraries(carto_runner PRIVATE
  cartographer_ros::cartographer_ros
  cartographer
  absl::memory
  gflags
  rclcpp::rclcpp
  tf2_ros::tf2_ros
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS})
