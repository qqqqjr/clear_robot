cmake_minimum_required(VERSION 3.8)
project(reflector_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -O2 -march=native)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_executable(reflector_detector src/reflector_detector_node.cpp)
target_compile_features(reflector_detector PRIVATE cxx_std_17)
ament_target_dependencies(reflector_detector
  rclcpp sensor_msgs visualization_msgs geometry_msgs std_msgs
  tf2_ros tf2_geometry_msgs)

install(TARGETS reflector_detector
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

ament_package()
