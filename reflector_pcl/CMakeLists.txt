cmake_minimum_required(VERSION 3.8)
project(reflector_pcl)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -O2)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters search segmentation)

add_executable(reflector_pcl_detector src/detector.cpp)
target_compile_features(reflector_pcl_detector PRIVATE cxx_std_17)
target_include_directories(reflector_pcl_detector PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(reflector_pcl_detector ${PCL_LIBRARIES})
ament_target_dependencies(reflector_pcl_detector
  rclcpp sensor_msgs visualization_msgs geometry_msgs std_msgs
  tf2_ros tf2_geometry_msgs pcl_conversions)

# 导航控制器（不依赖 PCL）
add_executable(reflector_nav_controller src/controller.cpp)
target_compile_features(reflector_nav_controller PRIVATE cxx_std_17)
ament_target_dependencies(reflector_nav_controller
  rclcpp sensor_msgs geometry_msgs nav_msgs)

# 纯里程计导航: 识别一次锁 odom 目标, 之后纯 odom PID
add_executable(reflector_odom_nav src/odom_nav.cpp)
target_compile_features(reflector_odom_nav PRIVATE cxx_std_17)
ament_target_dependencies(reflector_odom_nav
  rclcpp sensor_msgs geometry_msgs nav_msgs visualization_msgs)

install(TARGETS reflector_pcl_detector reflector_nav_controller reflector_odom_nav
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME})

ament_package()
