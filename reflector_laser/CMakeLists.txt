cmake_minimum_required(VERSION 3.8)
project(reflector_laser)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# 双层次 3D->2D 投影节点(普通层 + 地面反光板层)
add_executable(dual_scan_node src/dual_scan.cpp)
ament_target_dependencies(dual_scan_node rclcpp sensor_msgs tf2 tf2_ros tf2_sensor_msgs)
install(TARGETS dual_scan_node DESTINATION lib/${PROJECT_NAME})

# 反光板注入节点（C++ PCL 矢量化）
add_executable(reflector_injector src/reflector_injector.cpp)
target_compile_options(reflector_injector PRIVATE -O3)
ament_target_dependencies(reflector_injector
  rclcpp sensor_msgs)
install(TARGETS reflector_injector DESTINATION lib/${PROJECT_NAME})

ament_package()
