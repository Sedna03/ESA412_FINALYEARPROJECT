cmake_minimum_required(VERSION 3.8)
project(stm32_lidar_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rviz_2d_overlay_msgs REQUIRED)

add_executable(stm32_tcp_bridge_node src/stm32_tcp_bridge_node.cpp)
target_compile_features(stm32_tcp_bridge_node PUBLIC cxx_std_17)
target_link_libraries(stm32_tcp_bridge_node Boost::system)
ament_target_dependencies(stm32_tcp_bridge_node
  geometry_msgs
  nav_msgs
  rclcpp
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
)

add_executable(scan_deskew_node src/scan_deskew_node.cpp)
target_compile_features(scan_deskew_node PUBLIC cxx_std_17)
ament_target_dependencies(scan_deskew_node
  nav_msgs
  rclcpp
  sensor_msgs
  tf2
)

add_executable(imu_fused_odom_node src/imu_fused_odom_node.cpp)
target_compile_features(imu_fused_odom_node PUBLIC cxx_std_17)
ament_target_dependencies(imu_fused_odom_node
  geometry_msgs
  nav_msgs
  rclcpp
  sensor_msgs
  tf2
  tf2_ros
)

add_executable(slam_supervisor_node src/slam_supervisor_node.cpp)
target_compile_features(slam_supervisor_node PUBLIC cxx_std_17)
ament_target_dependencies(slam_supervisor_node
  geometry_msgs
  nav_msgs
  rclcpp
  sensor_msgs
  std_msgs
)

add_executable(tf_path_node src/tf_path_node.cpp)
target_compile_features(tf_path_node PUBLIC cxx_std_17)
ament_target_dependencies(tf_path_node
  geometry_msgs
  nav_msgs
  rclcpp
  tf2
  tf2_ros
  rviz_2d_overlay_msgs
)

install(TARGETS stm32_tcp_bridge_node scan_deskew_node imu_fused_odom_node slam_supervisor_node tf_path_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS scripts/replay_scan_csv.py scripts/navigation_metrics_logger.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
