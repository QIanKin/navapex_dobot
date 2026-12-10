cmake_minimum_required(VERSION 3.8)
project(local_elevation_map)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(local_elevation_map_node src/local_elevation_map_node.cpp)
target_compile_features(local_elevation_map_node PRIVATE cxx_std_17)
target_compile_options(local_elevation_map_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(local_elevation_map_node
  geometry_msgs grid_map_core grid_map_msgs grid_map_ros nav_msgs rclcpp sensor_msgs tf2 tf2_ros)

install(TARGETS local_elevation_map_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
