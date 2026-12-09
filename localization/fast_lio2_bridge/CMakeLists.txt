cmake_minimum_required(VERSION 3.8)
project(fast_lio2_bridge)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(custom_msg REQUIRED)
find_package(livox_ros_driver2 REQUIRED)

add_executable(fast_lio2_bridge_node src/bridge.cpp)
target_compile_features(fast_lio2_bridge_node PRIVATE cxx_std_17)
ament_target_dependencies(
  fast_lio2_bridge_node rclcpp custom_msg livox_ros_driver2
)

install(TARGETS fast_lio2_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()