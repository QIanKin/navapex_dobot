cmake_minimum_required(VERSION 3.8)
project(schedule_scheduler)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_map_server REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
option(BUILD_SCHEDULE_RVIZ_TEST "Build the interactive RViz scheduler test" OFF)

if(BUILD_SCHEDULE_RVIZ_TEST)
  find_package(pluginlib REQUIRED)
  find_package(rviz_common REQUIRED)
  find_package(rviz_default_plugins REQUIRED)
  add_library(schedule_test_rviz SHARED test/goal_tool.cpp)
  target_compile_features(schedule_test_rviz PRIVATE cxx_std_17)
  ament_target_dependencies(schedule_test_rviz geometry_msgs pluginlib rclcpp)
  target_link_libraries(schedule_test_rviz
    rviz_common::rviz_common rviz_default_plugins::rviz_default_plugins)
  pluginlib_export_plugin_description_file(rviz_common test/rviz_plugins.xml)
  install(TARGETS schedule_test_rviz DESTINATION lib)
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RouteSegment.msg"
  "msg/RoutePlan.msg"
  DEPENDENCIES geometry_msgs nav_msgs std_msgs
)

add_executable(scheduler src/scheduler_node.cpp src/route.cpp src/grid.cpp)
target_compile_features(scheduler PRIVATE cxx_std_17)
target_compile_options(scheduler PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(scheduler
  ament_index_cpp geometry_msgs nav2_map_server nav_msgs rclcpp std_msgs tf2 tf2_geometry_msgs tf2_ros)
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(scheduler yaml-cpp "${typesupport}")

install(TARGETS scheduler DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY ../map/ DESTINATION share/${PROJECT_NAME}/map)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
