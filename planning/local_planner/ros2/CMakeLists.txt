cmake_minimum_required(VERSION 3.16)
project(navapex_local_planner_ros LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(schedule_scheduler REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/.." "${CMAKE_CURRENT_BINARY_DIR}/local_planner_core")
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../../robot_control/rover_x1_control"
                 "${CMAKE_CURRENT_BINARY_DIR}/rover_x1_control")

add_executable(local_planner_node src/local_planner_node.cpp)
target_compile_features(local_planner_node PRIVATE cxx_std_17)
target_compile_options(local_planner_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(local_planner_node
  ament_index_cpp geometry_msgs nav_msgs rclcpp schedule_scheduler tf2 tf2_geometry_msgs tf2_ros)
target_link_libraries(local_planner_node
  NavapexLocalPlanner::Core rover_x1_control)

install(TARGETS local_planner_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES
  ../plan_manage/config/plan_manager.json
  ../traj_opt/config/ddr.json
  ../robot_model/config/robot.json
  DESTINATION share/${PROJECT_NAME}/config)

ament_package()
