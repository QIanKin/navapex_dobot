cmake_minimum_required(VERSION 3.16)
project(navapex_local_planner_core LANGUAGES CXX)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(nlohmann_json 3.2 REQUIRED)

add_library(navapex_local_planner_core
    esdf/esdf_map_2d.cpp
    robot_model/robot_model.cpp
    plan_manage/plan_manager.cpp
    traj_opt/optimizer_io.cpp
    traj_opt/optimizer_interface.cpp
    traj_opt/params/optimizer_params.cpp
    traj_opt/optimizer/ddr_opt/src/ddr_optimizer.cpp)
add_library(NavapexLocalPlanner::Core ALIAS navapex_local_planner_core)

target_compile_features(navapex_local_planner_core PUBLIC cxx_std_17)
target_include_directories(navapex_local_planner_core
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${OpenCV_INCLUDE_DIRS})
target_link_libraries(navapex_local_planner_core
    PUBLIC
        Eigen3::Eigen
        nlohmann_json::nlohmann_json
        ${OpenCV_LIBS})

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(navapex_local_planner_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    include(CTest)
    if(BUILD_TESTING)
        add_executable(ddr_optimizer_test test/ddr_optimizer_test.cpp)
        target_link_libraries(ddr_optimizer_test PRIVATE NavapexLocalPlanner::Core)
        add_test(NAME ddr_optimizer_test COMMAND ddr_optimizer_test)
    endif()
endif()
