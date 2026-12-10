cmake_minimum_required(VERSION 3.18)
project(rover_x1_control LANGUAGES CXX)

find_package(PkgConfig REQUIRED)
pkg_check_modules(GRPC REQUIRED IMPORTED_TARGET grpc++)
find_package(Protobuf REQUIRED)
find_package(Threads REQUIRED)
find_program(GRPC_CPP_PLUGIN grpc_cpp_plugin REQUIRED)

set(SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../dobot_quad_sdk/high_level/cpp")
set(PROTO_DIR "${SDK_DIR}/proto")
set(PROTO_FILE "${PROTO_DIR}/grpc_service.proto")
set(GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")

set(PROTO_SOURCES
    "${GENERATED_DIR}/grpc_service.pb.cc"
    "${GENERATED_DIR}/grpc_service.grpc.pb.cc"
)
set(PROTO_HEADERS
    "${GENERATED_DIR}/grpc_service.pb.h"
    "${GENERATED_DIR}/grpc_service.grpc.pb.h"
)

add_custom_command(
    OUTPUT ${PROTO_SOURCES} ${PROTO_HEADERS}
    COMMAND ${CMAKE_COMMAND} -E make_directory "${GENERATED_DIR}"
    COMMAND protobuf::protoc
        "--proto_path=${PROTO_DIR}"
        "--cpp_out=${GENERATED_DIR}"
        "--grpc_out=${GENERATED_DIR}"
        "--plugin=protoc-gen-grpc=${GRPC_CPP_PLUGIN}"
        "${PROTO_FILE}"
    DEPENDS "${PROTO_FILE}"
    VERBATIM
)

add_library(rover_x1_control STATIC
    src/rover_client.cpp
    ${PROTO_SOURCES}
    ${PROTO_HEADERS}
)

target_compile_features(rover_x1_control PUBLIC cxx_std_17)
target_include_directories(rover_x1_control
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include"
    PRIVATE "${SDK_DIR}" "${GENERATED_DIR}"
)
target_link_libraries(rover_x1_control PRIVATE
    PkgConfig::GRPC protobuf::libprotobuf Threads::Threads
)
set_target_properties(rover_x1_control PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(rover_keyboard_test tools/keyboard_velocity_test.cpp)
target_compile_features(rover_keyboard_test PRIVATE cxx_std_17)
target_compile_options(rover_keyboard_test PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(rover_keyboard_test PRIVATE rover_x1_control)
