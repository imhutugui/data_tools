cmake_minimum_required(VERSION 3.16)
project(tf2_zmq LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find dependencies
find_package(Protobuf REQUIRED CONFIG)
find_package(PkgConfig REQUIRED)
pkg_check_modules(ZMQ REQUIRED libzmq)

# Include paths for protobuf generated code
set(PROTO_GEN_DIR "${CMAKE_SOURCE_DIR}/../proto/cpp_ros2")

# Only the exact protobuf sources we need (avoids version conflicts with other generated files)
set(PROTO_PB_CC_FILES
    "${PROTO_GEN_DIR}/geometry_msgs/msg/TransformStamped.pb.cc"
    "${PROTO_GEN_DIR}/geometry_msgs/msg/Transform.pb.cc"
    "${PROTO_GEN_DIR}/geometry_msgs/msg/Vector3.pb.cc"
    "${PROTO_GEN_DIR}/geometry_msgs/msg/Quaternion.pb.cc"
    "${PROTO_GEN_DIR}/geometry_msgs/msg/Point.pb.cc"
    "${PROTO_GEN_DIR}/geometry_msgs/msg/Point32.pb.cc"
    "${PROTO_GEN_DIR}/geometry_msgs/msg/Pose.pb.cc"
    "${PROTO_GEN_DIR}/geometry_msgs/msg/Twist.pb.cc"
    "${PROTO_GEN_DIR}/std_msgs/msg/Header.pb.cc"
    "${PROTO_GEN_DIR}/builtin_interfaces/msg/Time.pb.cc"
    "${PROTO_GEN_DIR}/builtin_interfaces/msg/Duration.pb.cc"
    "${PROTO_GEN_DIR}/tf2_msgs/msg/TFMessage.pb.cc"
    "${PROTO_GEN_DIR}/tf2_msgs/msg/TF2Error.pb.cc"
)

# Library sources
set(TF2_ZMQ_SOURCES
    src/time.cpp
    src/transform_storage.cpp
    src/cache.cpp
    src/static_cache.cpp
    src/buffer_core.cpp
    src/transform_broadcaster.cpp
    src/static_transform_broadcaster.cpp
    src/transform_listener.cpp
    src/buffer.cpp
    ${PROTO_PB_CC_FILES}
)

# Create library
add_library(tf2_zmq STATIC ${TF2_ZMQ_SOURCES})

target_include_directories(tf2_zmq
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
        ${ZMQ_INCLUDE_DIRS}
        ${PROTO_GEN_DIR}
    PRIVATE
        ${PROTO_GEN_DIR}
)

target_link_libraries(tf2_zmq
    PUBLIC
        protobuf::libprotobuf
)

target_link_directories(tf2_zmq PUBLIC ${ZMQ_LIBRARY_DIRS})

target_link_libraries(tf2_zmq PUBLIC ${ZMQ_LIBRARIES})

# Compile options
target_compile_options(tf2_zmq PRIVATE -Wall -Wextra -Wno-unused-parameter -Wno-deprecated-declarations)

# Subdirectory for examples
add_subdirectory(examples)
