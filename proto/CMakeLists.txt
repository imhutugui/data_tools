# proto/CMakeLists.txt
# Proto source files for protobuf generation

# Collect all .proto files
file(GLOB_RECURSE PROTO_FILES "proto/*.proto")
file(GLOB_RECURSE PROTO_CC_FILES "proto/cpp_ros2/**/*.pb.cc")

# Target for proto-generated C++ files
add_custom_target(slam_proto_gen SOURCES ${PROTO_FILES})
