macro(add_tf2_example name source)
  add_executable(${name} ${source})
  target_link_libraries(${name} tf2_zmq ${ZMQ_LIBRARIES})
  target_include_directories(${name} PRIVATE ${PROTO_GEN_DIR} ${Protobuf_INCLUDE_DIRS} ${ZMQ_INCLUDE_DIRS})
  target_link_directories(${name} PRIVATE ${ZMQ_LIBRARY_DIRS})
endmacro()

add_tf2_example(tf2_broadcaster_example tf2_broadcaster_example.cpp)
add_tf2_example(tf2_listener_example tf2_listener_example.cpp)
add_tf2_example(tf2_basic_test tf2_basic_test.cpp)

add_tf2_example(static_broadcaster_example static_broadcaster_example.cpp)
add_tf2_example(static_transform_test static_transform_test.cpp)

add_tf2_example(transform_operations_test transform_operations_test.cpp)

add_tf2_example(zmq_integration_test zmq_integration_test.cpp)

# Subprocess integration test (launches examples as separate OS processes)
add_executable(subprocess_integration_test subprocess_integration_test.cpp)
target_link_libraries(subprocess_integration_test tf2_zmq ${ZMQ_LIBRARIES})
target_include_directories(subprocess_integration_test PRIVATE ${PROTO_GEN_DIR} ${Protobuf_INCLUDE_DIRS} ${ZMQ_INCLUDE_DIRS})
target_link_directories(subprocess_integration_test PRIVATE ${ZMQ_LIBRARY_DIRS})
