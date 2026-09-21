/**
 * tf2_listener_example.cpp
 *
 * Example program that listens for transforms between "map" and "base_link"
 * frames using ZMQ SUB socket.
 *
 * Usage:
 *   ./tf2_listener_example
 *
 * This will receive transforms on tcp://localhost:5556
 */

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <thread>

#include "tf2_zmq/buffer.hpp"
#include "tf2_zmq/transform_listener.hpp"

#include "geometry_msgs/msg/TransformStamped.pb.h"

int main()
{
  GOOGLE_PROTOBUF_VERIFY_VERSION;

  tf2_zmq::Buffer buffer;
  // Buffer automatically creates a TransformListener in a dedicated thread

  std::cout << "Listening for transforms on tcp://localhost:5556" << std::endl;

  // Wait a bit for data to arrive
  std::this_thread::sleep_for(std::chrono::milliseconds(500));

  // Try to look up the transform
  for (int i = 0; i < 50; ++i) {
    try {
      auto transform = buffer.lookupTransform(
        "base_link", "map", tf2_zmq::TimePointZero);

      std::cout << "Got transform: map -> base_link" << std::endl;
      std::cout << "  Translation: "
                << transform.transform().translation().x() << ", "
                << transform.transform().translation().y() << ", "
                << transform.transform().translation().z() << std::endl;
      std::cout << "  Rotation: "
                << transform.transform().rotation().x() << ", "
                << transform.transform().rotation().y() << ", "
                << transform.transform().rotation().z() << ", "
                << transform.transform().rotation().w() << std::endl;
    } catch (const tf2_zmq::TransformException & ex) {
      std::cout << "Transform not available yet: " << ex.what() << std::endl;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }

  google::protobuf::ShutdownProtobufLibrary();
  return 0;
}
