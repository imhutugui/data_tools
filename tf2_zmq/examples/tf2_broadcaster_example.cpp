/**
 * tf2_broadcaster_example.cpp
 *
 * Example program that broadcasts a transform between "map" and "base_link"
 * frames using ZMQ PUB socket.
 *
 * Usage:
 *   ./tf2_broadcaster_example
 *
 * This will publish transforms on tcp://*:5556
 */

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <thread>

#include "tf2_zmq/transform_broadcaster.hpp"

#include "geometry_msgs/msg/TransformStamped.pb.h"

int main()
{
  // Initialize protobuf (optional in protobuf 3.x+)
  GOOGLE_PROTOBUF_VERIFY_VERSION;

  tf2_zmq::TransformBroadcaster broadcaster;

  std::cout << "Broadcasting transforms on tcp://*:5556" << std::endl;

  double x = 0.0;
  while (true) {
    geometry_msgs::msg::pb::TransformStamped transform;

    // Set timestamp
    auto now = std::chrono::system_clock::now();
    auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch());
    auto sec = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch());
    transform.mutable_header()->mutable_stamp()->set_sec(static_cast<int32_t>(sec.count()));
    transform.mutable_header()->mutable_stamp()->set_nanosec(
      static_cast<uint32_t>(ns.count() % 1000000000ull));

    transform.mutable_header()->set_frame_id("map");
    transform.set_child_frame_id("base_link");

    // Set translation (moving in x)
    transform.mutable_transform()->mutable_translation()->set_x(x);
    transform.mutable_transform()->mutable_translation()->set_y(0.0);
    transform.mutable_transform()->mutable_translation()->set_z(0.0);

    // Set rotation (identity quaternion)
    transform.mutable_transform()->mutable_rotation()->set_x(0.0);
    transform.mutable_transform()->mutable_rotation()->set_y(0.0);
    transform.mutable_transform()->mutable_rotation()->set_z(0.0);
    transform.mutable_transform()->mutable_rotation()->set_w(1.0);

    broadcaster.sendTransform(transform);

    std::cout << "Published transform: map -> base_link at x=" << x << std::endl;

    x += 0.1;
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  google::protobuf::ShutdownProtobufLibrary();
  return 0;
}
