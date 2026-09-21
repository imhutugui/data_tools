/**
 * static_broadcaster_example.cpp
 *
 * Example program that broadcasts a static transform between "map" and "odom"
 * frames using ZMQ PUB socket on port 5557.
 *
 * Usage:
 *   ./static_broadcaster_example
 *
 * This will publish static transforms on tcp://*:5557 once at startup.
 * Late-joining listeners will still receive these transforms because
 * the broadcaster accumulates and re-publishes all static transforms.
 */

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <thread>

#include "tf2_zmq/static_transform_broadcaster.hpp"

#include "geometry_msgs/msg/TransformStamped.pb.h"

int main()
{
  GOOGLE_PROTOBUF_VERIFY_VERSION;

  tf2_zmq::StaticTransformBroadcaster broadcaster;

  std::cout << "Broadcasting static transforms on tcp://*:5557" << std::endl;

  // Static transform: map -> odom (fixed offset)
  {
    geometry_msgs::msg::pb::TransformStamped transform;
    transform.mutable_header()->mutable_stamp()->set_sec(0);
    transform.mutable_header()->mutable_stamp()->set_nanosec(0);
    transform.mutable_header()->set_frame_id("map");
    transform.set_child_frame_id("odom");
    transform.mutable_transform()->mutable_translation()->set_x(10.0);
    transform.mutable_transform()->mutable_translation()->set_y(0.0);
    transform.mutable_transform()->mutable_translation()->set_z(0.0);
    transform.mutable_transform()->mutable_rotation()->set_x(0.0);
    transform.mutable_transform()->mutable_rotation()->set_y(0.0);
    transform.mutable_transform()->mutable_rotation()->set_z(0.0);
    transform.mutable_transform()->mutable_rotation()->set_w(1.0);
    broadcaster.sendTransform(transform);
    std::cout << "Published static transform: map -> odom" << std::endl;
  }

  // Static transform: odom -> base_footprint (fixed offset)
  {
    geometry_msgs::msg::pb::TransformStamped transform;
    transform.mutable_header()->mutable_stamp()->set_sec(0);
    transform.mutable_header()->mutable_stamp()->set_nanosec(0);
    transform.mutable_header()->set_frame_id("odom");
    transform.set_child_frame_id("base_footprint");
    transform.mutable_transform()->mutable_translation()->set_x(0.0);
    transform.mutable_transform()->mutable_translation()->set_y(0.0);
    transform.mutable_transform()->mutable_translation()->set_z(0.2);
    transform.mutable_transform()->mutable_rotation()->set_x(0.0);
    transform.mutable_transform()->mutable_rotation()->set_y(0.0);
    transform.mutable_transform()->mutable_rotation()->set_z(0.0);
    transform.mutable_transform()->mutable_rotation()->set_w(1.0);
    broadcaster.sendTransform(transform);
    std::cout << "Published static transform: odom -> base_footprint" << std::endl;
  }

  std::cout << "Static transforms published. Listeners connecting later will still receive them."
            << std::endl;

  // Keep the process alive so late-joining subscribers can connect
  // and receive the accumulated static transforms
  std::cout << "Press Ctrl+C to exit." << std::endl;

  // Loop and republish static transforms periodically (like ROS2 behavior)
  int count = 0;
  while (true) {
    std::this_thread::sleep_for(std::chrono::seconds(5));
    if (count < 10) {
      // Republish to ensure new subscribers get the accumulated transforms
      geometry_msgs::msg::pb::TransformStamped heartbeat;
      // Send an empty heartbeat just to keep the broadcast active
      // Actually, StaticTransformBroadcaster accumulates and republishes all
      // on each sendTransform call. Let's just resend one transform as a trigger.
      geometry_msgs::msg::pb::TransformStamped trigger;
      trigger.mutable_header()->mutable_stamp()->set_sec(0);
      trigger.mutable_header()->mutable_stamp()->set_nanosec(0);
      trigger.mutable_header()->set_frame_id("map");
      trigger.set_child_frame_id("odom");
      trigger.mutable_transform()->mutable_translation()->set_x(10.0);
      trigger.mutable_transform()->mutable_translation()->set_y(0.0);
      trigger.mutable_transform()->mutable_translation()->set_z(0.0);
      trigger.mutable_transform()->mutable_rotation()->set_x(0.0);
      trigger.mutable_transform()->mutable_rotation()->set_y(0.0);
      trigger.mutable_transform()->mutable_rotation()->set_z(0.0);
      trigger.mutable_transform()->mutable_rotation()->set_w(1.0);
      broadcaster.sendTransform(trigger);
      count++;
    }
  }

  google::protobuf::ShutdownProtobufLibrary();
  return 0;
}
