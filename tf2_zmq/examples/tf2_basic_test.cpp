/**
 * tf2_basic_test.cpp
 *
 * Tests the core tf2_zmq functionality without ZMQ:
 * - Setting transforms
 * - Looking up transforms
 * - Frame graph operations
 */

#include <cstdlib>
#include <iostream>
#include <string>

#include "tf2_zmq/buffer_core.hpp"

#include "geometry_msgs/msg/TransformStamped.pb.h"

int main()
{
  GOOGLE_PROTOBUF_VERIFY_VERSION;

  tf2_zmq::BufferCore buffer;
  int passed = 0;
  int failed = 0;

  auto check = [&](bool condition, const std::string & name) {
    if (condition) {
      std::cout << "  PASS: " << name << std::endl;
      passed++;
    } else {
      std::cout << "  FAIL: " << name << std::endl;
      failed++;
    }
  };

  // Test 1: Set a transform
  std::cout << "\nTest 1: Set a simple transform" << std::endl;
  {
    geometry_msgs::msg::pb::TransformStamped ts;
    ts.mutable_header()->mutable_stamp()->set_sec(100);
    ts.mutable_header()->mutable_stamp()->set_nanosec(0);
    ts.mutable_header()->set_frame_id("world");
    ts.set_child_frame_id("base_link");
    ts.mutable_transform()->mutable_translation()->set_x(1.0);
    ts.mutable_transform()->mutable_translation()->set_y(2.0);
    ts.mutable_transform()->mutable_translation()->set_z(3.0);
    ts.mutable_transform()->mutable_rotation()->set_x(0.0);
    ts.mutable_transform()->mutable_rotation()->set_y(0.0);
    ts.mutable_transform()->mutable_rotation()->set_z(0.0);
    ts.mutable_transform()->mutable_rotation()->set_w(1.0);

    bool result = buffer.setTransform(ts, "test_authority");
    check(result, "setTransform should succeed");
  }

  // Test 2: Lookup the transform we just set
  // Note: lookupTransform returns the transform FROM source TO target.
  // Since base_link is at (1,2,3) in world frame, the origin of world
  // is at (-1,-2,-3) in base_link frame.
  std::cout << "\nTest 2: Lookup transform" << std::endl;
  {
    try {
      auto result = buffer.lookupTransform(
        "base_link", "world", tf2_zmq::TimePointZero);
      check(result.transform().translation().x() == -1.0, "Translation x should be -1.0");
      check(result.transform().translation().y() == -2.0, "Translation y should be -2.0");
      check(result.transform().translation().z() == -3.0, "Translation z should be -3.0");
      check(result.transform().rotation().w() == 1.0, "Rotation w should be 1.0");
      check(result.header().frame_id() == "base_link", "header.frame_id should be target_frame");
      check(result.child_frame_id() == "world", "child_frame_id should be source_frame");
    } catch (const tf2_zmq::TransformException & ex) {
      check(false, std::string("lookupTransform threw: ") + ex.what());
    }
  }

  // Test 3: canTransform
  std::cout << "\nTest 3: canTransform" << std::endl;
  {
    bool can = buffer.canTransform("base_link", "world", tf2_zmq::TimePointZero);
    check(can, "canTransform should return true");

    bool cannot = buffer.canTransform("base_link", "nonexistent", tf2_zmq::TimePointZero);
    check(!cannot, "canTransform for nonexistent frame should return false");
  }

  // Test 4: Multiple frame chain (world -> base_link -> laser)
  std::cout << "\nTest 4: Frame chain" << std::endl;
  {
    geometry_msgs::msg::pb::TransformStamped ts;
    ts.mutable_header()->mutable_stamp()->set_sec(100);
    ts.mutable_header()->mutable_stamp()->set_nanosec(0);
    ts.mutable_header()->set_frame_id("base_link");
    ts.set_child_frame_id("laser");
    ts.mutable_transform()->mutable_translation()->set_x(0.5);
    ts.mutable_transform()->mutable_translation()->set_y(0.0);
    ts.mutable_transform()->mutable_translation()->set_z(0.2);
    ts.mutable_transform()->mutable_rotation()->set_x(0.0);
    ts.mutable_transform()->mutable_rotation()->set_y(0.0);
    ts.mutable_transform()->mutable_rotation()->set_z(0.0);
    ts.mutable_transform()->mutable_rotation()->set_w(1.0);

    bool result = buffer.setTransform(ts, "test_authority");
    check(result, "setTransform for laser frame");

    // lookupTransform("laser", "world") = FROM world TO laser
    // world origin (0,0,0) in laser frame:
    // laser is at (0.5,0,0.2) in base_link, base_link is at (1,2,3) in world
    // world origin = -(1,2,3) in base_link, then -(0.5,0,0.2) in laser = (-1.5, -2, -3.2)
    auto transform = buffer.lookupTransform("laser", "world", tf2_zmq::TimePointZero);
    check(
      std::abs(transform.transform().translation().x() - (-1.5)) < 1e-6,
      "world -> laser x should be -(1.0 + 0.5) = -1.5");
    check(
      std::abs(transform.transform().translation().z() - (-3.2)) < 1e-6,
      "world -> laser z should be -(3.0 + 0.2) = -3.2");
  }

  // Test 5: Self transform
  std::cout << "\nTest 5: Self transform" << std::endl;
  {
    try {
      auto result = buffer.lookupTransform("base_link", "base_link", tf2_zmq::TimePointZero);
      check(result.transform().translation().x() == 0.0, "Self transform x should be 0");
      check(result.transform().translation().y() == 0.0, "Self transform y should be 0");
      check(result.transform().translation().z() == 0.0, "Self transform z should be 0");
    } catch (const tf2_zmq::TransformException & ex) {
      check(false, std::string("Self transform threw: ") + ex.what());
    }
  }

  // Test 6: Static transform
  std::cout << "\nTest 6: Static transform" << std::endl;
  {
    geometry_msgs::msg::pb::TransformStamped ts;
    ts.mutable_header()->mutable_stamp()->set_sec(50);
    ts.mutable_header()->mutable_stamp()->set_nanosec(0);
    ts.mutable_header()->set_frame_id("world");
    ts.set_child_frame_id("static_frame");
    ts.mutable_transform()->mutable_translation()->set_x(10.0);
    ts.mutable_transform()->mutable_translation()->set_y(0.0);
    ts.mutable_transform()->mutable_translation()->set_z(0.0);
    ts.mutable_transform()->mutable_rotation()->set_x(0.0);
    ts.mutable_transform()->mutable_rotation()->set_y(0.0);
    ts.mutable_transform()->mutable_rotation()->set_z(0.0);
    ts.mutable_transform()->mutable_rotation()->set_w(1.0);

    bool result = buffer.setTransform(ts, "test_authority", true);
    check(result, "setTransform for static frame");

    // Static transform should be available at any time
    // lookup returns FROM world TO static_frame = inverse = (-10, 0, 0)
    auto transform_at_0 = buffer.lookupTransform("static_frame", "world", tf2_zmq::timeFromSec(0));
    auto transform_at_200 = buffer.lookupTransform("static_frame", "world", tf2_zmq::timeFromSec(200));
    check(
      std::abs(transform_at_0.transform().translation().x() - (-10.0)) < 1e-6,
      "Static transform at time 0 should work, got " + std::to_string(transform_at_0.transform().translation().x()));
    check(
      std::abs(transform_at_200.transform().translation().x() - (-10.0)) < 1e-6,
      "Static transform at time 200 should work, got " + std::to_string(transform_at_200.transform().translation().x()));
  }

  // Test 7: getAllFrameNames
  std::cout << "\nTest 7: getAllFrameNames" << std::endl;
  {
    auto frame_names = buffer.getAllFrameNames();
    check(
      frame_names.size() >= 3,
      "Should have at least 3 frame names, got " + std::to_string(frame_names.size()));
    bool has_base_link = false;
    bool has_laser = false;
    for (const auto & name : frame_names) {
      if (name == "base_link") has_base_link = true;
      if (name == "laser") has_laser = true;
    }
    check(has_base_link, "Should contain base_link");
    check(has_laser, "Should contain laser");
  }

  // Test 8: allFramesAsString
  std::cout << "\nTest 8: allFramesAsString" << std::endl;
  {
    std::string frames = buffer.allFramesAsString();
    std::cout << "  Frame tree:\n" << frames;
    check(!frames.empty(), "Frame string should not be empty");
  }

  std::cout << "\n==========================================" << std::endl;
  std::cout << "Results: " << passed << " passed, " << failed << " failed" << std::endl;
  std::cout << "==========================================" << std::endl;

  google::protobuf::ShutdownProtobufLibrary();
  return failed > 0 ? 1 : 0;
}
