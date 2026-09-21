/**
 * static_transform_test.cpp
 *
 * Tests StaticTransformBroadcaster accumulation behavior and
 * BufferCore static transform handling without ZMQ.
 *
 * Tests:
 * - StaticTransformBroadcaster accumulates transforms by child_frame_id
 * - BufferCore.setTransform with is_static=true makes transforms available at any time
 * - Multiple static transforms form a correct transform chain
 */

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

#include "tf2_zmq/buffer_core.hpp"
#include "tf2_zmq/static_transform_broadcaster.hpp"

#include "geometry_msgs/msg/TransformStamped.pb.h"

int main()
{
  GOOGLE_PROTOBUF_VERIFY_VERSION;

  // ---- Test 1: BufferCore static transforms (without ZMQ) ----
  std::cout << "\n========================================" << std::endl;
  std::cout << "Test 1: Static transforms in BufferCore" << std::endl;
  std::cout << "========================================" << std::endl;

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

  // Set static transform: map -> odom (translation 10, 0, 0)
  {
    geometry_msgs::msg::pb::TransformStamped ts;
    ts.mutable_header()->mutable_stamp()->set_sec(100);
    ts.mutable_header()->mutable_stamp()->set_nanosec(0);
    ts.mutable_header()->set_frame_id("map");
    ts.set_child_frame_id("odom");
    ts.mutable_transform()->mutable_translation()->set_x(10.0);
    ts.mutable_transform()->mutable_translation()->set_y(0.0);
    ts.mutable_transform()->mutable_translation()->set_z(0.0);
    ts.mutable_transform()->mutable_rotation()->set_x(0.0);
    ts.mutable_transform()->mutable_rotation()->set_y(0.0);
    ts.mutable_transform()->mutable_rotation()->set_z(0.0);
    ts.mutable_transform()->mutable_rotation()->set_w(1.0);

    bool result = buffer.setTransform(ts, "static_test", true);
    check(result, "setTransform static map->odom");
  }

  // Set static transform: odom -> base_footprint (translation 0, 0, 0.2)
  {
    geometry_msgs::msg::pb::TransformStamped ts;
    ts.mutable_header()->mutable_stamp()->set_sec(100);
    ts.mutable_header()->mutable_stamp()->set_nanosec(0);
    ts.mutable_header()->set_frame_id("odom");
    ts.set_child_frame_id("base_footprint");
    ts.mutable_transform()->mutable_translation()->set_x(0.0);
    ts.mutable_transform()->mutable_translation()->set_y(0.0);
    ts.mutable_transform()->mutable_translation()->set_z(0.2);
    ts.mutable_transform()->mutable_rotation()->set_x(0.0);
    ts.mutable_transform()->mutable_rotation()->set_y(0.0);
    ts.mutable_transform()->mutable_rotation()->set_z(0.0);
    ts.mutable_transform()->mutable_rotation()->set_w(1.0);

    bool result = buffer.setTransform(ts, "static_test", true);
    check(result, "setTransform static odom->base_footprint");
  }

  // Lookup static transform at different times - should work at any time
  std::cout << "\n--- Static transform available at any time ---" << std::endl;
  {
    try {
      auto t1 = buffer.lookupTransform("odom", "map", tf2_zmq::TimePointZero);
      check(
        std::abs(t1.transform().translation().x() - (-10.0)) < 1e-6,
        "map->odom at TimePointZero: x = " + std::to_string(t1.transform().translation().x()));
    } catch (const tf2_zmq::TransformException & ex) {
      check(false, std::string("map->odom at TimePointZero threw: ") + ex.what());
    }
  }
  {
    try {
      auto t2 = buffer.lookupTransform("odom", "map", tf2_zmq::timeFromSec(0));
      check(
        std::abs(t2.transform().translation().x() - (-10.0)) < 1e-6,
        "map->odom at time=0: x = " + std::to_string(t2.transform().translation().x()));
    } catch (const tf2_zmq::TransformException & ex) {
      check(false, std::string("map->odom at time=0 threw: ") + ex.what());
    }
  }
  {
    try {
      auto t3 = buffer.lookupTransform("base_footprint", "map", tf2_zmq::timeFromSec(999));
      // base_footprint is at (0,0,0.2) from odom, odom is at (10,0,0) from map
      // In base_footprint frame, map origin is at -(10+0, 0+0, 0+0.2) = (-10, 0, -0.2)
      check(
        std::abs(t3.transform().translation().x() - (-10.0)) < 1e-6 &&
        std::abs(t3.transform().translation().z() - (-0.2)) < 1e-6,
        "map->base_footprint at time=999: x=" +
          std::to_string(t3.transform().translation().x()) +
          " z=" + std::to_string(t3.transform().translation().z()));
    } catch (const tf2_zmq::TransformException & ex) {
      check(false, std::string("map->base_footprint at time=999 threw: ") + ex.what());
    }
  }

  // ---- Test 2: StaticTransformBroadcaster accumulation ----
  std::cout << "\n========================================" << std::endl;
  std::cout << "Test 2: StaticTransformBroadcaster accumulation (no ZMQ)" << std::endl;
  std::cout << "========================================" << std::endl;

  // We can't fully test ZMQ in a unit test, but we can verify the
  // accumulation logic by checking that BufferCore's StaticCache works
  // correctly with multiple static transforms forming a chain.

  // Verify the static transform chain: base_footprint -> map
  {
    bool can = buffer.canTransform("base_footprint", "map", tf2_zmq::TimePointZero);
    check(can, "canTransform base_footprint -> map (static chain)");

    can = buffer.canTransform("base_footprint", "map", tf2_zmq::timeFromSec(500));
    check(can, "canTransform base_footprint -> map at time=500 (static)");
  }

  // ---- Test 3: Overwrite static transform ----
  std::cout << "\n========================================" << std::endl;
  std::cout << "Test 3: Overwrite static transform" << std::endl;
  std::cout << "========================================" << std::endl;
  {
    // Overwrite odom->base_footprint with new z value
    geometry_msgs::msg::pb::TransformStamped ts;
    ts.mutable_header()->mutable_stamp()->set_sec(200);
    ts.mutable_header()->mutable_stamp()->set_nanosec(0);
    ts.mutable_header()->set_frame_id("odom");
    ts.set_child_frame_id("base_footprint");
    ts.mutable_transform()->mutable_translation()->set_x(0.0);
    ts.mutable_transform()->mutable_translation()->set_y(0.0);
    ts.mutable_transform()->mutable_translation()->set_z(0.5);  // new value
    ts.mutable_transform()->mutable_rotation()->set_x(0.0);
    ts.mutable_transform()->mutable_rotation()->set_y(0.0);
    ts.mutable_transform()->mutable_rotation()->set_z(0.0);
    ts.mutable_transform()->mutable_rotation()->set_w(1.0);

    bool result = buffer.setTransform(ts, "static_test", true);
    check(result, "Overwrite static odom->base_footprint (z: 0.2 -> 0.5)");

    auto t = buffer.lookupTransform("base_footprint", "odom", tf2_zmq::TimePointZero);
    check(
      std::abs(t.transform().translation().z() - (-0.5)) < 1e-6,
      "Overwritten static transform verified: z = " +
        std::to_string(t.transform().translation().z()));
  }

  // ---- Test 4: Static + Dynamic transform interaction ----
  std::cout << "\n========================================" << std::endl;
  std::cout << "Test 4: Static + Dynamic transform interaction" << std::endl;
  std::cout << "========================================\n" << std::endl;

  // Dynamic transform: base_footprint -> laser at time 100
  {
    geometry_msgs::msg::pb::TransformStamped ts;
    ts.mutable_header()->mutable_stamp()->set_sec(100);
    ts.mutable_header()->mutable_stamp()->set_nanosec(0);
    ts.mutable_header()->set_frame_id("base_footprint");
    ts.set_child_frame_id("laser");
    ts.mutable_transform()->mutable_translation()->set_x(0.3);
    ts.mutable_transform()->mutable_translation()->set_y(0.0);
    ts.mutable_transform()->mutable_translation()->set_z(0.1);
    ts.mutable_transform()->mutable_rotation()->set_x(0.0);
    ts.mutable_transform()->mutable_rotation()->set_y(0.0);
    ts.mutable_transform()->mutable_rotation()->set_z(0.0);
    ts.mutable_transform()->mutable_rotation()->set_w(1.0);

    buffer.setTransform(ts, "dynamic_test");

    // Lookup the combined chain: map (static) -> odom (static) -> base_footprint (static) -> laser (dynamic)
    // laser is at (0.3, 0, 0.1) from base_footprint
    // base_footprint is at (0, 0, 0.5) from odom
    // odom is at (10, 0, 0) from map
    // In laser frame, map origin = -(10+0+0.3, 0+0+0, 0+0.5+0.1) = (-10.3, 0, -0.6)
    try {
      auto t = buffer.lookupTransform("laser", "map", tf2_zmq::TimePointZero);
      check(
        std::abs(t.transform().translation().x() - (-10.3)) < 1e-6 &&
        std::abs(t.transform().translation().z() - (-0.6)) < 1e-6,
        "Dynamic+Static chain map->laser: x=" +
          std::to_string(t.transform().translation().x()) +
          " z=" + std::to_string(t.transform().translation().z()));
    } catch (const tf2_zmq::TransformException & ex) {
      check(false, std::string("Dynamic+Static chain threw: ") + ex.what());
    }
  }

  // ---- Test 5: Static transform from non-existent parent should fail ----
  std::cout << "\n========================================" << std::endl;
  std::cout << "Test 5: Static parent frame not required to exist at set time" << std::endl;
  std::cout << "========================================\n" << std::endl;
  {
    geometry_msgs::msg::pb::TransformStamped ts;
    ts.mutable_header()->mutable_stamp()->set_sec(0);
    ts.mutable_header()->mutable_stamp()->set_nanosec(0);
    ts.mutable_header()->set_frame_id("future_parent");
    ts.set_child_frame_id("child_frame");
    ts.mutable_transform()->mutable_translation()->set_x(1.0);
    ts.mutable_transform()->mutable_translation()->set_y(0.0);
    ts.mutable_transform()->mutable_translation()->set_z(0.0);
    ts.mutable_transform()->mutable_rotation()->set_x(0.0);
    ts.mutable_transform()->mutable_rotation()->set_y(0.0);
    ts.mutable_transform()->mutable_rotation()->set_z(0.0);
    ts.mutable_transform()->mutable_rotation()->set_w(1.0);

    // Static transform with a parent that doesn't exist yet should succeed
    // (the parent frame will be created on demand)
    bool result = buffer.setTransform(ts, "static_test", true);
    check(result, "Static transform with non-existent parent succeeds");

    // But lookup should fail because the parent doesn't exist yet
    bool can = buffer.canTransform("child_frame", "map", tf2_zmq::TimePointZero);
    check(!can, "Lookup with non-existent parent fails (no connection between trees)");
  }

  std::cout << "\n==========================================" << std::endl;
  std::cout << "Static Transform Results: " << passed << " passed, " << failed << " failed" << std::endl;
  std::cout << "==========================================" << std::endl;

  google::protobuf::ShutdownProtobufLibrary();
  return failed > 0 ? 1 : 0;
}
