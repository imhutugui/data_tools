/**
 * zmq_integration_test.cpp
 *
 * End-to-end integration test for ZMQ-based transform communication.
 *
 * Tests:
 *   1. Dynamic transform: TransformBroadcaster sends, Buffer (with TransformListener)
 *      receives and stores the transform, lookupTransform succeeds.
 *   2. Static transform: StaticTransformBroadcaster sends, Buffer receives and stores
 *      as static, lookupTransform works at any time.
 *   3. Multiple transforms: Multiple frame chains can be sent and looked up.
 *   4. Transform updates: Previously sent transforms can be updated.
 *
 * Approach: Uses threads to run broadcaster and listener in the same process.
 * Handles ZMQ "slow joiner" problem with retry loops and delays.
 */

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

#include "tf2_zmq/buffer.hpp"
#include "tf2_zmq/static_transform_broadcaster.hpp"
#include "tf2_zmq/transform_broadcaster.hpp"

#include "geometry_msgs/msg/TransformStamped.pb.h"

// Test endpoints - use unique ports per run to avoid conflicts
static const char * DYNAMIC_ENDPOINT = "tcp://127.0.0.1:15556";
static const char * STATIC_ENDPOINT = "tcp://127.0.0.1:15557";

// Forward declare
static geometry_msgs::msg::pb::TransformStamped makeTransform(
  const std::string & parent, const std::string & child,
  double tx, double ty, double tz,
  double rx, double ry, double rz, double rw,
  int64_t sec = 100, uint32_t nsec = 0);

int main()
{
  GOOGLE_PROTOBUF_VERIFY_VERSION;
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

  std::cout << "\n============================================" << std::endl;
  std::cout << "ZMQ Integration Test Suite" << std::endl;
  std::cout << "============================================" << std::endl;
  std::cout << "Dynamic endpoint: " << DYNAMIC_ENDPOINT << std::endl;
  std::cout << "Static endpoint:  " << STATIC_ENDPOINT << std::endl;

  // ============================================================
  // Start a persistent broadcaster FIRST (to avoid slow joiner problem)
  // Then start the listener. The broadcaster sends continuously.
  // ============================================================

  // Broadcaster starts first and publishes periodically
  std::thread broadcaster_thread([&]() {
    tf2_zmq::TransformBroadcaster broadcaster(DYNAMIC_ENDPOINT);

    // Send in a loop to ensure late-joining subscribers get data
    for (int i = 0; i < 10; ++i) {
      // Send a transform: odom -> base_link (translation 1, 2, 3)
      auto ts = makeTransform("odom", "base_link", 1.0, 2.0, 3.0,
                              0.0, 0.0, 0.0, 1.0);
      broadcaster.sendTransform(ts);

      // Send another transform: base_link -> laser (translation 0.3, 0, 0.1)
      ts = makeTransform("base_link", "laser", 0.3, 0.0, 0.1,
                         0.0, 0.0, 0.0, 1.0);
      broadcaster.sendTransform(ts);

      // Send a third transform: map -> odom (translation 10, 0, 0)
      ts = makeTransform("map", "odom", 10.0, 0.0, 0.0,
                         0.0, 0.0, 0.0, 1.0);
      broadcaster.sendTransform(ts);

      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    std::cout << "  [broadcaster] Finished publishing" << std::endl;
  });

  // Give the broadcaster time to bind before starting the listener
  std::this_thread::sleep_for(std::chrono::milliseconds(200));

  // Now start the buffer (with listener) while broadcaster is active
  tf2_zmq::Buffer buffer(
    tf2_zmq::durationFromSec(10.0),
    DYNAMIC_ENDPOINT,
    STATIC_ENDPOINT,
    true);  // spin_thread = true

  // Wait for the listener thread to connect and start receiving
  std::this_thread::sleep_for(std::chrono::milliseconds(300));

  // ============================================================
  // Phase 1: Dynamic transform integration test
  // ============================================================
  std::cout << "\n--------------------------------------------" << std::endl;
  std::cout << "Phase 1: Dynamic Transform via ZMQ" << std::endl;
  std::cout << "--------------------------------------------" << std::endl;

  std::cout << "  [listener] Looking up transforms..." << std::endl;

  // Test 1a: Simple lookup (odom -> base_link)
  std::cout << "\n  --- Test 1a: Direct transform lookup ---" << std::endl;
  {
    bool found = false;
    for (int retry = 0; retry < 50 && !found; ++retry) {
      try {
        auto t = buffer.lookupTransform("base_link", "odom", tf2_zmq::TimePointZero);
        // lookup returns FROM source (odom) TO target (base_link)
        // base_link at (1,2,3) in odom => odom origin at (-1,-2,-3) in base_link
        check(
          std::abs(t.transform().translation().x() - (-1.0)) < 1e-6 &&
          std::abs(t.transform().translation().y() - (-2.0)) < 1e-6 &&
          std::abs(t.transform().translation().z() - (-3.0)) < 1e-6,
          "Dynamic: odom->base_link translation (-1,-2,-3)");
        check(t.header().frame_id() == "base_link",
              "Dynamic: header.frame_id = base_link (target)");
        check(t.child_frame_id() == "odom",
              "Dynamic: child_frame_id = odom (source)");
        found = true;
      } catch (const tf2_zmq::TransformException &) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
    if (!found) {
      check(false, "Dynamic: odom->base_link lookup (timed out)");
    }
  }

  // Test 1b: Chained lookup (map -> laser via odom and base_link)
  std::cout << "\n  --- Test 1b: Chained transform lookup ---" << std::endl;
  {
    bool found = false;
    for (int retry = 0; retry < 30 && !found; ++retry) {
      try {
        auto t = buffer.lookupTransform("laser", "map", tf2_zmq::TimePointZero);
        // map -> odom (10,0,0), odom -> base_link (1,2,3), base_link -> laser (0.3,0,0.1)
        // In laser frame, map origin = -(10+1+0.3, 0+2+0, 0+3+0.1) = (-11.3, -2, -3.1)
        check(
          std::abs(t.transform().translation().x() - (-11.3)) < 1e-6 &&
          std::abs(t.transform().translation().y() - (-2.0)) < 1e-6 &&
          std::abs(t.transform().translation().z() - (-3.1)) < 1e-6,
          "Dynamic: map->laser chained translation, got z=" +
            std::to_string(t.transform().translation().z()));
        found = true;
      } catch (const tf2_zmq::TransformException &) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
    if (!found) {
      check(false, "Dynamic: map->laser chained lookup (timed out)");
    }
  }

  // Test 1c: canTransform
  std::cout << "\n  --- Test 1c: canTransform ---" << std::endl;
  {
    bool can = buffer.canTransform("laser", "map", tf2_zmq::TimePointZero);
    check(can, "Dynamic: canTransform laser -> map");

    bool cannot = buffer.canTransform("laser", "nonexistent", tf2_zmq::TimePointZero);
    check(!cannot, "Dynamic: canTransform laser -> nonexistent = false");
  }

  // ============================================================
  // Phase 2: Static transform integration test
  // ============================================================
  std::cout << "\n--------------------------------------------" << std::endl;
  std::cout << "Phase 2: Static Transform via ZMQ" << std::endl;
  std::cout << "--------------------------------------------" << std::endl;

  // Start a static broadcaster in a separate thread
  std::thread static_broadcaster_thread([&]() {
    tf2_zmq::StaticTransformBroadcaster static_broadcaster(STATIC_ENDPOINT);

    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // Send static transform: map -> odom (stays fixed)
    auto ts = makeTransform("map", "odom", 10.0, 0.0, 0.0,
                            0.0, 0.0, 0.0, 1.0);
    static_broadcaster.sendTransform(ts);

    // Send static transform: base_footprint -> camera (stays fixed)
    ts = makeTransform("base_footprint", "camera", 0.0, 0.0, 0.5,
                       0.0, 0.0, 0.0, 1.0);
    static_broadcaster.sendTransform(ts);

    std::cout << "  [static_broadcaster] Published 2 static transforms" << std::endl;
  });

  static_broadcaster_thread.join();

  // Test 2a: Static transform lookup at various times
  std::cout << "\n  --- Test 2a: Static transform at various times ---" << std::endl;
  {
    // Wait for the static data to arrive (the Buffer is already listening)
    bool found = false;
    for (int retry = 0; retry < 30 && !found; ++retry) {
      try {
        auto t = buffer.lookupTransform("odom", "map", tf2_zmq::TimePointZero);
        check(
          std::abs(t.transform().translation().x() - (-10.0)) < 1e-6,
          "Static: map->odom at TimePointZero, x = " +
            std::to_string(t.transform().translation().x()));
        found = true;
      } catch (const tf2_zmq::TransformException &) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
    if (!found) {
      check(false, "Static: map->odom at TimePointZero (timed out)");
    }
  }

  // Static transforms should be available at any time
  {
    try {
      auto t = buffer.lookupTransform("odom", "map", tf2_zmq::timeFromSec(999));
      check(
        std::abs(t.transform().translation().x() - (-10.0)) < 1e-6,
        "Static: map->odom at time=999, x = " +
          std::to_string(t.transform().translation().x()));
    } catch (const tf2_zmq::TransformException & ex) {
      check(false, std::string("Static: map->odom at time=999 threw: ") + ex.what());
    }
  }

  // ============================================================
  // Phase 3: Dynamic + Static combined chain
  // ============================================================
  std::cout << "\n--------------------------------------------" << std::endl;
  std::cout << "Phase 3: Dynamic + Static combined chain" << std::endl;
  std::cout << "--------------------------------------------" << std::endl;

  // We have:
  //   DYNAMIC: odom -> base_link -> laser
  //   STATIC:  map -> odom
  //   STATIC:  base_footprint -> camera
  // But these don't form a single connected tree.

  // Test: camera -> base_footprint (direct static chain)
  // Retry to allow ZMQ delivery of the static transform
  {
    bool can = false;
    for (int retry = 0; retry < 30 && !can; ++retry) {
      can = buffer.canTransform("camera", "base_footprint", tf2_zmq::TimePointZero);
      if (!can) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
    check(can, "Combined: canTransform camera -> base_footprint via static only");

    // camera -> map: camera from base_footprint, but map and base_footprint are
    // different trees (no connection between odom and base_footprint).
    bool can2 = buffer.canTransform("camera", "map", tf2_zmq::TimePointZero);
    check(!can2, "Combined: camera -> map should fail (two unconnected static trees)");
  }

  // ============================================================
  // Phase 4: Update dynamic transform via ZMQ
  // ============================================================
  // Note: Phase 1's broadcaster has already finished its bounded loop.
  // We use a separate port for the update to avoid TCP TIME_WAIT issues
  // that occur when trying to rebind a recently-closed port.
  // A second TransformListener subscribes to the update endpoint.
  std::cout << "\n--------------------------------------------" << std::endl;
  std::cout << "Phase 4: Update dynamic transform via ZMQ" << std::endl;
  std::cout << "--------------------------------------------" << std::endl;

  // Wait for the original broadcaster to finish (bounded loop)
  broadcaster_thread.join();
  std::cout << "  [info] Original broadcaster finished" << std::endl;

  // Use a separate port to avoid TCP TIME_WAIT from port reuse
  static const char * UPDATE_ENDPOINT = "tcp://127.0.0.1:15558";

  {
    // Create a second TransformListener that also writes into the same Buffer
    tf2_zmq::TransformListener update_listener(
      buffer,               // Buffer IS-A BufferCore
      UPDATE_ENDPOINT,       // dynamic endpoint for updates
      STATIC_ENDPOINT,       // static endpoint (keeps existing static subscription)
      true);                 // spin_thread

    // Give the listener time to connect (handles slow joiner)
    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    // Create updater broadcaster on the separate port
    tf2_zmq::TransformBroadcaster updater(UPDATE_ENDPOINT);

    // Send in a loop so the subscriber has multiple chances to receive
    for (int i = 0; i < 5; ++i) {
      auto ts = makeTransform("odom", "base_link", 100.0, 200.0, 300.0,
                              0.0, 0.0, 0.0, 1.0);
      updater.sendTransform(ts);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    std::cout << "  [updater] Published updated odom->base_link on separate port" << std::endl;

    // Verify the update was received
    bool found = false;
    for (int retry = 0; retry < 50 && !found; ++retry) {
      try {
        auto t = buffer.lookupTransform("base_link", "odom", tf2_zmq::TimePointZero);
        check(
          std::abs(t.transform().translation().x() - (-100.0)) < 1e-6 &&
          std::abs(t.transform().translation().y() - (-200.0)) < 1e-6,
          "Updated: odom->base_link translation = (-100, -200), got (" +
            std::to_string(t.transform().translation().x()) + ", " +
            std::to_string(t.transform().translation().y()) + ")");
        found = true;
      } catch (const tf2_zmq::TransformException &) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
    if (!found) {
      check(false, "Updated: odom->base_link lookup (timed out)");
    }
  }
  // update_listener destroyed here → its thread joins automatically
  // updater destroyed here → its ZMQ socket is closed (no rebind needed)

  // ============================================================
  // Summary
  // ============================================================
  std::cout << "\n==========================================" << std::endl;
  std::cout << "ZMQ Integration Test Results: "
            << passed << " passed, " << failed << " failed" << std::endl;
  std::cout << "==========================================" << std::endl;

  google::protobuf::ShutdownProtobufLibrary();
  return failed > 0 ? 1 : 0;
}

// Helper to create a TransformStamped with the given parameters
static geometry_msgs::msg::pb::TransformStamped makeTransform(
  const std::string & parent, const std::string & child,
  double tx, double ty, double tz,
  double rx, double ry, double rz, double rw,
  int64_t sec, uint32_t nsec)
{
  geometry_msgs::msg::pb::TransformStamped ts;
  ts.mutable_header()->mutable_stamp()->set_sec(static_cast<int32_t>(sec));
  ts.mutable_header()->mutable_stamp()->set_nanosec(nsec);
  ts.mutable_header()->set_frame_id(parent);
  ts.set_child_frame_id(child);
  ts.mutable_transform()->mutable_translation()->set_x(tx);
  ts.mutable_transform()->mutable_translation()->set_y(ty);
  ts.mutable_transform()->mutable_translation()->set_z(tz);
  ts.mutable_transform()->mutable_rotation()->set_x(rx);
  ts.mutable_transform()->mutable_rotation()->set_y(ry);
  ts.mutable_transform()->mutable_rotation()->set_z(rz);
  ts.mutable_transform()->mutable_rotation()->set_w(rw);
  return ts;
}
