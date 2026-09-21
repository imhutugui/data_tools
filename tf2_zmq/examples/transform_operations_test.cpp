/**
 * transform_operations_test.cpp
 *
 * Tests the transform operations: doTransform, convert, toMsg/fromMsg,
 * getTimestamp/getFrameId, Stamped<T>, and WithCovarianceStamped<T>.
 */

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

#include "tf2_zmq/convert.hpp"
#include "tf2_zmq/transform_datatypes.hpp"
#include "tf2_zmq/time.hpp"

#include "geometry_msgs/msg/TransformStamped.pb.h"
#include "geometry_msgs/msg/Point.pb.h"
#include "geometry_msgs/msg/Pose.pb.h"
#include "geometry_msgs/msg/Quaternion.pb.h"
#include "geometry_msgs/msg/Vector3.pb.h"
#include "geometry_msgs/msg/Twist.pb.h"
#include "builtin_interfaces/msg/Time.pb.h"
#include "builtin_interfaces/msg/Duration.pb.h"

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

  // ============================================================
  // Setup: Create a simple identity transform with translation (1,2,3)
  // and 90-degree rotation around Z-axis.
  // ============================================================
  tf2_zmq::TimePoint t0 = tf2_zmq::TimePointZero;

  geometry_msgs::msg::pb::TransformStamped id_transform;
  id_transform.mutable_header()->mutable_stamp()->set_sec(100);
  id_transform.mutable_header()->mutable_stamp()->set_nanosec(0);
  id_transform.mutable_header()->set_frame_id("frame_a");
  id_transform.set_child_frame_id("frame_b");
  id_transform.mutable_transform()->mutable_translation()->set_x(1.0);
  id_transform.mutable_transform()->mutable_translation()->set_y(2.0);
  id_transform.mutable_transform()->mutable_translation()->set_z(3.0);
  id_transform.mutable_transform()->mutable_rotation()->set_x(0.0);
  id_transform.mutable_transform()->mutable_rotation()->set_y(0.0);
  id_transform.mutable_transform()->mutable_rotation()->set_z(0.0);
  id_transform.mutable_transform()->mutable_rotation()->set_w(1.0);

  // A transform with 90-degree rotation around Z (and some translation)
  geometry_msgs::msg::pb::TransformStamped rot_transform;
  rot_transform.mutable_header()->mutable_stamp()->set_sec(100);
  rot_transform.mutable_header()->mutable_stamp()->set_nanosec(0);
  rot_transform.mutable_header()->set_frame_id("frame_a");
  rot_transform.set_child_frame_id("frame_b");
  rot_transform.mutable_transform()->mutable_translation()->set_x(0.0);
  rot_transform.mutable_transform()->mutable_translation()->set_y(0.0);
  rot_transform.mutable_transform()->mutable_translation()->set_z(0.0);
  // 90 degrees around Z: q = (0, 0, sin(45°), cos(45°))
  const double s45 = std::sqrt(2.0) / 2.0;
  rot_transform.mutable_transform()->mutable_rotation()->set_x(0.0);
  rot_transform.mutable_transform()->mutable_rotation()->set_y(0.0);
  rot_transform.mutable_transform()->mutable_rotation()->set_z(s45);
  rot_transform.mutable_transform()->mutable_rotation()->set_w(s45);

  // ============================================================
  // Test 1: doTransform - Point
  // ============================================================
  std::cout << "\n========================================" << std::endl;
  std::cout << "Test 1: doTransform - Point" << std::endl;
  std::cout << "========================================" << std::endl;

  geometry_msgs::msg::pb::Point point_in;
  point_in.set_x(10.0);
  point_in.set_y(0.0);
  point_in.set_z(5.0);

  geometry_msgs::msg::pb::Point point_out;

  // Identity transform: point + translation
  tf2_zmq::doTransform(point_in, point_out, id_transform);
  check(std::abs(point_out.x() - 11.0) < 1e-9, "Point: identity x = 10+1 = 11");
  check(std::abs(point_out.y() - 2.0) < 1e-9, "Point: identity y = 0+2 = 2");
  check(std::abs(point_out.z() - 8.0) < 1e-9, "Point: identity z = 5+3 = 8");

  // 90-degree rotation around Z: (10,0,5) -> (0,10,5) + no translation
  tf2_zmq::doTransform(point_in, point_out, rot_transform);
  check(std::abs(point_out.x() - 0.0) < 1e-9, "Point: rot90 x = 0");
  check(std::abs(point_out.y() - 10.0) < 1e-9, "Point: rot90 y = 10");
  check(std::abs(point_out.z() - 5.0) < 1e-9, "Point: rot90 z = 5");

  // ============================================================
  // Test 2: doTransform - Vector3 (no translation applied)
  // ============================================================
  std::cout << "\n========================================" << std::endl;
  std::cout << "Test 2: doTransform - Vector3 (no translation)" << std::endl;
  std::cout << "========================================" << std::endl;

  geometry_msgs::msg::pb::Vector3 vec_in;
  vec_in.set_x(10.0);
  vec_in.set_y(0.0);
  vec_in.set_z(5.0);

  geometry_msgs::msg::pb::Vector3 vec_out;

  // Identity: vector unchanged (no translation added)
  tf2_zmq::doTransform(vec_in, vec_out, id_transform);
  check(std::abs(vec_out.x() - 10.0) < 1e-9, "Vector3: identity x = 10");
  check(std::abs(vec_out.y() - 0.0) < 1e-9, "Vector3: identity y = 0");
  check(std::abs(vec_out.z() - 5.0) < 1e-9, "Vector3: identity z = 5");

  // 90-degree Z rotation: (10,0,5) -> (0,10,5)
  tf2_zmq::doTransform(vec_in, vec_out, rot_transform);
  check(std::abs(vec_out.x() - 0.0) < 1e-9, "Vector3: rot90 x = 0");
  check(std::abs(vec_out.y() - 10.0) < 1e-9, "Vector3: rot90 y = 10");
  check(std::abs(vec_out.z() - 5.0) < 1e-9, "Vector3: rot90 z = 5");

  // ============================================================
  // Test 3: doTransform - Quaternion
  // ============================================================
  std::cout << "\n========================================" << std::endl;
  std::cout << "Test 3: doTransform - Quaternion" << std::endl;
  std::cout << "========================================" << std::endl;

  geometry_msgs::msg::pb::Quaternion quat_in;
  quat_in.set_x(0.0);
  quat_in.set_y(0.0);
  quat_in.set_z(0.0);
  quat_in.set_w(1.0);

  geometry_msgs::msg::pb::Quaternion quat_out;

  // Identity: quaternion unchanged
  tf2_zmq::doTransform(quat_in, quat_out, id_transform);
  check(std::abs(quat_out.w() - 1.0) < 1e-9, "Quaternion: identity w = 1");

  // 90-degree Z rotation applied to identity
  tf2_zmq::doTransform(quat_in, quat_out, rot_transform);
  check(std::abs(quat_out.x() - 0.0) < 1e-9, "Quaternion: rot90 x = 0");
  check(std::abs(quat_out.y() - 0.0) < 1e-9, "Quaternion: rot90 y = 0");
  check(std::abs(quat_out.z() - s45) < 1e-9, "Quaternion: rot90 z = sin45");
  check(std::abs(quat_out.w() - s45) < 1e-9, "Quaternion: rot90 w = cos45");

  // ============================================================
  // Test 4: doTransform - Pose
  // ============================================================
  std::cout << "\n========================================" << std::endl;
  std::cout << "Test 4: doTransform - Pose" << std::endl;
  std::cout << "========================================" << std::endl;

  geometry_msgs::msg::pb::Pose pose_in;
  pose_in.mutable_position()->set_x(10.0);
  pose_in.mutable_position()->set_y(0.0);
  pose_in.mutable_position()->set_z(5.0);
  pose_in.mutable_orientation()->set_x(0.0);
  pose_in.mutable_orientation()->set_y(0.0);
  pose_in.mutable_orientation()->set_z(0.0);
  pose_in.mutable_orientation()->set_w(1.0);

  geometry_msgs::msg::pb::Pose pose_out;

  tf2_zmq::doTransform(pose_in, pose_out, id_transform);
  check(std::abs(pose_out.position().x() - 11.0) < 1e-9, "Pose: identity pos x = 11");
  check(std::abs(pose_out.orientation().w() - 1.0) < 1e-9, "Pose: identity orient w = 1");

  tf2_zmq::doTransform(pose_in, pose_out, rot_transform);
  check(std::abs(pose_out.position().x() - 0.0) < 1e-9, "Pose: rot90 pos x = 0");
  check(std::abs(pose_out.position().y() - 10.0) < 1e-9, "Pose: rot90 pos y = 10");

  // ============================================================
  // Test 5: doTransform - Twist
  // ============================================================
  std::cout << "\n========================================" << std::endl;
  std::cout << "Test 5: doTransform - Twist" << std::endl;
  std::cout << "========================================" << std::endl;

  geometry_msgs::msg::pb::Twist twist_in;
  twist_in.mutable_linear()->set_x(1.0);
  twist_in.mutable_linear()->set_y(0.0);
  twist_in.mutable_linear()->set_z(0.0);
  twist_in.mutable_angular()->set_x(0.0);
  twist_in.mutable_angular()->set_y(0.0);
  twist_in.mutable_angular()->set_z(1.0);

  geometry_msgs::msg::pb::Twist twist_out;

  tf2_zmq::doTransform(twist_in, twist_out, id_transform);
  check(std::abs(twist_out.linear().x() - 1.0) < 1e-9, "Twist: identity linear x = 1");

  tf2_zmq::doTransform(twist_in, twist_out, rot_transform);
  check(std::abs(twist_out.linear().x() - 0.0) < 1e-9, "Twist: rot90 linear x = 0");
  check(std::abs(twist_out.linear().y() - 1.0) < 1e-9, "Twist: rot90 linear y = 1");
  check(std::abs(twist_out.angular().x() - 0.0) < 1e-9, "Twist: rot90 angular x = 0");
  check(std::abs(twist_out.angular().z() - 1.0) < 1e-9, "Twist: rot90 angular z = 1");

  // ============================================================
  // Test 6: Stamped<T> datatype
  // ============================================================
  std::cout << "\n========================================" << std::endl;
  std::cout << "Test 6: Stamped<T>" << std::endl;
  std::cout << "========================================" << std::endl;

  tf2_zmq::Stamped<geometry_msgs::msg::pb::Point> stamped_point;
  stamped_point.data_.set_x(5.0);
  stamped_point.data_.set_y(10.0);
  stamped_point.data_.set_z(15.0);
  stamped_point.stamp_ = tf2_zmq::timeFromSec(42.5);
  stamped_point.frame_id_ = "base_link";

  check(std::abs(stamped_point.data_.x() - 5.0) < 1e-9, "Stamped<Point>::data_.x = 5");
  check(std::abs(stamped_point.data_.y() - 10.0) < 1e-9, "Stamped<Point>::data_.y = 10");
  check(std::abs(stamped_point.data_.z() - 15.0) < 1e-9, "Stamped<Point>::data_.z = 15");
  check(stamped_point.frame_id_ == "base_link", "Stamped<Point>::frame_id = base_link");
  check(std::abs(tf2_zmq::timeToSec(stamped_point.stamp_) - 42.5) < 1e-9,
        "Stamped<Point>::stamp_ = 42.5s");

  // ============================================================
  // Test 7: getTimestamp / getFrameId for Stamped<T>
  // ============================================================
  std::cout << "\n========================================" << std::endl;
  std::cout << "Test 7: getTimestamp/getFrameId" << std::endl;
  std::cout << "========================================" << std::endl;

  auto ts = tf2_zmq::getTimestamp(stamped_point);
  auto fid = tf2_zmq::getFrameId(stamped_point);
  check(std::abs(tf2_zmq::timeToSec(ts) - 42.5) < 1e-9,
        "getTimestamp(Stamped<Point>) = 42.5");
  check(fid == "base_link", "getFrameId(Stamped<Point>) = base_link");

  // ============================================================
  // Test 8: toMsg / fromMsg (TimePoint <-> pb::Time)
  // ============================================================
  std::cout << "\n========================================" << std::endl;
  std::cout << "Test 8: toMsg/fromMsg Time" << std::endl;
  std::cout << "========================================" << std::endl;

  tf2_zmq::TimePoint original_time = tf2_zmq::timeFromSec(123.456);
  auto pb_time = tf2_zmq::toMsg(original_time);
  tf2_zmq::TimePoint roundtrip_time = tf2_zmq::fromMsg(pb_time);

  check(pb_time.sec() == 123, "toMsg Time: sec = 123");
  check(pb_time.nanosec() == 456000000u, "toMsg Time: nanosec = 456000000");
  check(std::abs(tf2_zmq::timeToSec(roundtrip_time) - 123.456) < 1e-9,
        "fromMsg roundtrip preserves time");

  // ============================================================
  // Test 9: toMsg / fromMsg (Duration)
  // ============================================================
  std::cout << "\n========================================" << std::endl;
  std::cout << "Test 9: toMsg/fromMsg Duration" << std::endl;
  std::cout << "========================================" << std::endl;

  tf2_zmq::Duration original_dur = tf2_zmq::durationFromSec(5.5);
  auto pb_dur = tf2_zmq::toMsg(original_dur);
  tf2_zmq::Duration roundtrip_dur = tf2_zmq::fromMsg(pb_dur);

  check(pb_dur.sec() == 5, "toMsg Duration: sec = 5");
  check(pb_dur.nanosec() == 500000000u, "toMsg Duration: nanosec = 500000000");
  check(std::abs(tf2_zmq::durationToSec(roundtrip_dur) - 5.5) < 1e-9,
        "fromMsg Duration roundtrip");

  // ============================================================
  // Test 10: convert (identity copy)
  // ============================================================
  std::cout << "\n========================================" << std::endl;
  std::cout << "Test 10: convert (identity copy)" << std::endl;
  std::cout << "========================================" << std::endl;

  geometry_msgs::msg::pb::Point p1;
  p1.set_x(1.0);
  p1.set_y(2.0);
  p1.set_z(3.0);

  geometry_msgs::msg::pb::Point p2;
  tf2_zmq::convert(p1, p2);
  check(std::abs(p2.x() - 1.0) < 1e-9, "convert<Point,Point>: x = 1");

  // ============================================================
  // Test 11: Covariance helpers
  // ============================================================
  std::cout << "\n========================================" << std::endl;
  std::cout << "Test 11: Covariance helpers" << std::endl;
  std::cout << "========================================" << std::endl;

  std::array<double, 36> row_major = {};
  for (int i = 0; i < 36; i++) row_major[i] = static_cast<double>(i);

  auto nested = tf2_zmq::covarianceRowMajorToNested(row_major);
  check(std::abs(nested[0][0] - 0.0) < 1e-9, "covarianceRowMajorToNested[0][0] = 0");
  check(std::abs(nested[1][1] - 7.0) < 1e-9, "covarianceRowMajorToNested[1][1] = 7");
  check(std::abs(nested[5][5] - 35.0) < 1e-9, "covarianceRowMajorToNested[5][5] = 35");

  auto roundtrip_rm = tf2_zmq::covarianceNestedToRowMajor(nested);
  check(roundtrip_rm[0] == 0.0 && roundtrip_rm[35] == 35.0,
        "covarianceNestedToRowMajor preserves values");

  std::cout << "\n==========================================" << std::endl;
  std::cout << "Results: " << passed << " passed, " << failed << " failed" << std::endl;
  std::cout << "==========================================" << std::endl;

  google::protobuf::ShutdownProtobufLibrary();
  return failed > 0 ? 1 : 0;
}
