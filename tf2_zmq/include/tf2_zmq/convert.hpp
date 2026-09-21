#ifndef TF2_ZMQ__CONVERT_HPP_
#define TF2_ZMQ__CONVERT_HPP_

#include <array>
#include <string>

#include "LinearMath/Quaternion.hpp"
#include "LinearMath/Vector3.hpp"

#include "exceptions.hpp"
#include "impl/convert.hpp"
#include "time.hpp"
#include "transform_datatypes.hpp"
#include "visibility_control.h"

// Explicit includes for protobuf generated types
#include "builtin_interfaces/msg/Time.pb.h"
#include "builtin_interfaces/msg/Duration.pb.h"
#include "geometry_msgs/msg/TransformStamped.pb.h"
#include "geometry_msgs/msg/Point.pb.h"
#include "geometry_msgs/msg/Point32.pb.h"
#include "geometry_msgs/msg/Pose.pb.h"
#include "geometry_msgs/msg/Quaternion.pb.h"
#include "geometry_msgs/msg/Vector3.pb.h"
#include "geometry_msgs/msg/Twist.pb.h"
#include "geometry_msgs/msg/Transform.pb.h"

namespace tf2_zmq
{

// ============================================================
// doTransform: Apply a transform to arbitrary data types
// Must be specialized per type
// ============================================================

template<class T>
void doTransform(
  const T & data_in, T & data_out,
  const geometry_msgs::msg::pb::TransformStamped & transform);

// --- Vector3 specialization ---
template<>
inline void doTransform(
  const geometry_msgs::msg::pb::Vector3 & data_in,
  geometry_msgs::msg::pb::Vector3 & data_out,
  const geometry_msgs::msg::pb::TransformStamped & transform)
{
  const auto & q = transform.transform().rotation();
  const auto & t = transform.transform().translation();

  Quaternion rot(q.x(), q.y(), q.z(), q.w());
  Vector3 in_v(data_in.x(), data_in.y(), data_in.z());
  Vector3 trans(t.x(), t.y(), t.z());

  // For Vector3, we only rotate (no translation)
  Vector3 out_v = quatRotate(rot, in_v);

  data_out.set_x(out_v.x());
  data_out.set_y(out_v.y());
  data_out.set_z(out_v.z());
}

// --- Point specialization ---
template<>
inline void doTransform(
  const geometry_msgs::msg::pb::Point & data_in,
  geometry_msgs::msg::pb::Point & data_out,
  const geometry_msgs::msg::pb::TransformStamped & transform)
{
  const auto & q = transform.transform().rotation();
  const auto & t = transform.transform().translation();

  Quaternion rot(q.x(), q.y(), q.z(), q.w());
  Vector3 in_v(data_in.x(), data_in.y(), data_in.z());
  Vector3 trans(t.x(), t.y(), t.z());

  // point_out = rotation * point_in + translation
  Vector3 out_v = quatRotate(rot, in_v) + trans;

  data_out.set_x(out_v.x());
  data_out.set_y(out_v.y());
  data_out.set_z(out_v.z());
}

// --- Point32 specialization ---
template<>
inline void doTransform(
  const geometry_msgs::msg::pb::Point32 & data_in,
  geometry_msgs::msg::pb::Point32 & data_out,
  const geometry_msgs::msg::pb::TransformStamped & transform)
{
  const auto & q = transform.transform().rotation();
  const auto & t = transform.transform().translation();

  Quaternion rot(q.x(), q.y(), q.z(), q.w());
  Vector3 in_v(
    static_cast<double>(data_in.x()),
    static_cast<double>(data_in.y()),
    static_cast<double>(data_in.z()));
  Vector3 trans(t.x(), t.y(), t.z());

  Vector3 out_v = quatRotate(rot, in_v) + trans;

  data_out.set_x(static_cast<float>(out_v.x()));
  data_out.set_y(static_cast<float>(out_v.y()));
  data_out.set_z(static_cast<float>(out_v.z()));
}

// --- Quaternion specialization ---
template<>
inline void doTransform(
  const geometry_msgs::msg::pb::Quaternion & data_in,
  geometry_msgs::msg::pb::Quaternion & data_out,
  const geometry_msgs::msg::pb::TransformStamped & transform)
{
  const auto & q = transform.transform().rotation();
  Quaternion rot(q.x(), q.y(), q.z(), q.w());
  Quaternion in_q(data_in.x(), data_in.y(), data_in.z(), data_in.w());

  Quaternion out_q = rot * in_q;

  data_out.set_x(out_q.x());
  data_out.set_y(out_q.y());
  data_out.set_z(out_q.z());
  data_out.set_w(out_q.w());
}

// --- Pose specialization ---
template<>
inline void doTransform(
  const geometry_msgs::msg::pb::Pose & data_in,
  geometry_msgs::msg::pb::Pose & data_out,
  const geometry_msgs::msg::pb::TransformStamped & transform)
{
  doTransform(data_in.position(), *data_out.mutable_position(), transform);
  doTransform(data_in.orientation(), *data_out.mutable_orientation(), transform);
}

// --- Twist specialization ---
template<>
inline void doTransform(
  const geometry_msgs::msg::pb::Twist & data_in,
  geometry_msgs::msg::pb::Twist & data_out,
  const geometry_msgs::msg::pb::TransformStamped & transform)
{
  doTransform(data_in.linear(), *data_out.mutable_linear(), transform);
  doTransform(data_in.angular(), *data_out.mutable_angular(), transform);
}

// --- Transform specialization ---
template<>
inline void doTransform(
  const geometry_msgs::msg::pb::Transform & data_in,
  geometry_msgs::msg::pb::Transform & data_out,
  const geometry_msgs::msg::pb::TransformStamped & transform)
{
  doTransform(data_in.translation(), *data_out.mutable_translation(), transform);
  doTransform(data_in.rotation(), *data_out.mutable_rotation(), transform);
}

// ============================================================
// getTimestamp / getFrameId: Extract metadata from data
// ============================================================

template<class T>
TimePoint getTimestamp(const T & t);

template<class T>
std::string getFrameId(const T & t);

// --- Stamped<T> specializations ---
template<class P>
TimePoint getTimestamp(const Stamped<P> & t)
{
  return t.stamp_;
}

template<class P>
std::string getFrameId(const Stamped<P> & t)
{
  return t.frame_id_;
}

// --- WithCovarianceStamped<T> specializations ---
template<class P>
TimePoint getTimestamp(const WithCovarianceStamped<P> & t)
{
  return t.stamp_;
}

template<class P>
std::string getFrameId(const WithCovarianceStamped<P> & t)
{
  return t.frame_id_;
}

template<class P>
std::array<std::array<double, 6>, 6> getCovarianceMatrix(
  const WithCovarianceStamped<P> & t)
{
  return t.cov_mat_;
}

// ============================================================
// toMsg / fromMsg: Conversion between types
// ============================================================

template<typename A, typename B>
B toMsg(const A & a);

template<typename A, typename B>
void fromMsg(const A & a, B & b);

// --- TimePoint <-> builtin_interfaces Time ---
inline builtin_interfaces::msg::pb::Time toMsg(const TimePoint & t)
{
  auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch());
  auto s = std::chrono::duration_cast<std::chrono::seconds>(t.time_since_epoch());
  builtin_interfaces::msg::pb::Time time_msg;
  time_msg.set_sec(static_cast<int32_t>(s.count()));
  time_msg.set_nanosec(static_cast<uint32_t>(ns.count() % 1000000000ull));
  return time_msg;
}

inline TimePoint fromMsg(const builtin_interfaces::msg::pb::Time & time_msg)
{
  int64_t d = static_cast<int64_t>(time_msg.sec()) * 1000000000ll + time_msg.nanosec();
  return TimePoint(std::chrono::nanoseconds(d));
}

// --- Duration <-> builtin_interfaces Duration ---
inline builtin_interfaces::msg::pb::Duration toMsg(const Duration & d)
{
  auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(d);
  auto s = std::chrono::duration_cast<std::chrono::seconds>(d);
  builtin_interfaces::msg::pb::Duration duration_msg;
  duration_msg.set_sec(static_cast<int32_t>(s.count()));
  duration_msg.set_nanosec(static_cast<uint32_t>(ns.count() % 1000000000ull));
  return duration_msg;
}

inline Duration fromMsg(const builtin_interfaces::msg::pb::Duration & duration_msg)
{
  int64_t d = static_cast<int64_t>(duration_msg.sec()) * 1000000000ll + duration_msg.nanosec();
  return Duration(std::chrono::nanoseconds(d));
}

// ============================================================
// convert: Generic conversion dispatching to toMsg/fromMsg
// ============================================================

template<class A, class B>
void convert(const A & a, B & b)
{
  impl::Converter<false, false>::convert(a, b);
}

template<class A>
void convert(const A & a1, A & a2)
{
  if (&a1 != &a2) {
    a2 = a1;
  }
}

// ============================================================
// Covariance matrix helpers
// ============================================================

inline std::array<std::array<double, 6>, 6> covarianceRowMajorToNested(
  const std::array<double, 36> & row_major)
{
  std::array<std::array<double, 6>, 6> nested_array;
  auto ss = row_major.begin();
  for (auto & dd : nested_array) {
    std::copy_n(ss, dd.size(), dd.begin());
    ss += dd.size();
  }
  return nested_array;
}

inline std::array<double, 36> covarianceNestedToRowMajor(
  const std::array<std::array<double, 6>, 6> & nested_array)
{
  std::array<double, 36> row_major = {};
  size_t counter = 0;
  for (const auto & arr : nested_array) {
    for (double val : arr) {
      row_major[counter++] = val;
    }
  }
  return row_major;
}

}  // namespace tf2_zmq

#endif  // TF2_ZMQ__CONVERT_HPP_
