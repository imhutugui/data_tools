#ifndef TF2_ZMQ__TRANSFORM_STORAGE_HPP_
#define TF2_ZMQ__TRANSFORM_STORAGE_HPP_

#include <cstdint>
#include <string>

#include "LinearMath/Vector3.hpp"
#include "LinearMath/Quaternion.hpp"
#include "time.hpp"
#include "visibility_control.h"

namespace tf2_zmq
{

typedef uint32_t CompactFrameID;

class TransformStorage
{
public:
  TF2_ZMQ_PUBLIC TransformStorage();
  TF2_ZMQ_PUBLIC TransformStorage(
    const TimePoint & stamp, const Quaternion & q, const Vector3 & t,
    CompactFrameID frame_id, CompactFrameID child_frame_id);
  TF2_ZMQ_PUBLIC TransformStorage(const TransformStorage & rhs) { *this = rhs; }

  TF2_ZMQ_PUBLIC TransformStorage & operator=(const TransformStorage & rhs)
  {
    rotation_ = rhs.rotation_;
    translation_ = rhs.translation_;
    stamp_ = rhs.stamp_;
    frame_id_ = rhs.frame_id_;
    child_frame_id_ = rhs.child_frame_id_;
    return *this;
  }

  TF2_ZMQ_PUBLIC bool operator==(const TransformStorage & rhs) const
  {
    return rotation_ == rhs.rotation_ &&
           translation_ == rhs.translation_ &&
           stamp_ == rhs.stamp_ &&
           frame_id_ == rhs.frame_id_ &&
           child_frame_id_ == rhs.child_frame_id_;
  }

  TF2_ZMQ_PUBLIC bool operator!=(const TransformStorage & rhs) const
  {
    return !(*this == rhs);
  }

  Quaternion rotation_;
  Vector3 translation_;
  TimePoint stamp_;
  CompactFrameID frame_id_;
  CompactFrameID child_frame_id_;
};

}  // namespace tf2_zmq

#endif  // TF2_ZMQ__TRANSFORM_STORAGE_HPP_
