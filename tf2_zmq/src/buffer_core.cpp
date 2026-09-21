#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "tf2_zmq/buffer_core.hpp"
#include "tf2_zmq/time_cache.hpp"
#include "tf2_zmq/exceptions.hpp"
#include "tf2_zmq/LinearMath/Quaternion.hpp"
#include "tf2_zmq/LinearMath/Transform.hpp"
#include "tf2_zmq/LinearMath/Vector3.hpp"

#include "geometry_msgs/msg/TransformStamped.pb.h"

namespace tf2_zmq
{

namespace
{

constexpr static double QUATERNION_NORMALIZATION_TOLERANCE = 10e-3;

bool startsWithSlash(const std::string & frame_id)
{
  if (frame_id.size() > 0) {
    if (frame_id[0] == '/') {
      return true;
    }
  }
  return false;
}

std::string stripSlash(const std::string & in)
{
  std::string out = in;
  if (startsWithSlash(in)) {
    out.erase(0, 1);
  }
  return out;
}

void fillOrWarnMessageForInvalidFrame(
  const char * function_name_arg,
  const std::string & frame_id,
  std::string * error_msg,
  const char * rationale)
{
  std::string s = std::string("Invalid frame ID \"") + frame_id +
    "\" passed to " + function_name_arg + " - " + rationale;
  if (error_msg != nullptr) {
    *error_msg = s;
  } else {
    std::cerr << "Warning: " << s << std::endl;
  }
}

}  // anonymous namespace

BufferCore::BufferCore(Duration cache_time)
: cache_time_(cache_time),
  transformable_callbacks_counter_(0),
  transformable_requests_counter_(0),
  using_dedicated_thread_(false)
{
  frameIDs_["NO_PARENT"] = 0;
  frames_.push_back(TimeCacheInterfacePtr());
  frameIDs_reverse_.push_back("NO_PARENT");
}

BufferCore::~BufferCore() {}

void BufferCore::clear()
{
  std::unique_lock<std::mutex> lock(frame_mutex_);
  if (frames_.size() > 1) {
    for (auto & cache_it : frames_) {
      if (cache_it) {
        cache_it->clearList();
      }
    }
  }
}

bool BufferCore::setTransform(
  const geometry_msgs::msg::pb::TransformStamped & transform,
  const std::string & authority, bool is_static)
{
  Transform tf2_transform(
    Quaternion(
      transform.transform().rotation().x(),
      transform.transform().rotation().y(),
      transform.transform().rotation().z(),
      transform.transform().rotation().w()),
    Vector3(
      transform.transform().translation().x(),
      transform.transform().translation().y(),
      transform.transform().translation().z()));

  TimePoint time_point(std::chrono::nanoseconds(transform.header().stamp().nanosec()) +
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::seconds(transform.header().stamp().sec())));

  return setTransformImpl(
    tf2_transform, transform.header().frame_id(), transform.child_frame_id(),
    time_point, authority, is_static);
}

bool BufferCore::setTransformImpl(
  const Transform & transform_in, const std::string frame_id,
  const std::string child_frame_id, const TimePoint stamp,
  const std::string & authority, bool is_static)
{
  std::string stripped_frame_id = stripSlash(frame_id);
  std::string stripped_child_frame_id = stripSlash(child_frame_id);

  bool error_exists = false;
  if (stripped_child_frame_id == stripped_frame_id) {
    std::cerr << "TF_SELF_TRANSFORM: Ignoring transform from authority \"" << authority
              << "\" with frame_id and child_frame_id \"" << stripped_child_frame_id
              << "\" because they are the same" << std::endl;
    error_exists = true;
  }

  if (stripped_child_frame_id.empty()) {
    std::cerr << "TF_NO_CHILD_FRAME_ID: Ignoring transform from authority \"" << authority
              << "\" because child_frame_id not set" << std::endl;
    error_exists = true;
  }

  if (stripped_frame_id.empty()) {
    std::cerr << "TF_NO_FRAME_ID: Ignoring transform with child_frame_id \""
              << stripped_child_frame_id << "\" from authority \"" << authority
              << "\" because frame_id not set" << std::endl;
    error_exists = true;
  }

  if (std::isnan(transform_in.getOrigin().x()) || std::isnan(transform_in.getOrigin().y()) ||
    std::isnan(transform_in.getOrigin().z()) ||
    std::isnan(transform_in.getRotation().x()) || std::isnan(transform_in.getRotation().y()) ||
    std::isnan(transform_in.getRotation().z()) || std::isnan(transform_in.getRotation().w()))
  {
    std::cerr << "TF_NAN_INPUT: Ignoring transform for child_frame_id \""
              << stripped_child_frame_id << "\" from authority \"" << authority
              << "\" because of a nan value in the transform ("
              << transform_in.getOrigin().x() << " " << transform_in.getOrigin().y() << " "
              << transform_in.getOrigin().z() << ") ("
              << transform_in.getRotation().x() << " " << transform_in.getRotation().y() << " "
              << transform_in.getRotation().z() << " " << transform_in.getRotation().w() << ")"
              << std::endl;
    error_exists = true;
  }

  bool valid = std::abs(
    (transform_in.getRotation().w() * transform_in.getRotation().w() +
    transform_in.getRotation().x() * transform_in.getRotation().x() +
    transform_in.getRotation().y() * transform_in.getRotation().y() +
    transform_in.getRotation().z() * transform_in.getRotation().z()) - 1.0f) <
    QUATERNION_NORMALIZATION_TOLERANCE;

  if (!valid) {
    std::cerr << "TF_DENORMALIZED_QUATERNION: Ignoring transform for child_frame_id \""
              << stripped_child_frame_id << "\" from authority \"" << authority
              << "\" because of an invalid quaternion in the transform ("
              << transform_in.getRotation().x() << " " << transform_in.getRotation().y() << " "
              << transform_in.getRotation().z() << " " << transform_in.getRotation().w() << ")"
              << std::endl;
    error_exists = true;
  }

  if (error_exists) {
    return false;
  }

  {
    std::unique_lock<std::mutex> lock(frame_mutex_);
    CompactFrameID frame_number = lookupOrInsertFrameNumber(stripped_child_frame_id);
    TimeCacheInterfacePtr frame = getFrame(frame_number);
    if (frame == nullptr) {
      frame = allocateFrame(frame_number, is_static);
    } else {
      const TimeCache * time_cache_ptr = dynamic_cast<TimeCache *>(frame.get());
      const StaticCache * static_cache_ptr = dynamic_cast<StaticCache *>(frame.get());
      if (time_cache_ptr && is_static) {
        frame = allocateFrame(frame_number, is_static);
      } else if (static_cache_ptr && !is_static) {
        frame = allocateFrame(frame_number, is_static);
      }
    }

    if (frame->insertData(
        TransformStorage(
          stamp, transform_in.getRotation(),
          transform_in.getOrigin(), lookupOrInsertFrameNumber(stripped_frame_id), frame_number)))
    {
      frame_authority_[frame_number] = authority;
    } else {
      std::cerr << "TF_OLD_DATA ignoring data from the past for frame "
                << stripped_child_frame_id << " at time " << displayTimePoint(stamp)
                << " according to authority " << authority << std::endl;
      return false;
    }
  }

  testTransformableRequests();

  return true;
}

TimeCacheInterfacePtr BufferCore::allocateFrame(CompactFrameID cfid, bool is_static)
{
  if (is_static) {
    frames_[cfid] = std::make_shared<StaticCache>();
  } else {
    frames_[cfid] = std::make_shared<TimeCache>(cache_time_);
  }
  return frames_[cfid];
}

enum WalkEnding
{
  Identity,
  TargetParentOfSource,
  SourceParentOfTarget,
  FullPath,
};

struct TransformAccum
{
  TransformAccum()
  : source_to_top_quat(0.0, 0.0, 0.0, 1.0),
    source_to_top_vec(0.0, 0.0, 0.0),
    target_to_top_quat(0.0, 0.0, 0.0, 1.0),
    target_to_top_vec(0.0, 0.0, 0.0),
    result_quat(0.0, 0.0, 0.0, 1.0),
    result_vec(0.0, 0.0, 0.0)
  {}

  CompactFrameID gather(TimeCacheInterfacePtr cache, TimePoint time, std::string * error_string)
  {
    if (!cache->getData(time, st, error_string)) {
      return 0;
    }
    return st.frame_id_;
  }

  void accum(bool source)
  {
    if (source) {
      source_to_top_vec = quatRotate(st.rotation_, source_to_top_vec) + st.translation_;
      source_to_top_quat = st.rotation_ * source_to_top_quat;
    } else {
      target_to_top_vec = quatRotate(st.rotation_, target_to_top_vec) + st.translation_;
      target_to_top_quat = st.rotation_ * target_to_top_quat;
    }
  }

  void finalize(WalkEnding end, TimePoint _time)
  {
    switch (end) {
      case Identity:
        break;
      case TargetParentOfSource:
        result_vec = source_to_top_vec;
        result_quat = source_to_top_quat;
        break;
      case SourceParentOfTarget:
        {
          Quaternion inv_target_quat = target_to_top_quat.inverse();
          Vector3 inv_target_vec = quatRotate(inv_target_quat, -target_to_top_vec);
          result_vec = inv_target_vec;
          result_quat = inv_target_quat;
          break;
        }
      case FullPath:
        {
          Quaternion inv_target_quat = target_to_top_quat.inverse();
          Vector3 inv_target_vec = quatRotate(inv_target_quat, -target_to_top_vec);
          result_vec = quatRotate(inv_target_quat, source_to_top_vec) + inv_target_vec;
          result_quat = inv_target_quat * source_to_top_quat;
        }
        break;
    }
    time = _time;
  }

  TransformStorage st;
  TimePoint time;
  Quaternion source_to_top_quat;
  Vector3 source_to_top_vec;
  Quaternion target_to_top_quat;
  Vector3 target_to_top_vec;
  Quaternion result_quat;
  Vector3 result_vec;
};

void BufferCore::lookupTransformImpl(
  const std::string & target_frame,
  const std::string & source_frame,
  const TimePoint & time, Transform & transform,
  TimePoint & time_out) const
{
  std::unique_lock<std::mutex> lock(frame_mutex_);

  if (target_frame == source_frame) {
    transform.setIdentity();
    if (time == TimePointZero) {
      CompactFrameID target_id = lookupFrameNumber(target_frame);
      TimeCacheInterfacePtr cache = getFrame(target_id);
      if (cache) {
        time_out = cache->getLatestTimestamp();
      } else {
        time_out = time;
      }
    } else {
      time_out = time;
    }
    return;
  }

  CompactFrameID target_id = validateFrameId("lookupTransform argument target_frame", target_frame);
  CompactFrameID source_id = validateFrameId("lookupTransform argument source_frame", source_frame);

  std::string error_string;
  TransformAccum accum;
  TF2Error retval = walkToTopParent(accum, time, target_id, source_id, &error_string, nullptr);
  if (retval != TF2Error::TF2_NO_ERROR) {
    switch (retval) {
      case TF2Error::TF2_CONNECTIVITY_ERROR:
        throw ConnectivityException(error_string);
      case TF2Error::TF2_EXTRAPOLATION_ERROR:
        throw ExtrapolationException(error_string);
      case TF2Error::TF2_LOOKUP_ERROR:
        throw LookupException(error_string);
      default:
        std::cerr << "Unknown error code: " << static_cast<int>(retval) << std::endl;
        assert(0);
    }
  }

  time_out = accum.time;
  transform.setOrigin(accum.result_vec);
  transform.setRotation(accum.result_quat);
}

void BufferCore::lookupTransformImpl(
  const std::string & target_frame,
  const TimePoint & target_time,
  const std::string & source_frame,
  const TimePoint & source_time,
  const std::string & fixed_frame, Transform & transform,
  TimePoint & time_out) const
{
  validateFrameId("lookupTransform argument target_frame", target_frame);
  validateFrameId("lookupTransform argument source_frame", source_frame);
  validateFrameId("lookupTransform argument fixed_frame", fixed_frame);

  Transform transform1, transform2;
  lookupTransformImpl(fixed_frame, source_frame, source_time, transform1, time_out);
  lookupTransformImpl(target_frame, fixed_frame, target_time, transform2, time_out);

  transform = transform2 * transform1;
}

geometry_msgs::msg::pb::TransformStamped
BufferCore::lookupTransform(
  const std::string & target_frame, const std::string & source_frame,
  const TimePoint & time) const
{
  Transform transform;
  TimePoint time_out;
  lookupTransformImpl(target_frame, source_frame, time, transform, time_out);

  geometry_msgs::msg::pb::TransformStamped msg;
  msg.mutable_transform()->mutable_translation()->set_x(transform.getOrigin().x());
  msg.mutable_transform()->mutable_translation()->set_y(transform.getOrigin().y());
  msg.mutable_transform()->mutable_translation()->set_z(transform.getOrigin().z());
  msg.mutable_transform()->mutable_rotation()->set_x(transform.getRotation().x());
  msg.mutable_transform()->mutable_rotation()->set_y(transform.getRotation().y());
  msg.mutable_transform()->mutable_rotation()->set_z(transform.getRotation().z());
  msg.mutable_transform()->mutable_rotation()->set_w(transform.getRotation().w());

  auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(time_out.time_since_epoch());
  auto s = std::chrono::duration_cast<std::chrono::seconds>(time_out.time_since_epoch());
  msg.mutable_header()->mutable_stamp()->set_sec(static_cast<int32_t>(s.count()));
  msg.mutable_header()->mutable_stamp()->set_nanosec(static_cast<uint32_t>(ns.count() % 1000000000ull));
  msg.mutable_header()->set_frame_id(target_frame);
  msg.set_child_frame_id(source_frame);

  return msg;
}

geometry_msgs::msg::pb::TransformStamped
BufferCore::lookupTransform(
  const std::string & target_frame, const TimePoint & target_time,
  const std::string & source_frame, const TimePoint & source_time,
  const std::string & fixed_frame) const
{
  Transform transform;
  TimePoint time_out;
  lookupTransformImpl(
    target_frame, target_time, source_frame, source_time,
    fixed_frame, transform, time_out);

  geometry_msgs::msg::pb::TransformStamped msg;
  msg.mutable_transform()->mutable_translation()->set_x(transform.getOrigin().x());
  msg.mutable_transform()->mutable_translation()->set_y(transform.getOrigin().y());
  msg.mutable_transform()->mutable_translation()->set_z(transform.getOrigin().z());
  msg.mutable_transform()->mutable_rotation()->set_x(transform.getRotation().x());
  msg.mutable_transform()->mutable_rotation()->set_y(transform.getRotation().y());
  msg.mutable_transform()->mutable_rotation()->set_z(transform.getRotation().z());
  msg.mutable_transform()->mutable_rotation()->set_w(transform.getRotation().w());

  auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(time_out.time_since_epoch());
  auto s = std::chrono::duration_cast<std::chrono::seconds>(time_out.time_since_epoch());
  msg.mutable_header()->mutable_stamp()->set_sec(static_cast<int32_t>(s.count()));
  msg.mutable_header()->mutable_stamp()->set_nanosec(static_cast<uint32_t>(ns.count() % 1000000000ull));
  msg.mutable_header()->set_frame_id(target_frame);
  msg.set_child_frame_id(source_frame);

  return msg;
}

template<typename F>
TF2Error BufferCore::walkToTopParent(
  F & f, TimePoint time, CompactFrameID target_id,
  CompactFrameID source_id, std::string * error_string,
  std::vector<CompactFrameID> * frame_chain) const
{
  if (frame_chain) {
    frame_chain->clear();
  }

  if (source_id == target_id) {
    f.finalize(Identity, time);
    return TF2Error::TF2_NO_ERROR;
  }

  if (time == TimePointZero) {
    TF2Error retval = getLatestCommonTime(target_id, source_id, time, error_string);
    if (retval != TF2Error::TF2_NO_ERROR) {
      return retval;
    }
  }

  CompactFrameID frame = source_id;
  CompactFrameID top_parent = frame;
  uint32_t depth = 0;

  std::string extrapolation_error_string;
  bool extrapolation_might_have_occurred = false;
  TimePoint extrapolation_latest_time = TimePointZero;

  while (frame != 0) {
    TimeCacheInterfacePtr cache = getFrame(frame);
    if (frame_chain) {
      frame_chain->push_back(frame);
    }

    if (!cache) {
      top_parent = frame;
      break;
    }

    CompactFrameID parent = f.gather(cache, time, &extrapolation_error_string);
    if (parent == 0) {
      top_parent = frame;
      extrapolation_might_have_occurred = true;
      extrapolation_latest_time = cache->getLatestTimestamp();
      break;
    }

    if (frame == target_id) {
      f.finalize(TargetParentOfSource, time);
      return TF2Error::TF2_NO_ERROR;
    }

    f.accum(true);
    top_parent = frame;
    frame = parent;

    ++depth;
    if (depth > MAX_GRAPH_DEPTH) {
      if (error_string) {
        std::stringstream ss;
        ss << "The tf tree is invalid because it contains a loop." << std::endl
           << allFramesAsStringNoLock() << std::endl;
        *error_string = ss.str();
      }
      return TF2Error::TF2_LOOKUP_ERROR;
    }
  }

  frame = target_id;
  depth = 0;
  std::vector<CompactFrameID> reverse_frame_chain;

  while (frame != top_parent) {
    TimeCacheInterfacePtr cache = getFrame(frame);
    if (frame_chain) {
      reverse_frame_chain.push_back(frame);
    }

    if (!cache) {
      break;
    }

    CompactFrameID parent = f.gather(cache, time, error_string);
    if (parent == 0) {
      if (extrapolation_might_have_occurred) {
        TimePoint phase2_latest = cache->getLatestTimestamp();
        bool prefer_phase1 = (extrapolation_latest_time >= phase2_latest);
        if (prefer_phase1) {
          if (error_string) {
            std::stringstream ss;
            ss << extrapolation_error_string << ", when looking up transform from frame ["
               << lookupFrameString(source_id) << "] to frame [" << lookupFrameString(target_id)
               << "]";
            *error_string = ss.str();
          }
          return TF2Error::TF2_EXTRAPOLATION_ERROR;
        }
      }
      if (error_string) {
        std::stringstream ss;
        ss << *error_string << ", when looking up transform from frame ["
           << lookupFrameString(source_id) << "] to frame [" << lookupFrameString(target_id) << "]";
        *error_string = ss.str();
      }
      return TF2Error::TF2_EXTRAPOLATION_ERROR;
    }

    if (frame == source_id) {
      f.finalize(SourceParentOfTarget, time);
      if (frame_chain) {
        frame_chain->swap(reverse_frame_chain);
      }
      return TF2Error::TF2_NO_ERROR;
    }

    f.accum(false);
    frame = parent;

    ++depth;
    if (depth > MAX_GRAPH_DEPTH) {
      if (error_string) {
        std::stringstream ss;
        ss << "The tf tree is invalid because it contains a loop." << std::endl
           << allFramesAsStringNoLock() << std::endl;
        *error_string = ss.str();
      }
      return TF2Error::TF2_LOOKUP_ERROR;
    }
  }

  if (frame != top_parent) {
    if (extrapolation_might_have_occurred) {
      if (error_string) {
        std::stringstream ss;
        ss << extrapolation_error_string << ", when looking up transform from frame ["
           << lookupFrameString(source_id) << "] to frame [" << lookupFrameString(target_id) << "]";
        *error_string = ss.str();
      }
      return TF2Error::TF2_EXTRAPOLATION_ERROR;
    }
    createConnectivityErrorString(source_id, target_id, error_string);
    return TF2Error::TF2_CONNECTIVITY_ERROR;
  }

  f.finalize(FullPath, time);
  if (frame_chain) {
    size_t m = reverse_frame_chain.size();
    size_t n = frame_chain->size();
    while (m > 0u && n > 0u) {
      --m;
      --n;
      if ((*frame_chain)[n] != reverse_frame_chain[m]) {
        break;
      }
    }
    if (n > 0u) {
      frame_chain->erase(frame_chain->begin() + (n - 1u), frame_chain->end());
    }
    if (m < reverse_frame_chain.size()) {
      size_t i = m + 1uL;
      while (i > 0u) {
        --i;
        frame_chain->push_back(reverse_frame_chain[i]);
      }
    }
  }

  return TF2Error::TF2_NO_ERROR;
}

struct CanTransformAccum
{
  CompactFrameID gather(TimeCacheInterfacePtr cache, TimePoint time, std::string * error_string)
  {
    return cache->getParent(time, error_string);
  }

  void accum(bool source) { (void)source; }
  void finalize(WalkEnding end, TimePoint _time) { (void)end; (void)_time; }

  TransformStorage st;
};

bool BufferCore::canTransformInternal(
  CompactFrameID target_id, CompactFrameID source_id,
  const TimePoint & time, std::string * error_msg) const
{
  std::unique_lock<std::mutex> lock(frame_mutex_);
  if (target_id == 0 || source_id == 0) {
    if (error_msg) {
      *error_msg = "Source or target frame is not yet defined";
    }
    return false;
  }

  if (target_id == source_id) {
    return true;
  }

  CanTransformAccum accum;
  if (walkToTopParent(accum, time, target_id, source_id, error_msg, nullptr)
      == TF2Error::TF2_NO_ERROR) {
    return true;
  }

  return false;
}

bool BufferCore::canTransform(
  const std::string & target_frame, const std::string & source_frame,
  const TimePoint & time, std::string * error_msg) const
{
  if (target_frame == source_frame) {
    return true;
  }

  CompactFrameID target_id = validateFrameId(
    "canTransform argument target_frame", target_frame, error_msg);
  if (target_id == 0) {
    return false;
  }
  CompactFrameID source_id = validateFrameId(
    "canTransform argument source_frame", source_frame, error_msg);
  if (source_id == 0) {
    return false;
  }

  return canTransformInternal(target_id, source_id, time, error_msg);
}

bool BufferCore::canTransform(
  const std::string & target_frame, const TimePoint & target_time,
  const std::string & source_frame, const TimePoint & source_time,
  const std::string & fixed_frame, std::string * error_msg) const
{
  CompactFrameID target_id = validateFrameId(
    "canTransform argument target_frame", target_frame, error_msg);
  if (target_id == 0) return false;
  CompactFrameID source_id = validateFrameId(
    "canTransform argument source_frame", source_frame, error_msg);
  if (source_id == 0) return false;
  CompactFrameID fixed_id = validateFrameId(
    "canTransform argument fixed_frame", fixed_frame, error_msg);
  if (fixed_id == 0) return false;

  return canTransformInternal(target_id, fixed_id, target_time, error_msg) &&
         canTransformInternal(fixed_id, source_id, source_time, error_msg);
}

TimeCacheInterfacePtr BufferCore::getFrame(CompactFrameID frame_id) const
{
  if (frame_id >= frames_.size()) {
    return TimeCacheInterfacePtr();
  }
  return frames_[frame_id];
}

CompactFrameID BufferCore::lookupFrameNumber(const std::string & frameid_str) const
{
  auto map_it = frameIDs_.find(frameid_str);
  if (map_it == frameIDs_.end()) {
    return CompactFrameID(0);
  }
  return map_it->second;
}

CompactFrameID BufferCore::lookupOrInsertFrameNumber(const std::string & frameid_str)
{
  auto map_it = frameIDs_.find(frameid_str);
  if (map_it == frameIDs_.end()) {
    CompactFrameID retval = CompactFrameID(frames_.size());
    frames_.push_back(TimeCacheInterfacePtr());
    frameIDs_[frameid_str] = retval;
    frameIDs_reverse_.push_back(frameid_str);
    return retval;
  }
  return map_it->second;
}

const std::string & BufferCore::lookupFrameString(CompactFrameID frame_id_num) const
{
  if (frame_id_num >= frameIDs_reverse_.size()) {
    throw LookupException("Reverse lookup of frame id " + std::to_string(frame_id_num) + " failed!");
  }
  return frameIDs_reverse_[frame_id_num];
}

CompactFrameID BufferCore::validateFrameId(
  const char * function_name_arg,
  const std::string & frame_id,
  std::string * error_msg) const
{
  if (frame_id.empty()) {
    fillOrWarnMessageForInvalidFrame(
      function_name_arg, frame_id, error_msg, "in tf2 frame_ids cannot be empty");
    return 0;
  }

  if (startsWithSlash(frame_id)) {
    fillOrWarnMessageForInvalidFrame(
      function_name_arg, frame_id, error_msg, "in tf2 frame_ids cannot start with a '/'");
    return 0;
  }

  CompactFrameID id = lookupFrameNumber(frame_id);
  if (id == 0) {
    fillOrWarnMessageForInvalidFrame(
      function_name_arg, frame_id, error_msg, "frame does not exist");
  }
  return id;
}

CompactFrameID BufferCore::validateFrameId(
  const char * function_name_arg,
  const std::string & frame_id) const
{
  if (frame_id.empty()) {
    throw InvalidArgumentException(
      std::string("Invalid argument \"") + frame_id + "\" passed to " + function_name_arg +
      " - in tf2 frame_ids cannot be empty");
  }

  if (startsWithSlash(frame_id)) {
    throw InvalidArgumentException(
      std::string("Invalid argument \"") + frame_id + "\" passed to " + function_name_arg +
      " - in tf2 frame_ids cannot start with a '/'");
  }

  CompactFrameID id = lookupFrameNumber(frame_id);
  if (id == 0) {
    throw LookupException(
      std::string("\"") + frame_id + "\" passed to " + function_name_arg + " does not exist.");
  }

  return id;
}

void BufferCore::createConnectivityErrorString(
  CompactFrameID source_frame,
  CompactFrameID target_frame, std::string * out) const
{
  if (!out) return;
  *out = "Could not find a connection between '" + lookupFrameString(target_frame) +
         "' and '" + lookupFrameString(source_frame) +
         "' because they are not part of the same tree. " +
         "Tf has two or more unconnected trees.";
}

std::vector<std::string> BufferCore::getAllFrameNames() const
{
  std::vector<std::string> frames;
  _getFrameStrings(frames);
  return frames;
}

std::string BufferCore::allFramesAsString() const
{
  std::unique_lock<std::mutex> lock(frame_mutex_);
  return allFramesAsStringNoLock();
}

std::string BufferCore::allFramesAsStringNoLock() const
{
  std::stringstream mstream;
  TransformStorage temp;

  for (size_t counter = 1; counter < frames_.size(); counter++) {
    TimeCacheInterfacePtr frame_ptr = getFrame(static_cast<CompactFrameID>(counter));
    if (frame_ptr == nullptr) continue;

    CompactFrameID frame_id_num;
    if (frame_ptr->getData(TimePointZero, temp)) {
      frame_id_num = temp.frame_id_;
    } else {
      frame_id_num = 0;
    }
    mstream << "Frame " << frameIDs_reverse_[counter] << " exists with parent "
            << frameIDs_reverse_[frame_id_num] << "." << std::endl;
  }

  return mstream.str();
}

struct TimeAndFrameIDFrameComparator
{
  explicit TimeAndFrameIDFrameComparator(CompactFrameID id) : id(id) {}
  bool operator()(const P_TimeAndFrameID & rhs) const { return rhs.second == id; }
  CompactFrameID id;
};

TF2Error BufferCore::getLatestCommonTime(
  CompactFrameID target_id, CompactFrameID source_id,
  TimePoint & time, std::string * error_string) const
{
  if (source_id == 0 || target_id == 0) return TF2Error::TF2_LOOKUP_ERROR;

  if (source_id == target_id) {
    TimeCacheInterfacePtr cache = getFrame(source_id);
    if (cache) {
      time = cache->getLatestTimestamp();
    } else {
      time = TimePointZero;
    }
    return TF2Error::TF2_NO_ERROR;
  }

  std::vector<P_TimeAndFrameID> lct_cache;
  CompactFrameID frame = source_id;
  uint32_t depth = 0;
  TimePoint common_time = TimePoint::max();

  while (frame != 0) {
    TimeCacheInterfacePtr cache = getFrame(frame);
    if (!cache) break;

    P_TimeAndFrameID latest = cache->getLatestTimeAndParent();
    if (latest.second == 0) break;

    if (latest.first != TimePointZero) {
      common_time = std::min(latest.first, common_time);
    }

    lct_cache.push_back(latest);
    frame = latest.second;

    if (frame == target_id) {
      time = common_time;
      if (time == TimePoint::max()) time = TimePointZero;
      return TF2Error::TF2_NO_ERROR;
    }

    ++depth;
    if (depth > MAX_GRAPH_DEPTH) {
      if (error_string) {
        std::stringstream ss;
        ss << "The tf tree is invalid because it contains a loop." << std::endl
           << allFramesAsStringNoLock() << std::endl;
        *error_string = ss.str();
      }
      return TF2Error::TF2_LOOKUP_ERROR;
    }
  }

  frame = target_id;
  depth = 0;
  common_time = TimePoint::max();
  CompactFrameID common_parent = 0;

  while (true) {
    TimeCacheInterfacePtr cache = getFrame(frame);
    if (!cache) break;

    P_TimeAndFrameID latest = cache->getLatestTimeAndParent();
    if (latest.second == 0) break;

    if (latest.first != TimePointZero) {
      common_time = std::min(latest.first, common_time);
    }

    auto it = std::find_if(
      lct_cache.begin(), lct_cache.end(),
      TimeAndFrameIDFrameComparator(latest.second));
    if (it != lct_cache.end()) {
      common_parent = it->second;
      break;
    }

    frame = latest.second;
    if (frame == source_id) {
      time = common_time;
      if (time == TimePoint::max()) time = TimePointZero;
      return TF2Error::TF2_NO_ERROR;
    }

    ++depth;
    if (depth > MAX_GRAPH_DEPTH) {
      if (error_string) {
        std::stringstream ss;
        ss << "The tf tree is invalid because it contains a loop." << std::endl
           << allFramesAsStringNoLock() << std::endl;
        *error_string = ss.str();
      }
      return TF2Error::TF2_LOOKUP_ERROR;
    }
  }

  if (common_parent == 0) {
    createConnectivityErrorString(source_id, target_id, error_string);
    return TF2Error::TF2_CONNECTIVITY_ERROR;
  }

  {
    auto it = lct_cache.begin();
    auto end = lct_cache.end();
    for (; it != end; ++it) {
      if (it->first != TimePointZero) {
        common_time = std::min(common_time, it->first);
      }
      if (it->second == common_parent) break;
    }
  }

  if (common_time == TimePoint::max()) common_time = TimePointZero;
  time = common_time;
  return TF2Error::TF2_NO_ERROR;
}

std::string BufferCore::allFramesAsYAML(TimePoint current_time) const
{
  std::stringstream mstream;
  std::unique_lock<std::mutex> lock(frame_mutex_);

  TransformStorage temp;

  if (frames_.size() == 1) {
    mstream << "[]";
  }

  mstream.precision(3);
  mstream.setf(std::ios::fixed, std::ios::floatfield);

  for (size_t counter = 1; counter < frames_.size(); counter++) {
    CompactFrameID cfid = static_cast<CompactFrameID>(counter);
    TimeCacheInterfacePtr cache = getFrame(cfid);
    if (!cache) continue;
    if (!cache->getData(TimePointZero, temp)) continue;

    CompactFrameID frame_id_num = temp.frame_id_;

    std::string authority = "no recorded authority";
    auto it = frame_authority_.find(cfid);
    if (it != frame_authority_.end()) {
      authority = it->second;
    }

    Duration dur1 = cache->getLatestTimestamp() - cache->getOldestTimestamp();
    Duration dur2 = std::chrono::microseconds(100);

    double rate;
    if (dur1 > dur2) {
      rate = (cache->getListLength() * 1e9) /
             std::chrono::duration_cast<std::chrono::nanoseconds>(dur1).count();
    } else {
      rate = (cache->getListLength() * 1e9) /
             std::chrono::duration_cast<std::chrono::nanoseconds>(dur2).count();
    }

    mstream << std::fixed;
    mstream.precision(3);
    mstream << frameIDs_reverse_[cfid] << ": " << std::endl;
    mstream << "  parent: '" << frameIDs_reverse_[frame_id_num] << "'" << std::endl;
    mstream << "  broadcaster: '" << authority << "'" << std::endl;
    mstream << "  rate: " << rate << std::endl;
    mstream << "  most_recent_transform: " << displayTimePoint(cache->getLatestTimestamp()) << std::endl;
    mstream << "  oldest_transform: " << displayTimePoint(cache->getOldestTimestamp()) << std::endl;
    if (current_time != TimePointZero) {
      mstream << "  transform_delay: " << durationToSec(current_time - cache->getLatestTimestamp()) << std::endl;
    }
    mstream << "  buffer_length: " << durationToSec(cache->getLatestTimestamp() - cache->getOldestTimestamp()) << std::endl;
  }

  return mstream.str();
}

std::string BufferCore::allFramesAsYAML() const
{
  return allFramesAsYAML(TimePointZero);
}

TransformableRequestHandle BufferCore::addTransformableRequest(
  const TransformableCallback & cb,
  const std::string & target_frame,
  const std::string & source_frame,
  TimePoint time)
{
  if (target_frame == source_frame) return 0;

  std::unique_lock<std::mutex> lock(transformable_requests_mutex_);

  TransformableRequest req;
  req.target_id = lookupFrameNumber(target_frame);
  req.source_id = lookupFrameNumber(source_frame);

  if (canTransformInternal(req.target_id, req.source_id, time, nullptr)) {
    return 0;
  }

  if (req.target_id && req.source_id) {
    TimePoint latest_time;
    getLatestCommonTime(req.target_id, req.source_id, latest_time, nullptr);
    if ((latest_time != TimePointZero) && (time + cache_time_ < latest_time)) {
      return 0xffffffffffffffffULL;
    }
  }

  {
    std::unique_lock<std::mutex> lock2(transformable_callbacks_mutex_);
    TransformableCallbackHandle handle = ++transformable_callbacks_counter_;
    transformable_callbacks_.insert(std::make_pair(handle, cb));
    req.cb_handle = handle;
  }

  req.time = time;
  req.request_handle = ++transformable_requests_counter_;
  if (req.request_handle == 0 || req.request_handle == 0xffffffffffffffffULL) {
    req.request_handle = 1;
  }

  if (req.target_id == 0) req.target_string = target_frame;
  if (req.source_id == 0) req.source_string = source_frame;

  transformable_requests_.push_back(req);
  return req.request_handle;
}

void BufferCore::cancelTransformableRequest(TransformableRequestHandle handle)
{
  std::unique_lock<std::mutex> tr_lock(transformable_requests_mutex_);
  std::unique_lock<std::mutex> tc_lock(transformable_callbacks_mutex_);

  auto remove_it = std::stable_partition(
    transformable_requests_.begin(), transformable_requests_.end(),
    [handle](const TransformableRequest & req) { return handle != req.request_handle; });

  for (auto it = remove_it; it != transformable_requests_.end(); ++it) {
    transformable_callbacks_.erase(it->cb_handle);
  }

  transformable_requests_.erase(remove_it, transformable_requests_.end());
}

bool BufferCore::_frameExists(const std::string & frame_id_str) const
{
  std::unique_lock<std::mutex> lock(frame_mutex_);
  return frameIDs_.count(frame_id_str) != 0;
}

bool BufferCore::_getParent(
  const std::string & frame_id, TimePoint time,
  std::string & parent) const
{
  std::unique_lock<std::mutex> lock(frame_mutex_);
  CompactFrameID frame_number = lookupFrameNumber(frame_id);
  TimeCacheInterfacePtr frame = getFrame(frame_number);

  if (!frame) return false;

  CompactFrameID parent_id = frame->getParent(time, nullptr);
  if (parent_id == 0) return false;

  parent = lookupFrameString(parent_id);
  return true;
}

void BufferCore::_getFrameStrings(std::vector<std::string> & vec) const
{
  vec.clear();
  std::unique_lock<std::mutex> lock(frame_mutex_);

  for (size_t counter = 1; counter < frameIDs_reverse_.size(); counter++) {
    vec.push_back(frameIDs_reverse_[counter]);
  }
}

void BufferCore::testTransformableRequests()
{
  std::unique_lock<std::mutex> lock(transformable_requests_mutex_);
  auto it = transformable_requests_.begin();

  while (it != transformable_requests_.end()) {
    TransformableRequest & req = *it;

    if (req.target_id == 0) req.target_id = lookupFrameNumber(req.target_string);
    if (req.source_id == 0) req.source_id = lookupFrameNumber(req.source_string);

    bool do_cb = false;
    TransformableResult result = TransformAvailable;

    TimePoint latest_time;
    getLatestCommonTime(req.target_id, req.source_id, latest_time, nullptr);
    if ((latest_time != TimePointZero) && (req.time + cache_time_ < latest_time)) {
      do_cb = true;
      result = TransformFailure;
    } else if (canTransformInternal(req.target_id, req.source_id, req.time, nullptr)) {
      do_cb = true;
      result = TransformAvailable;
    }

    if (do_cb) {
      {
        std::unique_lock<std::mutex> lock2(transformable_callbacks_mutex_);
        auto cb_it = transformable_callbacks_.find(req.cb_handle);
        if (cb_it != transformable_callbacks_.end()) {
          cb_it->second(
            req.request_handle, lookupFrameString(req.target_id),
            lookupFrameString(req.source_id), req.time, result);
          transformable_callbacks_.erase(req.cb_handle);
        }
      }

      if (transformable_requests_.size() > 1) {
        transformable_requests_[it - transformable_requests_.begin()] = transformable_requests_.back();
      }
      transformable_requests_.erase(transformable_requests_.end() - 1);

      if (transformable_requests_.size() == 0) {
        it = transformable_requests_.end();
      }
    } else {
      ++it;
    }
  }
}

std::string BufferCore::_allFramesAsDot(TimePoint current_time) const
{
  std::stringstream mstream;
  mstream << "digraph G {" << std::endl;
  std::unique_lock<std::mutex> lock(frame_mutex_);

  TransformStorage temp;

  if (frames_.size() == 1) {
    mstream << "\"no tf data received\"";
  }

  mstream.precision(3);
  mstream.setf(std::ios::fixed, std::ios::floatfield);

  for (size_t counter = 1; counter < frames_.size(); counter++) {
    CompactFrameID cfid = static_cast<CompactFrameID>(counter);
    TimeCacheInterfacePtr counter_frame = getFrame(cfid);
    if (!counter_frame) continue;
    if (!counter_frame->getData(TimePointZero, temp)) continue;

    CompactFrameID frame_id_num = temp.frame_id_;

    std::string authority = "no recorded authority";
    auto auth_it = frame_authority_.find(cfid);
    if (auth_it != frame_authority_.end()) authority = auth_it->second;

    Duration dur1 = counter_frame->getLatestTimestamp() - counter_frame->getOldestTimestamp();
    Duration dur2 = std::chrono::microseconds(100);

    double rate;
    if (dur1 > dur2) {
      rate = (counter_frame->getListLength() * 1e9) /
             std::chrono::duration_cast<std::chrono::nanoseconds>(dur1).count();
    } else {
      rate = (counter_frame->getListLength() * 1e9) /
             std::chrono::duration_cast<std::chrono::nanoseconds>(dur2).count();
    }

    mstream << std::fixed;
    mstream.precision(3);
    mstream << "\"" << frameIDs_reverse_[frame_id_num] << "\" -> \""
            << frameIDs_reverse_[counter] << "\"[label=\"Broadcaster: " << authority
            << "\\nAverage rate: " << rate << " Hz\\n"
            << "Most recent transform: " << displayTimePoint(counter_frame->getLatestTimestamp()) << " ";
    if (current_time != TimePointZero) {
      mstream << "( " << durationToSec(current_time - counter_frame->getLatestTimestamp())
              << " sec old)";
    }
    mstream << "\\nBuffer length: "
            << durationToSec(counter_frame->getLatestTimestamp() - counter_frame->getOldestTimestamp())
            << " sec\\n\"];" << std::endl;
  }

  for (size_t counter = 1; counter < frames_.size(); counter++) {
    CompactFrameID cfid = static_cast<CompactFrameID>(counter);
    TimeCacheInterfacePtr counter_frame = getFrame(cfid);
    if (!counter_frame) {
      if (current_time != TimePointZero) {
        mstream << "edge [style=invis];" << std::endl;
        mstream << " subgraph cluster_legend { style=bold; color=black; label =\"view_frames Result\";\\n";
        if (current_time != TimePointZero) {
          mstream << "\"Recorded at time: " << displayTimePoint(current_time)
                  << "\"[ shape=plaintext ] ;\\n ";
        }
        mstream << "}" << "->" << "\"" << frameIDs_reverse_[counter] << "\";" << std::endl;
      }
      continue;
    }

    CompactFrameID frame_id_num;
    if (counter_frame->getData(TimePointZero, temp)) {
      frame_id_num = temp.frame_id_;
    } else {
      frame_id_num = 0;
    }

    if (frameIDs_reverse_[frame_id_num] == "NO_PARENT") {
      mstream << "edge [style=invis];" << std::endl;
      mstream << " subgraph cluster_legend { style=bold; color=black; label =\"view_frames Result\";\\n";
      if (current_time != TimePointZero) {
        mstream << "\"Recorded at time: " << displayTimePoint(current_time)
                << "\"[ shape=plaintext ] ;\\n ";
      }
      mstream << "}" << "->" << "\"" << frameIDs_reverse_[counter] << "\";" << std::endl;
    }
  }

  mstream << "}";
  return mstream.str();
}

std::string BufferCore::_allFramesAsDot() const
{
  return _allFramesAsDot(TimePointZero);
}

void BufferCore::_chainAsVector(
  const std::string & target_frame, TimePoint target_time,
  const std::string & source_frame, TimePoint source_time,
  const std::string & fixed_frame,
  std::vector<std::string> & output) const
{
  std::string error_string;
  output.clear();

  std::unique_lock<std::mutex> lock(frame_mutex_);
  TransformAccum accum;

  CompactFrameID source_id = lookupFrameNumber(source_frame);
  CompactFrameID fixed_id = lookupFrameNumber(fixed_frame);
  CompactFrameID target_id = lookupFrameNumber(target_frame);

  std::vector<CompactFrameID> source_frame_chain;
  TF2Error retval = walkToTopParent(
    accum, source_time, fixed_id, source_id, &error_string, &source_frame_chain);

  if (retval != TF2Error::TF2_NO_ERROR) {
    switch (retval) {
      case TF2Error::TF2_CONNECTIVITY_ERROR: throw ConnectivityException(error_string);
      case TF2Error::TF2_EXTRAPOLATION_ERROR: throw ExtrapolationException(error_string);
      case TF2Error::TF2_LOOKUP_ERROR: throw LookupException(error_string);
      default:
        std::cerr << "Unknown error code: " << static_cast<int>(retval) << std::endl;
        assert(0);
    }
  }

  if (source_time != target_time) {
    std::vector<CompactFrameID> target_frame_chain;
    retval = walkToTopParent(
      accum, target_time, target_id, fixed_id, &error_string, &target_frame_chain);

    if (retval != TF2Error::TF2_NO_ERROR) {
      switch (retval) {
        case TF2Error::TF2_CONNECTIVITY_ERROR: throw ConnectivityException(error_string);
        case TF2Error::TF2_EXTRAPOLATION_ERROR: throw ExtrapolationException(error_string);
        case TF2Error::TF2_LOOKUP_ERROR: throw LookupException(error_string);
        default:
          std::cerr << "Unknown error code: " << static_cast<int>(retval) << std::endl;
          assert(0);
      }
    }

    size_t m = target_frame_chain.size();
    size_t n = source_frame_chain.size();
    while (m > 0u && n > 0u) {
      --m; --n;
      if (source_frame_chain[n] != target_frame_chain[m]) break;
    }
    if (n > 0u) {
      source_frame_chain.erase(source_frame_chain.begin() + (n - 1u), source_frame_chain.end());
    }
    if (m < target_frame_chain.size()) {
      for (size_t i = 0u; i <= m; ++i) {
        source_frame_chain.push_back(target_frame_chain[i]);
      }
    }
  }

  for (size_t i = 0u; i < source_frame_chain.size(); ++i) {
    output.push_back(lookupFrameString(source_frame_chain[i]));
  }
}

// Template instantiation for walkToTopParent
template TF2Error BufferCore::walkToTopParent<TransformAccum>(
  TransformAccum &, TimePoint, CompactFrameID, CompactFrameID,
  std::string *, std::vector<CompactFrameID> *) const;

template TF2Error BufferCore::walkToTopParent<CanTransformAccum>(
  CanTransformAccum &, TimePoint, CompactFrameID, CompactFrameID,
  std::string *, std::vector<CompactFrameID> *) const;

}  // namespace tf2_zmq
