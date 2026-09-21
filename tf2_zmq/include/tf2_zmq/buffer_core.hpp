#ifndef TF2_ZMQ__BUFFER_CORE_HPP_
#define TF2_ZMQ__BUFFER_CORE_HPP_

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "LinearMath/Transform.hpp"
#include "exceptions.hpp"
#include "time_cache.hpp"
#include "transform_storage.hpp"
#include "visibility_control.h"

// Forward declare protobuf types
namespace geometry_msgs {
namespace msg {
namespace pb {
class TransformStamped;
}  // namespace pb
}  // namespace msg
}  // namespace geometry_msgs

namespace tf2_zmq
{

enum TransformableResult
{
  TransformAvailable,
  TransformFailure,
};

typedef std::pair<TimePoint, CompactFrameID> P_TimeAndFrameID;
typedef uint64_t TransformableRequestHandle;

static constexpr Duration BUFFER_CORE_DEFAULT_CACHE_TIME = std::chrono::seconds(10);

class BufferCore
{
public:
  TF2_ZMQ_PUBLIC
  static const uint32_t MAX_GRAPH_DEPTH = 1000UL;

  TF2_ZMQ_PUBLIC
  explicit BufferCore(Duration cache_time_ = BUFFER_CORE_DEFAULT_CACHE_TIME);

  TF2_ZMQ_PUBLIC
  virtual ~BufferCore();

  TF2_ZMQ_PUBLIC
  void clear();

  TF2_ZMQ_PUBLIC
  bool setTransform(
    const geometry_msgs::msg::pb::TransformStamped & transform,
    const std::string & authority, bool is_static = false);

  TF2_ZMQ_PUBLIC
  geometry_msgs::msg::pb::TransformStamped
  lookupTransform(
    const std::string & target_frame, const std::string & source_frame,
    const TimePoint & time) const;

  TF2_ZMQ_PUBLIC
  geometry_msgs::msg::pb::TransformStamped
  lookupTransform(
    const std::string & target_frame, const TimePoint & target_time,
    const std::string & source_frame, const TimePoint & source_time,
    const std::string & fixed_frame) const;

  TF2_ZMQ_PUBLIC
  bool canTransform(
    const std::string & target_frame, const std::string & source_frame,
    const TimePoint & time, std::string * error_msg = nullptr) const;

  TF2_ZMQ_PUBLIC
  bool canTransform(
    const std::string & target_frame, const TimePoint & target_time,
    const std::string & source_frame, const TimePoint & source_time,
    const std::string & fixed_frame, std::string * error_msg = nullptr) const;

  TF2_ZMQ_PUBLIC
  std::vector<std::string> getAllFrameNames() const;

  TF2_ZMQ_PUBLIC
  std::string allFramesAsYAML(TimePoint current_time) const;

  TF2_ZMQ_PUBLIC
  std::string allFramesAsYAML() const;

  TF2_ZMQ_PUBLIC
  std::string allFramesAsString() const;

  using TransformableCallback = std::function<
    void (TransformableRequestHandle request_handle, const std::string & target_frame,
    const std::string & source_frame,
    TimePoint time, TransformableResult result)>;

  TF2_ZMQ_PUBLIC
  TransformableRequestHandle addTransformableRequest(
    const TransformableCallback & cb,
    const std::string & target_frame,
    const std::string & source_frame,
    TimePoint time);

  TF2_ZMQ_PUBLIC
  void cancelTransformableRequest(TransformableRequestHandle handle);

  TF2_ZMQ_PUBLIC
  void setUsingDedicatedThread(bool value) { using_dedicated_thread_ = value; }

  TF2_ZMQ_PUBLIC
  bool isUsingDedicatedThread() const { return using_dedicated_thread_; }

  TF2_ZMQ_PUBLIC
  bool _frameExists(const std::string & frame_id_str) const;

  TF2_ZMQ_PUBLIC
  bool _getParent(const std::string & frame_id, TimePoint time, std::string & parent) const;

  TF2_ZMQ_PUBLIC
  void _getFrameStrings(std::vector<std::string> & ids) const;

  TF2_ZMQ_PUBLIC
  CompactFrameID _lookupFrameNumber(const std::string & frameid_str) const
  {
    return lookupFrameNumber(frameid_str);
  }

  TF2_ZMQ_PUBLIC
  CompactFrameID _lookupOrInsertFrameNumber(const std::string & frameid_str)
  {
    return lookupOrInsertFrameNumber(frameid_str);
  }

  TF2_ZMQ_PUBLIC
  Duration getCacheLength() { return cache_time_; }

  TF2_ZMQ_PUBLIC
  std::string _allFramesAsDot(TimePoint current_time) const;

  TF2_ZMQ_PUBLIC
  std::string _allFramesAsDot() const;

  TF2_ZMQ_PUBLIC
  void _chainAsVector(
    const std::string & target_frame, TimePoint target_time,
    const std::string & source_frame, TimePoint source_time,
    const std::string & fixed_frame,
    std::vector<std::string> & output) const;

private:
  typedef std::vector<TimeCacheInterfacePtr> V_TimeCacheInterface;
  V_TimeCacheInterface frames_;
  mutable std::mutex frame_mutex_;

  typedef std::unordered_map<std::string, CompactFrameID> M_StringToCompactFrameID;
  M_StringToCompactFrameID frameIDs_;
  std::vector<std::string> frameIDs_reverse_;
  std::map<CompactFrameID, std::string> frame_authority_;

  Duration cache_time_;

  typedef uint32_t TransformableCallbackHandle;
  typedef std::unordered_map<TransformableCallbackHandle, TransformableCallback> M_TransformableCallback;
  M_TransformableCallback transformable_callbacks_;
  uint32_t transformable_callbacks_counter_;
  std::mutex transformable_callbacks_mutex_;

  struct TransformableRequest
  {
    TimePoint time;
    TransformableRequestHandle request_handle;
    TransformableCallbackHandle cb_handle;
    CompactFrameID target_id;
    CompactFrameID source_id;
    std::string target_string;
    std::string source_string;
  };
  typedef std::vector<TransformableRequest> V_TransformableRequest;
  V_TransformableRequest transformable_requests_;
  std::mutex transformable_requests_mutex_;
  uint64_t transformable_requests_counter_;

  bool using_dedicated_thread_;

  std::string allFramesAsStringNoLock() const;

  bool setTransformImpl(
    const Transform & transform_in, const std::string frame_id,
    const std::string child_frame_id, const TimePoint stamp,
    const std::string & authority, bool is_static);

  void lookupTransformImpl(
    const std::string & target_frame, const std::string & source_frame,
    const TimePoint & time_in, Transform & transform, TimePoint & time_out) const;

  void lookupTransformImpl(
    const std::string & target_frame, const TimePoint & target_time,
    const std::string & source_frame, const TimePoint & source_time,
    const std::string & fixed_frame, Transform & transform, TimePoint & time_out) const;

  TimeCacheInterfacePtr getFrame(CompactFrameID c_frame_id) const;
  TimeCacheInterfacePtr allocateFrame(CompactFrameID cfid, bool is_static);

  CompactFrameID validateFrameId(
    const char * function_name_arg,
    const std::string & frame_id,
    std::string * error_msg) const;

  CompactFrameID validateFrameId(
    const char * function_name_arg,
    const std::string & frame_id) const;

  CompactFrameID lookupFrameNumber(const std::string & frameid_str) const;
  CompactFrameID lookupOrInsertFrameNumber(const std::string & frameid_str);
  const std::string & lookupFrameString(CompactFrameID frame_id_num) const;

  void createConnectivityErrorString(
    CompactFrameID source_frame, CompactFrameID target_frame,
    std::string * out) const;

  TF2Error getLatestCommonTime(
    CompactFrameID target_frame, CompactFrameID source_frame,
    TimePoint & time, std::string * error_string) const;

  template<typename F>
  TF2Error walkToTopParent(
    F & f, TimePoint time, CompactFrameID target_id,
    CompactFrameID source_id, std::string * error_string,
    std::vector<CompactFrameID> * frame_chain) const;

  void testTransformableRequests();

  bool canTransformInternal(
    CompactFrameID target_id, CompactFrameID source_id,
    const TimePoint & time, std::string * error_msg) const;
};

}  // namespace tf2_zmq

#endif  // TF2_ZMQ__BUFFER_CORE_HPP_
