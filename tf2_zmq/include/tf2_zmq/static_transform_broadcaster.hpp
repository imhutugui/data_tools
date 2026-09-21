#ifndef TF2_ZMQ__STATIC_TRANSFORM_BROADCASTER_HPP_
#define TF2_ZMQ__STATIC_TRANSFORM_BROADCASTER_HPP_

#include <memory>
#include <string>
#include <vector>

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

/**
 * \brief Publishes static coordinate frame transform information via ZMQ.
 *
 * StaticTransformBroadcaster opens a ZMQ PUB socket on a dedicated endpoint
 * (default "tcp://*:5557") and publishes static TransformStamped messages
 * serialized with protobuf.
 *
 * Like the ROS2 tf2_ros::StaticTransformBroadcaster, it accumulates all
 * previously sent static transforms and re-publishes the full set whenever
 * a new transform is added, so that late-joining listeners receive the
 * complete static transform tree.
 *
 * The corresponding listener (TransformListener) subscribes to this endpoint
 * and calls BufferCore::setTransform(..., is_static=true) so static transforms
 * remain available for all time queries.
 */
class StaticTransformBroadcaster
{
public:
  /**
   * \brief Constructor
   * \param endpoint The ZMQ endpoint to publish on (e.g., "tcp://*:5557")
   */
  TF2_ZMQ_PUBLIC
  explicit StaticTransformBroadcaster(const std::string & endpoint = "tcp://*:5557");

  TF2_ZMQ_PUBLIC
  virtual ~StaticTransformBroadcaster();

  /**
   * \brief Send a single static transform
   *
   * The transform is accumulated in an internal message so that late-joining
   * subscribers receive the complete set of static transforms.
   */
  TF2_ZMQ_PUBLIC
  void sendTransform(const geometry_msgs::msg::pb::TransformStamped & transform);

  /**
   * \brief Send multiple static transforms
   *
   * All transforms are accumulated. Previously sent static transforms with
   * the same child_frame_id are overwritten.
   */
  TF2_ZMQ_PUBLIC
  void sendTransform(const std::vector<geometry_msgs::msg::pb::TransformStamped> & transforms);

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace tf2_zmq

#endif  // TF2_ZMQ__STATIC_TRANSFORM_BROADCASTER_HPP_
