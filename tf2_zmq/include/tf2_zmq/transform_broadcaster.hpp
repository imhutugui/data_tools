#ifndef TF2_ZMQ__TRANSFORM_BROADCASTER_HPP_
#define TF2_ZMQ__TRANSFORM_BROADCASTER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "visibility_control.h"

// Forward declare protobuf and zmq types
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
 * \brief Publishes coordinate frame transform information via ZMQ.
 *
 * TransformBroadcaster opens a ZMQ PUB socket and publishes
 * TransformStamped messages serialized with protobuf.
 */
class TransformBroadcaster
{
public:
  /**
   * \brief Constructor
   * \param endpoint The ZMQ endpoint to publish on (e.g., "tcp://*:5556")
   */
  TF2_ZMQ_PUBLIC
  explicit TransformBroadcaster(const std::string & endpoint = "tcp://*:5556");

  TF2_ZMQ_PUBLIC
  virtual ~TransformBroadcaster();

  /**
   * \brief Send a single transform
   */
  TF2_ZMQ_PUBLIC
  void sendTransform(const geometry_msgs::msg::pb::TransformStamped & transform);

  /**
   * \brief Send multiple transforms
   */
  TF2_ZMQ_PUBLIC
  void sendTransform(const std::vector<geometry_msgs::msg::pb::TransformStamped> & transforms);

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace tf2_zmq

#endif  // TF2_ZMQ__TRANSFORM_BROADCASTER_HPP_
