#include "tf2_zmq/static_transform_broadcaster.hpp"

#include <string>
#include <vector>

#include <zmq.hpp>
#include "geometry_msgs/msg/TransformStamped.pb.h"
#include "tf2_msgs/msg/TFMessage.pb.h"

namespace tf2_zmq
{

class StaticTransformBroadcaster::Impl
{
public:
  Impl(const std::string & endpoint)
    : context_(1), socket_(context_, zmq::socket_type::pub)
  {
    socket_.bind(endpoint);
  }

  void send(const geometry_msgs::msg::pb::TransformStamped & transform)
  {
    // Accumulate: overwrite existing transform with same child_frame_id
    bool match_found = false;
    for (int i = 0; i < net_message_.transforms_size(); ++i) {
      if (net_message_.transforms(i).child_frame_id() == transform.child_frame_id()) {
        *net_message_.mutable_transforms(i) = transform;
        match_found = true;
        break;
      }
    }
    if (!match_found) {
      *net_message_.add_transforms() = transform;
    }

    // Publish the complete accumulated message
    std::string serialized;
    net_message_.SerializeToString(&serialized);

    zmq::message_t zmq_msg(serialized.size());
    memcpy(zmq_msg.data(), serialized.data(), serialized.size());
    socket_.send(zmq_msg, zmq::send_flags::none);
  }

  void send(const std::vector<geometry_msgs::msg::pb::TransformStamped> & transforms)
  {
    for (const auto & t : transforms) {
      bool match_found = false;
      for (int i = 0; i < net_message_.transforms_size(); ++i) {
        if (net_message_.transforms(i).child_frame_id() == t.child_frame_id()) {
          *net_message_.mutable_transforms(i) = t;
          match_found = true;
          break;
        }
      }
      if (!match_found) {
        *net_message_.add_transforms() = t;
      }
    }

    std::string serialized;
    net_message_.SerializeToString(&serialized);

    zmq::message_t zmq_msg(serialized.size());
    memcpy(zmq_msg.data(), serialized.data(), serialized.size());
    socket_.send(zmq_msg, zmq::send_flags::none);
  }

private:
  zmq::context_t context_;
  zmq::socket_t socket_;
  tf2_msgs::msg::pb::TFMessage net_message_;  // accumulated static transforms
};

StaticTransformBroadcaster::StaticTransformBroadcaster(const std::string & endpoint)
  : impl_(std::make_unique<Impl>(endpoint))
{}

StaticTransformBroadcaster::~StaticTransformBroadcaster() = default;

void StaticTransformBroadcaster::sendTransform(
  const geometry_msgs::msg::pb::TransformStamped & transform)
{
  impl_->send(transform);
}

void StaticTransformBroadcaster::sendTransform(
  const std::vector<geometry_msgs::msg::pb::TransformStamped> & transforms)
{
  impl_->send(transforms);
}

}  // namespace tf2_zmq
