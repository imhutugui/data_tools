#include "tf2_zmq/transform_broadcaster.hpp"

#include <string>
#include <vector>

#include <zmq.hpp>
#include "geometry_msgs/msg/TransformStamped.pb.h"
#include "tf2_msgs/msg/TFMessage.pb.h"

namespace tf2_zmq
{

class TransformBroadcaster::Impl
{
public:
  Impl(const std::string & endpoint)
    : context_(1), socket_(context_, zmq::socket_type::pub)
  {
    socket_.bind(endpoint);
  }

  void send(const geometry_msgs::msg::pb::TransformStamped & transform)
  {
    tf2_msgs::msg::pb::TFMessage msg;
    *msg.add_transforms() = transform;

    std::string serialized;
    msg.SerializeToString(&serialized);

    zmq::message_t zmq_msg(serialized.size());
    memcpy(zmq_msg.data(), serialized.data(), serialized.size());
    socket_.send(zmq_msg, zmq::send_flags::none);
  }

  void send(const std::vector<geometry_msgs::msg::pb::TransformStamped> & transforms)
  {
    tf2_msgs::msg::pb::TFMessage msg;
    for (const auto & t : transforms) {
      *msg.add_transforms() = t;
    }

    std::string serialized;
    msg.SerializeToString(&serialized);

    zmq::message_t zmq_msg(serialized.size());
    memcpy(zmq_msg.data(), serialized.data(), serialized.size());
    socket_.send(zmq_msg, zmq::send_flags::none);
  }

private:
  zmq::context_t context_;
  zmq::socket_t socket_;
};

TransformBroadcaster::TransformBroadcaster(const std::string & endpoint)
  : impl_(std::make_unique<Impl>(endpoint))
{}

TransformBroadcaster::~TransformBroadcaster() = default;

void TransformBroadcaster::sendTransform(const geometry_msgs::msg::pb::TransformStamped & transform)
{
  impl_->send(transform);
}

void TransformBroadcaster::sendTransform(
  const std::vector<geometry_msgs::msg::pb::TransformStamped> & transforms)
{
  impl_->send(transforms);
}

}  // namespace tf2_zmq
