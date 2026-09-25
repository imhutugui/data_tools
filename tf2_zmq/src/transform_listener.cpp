#include "tf2_zmq/transform_listener.hpp"

#include <chrono>
#include <string>
#include <thread>
#include <vector>

#include <zmq.hpp>
#include "geometry_msgs/msg/TransformStamped.pb.h"
#include "tf2_msgs/msg/TFMessage.pb.h"
#include "datatools_logging.hpp"

namespace tf2_zmq
{

class TransformListener::Impl
{
public:
  Impl(const std::string & endpoint, const std::string & static_endpoint)
    : context_(1),
      socket_(context_, zmq::socket_type::sub),
      static_socket_(context_, zmq::socket_type::sub)
  {
    // Dynamic transforms endpoint
    socket_.connect(endpoint);
    socket_.set(zmq::sockopt::subscribe, "");

    // Static transforms endpoint
    static_socket_.connect(static_endpoint);
    static_socket_.set(zmq::sockopt::subscribe, "");

    // Store for poll items
    items_[0].socket = socket_;
    items_[0].events = ZMQ_POLLIN;
    items_[1].socket = static_socket_;
    items_[1].events = ZMQ_POLLIN;
  }

  /**
   * \brief Poll both sockets and return data from whichever has a message.
   * \param data_out The received message data
   * \param is_static_out Set to true if data came from the static endpoint
   * \return true if a message was received
   */
  bool receive(std::string & data_out, bool & is_static_out)
  {
    zmq::poll(&items_[0], 2, std::chrono::milliseconds(100));

    if (items_[0].revents & ZMQ_POLLIN) {
      zmq::message_t zmq_msg;
      auto result = socket_.recv(zmq_msg, zmq::recv_flags::none);
      if (result) {
        data_out.assign(static_cast<const char *>(zmq_msg.data()), zmq_msg.size());
        is_static_out = false;
        return true;
      }
    }

    if (items_[1].revents & ZMQ_POLLIN) {
      zmq::message_t zmq_msg;
      auto result = static_socket_.recv(zmq_msg, zmq::recv_flags::none);
      if (result) {
        data_out.assign(static_cast<const char *>(zmq_msg.data()), zmq_msg.size());
        is_static_out = true;
        return true;
      }
    }

    return false;
  }

private:
  zmq::context_t context_;
  zmq::socket_t socket_;
  zmq::socket_t static_socket_;
  zmq::pollitem_t items_[2];
};

TransformListener::TransformListener(
  BufferCore & buffer,
  const std::string & endpoint,
  const std::string & static_endpoint,
  bool spin_thread)
: buffer_(buffer),
  endpoint_(endpoint),
  static_endpoint_(static_endpoint),
  spin_thread_(spin_thread),
  running_(false),
  impl_(std::make_unique<Impl>(endpoint, static_endpoint))
{
  if (spin_thread_) {
    running_ = true;
    dedicated_listener_thread_ = std::make_unique<std::thread>(&TransformListener::spin, this);
    buffer_.setUsingDedicatedThread(true);
  }
}

TransformListener::~TransformListener()
{
  running_ = false;
  if (dedicated_listener_thread_ && dedicated_listener_thread_->joinable()) {
    dedicated_listener_thread_->join();
  }
}

void TransformListener::subscriptionCallback(
  const std::string & serialized_data, bool is_static)
{
  tf2_msgs::msg::pb::TFMessage msg;
  if (!msg.ParseFromString(serialized_data)) {
    LOG(E, "Failed to parse TFMessage from ZMQ data");
    return;
  }

  for (int i = 0; i < msg.transforms_size(); ++i) {
    const auto & transform = msg.transforms(i);
    buffer_.setTransform(transform, "zmq_listener", is_static);
  }
}

void TransformListener::spin()
{
  while (running_) {
    std::string data;
    bool is_static = false;
    if (impl_->receive(data, is_static)) {
      subscriptionCallback(data, is_static);
    }
  }
}

}  // namespace tf2_zmq
