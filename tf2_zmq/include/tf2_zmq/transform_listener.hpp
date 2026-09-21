#ifndef TF2_ZMQ__TRANSFORM_LISTENER_HPP_
#define TF2_ZMQ__TRANSFORM_LISTENER_HPP_

#include <memory>
#include <string>
#include <thread>

#include "buffer_core.hpp"
#include "visibility_control.h"

namespace tf2_zmq
{

/**
 * \brief Receives coordinate frame transform information via ZMQ.
 *
 * TransformListener opens ZMQ SUB sockets and receives
 * TFMessage (TransformStamped) messages serialized with protobuf.
 * It supports two endpoints:
 *   - A regular endpoint (default "tcp://localhost:5556") for dynamic transforms
 *   - A static endpoint (default "tcp://localhost:5557") for static transforms
 *
 * Received transforms are stored in the provided BufferCore.
 * Static transforms are stored with is_static=true, making them available
 * for all time queries.
 */
class TransformListener
{
public:
  /**
   * \brief Constructor
   * \param buffer The BufferCore to store received transforms
   * \param endpoint The ZMQ endpoint for dynamic transforms (e.g., "tcp://localhost:5556")
   * \param static_endpoint The ZMQ endpoint for static transforms (e.g., "tcp://localhost:5557")
   * \param spin_thread Whether to start a dedicated thread for receiving messages
   */
  TF2_ZMQ_PUBLIC
  explicit TransformListener(
    BufferCore & buffer,
    const std::string & endpoint = "tcp://localhost:5556",
    const std::string & static_endpoint = "tcp://localhost:5557",
    bool spin_thread = true);

  TF2_ZMQ_PUBLIC
  virtual ~TransformListener();

private:
  void subscriptionCallback(const std::string & serialized_data, bool is_static);
  void spin();

  BufferCore & buffer_;
  std::string endpoint_;
  std::string static_endpoint_;
  bool spin_thread_;
  std::unique_ptr<std::thread> dedicated_listener_thread_;
  bool running_;

  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace tf2_zmq

#endif  // TF2_ZMQ__TRANSFORM_LISTENER_HPP_
