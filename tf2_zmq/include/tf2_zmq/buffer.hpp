#ifndef TF2_ZMQ__BUFFER_HPP_
#define TF2_ZMQ__BUFFER_HPP_

#include <memory>
#include <string>

#include "buffer_core.hpp"
#include "transform_listener.hpp"
#include "visibility_control.h"

namespace tf2_zmq
{

/**
 * \brief Standard implementation of a transform buffer with ZMQ communication.
 *
 * Inherits from BufferCore and provides a TransformListener
 * to receive both dynamic and static transforms from ZMQ endpoints.
 *
 * Usage:
 *   Buffer buffer;
 *   // Buffer automatically listens and stores transforms
 *   auto transform = buffer.lookupTransform("target_frame", "source_frame", tf2_zmq::TimePointZero);
 */
class Buffer : public BufferCore
{
public:
  using SharedPtr = std::shared_ptr<Buffer>;

  /**
   * \brief Constructor
   * \param cache_time How long to keep a history of transforms
   * \param listen_endpoint The ZMQ endpoint for dynamic transforms (default: "tcp://localhost:5556")
   * \param static_endpoint The ZMQ endpoint for static transforms (default: "tcp://localhost:5557")
   * \param spin_thread Whether to start a dedicated listener thread
   */
  TF2_ZMQ_PUBLIC
  explicit Buffer(
    Duration cache_time = BUFFER_CORE_DEFAULT_CACHE_TIME,
    const std::string & listen_endpoint = "tcp://localhost:5556",
    const std::string & static_endpoint = "tcp://localhost:5557",
    bool spin_thread = true);

  TF2_ZMQ_PUBLIC
  virtual ~Buffer() = default;

private:
  std::unique_ptr<TransformListener> listener_;
};

}  // namespace tf2_zmq

#endif  // TF2_ZMQ__BUFFER_HPP_
