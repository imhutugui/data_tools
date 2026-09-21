#include "tf2_zmq/buffer.hpp"

namespace tf2_zmq
{

Buffer::Buffer(
  Duration cache_time,
  const std::string & listen_endpoint,
  const std::string & static_endpoint,
  bool spin_thread)
: BufferCore(cache_time)
{
  if (spin_thread) {
    listener_ = std::make_unique<TransformListener>(
      static_cast<BufferCore &>(*this),
      listen_endpoint,
      static_endpoint,
      true);
  }
}

}  // namespace tf2_zmq
