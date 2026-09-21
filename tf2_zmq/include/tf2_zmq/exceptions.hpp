#ifndef TF2_ZMQ__EXCEPTIONS_HPP_
#define TF2_ZMQ__EXCEPTIONS_HPP_

#include <cstdint>
#include <stdexcept>
#include <string>

#include "visibility_control.h"

namespace tf2_zmq
{

enum class TF2Error : std::uint8_t
{
  TF2_NO_ERROR = 0,
  TF2_LOOKUP_ERROR = 1,
  TF2_CONNECTIVITY_ERROR = 2,
  TF2_EXTRAPOLATION_ERROR = 3,
  TF2_INVALID_ARGUMENT_ERROR = 4,
  TF2_TIMEOUT_ERROR = 5,
  TF2_TRANSFORM_ERROR = 6,
};

class TransformException : public std::runtime_error
{
public:
  TF2_ZMQ_PUBLIC
  explicit TransformException(const std::string & errorDescription)
    : std::runtime_error(errorDescription) {}
};

class ConnectivityException : public TransformException
{
public:
  TF2_ZMQ_PUBLIC
  explicit ConnectivityException(const std::string & errorDescription)
    : TransformException(errorDescription) {}
};

class LookupException : public TransformException
{
public:
  TF2_ZMQ_PUBLIC
  explicit LookupException(const std::string & errorDescription)
    : TransformException(errorDescription) {}
};

class ExtrapolationException : public TransformException
{
public:
  TF2_ZMQ_PUBLIC
  explicit ExtrapolationException(const std::string & errorDescription)
    : TransformException(errorDescription) {}
};

class InvalidArgumentException : public TransformException
{
public:
  TF2_ZMQ_PUBLIC
  explicit InvalidArgumentException(const std::string & errorDescription)
    : TransformException(errorDescription) {}
};

class TimeoutException : public TransformException
{
public:
  TF2_ZMQ_PUBLIC
  explicit TimeoutException(const std::string & errorDescription)
    : TransformException(errorDescription) {}
};

}  // namespace tf2_zmq

#endif  // TF2_ZMQ__EXCEPTIONS_HPP_
