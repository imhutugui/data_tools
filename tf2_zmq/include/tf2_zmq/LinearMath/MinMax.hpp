#ifndef TF2_ZMQ__LINEARMATH__MINMAX_HPP_
#define TF2_ZMQ__LINEARMATH__MINMAX_HPP_

#include "Scalar.hpp"

namespace tf2_zmq
{

template <class T>
TF2SIMD_FORCE_INLINE const T & tf2Min(const T & a, const T & b)
{
  return (a < b) ? a : b;
}

template <class T>
TF2SIMD_FORCE_INLINE const T & tf2Max(const T & a, const T & b)
{
  return (a > b) ? a : b;
}

}  // namespace tf2_zmq

#endif  // TF2_ZMQ__LINEARMATH__MINMAX_HPP_
