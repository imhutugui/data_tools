#ifndef TF2_ZMQ__LINEARMATH__QUADWORD_HPP_
#define TF2_ZMQ__LINEARMATH__QUADWORD_HPP_

#include "Scalar.hpp"

namespace tf2_zmq
{

class QuadWord
{
public:
  QuadWord() {}
  QuadWord(const tf2Scalar & x, const tf2Scalar & y, const tf2Scalar & z, const tf2Scalar & w)
  {
    m_floats[0] = x;
    m_floats[1] = y;
    m_floats[2] = z;
    m_floats[3] = w;
  }

  tf2Scalar x() const { return m_floats[0]; }
  tf2Scalar y() const { return m_floats[1]; }
  tf2Scalar z() const { return m_floats[2]; }
  tf2Scalar w() const { return m_floats[3]; }

  tf2Scalar getX() const { return m_floats[0]; }
  tf2Scalar getY() const { return m_floats[1]; }
  tf2Scalar getZ() const { return m_floats[2]; }
  tf2Scalar getW() const { return m_floats[3]; }

  void setValue(const tf2Scalar & x, const tf2Scalar & y, const tf2Scalar & z, const tf2Scalar & w)
  {
    m_floats[0] = x;
    m_floats[1] = y;
    m_floats[2] = z;
    m_floats[3] = w;
  }

  tf2Scalar m_floats[4];
};

}  // namespace tf2_zmq

#endif  // TF2_ZMQ__LINEARMATH__QUADWORD_HPP_
