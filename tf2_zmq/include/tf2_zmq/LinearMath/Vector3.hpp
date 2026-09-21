/*
Copyright (c) 2003-2006 Gino van den Bergen / Erwin Coumans  http://continuousphysics.com/Bullet/

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the use of this software.
Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it freely,
subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not claim that you wrote the original software. If you use this software in a product, an acknowledgment in the product documentation would be appreciated but is not required.
2. Altered source versions must be plainly marked as such, and must not be misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
*/

#ifndef TF2_ZMQ__LINEARMATH__VECTOR3_HPP_
#define TF2_ZMQ__LINEARMATH__VECTOR3_HPP_

#include "Scalar.hpp"
#include "MinMax.hpp"

namespace tf2_zmq
{

class Vector3
{
public:
  tf2Scalar m_floats[4];

  Vector3() {}
  Vector3(const tf2Scalar & x, const tf2Scalar & y, const tf2Scalar & z)
  {
    m_floats[0] = x;
    m_floats[1] = y;
    m_floats[2] = z;
    m_floats[3] = tf2Scalar(0.);
  }

  Vector3 & operator+=(const Vector3 & v)
  {
    m_floats[0] += v.m_floats[0];
    m_floats[1] += v.m_floats[1];
    m_floats[2] += v.m_floats[2];
    return *this;
  }

  Vector3 & operator-=(const Vector3 & v)
  {
    m_floats[0] -= v.m_floats[0];
    m_floats[1] -= v.m_floats[1];
    m_floats[2] -= v.m_floats[2];
    return *this;
  }

  Vector3 & operator*=(const tf2Scalar & s)
  {
    m_floats[0] *= s;
    m_floats[1] *= s;
    m_floats[2] *= s;
    return *this;
  }

  Vector3 & operator/=(const tf2Scalar & s)
  {
    tf2FullAssert(s != tf2Scalar(0.0));
    return *this *= tf2Scalar(1.0) / s;
  }

  tf2Scalar dot(const Vector3 & v) const
  {
    return m_floats[0] * v.m_floats[0] + m_floats[1] * v.m_floats[1] + m_floats[2] * v.m_floats[2];
  }

  tf2Scalar length2() const { return dot(*this); }
  tf2Scalar length() const { return tf2Sqrt(length2()); }

  Vector3 & normalize() { return *this /= length(); }
  Vector3 normalized() const {
    tf2Scalar len = length();
    return Vector3(m_floats[0]/len, m_floats[1]/len, m_floats[2]/len);
  }

  Vector3 cross(const Vector3 & v) const
  {
    return Vector3(
      m_floats[1] * v.m_floats[2] - m_floats[2] * v.m_floats[1],
      m_floats[2] * v.m_floats[0] - m_floats[0] * v.m_floats[2],
      m_floats[0] * v.m_floats[1] - m_floats[1] * v.m_floats[0]);
  }

  Vector3 absolute() const
  {
    return Vector3(tf2Fabs(m_floats[0]), tf2Fabs(m_floats[1]), tf2Fabs(m_floats[2]));
  }

  void setInterpolate3(const Vector3 & v0, const Vector3 & v1, tf2Scalar rt)
  {
    tf2Scalar s = tf2Scalar(1.0) - rt;
    m_floats[0] = s * v0.m_floats[0] + rt * v1.m_floats[0];
    m_floats[1] = s * v0.m_floats[1] + rt * v1.m_floats[1];
    m_floats[2] = s * v0.m_floats[2] + rt * v1.m_floats[2];
  }

  Vector3 lerp(const Vector3 & v, const tf2Scalar & t) const
  {
    return Vector3(
      m_floats[0] + (v.m_floats[0] - m_floats[0]) * t,
      m_floats[1] + (v.m_floats[1] - m_floats[1]) * t,
      m_floats[2] + (v.m_floats[2] - m_floats[2]) * t);
  }

  const tf2Scalar & getX() const { return m_floats[0]; }
  const tf2Scalar & getY() const { return m_floats[1]; }
  const tf2Scalar & getZ() const { return m_floats[2]; }
  const tf2Scalar & x() const { return m_floats[0]; }
  const tf2Scalar & y() const { return m_floats[1]; }
  const tf2Scalar & z() const { return m_floats[2]; }

  void setX(tf2Scalar x) { m_floats[0] = x; }
  void setY(tf2Scalar y) { m_floats[1] = y; }
  void setZ(tf2Scalar z) { m_floats[2] = z; }
  void setW(tf2Scalar w) { m_floats[3] = w; }

  void setValue(const tf2Scalar & x, const tf2Scalar & y, const tf2Scalar & z)
  {
    m_floats[0] = x;
    m_floats[1] = y;
    m_floats[2] = z;
    m_floats[3] = tf2Scalar(0.);
  }

  void setZero() { setValue(tf2Scalar(0.), tf2Scalar(0.), tf2Scalar(0.)); }

  bool operator==(const Vector3 & other) const
  {
    return m_floats[0] == other.m_floats[0] &&
           m_floats[1] == other.m_floats[1] &&
           m_floats[2] == other.m_floats[2];
  }

  bool operator!=(const Vector3 & other) const { return !(*this == other); }

  tf2Scalar & operator[](int i) { return m_floats[i]; }
  const tf2Scalar & operator[](int i) const { return m_floats[i]; }
};

inline Vector3 operator+(const Vector3 & v1, const Vector3 & v2)
{
  return Vector3(v1.m_floats[0] + v2.m_floats[0],
                 v1.m_floats[1] + v2.m_floats[1],
                 v1.m_floats[2] + v2.m_floats[2]);
}

inline Vector3 operator-(const Vector3 & v1, const Vector3 & v2)
{
  return Vector3(v1.m_floats[0] - v2.m_floats[0],
                 v1.m_floats[1] - v2.m_floats[1],
                 v1.m_floats[2] - v2.m_floats[2]);
}

inline Vector3 operator-(const Vector3 & v)
{
  return Vector3(-v.m_floats[0], -v.m_floats[1], -v.m_floats[2]);
}

inline Vector3 operator*(const Vector3 & v, const tf2Scalar & s)
{
  return Vector3(v.m_floats[0] * s, v.m_floats[1] * s, v.m_floats[2] * s);
}

inline Vector3 operator*(const tf2Scalar & s, const Vector3 & v) { return v * s; }

inline Vector3 operator/(const Vector3 & v, const tf2Scalar & s)
{
  tf2FullAssert(s != tf2Scalar(0.0));
  return v * (tf2Scalar(1.0) / s);
}

}  // namespace tf2_zmq

#endif  // TF2_ZMQ__LINEARMATH__VECTOR3_HPP_
