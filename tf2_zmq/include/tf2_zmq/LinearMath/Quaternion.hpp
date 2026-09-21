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

#ifndef TF2_ZMQ__LINEARMATH__QUATERNION_HPP_
#define TF2_ZMQ__LINEARMATH__QUATERNION_HPP_

#include "Vector3.hpp"
#include "QuadWord.hpp"

namespace tf2_zmq
{

class Quaternion : public QuadWord
{
public:
  Quaternion() {}
  Quaternion(const tf2Scalar & x, const tf2Scalar & y, const tf2Scalar & z, const tf2Scalar & w)
    : QuadWord(x, y, z, w) {}
  Quaternion(const Vector3 & axis, const tf2Scalar & angle)
  {
    setRotation(axis, angle);
  }

  void setRotation(const Vector3 & axis, const tf2Scalar & angle)
  {
    tf2Scalar d = axis.length();
    tf2Scalar s = tf2Sin(angle * tf2Scalar(0.5)) / d;
    setValue(axis.x() * s, axis.y() * s, axis.z() * s, tf2Cos(angle * tf2Scalar(0.5)));
  }

  void setEuler(const tf2Scalar & yaw, const tf2Scalar & pitch, const tf2Scalar & roll)
  {
    tf2Scalar halfYaw = tf2Scalar(yaw) * tf2Scalar(0.5);
    tf2Scalar halfPitch = tf2Scalar(pitch) * tf2Scalar(0.5);
    tf2Scalar halfRoll = tf2Scalar(roll) * tf2Scalar(0.5);
    tf2Scalar cosYaw = tf2Cos(halfYaw);
    tf2Scalar sinYaw = tf2Sin(halfYaw);
    tf2Scalar cosPitch = tf2Cos(halfPitch);
    tf2Scalar sinPitch = tf2Sin(halfPitch);
    tf2Scalar cosRoll = tf2Cos(halfRoll);
    tf2Scalar sinRoll = tf2Sin(halfRoll);
    setValue(
      cosRoll * sinPitch * cosYaw + sinRoll * cosPitch * sinYaw,
      cosRoll * cosPitch * sinYaw - sinRoll * sinPitch * cosYaw,
      sinRoll * cosPitch * cosYaw - cosRoll * sinPitch * sinYaw,
      cosRoll * cosPitch * cosYaw + sinRoll * sinPitch * sinYaw);
  }

  void setRPY(const tf2Scalar & roll, const tf2Scalar & pitch, const tf2Scalar & yaw)
  {
    tf2Scalar halfYaw = tf2Scalar(yaw) * tf2Scalar(0.5);
    tf2Scalar halfPitch = tf2Scalar(pitch) * tf2Scalar(0.5);
    tf2Scalar halfRoll = tf2Scalar(roll) * tf2Scalar(0.5);
    tf2Scalar cosYaw = tf2Cos(halfYaw);
    tf2Scalar sinYaw = tf2Sin(halfYaw);
    tf2Scalar cosPitch = tf2Cos(halfPitch);
    tf2Scalar sinPitch = tf2Sin(halfPitch);
    tf2Scalar cosRoll = tf2Cos(halfRoll);
    tf2Scalar sinRoll = tf2Sin(halfRoll);
    setValue(
      sinRoll * cosPitch * cosYaw - cosRoll * sinPitch * sinYaw,
      cosRoll * sinPitch * cosYaw + sinRoll * cosPitch * sinYaw,
      cosRoll * cosPitch * sinYaw - sinRoll * sinPitch * cosYaw,
      cosRoll * cosPitch * cosYaw + sinRoll * sinPitch * sinYaw);
  }

  Quaternion & operator+=(const Quaternion & q)
  {
    m_floats[0] += q.x(); m_floats[1] += q.y();
    m_floats[2] += q.z(); m_floats[3] += q.w();
    return *this;
  }

  Quaternion & operator-=(const Quaternion & q)
  {
    m_floats[0] -= q.x(); m_floats[1] -= q.y();
    m_floats[2] -= q.z(); m_floats[3] -= q.w();
    return *this;
  }

  Quaternion & operator*=(const tf2Scalar & s)
  {
    m_floats[0] *= s; m_floats[1] *= s;
    m_floats[2] *= s; m_floats[3] *= s;
    return *this;
  }

  Quaternion & operator*=(const Quaternion & q)
  {
    setValue(
      m_floats[3] * q.x() + m_floats[0] * q.w() + m_floats[1] * q.z() - m_floats[2] * q.y(),
      m_floats[3] * q.y() + m_floats[1] * q.w() + m_floats[2] * q.x() - m_floats[0] * q.z(),
      m_floats[3] * q.z() + m_floats[2] * q.w() + m_floats[0] * q.y() - m_floats[1] * q.x(),
      m_floats[3] * q.w() - m_floats[0] * q.x() - m_floats[1] * q.y() - m_floats[2] * q.z());
    return *this;
  }

  tf2Scalar dot(const Quaternion & q) const
  {
    return m_floats[0] * q.x() + m_floats[1] * q.y() +
           m_floats[2] * q.z() + m_floats[3] * q.w();
  }

  tf2Scalar length2() const { return dot(*this); }
  tf2Scalar length() const { return tf2Sqrt(length2()); }
  Quaternion & normalize() { return *this /= length(); }
  Quaternion normalized() const { return *this / length(); }

  Quaternion operator*(const tf2Scalar & s) const
  {
    return Quaternion(x() * s, y() * s, z() * s, w() * s);
  }

  Quaternion operator/(const tf2Scalar & s) const
  {
    tf2Assert(s != tf2Scalar(0.0));
    return *this * (tf2Scalar(1.0) / s);
  }

  Quaternion & operator/=(const tf2Scalar & s)
  {
    tf2Assert(s != tf2Scalar(0.0));
    return *this *= tf2Scalar(1.0) / s;
  }

  tf2Scalar angle(const Quaternion & q) const
  {
    tf2Scalar s = tf2Sqrt(length2() * q.length2());
    tf2Assert(s != tf2Scalar(0.0));
    return tf2Acos(dot(q) / s);
  }

  tf2Scalar getAngle() const
  {
    return tf2Scalar(2.) * tf2Acos(m_floats[3]);
  }

  Vector3 getAxis() const
  {
    tf2Scalar s_squared = tf2Scalar(1.) - tf2Pow(m_floats[3], tf2Scalar(2.));
    if (s_squared < tf2Scalar(10.) * TF2SIMD_EPSILON)
      return Vector3(1.0, 0.0, 0.0);
    tf2Scalar s = tf2Sqrt(s_squared);
    return Vector3(m_floats[0] / s, m_floats[1] / s, m_floats[2] / s);
  }

  Quaternion inverse() const
  {
    return Quaternion(-m_floats[0], -m_floats[1], -m_floats[2], m_floats[3]);
  }

  Quaternion operator+(const Quaternion & q2) const
  {
    return Quaternion(x() + q2.x(), y() + q2.y(), z() + q2.z(), w() + q2.w());
  }

  Quaternion operator-(const Quaternion & q2) const
  {
    return Quaternion(x() - q2.x(), y() - q2.y(), z() - q2.z(), w() - q2.w());
  }

  Quaternion operator-() const
  {
    return Quaternion(-x(), -y(), -z(), -w());
  }

  Quaternion slerp(const Quaternion & q, const tf2Scalar & t) const
  {
    tf2Scalar theta = angle(q) / tf2Scalar(2.0);
    if (theta != tf2Scalar(0.0)) {
      tf2Scalar d = tf2Scalar(1.0) / tf2Sin(theta);
      tf2Scalar s0 = tf2Sin((tf2Scalar(1.0) - t) * theta);
      tf2Scalar s1 = tf2Sin(t * theta);
      return Quaternion(
        (m_floats[0] * s0 + q.x() * s1) * d,
        (m_floats[1] * s0 + q.y() * s1) * d,
        (m_floats[2] * s0 + q.z() * s1) * d,
        (m_floats[3] * s0 + q.w() * s1) * d);
    }
    return *this;
  }

  static const Quaternion & getIdentity()
  {
    static const Quaternion identityQuat(tf2Scalar(0.), tf2Scalar(0.), tf2Scalar(0.), tf2Scalar(1.));
    return identityQuat;
  }

  static Quaternion createFromRPY(const tf2Scalar & roll, const tf2Scalar & pitch, const tf2Scalar & yaw)
  {
    Quaternion q;
    q.setRPY(roll, pitch, yaw);
    return q;
  }
};

inline Quaternion operator*(const Quaternion & q1, const Quaternion & q2)
{
  return Quaternion(
    q1.w() * q2.x() + q1.x() * q2.w() + q1.y() * q2.z() - q1.z() * q2.y(),
    q1.w() * q2.y() + q1.y() * q2.w() + q1.z() * q2.x() - q1.x() * q2.z(),
    q1.w() * q2.z() + q1.z() * q2.w() + q1.x() * q2.y() - q1.y() * q2.x(),
    q1.w() * q2.w() - q1.x() * q2.x() - q1.y() * q2.y() - q1.z() * q2.z());
}

inline Quaternion operator*(const Quaternion & q, const Vector3 & w)
{
  return Quaternion(
    q.w() * w.x() + q.y() * w.z() - q.z() * w.y(),
    q.w() * w.y() + q.z() * w.x() - q.x() * w.z(),
    q.w() * w.z() + q.x() * w.y() - q.y() * w.x(),
    -q.x() * w.x() - q.y() * w.y() - q.z() * w.z());
}

inline bool operator==(const Quaternion & q1, const Quaternion & q2)
{
  return q1.x() == q2.x() && q1.y() == q2.y() && q1.z() == q2.z() && q1.w() == q2.w();
}

inline Quaternion slerp(const Quaternion & q1, const Quaternion & q2, const tf2Scalar & t)
{
  return q1.slerp(q2, t);
}

inline Vector3 quatRotate(const Quaternion & rotation, const Vector3 & v)
{
  Quaternion q = rotation * v;
  q *= rotation.inverse();
  return Vector3(q.getX(), q.getY(), q.getZ());
}

}  // namespace tf2_zmq

#endif  // TF2_ZMQ__LINEARMATH__QUATERNION_HPP_
