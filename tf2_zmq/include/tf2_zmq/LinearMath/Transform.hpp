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

#ifndef TF2_ZMQ__LINEARMATH__TRANSFORM_HPP_
#define TF2_ZMQ__LINEARMATH__TRANSFORM_HPP_

#include "Matrix3x3.hpp"

namespace tf2_zmq
{

class Transform
{
  Matrix3x3 m_basis;
  Vector3 m_origin;

public:
  Transform() {}
  explicit Transform(const Quaternion & q,
                     const Vector3 & c = Vector3(tf2Scalar(0), tf2Scalar(0), tf2Scalar(0)))
    : m_basis(q), m_origin(c) {}
  explicit Transform(const Matrix3x3 & b,
                     const Vector3 & c = Vector3(tf2Scalar(0), tf2Scalar(0), tf2Scalar(0)))
    : m_basis(b), m_origin(c) {}
  Transform(const Transform & other)
    : m_basis(other.m_basis), m_origin(other.m_origin) {}

  Transform & operator=(const Transform & other)
  {
    m_basis = other.m_basis;
    m_origin = other.m_origin;
    return *this;
  }

  Vector3 operator()(const Vector3 & x) const
  {
    return Vector3(
      m_basis[0].dot(x) + m_origin.x(),
      m_basis[1].dot(x) + m_origin.y(),
      m_basis[2].dot(x) + m_origin.z());
  }

  Vector3 operator*(const Vector3 & x) const { return (*this)(x); }
  Quaternion operator*(const Quaternion & q) const { return getRotation() * q; }

  Matrix3x3 & getBasis() { return m_basis; }
  const Matrix3x3 & getBasis() const { return m_basis; }
  Vector3 & getOrigin() { return m_origin; }
  const Vector3 & getOrigin() const { return m_origin; }

  Quaternion getRotation() const
  {
    Quaternion q;
    m_basis.getRotation(q);
    return q;
  }

  void setOrigin(const Vector3 & origin) { m_origin = origin; }
  void setBasis(const Matrix3x3 & basis) { m_basis = basis; }
  void setRotation(const Quaternion & q) { m_basis.setRotation(q); }

  void setIdentity()
  {
    m_basis.setIdentity();
    m_origin.setValue(tf2Scalar(0.0), tf2Scalar(0.0), tf2Scalar(0.0));
  }

  Transform & operator*=(const Transform & t)
  {
    m_origin += m_basis * t.m_origin;
    m_basis *= t.m_basis;
    return *this;
  }

  Transform inverse() const
  {
    Matrix3x3 inv = m_basis.transpose();
    return Transform(inv, inv * -m_origin);
  }

  Transform operator*(const Transform & t) const
  {
    return Transform(m_basis * t.m_basis, (*this)(t.m_origin));
  }

  static const Transform & getIdentity()
  {
    static const Transform identityTransform(Matrix3x3::getIdentity());
    return identityTransform;
  }
};

inline bool operator==(const Transform & t1, const Transform & t2)
{
  return t1.getBasis() == t2.getBasis() && t1.getOrigin() == t2.getOrigin();
}

}  // namespace tf2_zmq

#endif  // TF2_ZMQ__LINEARMATH__TRANSFORM_HPP_
