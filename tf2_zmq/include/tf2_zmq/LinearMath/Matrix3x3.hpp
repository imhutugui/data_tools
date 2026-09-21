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

#ifndef TF2_ZMQ__LINEARMATH__MATRIX3X3_HPP_
#define TF2_ZMQ__LINEARMATH__MATRIX3X3_HPP_

#include "Vector3.hpp"
#include "Quaternion.hpp"

namespace tf2_zmq
{

class Matrix3x3
{
public:
  Vector3 m_el[3];

  Matrix3x3() {}
  Matrix3x3(const Quaternion & q)
  {
    setRotation(q);
  }

  Matrix3x3(const Matrix3x3 & other)
  {
    m_el[0] = other.m_el[0];
    m_el[1] = other.m_el[1];
    m_el[2] = other.m_el[2];
  }

  Matrix3x3 & operator=(const Matrix3x3 & other)
  {
    m_el[0] = other.m_el[0];
    m_el[1] = other.m_el[1];
    m_el[2] = other.m_el[2];
    return *this;
  }

  void setValue(const tf2Scalar & xx, const tf2Scalar & xy, const tf2Scalar & xz,
                const tf2Scalar & yx, const tf2Scalar & yy, const tf2Scalar & yz,
                const tf2Scalar & zx, const tf2Scalar & zy, const tf2Scalar & zz)
  {
    m_el[0].setValue(xx, xy, xz);
    m_el[1].setValue(yx, yy, yz);
    m_el[2].setValue(zx, zy, zz);
  }

  void setIdentity()
  {
    setValue(tf2Scalar(1.0), tf2Scalar(0.0), tf2Scalar(0.0),
             tf2Scalar(0.0), tf2Scalar(1.0), tf2Scalar(0.0),
             tf2Scalar(0.0), tf2Scalar(0.0), tf2Scalar(1.0));
  }

  void setRotation(const Quaternion & q)
  {
    tf2Scalar d = q.length2();
    tf2Scalar s = tf2Scalar(2.0) / d;
    tf2Scalar xs = q.x() * s, ys = q.y() * s, zs = q.z() * s;
    tf2Scalar wx = q.w() * xs, wy = q.w() * ys, wz = q.w() * zs;
    tf2Scalar xx = q.x() * xs, xy = q.x() * ys, xz = q.x() * zs;
    tf2Scalar yy = q.y() * ys, yz = q.y() * zs, zz = q.z() * zs;
    setValue(tf2Scalar(1.0) - (yy + zz), xy - wz, xz + wy,
             xy + wz, tf2Scalar(1.0) - (xx + zz), yz - wx,
             xz - wy, yz + wx, tf2Scalar(1.0) - (xx + yy));
  }

  void getRotation(Quaternion & q) const
  {
    tf2Scalar trace = m_el[0].x() + m_el[1].y() + m_el[2].z();
    tf2Scalar temp[4];

    if (trace > tf2Scalar(0.0)) {
      tf2Scalar s = tf2Sqrt(trace + tf2Scalar(1.0));
      temp[3] = s * tf2Scalar(0.5);
      s = tf2Scalar(0.5) / s;
      temp[0] = (m_el[2].y() - m_el[1].z()) * s;
      temp[1] = (m_el[0].z() - m_el[2].x()) * s;
      temp[2] = (m_el[1].x() - m_el[0].y()) * s;
    } else {
      int i = m_el[0].x() < m_el[1].y() ?
              (m_el[1].y() < m_el[2].z() ? 2 : 1) :
              (m_el[0].x() < m_el[2].z() ? 2 : 0);
      int j = (i + 1) % 3;
      int k = (i + 2) % 3;

      tf2Scalar s = tf2Sqrt(m_el[i][i] - m_el[j][j] - m_el[k][k] + tf2Scalar(1.0));
      temp[i] = s * tf2Scalar(0.5);
      s = tf2Scalar(0.5) / s;
      temp[3] = (m_el[k][j] - m_el[j][k]) * s;
      temp[j] = (m_el[j][i] + m_el[i][j]) * s;
      temp[k] = (m_el[k][i] + m_el[i][k]) * s;
    }
    q.setValue(temp[0], temp[1], temp[2], temp[3]);
  }

  const Vector3 & operator[](int i) const { return m_el[i]; }
  Vector3 & operator[](int i) { return m_el[i]; }

  bool operator==(const Matrix3x3 & other) const {
    return m_el[0] == other.m_el[0] && m_el[1] == other.m_el[1] && m_el[2] == other.m_el[2];
  }

  bool operator!=(const Matrix3x3 & other) const { return !(*this == other); }

  Matrix3x3 operator*(const Matrix3x3 & m) const
  {
    Matrix3x3 result;
    result.m_el[0].setValue(
      m_el[0].dot(m.m_el[0]), m_el[0].dot(m.m_el[1]), m_el[0].dot(m.m_el[2]));
    result.m_el[1].setValue(
      m_el[1].dot(m.m_el[0]), m_el[1].dot(m.m_el[1]), m_el[1].dot(m.m_el[2]));
    result.m_el[2].setValue(
      m_el[2].dot(m.m_el[0]), m_el[2].dot(m.m_el[1]), m_el[2].dot(m.m_el[2]));
    return result;
  }

  Matrix3x3 & operator*=(const Matrix3x3 & m)
  {
    *this = *this * m;
    return *this;
  }

  Vector3 operator*(const Vector3 & v) const
  {
    return Vector3(m_el[0].dot(v), m_el[1].dot(v), m_el[2].dot(v));
  }

  Matrix3x3 transpose() const
  {
    Matrix3x3 result;
    result.m_el[0].setValue(m_el[0].x(), m_el[1].x(), m_el[2].x());
    result.m_el[1].setValue(m_el[0].y(), m_el[1].y(), m_el[2].y());
    result.m_el[2].setValue(m_el[0].z(), m_el[1].z(), m_el[2].z());
    return result;
  }

  Matrix3x3 inverse() const { return transpose(); }

  Matrix3x3 transposeTimes(const Matrix3x3 & m) const
  {
    Matrix3x3 result;
    result.m_el[0].setValue(
      m_el[0].x() * m.m_el[0].x() + m_el[1].x() * m.m_el[1].x() + m_el[2].x() * m.m_el[2].x(),
      m_el[0].x() * m.m_el[0].y() + m_el[1].x() * m.m_el[1].y() + m_el[2].x() * m.m_el[2].y(),
      m_el[0].x() * m.m_el[0].z() + m_el[1].x() * m.m_el[1].z() + m_el[2].x() * m.m_el[2].z());
    result.m_el[1].setValue(
      m_el[0].y() * m.m_el[0].x() + m_el[1].y() * m.m_el[1].x() + m_el[2].y() * m.m_el[2].x(),
      m_el[0].y() * m.m_el[0].y() + m_el[1].y() * m.m_el[1].y() + m_el[2].y() * m.m_el[2].y(),
      m_el[0].y() * m.m_el[0].z() + m_el[1].y() * m.m_el[1].z() + m_el[2].y() * m.m_el[2].z());
    result.m_el[2].setValue(
      m_el[0].z() * m.m_el[0].x() + m_el[1].z() * m.m_el[1].x() + m_el[2].z() * m.m_el[2].x(),
      m_el[0].z() * m.m_el[0].y() + m_el[1].z() * m.m_el[1].y() + m_el[2].z() * m.m_el[2].y(),
      m_el[0].z() * m.m_el[0].z() + m_el[1].z() * m.m_el[1].z() + m_el[2].z() * m.m_el[2].z());
    return result;
  }

  static const Matrix3x3 & getIdentity()
  {
    static const Matrix3x3 identityMat(Quaternion::getIdentity());
    return identityMat;
  }
};

}  // namespace tf2_zmq

#endif  // TF2_ZMQ__LINEARMATH__MATRIX3X3_HPP_
