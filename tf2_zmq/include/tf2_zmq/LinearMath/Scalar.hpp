/*
Copyright (c) 2003-2006 Gino van den Bergen / Erwin Coumans  http://continuousphysics.com/Bullet/
*/

#ifndef TF2_ZMQ__LINEARMATH__SCALAR_HPP_
#define TF2_ZMQ__LINEARMATH__SCALAR_HPP_

#include <math.h>
#include <stdlib.h>
#include <cstdint>
#include <float.h>

#define TF2SIMD_FORCE_INLINE inline
#define TF2SIMD_INLINE
#define ATTRIBUTE_ALIGNED16(a) a
#define TF2SIMD_ALIGN16

#define TF2SIMD_PI 3.1415926535897932384626433832795
#define TF2SIMD_HALF_PI 1.57079632679489661923
#define TF2SIMD_TWO_PI 6.28318530717958647692
#define TF2SIMD_EPSILON 1.1920928955078125e-7
#define TF2SIMD_INFINITY 1e30
#define TF2SIMD_SQRT12 0.7071067811865475244008443621048490
#define TF2_LARGE_FLOAT 1e18
#define TF2SIMD_NEAR_EPSILON 1e-6f

namespace tf2_zmq
{

typedef double tf2Scalar;

#define TF2SIMD_USE_DOUBLE_PRECISION

inline tf2Scalar tf2Sqrt(tf2Scalar x) { return sqrt(x); }
inline tf2Scalar tf2Fabs(tf2Scalar x) { return fabs(x); }
inline tf2Scalar tf2Cos(tf2Scalar x) { return cos(x); }
inline tf2Scalar tf2Sin(tf2Scalar x) { return sin(x); }
inline tf2Scalar tf2Acos(tf2Scalar x) {
  if (x < tf2Scalar(-1)) x = tf2Scalar(-1);
  if (x > tf2Scalar(1)) x = tf2Scalar(1);
  return acos(x);
}
inline tf2Scalar tf2Atan2(tf2Scalar x, tf2Scalar y) { return atan2(x, y); }
inline tf2Scalar tf2Exp(tf2Scalar x) { return exp(x); }
inline tf2Scalar tf2Log(tf2Scalar x) { return log(x); }
inline tf2Scalar tf2Pow(tf2Scalar x, tf2Scalar y) { return pow(x, y); }
inline tf2Scalar tf2Fmod(tf2Scalar x, tf2Scalar y) { return fmod(x, y); }
inline tf2Scalar tf2Atan(tf2Scalar x) { return atan(x); }
inline tf2Scalar tf2RecipSqrt(tf2Scalar x) { return 1.0 / sqrt(x); }

inline void tf2SetMax(double & a, double b) { if (a < b) a = b; }
inline void tf2SetMin(double & a, double b) { if (a > b) a = b; }
inline void tf2FullAssert(bool) {}
inline void tf2Assert(bool) {}

}  // namespace tf2_zmq

#endif  // TF2_ZMQ__LINEARMATH__SCALAR_HPP_
