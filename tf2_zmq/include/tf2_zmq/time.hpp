#ifndef TF2_ZMQ__TIME_HPP_
#define TF2_ZMQ__TIME_HPP_

#include <chrono>
#include <cmath>
#include <string>

#include "visibility_control.h"

namespace tf2_zmq
{

using Duration = std::chrono::nanoseconds;
using TimePoint = std::chrono::time_point<std::chrono::system_clock, Duration>;
using IDuration = std::chrono::duration<int, std::nano>;

static const TimePoint TimePointZero = TimePoint(IDuration::zero());

TF2_ZMQ_PUBLIC TimePoint get_now();
TF2_ZMQ_PUBLIC Duration durationFromSec(double t_sec);
TF2_ZMQ_PUBLIC TimePoint timeFromSec(double t_sec);
TF2_ZMQ_PUBLIC double durationToSec(const Duration & input);
TF2_ZMQ_PUBLIC double timeToSec(const TimePoint & timepoint);
TF2_ZMQ_PUBLIC std::string displayTimePoint(const TimePoint & stamp);

}  // namespace tf2_zmq

#endif  // TF2_ZMQ__TIME_HPP_
