#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <cstdio>

#include "tf2_zmq/time.hpp"

namespace tf2_zmq
{

TimePoint get_now()
{
  return std::chrono::system_clock::now();
}

Duration durationFromSec(double t_sec)
{
  if (t_sec > std::numeric_limits<int32_t>::max() || t_sec < std::numeric_limits<int32_t>::min()) {
    throw std::overflow_error("Input t_sec is too large or too small for Duration");
  }
  int32_t sec = static_cast<int32_t>(std::floor(t_sec));
  int32_t nsec = static_cast<int32_t>(std::round((t_sec - sec) * 1e9));
  sec += (nsec / 1000000000l);
  nsec %= 1000000000l;
  return std::chrono::seconds(sec) + std::chrono::nanoseconds(nsec);
}

TimePoint timeFromSec(double t_sec)
{
  return TimePoint(durationFromSec(t_sec));
}

double durationToSec(const Duration & input)
{
  int64_t count = input.count();
  int32_t sec = static_cast<int32_t>(count / 1000000000l);
  int32_t nsec = static_cast<int32_t>(count % 1000000000l);
  return static_cast<double>(sec) + 1e-9 * static_cast<double>(nsec);
}

double timeToSec(const TimePoint & timepoint)
{
  return durationToSec(Duration(timepoint.time_since_epoch()));
}

std::string displayTimePoint(const TimePoint & stamp)
{
  double current_time = timeToSec(stamp);
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%.6f", current_time);
  return std::string(buffer);
}

}  // namespace tf2_zmq
