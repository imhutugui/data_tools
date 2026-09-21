#ifndef TF2_ZMQ__TRANSFORM_DATATYPES_HPP_
#define TF2_ZMQ__TRANSFORM_DATATYPES_HPP_

#include <array>
#include <chrono>
#include <string>

#include "time.hpp"

namespace tf2_zmq
{

/**
 * \brief The data type which will be cross compatible with geometry_msgs.
 *
 * This is the tf2_zmq equivalent of a MessageStamped.
 * It wraps any data type T with a timestamp and frame_id.
 *
 * Note: Uses composition (not inheritance) because protobuf v35+
 * generates classes marked 'final'.
 */
template<typename T>
class Stamped
{
public:
  T data_;          ///< The wrapped data
  TimePoint stamp_;   ///< The timestamp associated with this data
  std::string frame_id_;  ///< The frame_id associated with this data

  Stamped()
  : frame_id_("NO_ID_STAMPED_DEFAULT_CONSTRUCTION")
  {}

  Stamped(const T & input, const TimePoint & timestamp, const std::string & frame_id)
  : data_(input), stamp_(timestamp), frame_id_(frame_id)
  {}

  Stamped(const Stamped<T> & s)
  : data_(s.data_), stamp_(s.stamp_), frame_id_(s.frame_id_)
  {}

  Stamped & operator=(const Stamped<T> & s)
  {
    this->data_ = s.data_;
    this->stamp_ = s.stamp_;
    this->frame_id_ = s.frame_id_;
    return *this;
  }
};

template<typename T>
bool operator==(const Stamped<T> & a, const Stamped<T> & b)
{
  return a.frame_id_ == b.frame_id_ && a.stamp_ == b.stamp_ && a.data_ == b.data_;
}

/**
 * \brief The data type for stamped data with covariance.
 *
 * This is the tf2_zmq equivalent of a MessageWithCovarianceStamped.
 */
template<typename T>
class WithCovarianceStamped
{
public:
  T data_;  ///< The wrapped data
  TimePoint stamp_;   ///< The timestamp associated with this data
  std::string frame_id_;  ///< The frame_id associated with this data
  std::array<std::array<double, 6>, 6> cov_mat_{};  ///< The covariance matrix

  WithCovarianceStamped()
  : frame_id_("NO_ID_STAMPED_DEFAULT_CONSTRUCTION")
  {}

  WithCovarianceStamped(
    const T & input,
    const TimePoint & timestamp,
    const std::string & frame_id,
    const std::array<std::array<double, 6>, 6> & covariance_matrix)
  : data_(input), stamp_(timestamp), frame_id_(frame_id), cov_mat_(covariance_matrix)
  {}

  WithCovarianceStamped(const WithCovarianceStamped<T> & w)
  : data_(w.data_), stamp_(w.stamp_), frame_id_(w.frame_id_), cov_mat_(w.cov_mat_)
  {}

  WithCovarianceStamped & operator=(const WithCovarianceStamped<T> & w)
  {
    this->data_ = w.data_;
    this->stamp_ = w.stamp_;
    this->frame_id_ = w.frame_id_;
    this->cov_mat_ = w.cov_mat_;
    return *this;
  }
};

template<typename T>
bool operator==(const WithCovarianceStamped<T> & a, const WithCovarianceStamped<T> & b)
{
  return a.frame_id_ == b.frame_id_ && a.stamp_ == b.stamp_ &&
         a.cov_mat_ == b.cov_mat_ && a.data_ == b.data_;
}

}  // namespace tf2_zmq

#endif  // TF2_ZMQ__TRANSFORM_DATATYPES_HPP_
