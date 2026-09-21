#ifndef TF2_ZMQ__TIME_CACHE_HPP_
#define TF2_ZMQ__TIME_CACHE_HPP_

#include <chrono>
#include <list>
#include <memory>
#include <sstream>
#include <string>
#include <utility>

#include "transform_storage.hpp"
#include "visibility_control.h"

namespace tf2_zmq
{

typedef std::pair<TimePoint, CompactFrameID> P_TimeAndFrameID;

class TimeCacheInterface
{
public:
  TF2_ZMQ_PUBLIC virtual ~TimeCacheInterface() = default;

  TF2_ZMQ_PUBLIC virtual bool getData(
    TimePoint time, TransformStorage & data_out,
    std::string * error_str = 0) = 0;

  TF2_ZMQ_PUBLIC virtual bool insertData(const TransformStorage & new_data) = 0;
  TF2_ZMQ_PUBLIC virtual void clearList() = 0;
  TF2_ZMQ_PUBLIC virtual CompactFrameID getParent(TimePoint time, std::string * error_str) = 0;
  TF2_ZMQ_PUBLIC virtual P_TimeAndFrameID getLatestTimeAndParent() = 0;
  TF2_ZMQ_PUBLIC virtual unsigned int getListLength() = 0;
  TF2_ZMQ_PUBLIC virtual TimePoint getLatestTimestamp() = 0;
  TF2_ZMQ_PUBLIC virtual TimePoint getOldestTimestamp() = 0;
};

using TimeCacheInterfacePtr = std::shared_ptr<TimeCacheInterface>;

constexpr Duration TIMECACHE_DEFAULT_MAX_STORAGE_TIME = std::chrono::seconds(10);

class TimeCache : public TimeCacheInterface
{
public:
  TF2_ZMQ_PUBLIC static const int MIN_INTERPOLATION_DISTANCE = 5;
  TF2_ZMQ_PUBLIC static const unsigned int MAX_LENGTH_LINKED_LIST = 1000000;

  TF2_ZMQ_PUBLIC explicit TimeCache(Duration max_storage_time = TIMECACHE_DEFAULT_MAX_STORAGE_TIME);

  TF2_ZMQ_PUBLIC virtual bool getData(
    TimePoint time, TransformStorage & data_out,
    std::string * error_str = 0) override;
  TF2_ZMQ_PUBLIC virtual bool insertData(const TransformStorage & new_data) override;
  TF2_ZMQ_PUBLIC virtual void clearList() override;
  TF2_ZMQ_PUBLIC virtual CompactFrameID getParent(TimePoint time, std::string * error_str) override;
  TF2_ZMQ_PUBLIC virtual P_TimeAndFrameID getLatestTimeAndParent() override;
  TF2_ZMQ_PUBLIC virtual unsigned int getListLength() override;
  TF2_ZMQ_PUBLIC virtual TimePoint getLatestTimestamp() override;
  TF2_ZMQ_PUBLIC virtual TimePoint getOldestTimestamp() override;

protected:
  TF2_ZMQ_PUBLIC const std::list<TransformStorage> & getAllItems() const;

private:
  typedef std::list<TransformStorage> L_TransformStorage;
  L_TransformStorage storage_;
  Duration max_storage_time_;

  inline uint8_t findClosest(
    TransformStorage * & one, TransformStorage * & two,
    TimePoint target_time, std::string * error_str);

  inline void interpolate(
    const TransformStorage & one, const TransformStorage & two,
    TimePoint time, TransformStorage & output);

  void pruneList();
};

class StaticCache : public TimeCacheInterface
{
public:
  TF2_ZMQ_PUBLIC virtual bool getData(
    TimePoint time, TransformStorage & data_out,
    std::string * error_str = 0) override;
  TF2_ZMQ_PUBLIC virtual bool insertData(const TransformStorage & new_data) override;
  TF2_ZMQ_PUBLIC virtual void clearList() override;
  TF2_ZMQ_PUBLIC virtual CompactFrameID getParent(TimePoint time, std::string * error_str) override;
  TF2_ZMQ_PUBLIC virtual P_TimeAndFrameID getLatestTimeAndParent() override;
  TF2_ZMQ_PUBLIC virtual unsigned int getListLength() override;
  TF2_ZMQ_PUBLIC virtual TimePoint getLatestTimestamp() override;
  TF2_ZMQ_PUBLIC virtual TimePoint getOldestTimestamp() override;

private:
  TransformStorage storage_;
};

}  // namespace tf2_zmq

#endif  // TF2_ZMQ__TIME_CACHE_HPP_
