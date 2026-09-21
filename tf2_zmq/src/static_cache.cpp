#include <string>
#include <utility>

#include "tf2_zmq/time_cache.hpp"
#include "tf2_zmq/exceptions.hpp"

namespace tf2_zmq
{

bool StaticCache::getData(
  TimePoint time,
  TransformStorage & data_out, std::string * error_str)
{
  (void)error_str;
  data_out = storage_;
  data_out.stamp_ = time;
  return true;
}

bool StaticCache::insertData(const TransformStorage & new_data)
{
  storage_ = new_data;
  return true;
}

void StaticCache::clearList() {}

unsigned StaticCache::getListLength() { return 1; }

CompactFrameID StaticCache::getParent(TimePoint time, std::string * error_str)
{
  (void)time;
  (void)error_str;
  return storage_.frame_id_;
}

P_TimeAndFrameID StaticCache::getLatestTimeAndParent()
{
  return std::make_pair(TimePoint(), storage_.frame_id_);
}

TimePoint StaticCache::getLatestTimestamp()
{
  return TimePoint();
}

TimePoint StaticCache::getOldestTimestamp()
{
  return TimePoint();
}

}  // namespace tf2_zmq
