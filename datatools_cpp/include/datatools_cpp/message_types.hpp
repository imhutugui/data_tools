// datatools_cpp — 共享消息类型。
//
// 定义消费端回调使用的 TopicMessage / MessageCallback，
// 供 ZMQ（message_consumer.hpp）与 eCAL（ecal_consumer.hpp）共用。
//
// 线上格式约定（各后端）：
//   - ZMQ: 多帧 [topic_utf8, 1B_schema + protobuf_payload]
//   - eCAL: 单帧 [8B_big_endian_timestamp_ns + protobuf_payload]

#ifndef DATATOOLS_CPP_MESSAGE_TYPES_HPP
#define DATATOOLS_CPP_MESSAGE_TYPES_HPP

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace datatools {

/// 每条消息收到的回调参数（payload 已去掉后端私有前缀）。
struct TopicMessage {
    std::string topic;             // topic 名称，如 "/sensor_msgs/Imu"
    std::vector<uint8_t> payload;  // protobuf 二进制（不含 1B schema / 8B ts 前缀）
    int64_t timestamp_ns;          // 消息时间戳（纳秒，0 表示后端未提供）
};

/// 用户消息回调
using MessageCallback = std::function<void(const TopicMessage&)>;

}  // namespace datatools

#endif  // DATATOOLS_CPP_MESSAGE_TYPES_HPP
