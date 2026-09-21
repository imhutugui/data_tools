// datatools_cpp — Proto 解析工具。
//
// 提供 protobuf 消息的 wire 解析/序列化函数，
// 支持 ZMQ 多帧格式、eCAL/WS 单帧 [8B_ts + payload] 格式。
//
// 用法:
//
//     #include <datatools_cpp/proto_utils.hpp>
//
//     // 解析 ZMQ 多帧消息
//     ZmqMessage zmq_msg;
//     parse_zmq_frames(frames, zmq_msg);
//     Imu imu;
//     parse_proto(zmq_msg.payload.data(), zmq_msg.payload.size(), imu);
//
//     // 序列化 proto 消息为 wire bytes
//     auto packed = pack_proto(imu);
//     pub.publish("/sensor_msgs/Imu", packed.data(), packed.size());

#ifndef DATATOOLS_CPP_PROTO_UTILS_HPP
#define DATATOOLS_CPP_PROTO_UTILS_HPP

#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <vector>

#include <google/protobuf/message.h>

#ifdef DATATOOLS_CPP_HAS_ZMQ
#include <zmq.hpp>
#endif

namespace datatools {

// ------------------------------------------------------------------
// 常量
// ------------------------------------------------------------------

/// 默认 schema 版本号（protobuf 序列化）
constexpr uint8_t SCHEMA_VERSION_PROTO = 0x01;

/// 单帧时间戳前缀长度（8B big-endian int64_ns）
constexpr size_t TS_PREFIX_SIZE = 8;

// ------------------------------------------------------------------
// 解析结果结构
// ------------------------------------------------------------------

/// ZMQ 多帧消息解析结果
struct ZmqMessage {
    std::string topic;        // frame[0]
    uint8_t schema_version;   // frame[1][0]
    std::vector<uint8_t> payload;  // frame[1][1:]
};

/// 单帧消息解析结果（eCAL / WS）
struct PackedMessage {
    int64_t timestamp_ns;
    std::vector<uint8_t> payload;
};

// ------------------------------------------------------------------
// proto 解析
// ------------------------------------------------------------------

/// 从 wire bytes 解析 protobuf 消息。
///
/// @tparam T  继承自 google::protobuf::Message 的类型（如 sensor_msgs::Imu）
/// @param data   指向 payload bytes（不含 1B schema 前缀）
/// @param size   bytes 长度
/// @param out    输出消息对象
/// @return 成功 true；失败（data==nullptr / 格式错误）false
template <typename T>
bool parse_proto(const uint8_t* data, size_t size, T& out) {
    if (data == nullptr || size == 0) {
        return false;
    }
    return out.ParseFromArray(data, static_cast<int>(size));
}

// ------------------------------------------------------------------
// ZMQ 多帧解析
// ------------------------------------------------------------------

#ifdef DATATOOLS_CPP_HAS_ZMQ
/// 从 ZMQ 多帧消息解析 topic + schema_version + payload。
///
/// @param frames  ZMQ 多帧（frames[0]=topic_utf8, frames[1]=schema+payload）
/// @param out     解析结果
/// @return 成功 true；帧数不足或解析失败 false
inline bool parse_zmq_frames(const std::vector<zmq::message_t>& frames,
                             ZmqMessage& out) {
    if (frames.size() < 2) {
        return false;
    }
    // frame[0] = topic
    out.topic.assign(static_cast<const char*>(frames[0].data()),
                     frames[0].size());

    // frame[1] = [1B schema_version + payload]
    auto* f1 = static_cast<const uint8_t*>(frames[1].data());
    auto f1_size = frames[1].size();
    if (f1_size < 1) {
        return false;
    }
    out.schema_version = f1[0];
    out.payload.assign(f1 + 1, f1 + f1_size);
    return true;
}
#endif  // DATATOOLS_CPP_HAS_ZMQ

// ------------------------------------------------------------------
// 单帧解析（eCAL / WS）
// ------------------------------------------------------------------

/// 从单帧 [8B_ts (big-endian signed) + payload] 提取时间戳和 payload。
///
/// @param data   指向单帧 bytes
/// @param size   单帧总长度
/// @param out    解析结果
/// @return 成功 true；长度不足 false
inline bool parse_packed_frame(const uint8_t* data, size_t size,
                               PackedMessage& out) {
    if (data == nullptr || size < TS_PREFIX_SIZE) {
        return false;
    }
    // big-endian int64
    uint64_t be_val = 0;
    for (int i = 0; i < 8; ++i) {
        be_val = (be_val << 8) | data[i];
    }
    out.timestamp_ns = static_cast<int64_t>(be_val);
    out.payload.assign(data + TS_PREFIX_SIZE, data + size);
    return true;
}

// ------------------------------------------------------------------
// proto 序列化
// ------------------------------------------------------------------

/// 将 proto 消息序列化为 wire bytes（1B schema 前缀 + payload）。
///
/// @tparam T  继承自 google::protobuf::Message 的类型
/// @param msg              proto 消息对象
/// @param schema_version   schema 版本号，默认 0x01（protobuf）
/// @return 打包后的 bytes（首字节为 schema_version）
template <typename T>
std::vector<uint8_t> pack_proto(const T& msg,
                                uint8_t schema_version = SCHEMA_VERSION_PROTO) {
    auto serialized = msg.SerializeAsString();
    auto result = std::vector<uint8_t>();
    result.reserve(1 + serialized.size());
    result.push_back(schema_version);
    result.insert(result.end(),
                  reinterpret_cast<const uint8_t*>(serialized.data()),
                  reinterpret_cast<const uint8_t*>(serialized.data()) + serialized.size());
    return result;
}

/// 将 proto 消息 + 时间戳打包为单帧 [8B_ts (big-endian signed) + payload]。
/// 用于 eCAL / WS 发布端。
template <typename T>
std::vector<uint8_t> pack_packed_frame(const T& msg, int64_t timestamp_ns) {
    auto serialized = msg.SerializeAsString();
    auto result = std::vector<uint8_t>();
    result.reserve(TS_PREFIX_SIZE + serialized.size());
    // big-endian int64
    uint64_t be_val = static_cast<uint64_t>(timestamp_ns);
    for (int i = 7; i >= 0; --i) {
        result.push_back(static_cast<uint8_t>((be_val >> (i * 8)) & 0xFF));
    }
    result.insert(result.end(),
                  reinterpret_cast<const uint8_t*>(serialized.data()),
                  reinterpret_cast<const uint8_t*>(serialized.data()) + serialized.size());
    return result;
}

}  // namespace datatools

#endif  // DATATOOLS_CPP_PROTO_UTILS_HPP
