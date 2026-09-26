// datatools_cpp — Proto 解析工具。
//
// 提供 protobuf 消息的 wire 解析/序列化函数。
// 三个后端统一载荷帧格式（v2，与 Python datatools.backend.frame_format 一致）：
//
//     [8B 大端 timestamp_ns]  [1B schema_ver]  [protobuf payload]
//
//   - ZMQ:  多帧 Frame0 = topic (UTF-8)，Frame1 = 上述格式
//   - eCAL: 单帧 = 上述格式
//   - WS:   raw 模式 binary 帧 = 上述格式（foxglove 模式走协议自带 ts）
//
// schema_ver: 0x01 = protobuf 数据帧，0x00 = EOF 控制帧（无 payload，topic "__eof"）。
// 消费端除 EOF 外必须同时实现超时兜底（发布端可能异常退出而不发 EOF）。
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

/// 默认 schema 版本号（protobuf 数据帧）
constexpr uint8_t SCHEMA_VERSION_PROTO = 0x01;

/// schema 版本号：EOF 控制帧（流结束标记，无 payload，topic "__eof"）
constexpr uint8_t SCHEMA_VERSION_EOF = 0x00;

/// EOF 控制帧使用的 topic 名（与 Python backend/frame_format.py 的 EOF_TOPIC 一致）
constexpr const char* EOF_TOPIC = "__eof";

/// 单帧时间戳前缀长度（8B big-endian int64_ns）
constexpr size_t TS_PREFIX_SIZE = 8;

/// 帧头总大小：8B timestamp + 1B schema_ver
constexpr size_t FRAME_HEADER_SIZE = 9;

// ------------------------------------------------------------------
// 解析结果结构
// ------------------------------------------------------------------

/// ZMQ 多帧消息解析结果
struct ZmqMessage {
    std::string topic;        // frame[0]
    uint8_t schema_version;   // frame[1][8]
    int64_t timestamp_ns;     // frame[1][0:8]（大端）
    std::vector<uint8_t> payload;  // frame[1][9:]
};

/// 单帧消息解析结果（eCAL / WS）
struct PackedMessage {
    int64_t timestamp_ns;
    uint8_t schema_version;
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
/// 从 ZMQ 多帧消息解析 topic + ts + schema_version + payload。
///
/// frame[1] 格式: [8B BE ts][1B schema_ver][payload]
///
/// @param frames  ZMQ 多帧（frames[0]=topic_utf8, frames[1]=帧头+payload）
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

    // frame[1] = [8B BE ts][1B schema_ver][payload]
    auto* f1 = static_cast<const uint8_t*>(frames[1].data());
    auto f1_size = frames[1].size();
    if (f1_size < FRAME_HEADER_SIZE) {
        return false;
    }
    uint64_t be_val = 0;
    for (int i = 0; i < 8; ++i) {
        be_val = (be_val << 8) | f1[i];
    }
    out.timestamp_ns = static_cast<int64_t>(be_val);
    out.schema_version = f1[TS_PREFIX_SIZE];
    out.payload.assign(f1 + FRAME_HEADER_SIZE, f1 + f1_size);
    return true;
}
#endif  // DATATOOLS_CPP_HAS_ZMQ

// ------------------------------------------------------------------
// 单帧解析（eCAL / WS）
// ------------------------------------------------------------------

/// 从单帧 [8B BE ts + 1B schema_ver + payload] 提取时间戳、schema 版本与 payload。
///
/// @param data   指向单帧 bytes
/// @param size   单帧总长度
/// @param out    解析结果
/// @return 成功 true；长度不足 false
inline bool parse_packed_frame(const uint8_t* data, size_t size,
                               PackedMessage& out) {
    if (data == nullptr || size < FRAME_HEADER_SIZE) {
        return false;
    }
    // big-endian int64
    uint64_t be_val = 0;
    for (int i = 0; i < 8; ++i) {
        be_val = (be_val << 8) | data[i];
    }
    out.timestamp_ns = static_cast<int64_t>(be_val);
    out.schema_version = data[TS_PREFIX_SIZE];
    out.payload.assign(data + FRAME_HEADER_SIZE, data + size);
    return true;
}

// ------------------------------------------------------------------
// proto 序列化
// ------------------------------------------------------------------

/// 将 proto 消息序列化为 wire bytes（[8B BE ts][1B schema_ver][payload]）。
///
/// @tparam T  继承自 google::protobuf::Message 的类型
/// @param msg              proto 消息对象
/// @param timestamp_ns     消息时间戳（纳秒，随帧携带，消费端免解 proto 即可取到）
/// @param schema_version   schema 版本号，默认 0x01（protobuf）
/// @return 打包后的 bytes
template <typename T>
std::vector<uint8_t> pack_proto(const T& msg,
                                int64_t timestamp_ns,
                                uint8_t schema_version = SCHEMA_VERSION_PROTO) {
    auto serialized = msg.SerializeAsString();
    auto result = std::vector<uint8_t>();
    result.reserve(FRAME_HEADER_SIZE + serialized.size());
    uint64_t be_val = static_cast<uint64_t>(timestamp_ns);
    for (int i = 7; i >= 0; --i) {
        result.push_back(static_cast<uint8_t>((be_val >> (i * 8)) & 0xFF));
    }
    result.push_back(schema_version);
    result.insert(result.end(),
                  reinterpret_cast<const uint8_t*>(serialized.data()),
                  reinterpret_cast<const uint8_t*>(serialized.data()) + serialized.size());
    return result;
}

/// 将 proto 消息 + 时间戳打包为单帧 [8B BE ts][1B schema_ver][payload]。
/// 用于 eCAL / WS 发布端。与 pack_proto(msg, ts) 等价，保留旧名以减少调用方改动。
template <typename T>
std::vector<uint8_t> pack_packed_frame(const T& msg, int64_t timestamp_ns) {
    return pack_proto(msg, timestamp_ns);
}

}  // namespace datatools

#endif  // DATATOOLS_CPP_PROTO_UTILS_HPP
