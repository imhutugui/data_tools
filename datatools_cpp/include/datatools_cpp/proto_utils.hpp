// datatools_cpp — Proto 解析工具。
//
// ⚠️ **2026-10-14 起 eCAL / ZMQ 的线上载荷是裸 proto，没有帧头。** 本文件因此
// 分成两套，**不要混用**：
//
// 一、载荷级（eCAL / ZMQ，现役）：
//
//     [protobuf payload]                     ← 整段就是 proto 序列化字节
//
//   - ZMQ:  多帧 Frame0 = topic (UTF-8)，Frame1 = **裸 proto**
//           （Frame0 是**寻址**，不是载荷信封：同端口靠它区分 topic）
//   - eCAL: 单帧 = 裸 proto
//
//   发布端直接 `Send(payload, size)` / `send_multipart([topic, payload])`；
//   消费端把收到的整段当 payload。时间戳在消息自己的 `header.stamp` 里，
//   **不要**想从帧里拿 —— 而且不能拿中间件的发送时刻替代：回放场景下
//   发送时刻与数据时刻无关，用它归并多传感器会错位。
//   也**没有 EOF 控制帧**了（它的载体就是帧头）：流结束由消费者的空闲超时判定，
//   而超时兜底本来就是必须的（发布端可能异常退出）。
//
// 二、带帧头（**仅 WS raw**，见 ws_subscriber_protocol.cpp）：
//
//     [8B 大端 timestamp_ns]  [1B schema_ver]  [payload]
//     schema_ver: 0x01 = protobuf 数据帧，0x00 = EOF 控制帧
//
//   下面 `pack_proto` / `parse_packed_frame` / `parse_zmq_frames` / `HEADER_SIZE`
//   / `EOF_TOPIC` 这些**只服务这一套**。改 eCAL/ZMQ 时不要顺手改它们；
//   反过来，在 eCAL/ZMQ 路径上调 `pack_proto` 会把 9 字节帧头塞进 payload 里 ——
//   对端解出来是"字段错位的 proto"或一片 unknown field，而不是一个报错。
//
// 用法（现役路径）:
//
//     #include <datatools_cpp/proto_utils.hpp>
//
//     // 发布：直接发序列化字节
//     const auto bytes = imu.SerializeAsString();
//     pub.publish("/imu", reinterpret_cast<const uint8_t*>(bytes.data()), bytes.size());
//
//     // 消费：整段就是消息
//     Imu imu;
//     parse_proto(msg.payload.data(), msg.payload.size(), imu);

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
