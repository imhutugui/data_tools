// datatools_cpp — WebSocket 协议编解码层（内部头文件）。
//
// 只关心「线上字节长什么样」，不碰 socket / 线程：
//   - serverInfo 文本
//   - advertise 文本（Foxglove 合并成一条；raw 每个 channel 一条）
//   - 业务消息帧编码（Foxglove: 单二进制帧；raw: 文本头 + 二进制帧）
//   - subscribe / unsubscribe 请求解析
//
// 由 ws_publisher.cpp（服务器）与 ws_session.cpp（连接）共用。
// 纯函数、无状态，便于单独测试。

#ifndef DATATOOLS_CPP_WS_PROTOCOL_HPP
#define DATATOOLS_CPP_WS_PROTOCOL_HPP

#include <cstdint>
#include <set>
#include <string>
#include <vector>

#include <datatools_cpp/json_lite.hpp>
#include <datatools_cpp/ws_publisher.hpp>

namespace datatools {
namespace ws_proto {

/// Foxglove Studio 请求的 WebSocket 子协议名（握手时回选）。
constexpr const char* kFoxgloveSubprotocol = "foxglove.websocket.v1";

/// Foxglove 二进制消息帧的首字节 opcode。
constexpr uint8_t kOpMessageData = 0x01;

/// 单连接发送队列上限（超出丢弃最旧的帧）。
constexpr size_t kMaxQueuedFrames = 4096;

/// 一个待发送的 WebSocket 帧。
struct Frame {
    bool binary = false;
    std::string data;
};

/// 当前系统时间（纳秒）。
int64_t now_ns();

/// serverInfo 文本。两种协议的字段名不同（op vs type）。
std::string server_info_text(WsProtocol protocol, const std::string& server_name,
                             uint64_t client_id);

/// 单个 channel 的 advertise 文本（raw 模式每个 channel 一条）。
std::vector<std::string> advertise_text(WsProtocol protocol, int channel_id,
                                        const WsChannelInfo& info);

/// 全部 channel 的 advertise 文本
/// （Foxglove 模式合并为一条 channels[]；raw 模式每 channel 一条）。
std::vector<std::string> advertise_text_all(
    WsProtocol protocol, const std::vector<WsChannelInfo>& channels);

/// 把一条业务消息编码为待发送帧序列。
///   Foxglove: [1B opcode][u32 LE channel][u64 LE ts][payload]（单二进制帧）
///   raw:      文本 {"op":"binary","channel":"id"} + [u64 BE ts][payload]
std::vector<Frame> encode_message(WsProtocol protocol, int channel_id,
                                  int64_t timestamp_ns,
                                  const std::string& payload);

/// 解析 subscribe / unsubscribe 请求并更新订阅集合。
/// 同时兼容标准 Foxglove（subscriptions[].channelId）与
/// Python WsBackend（channels:[...]）两种形状。
/// @return 识别出 op 并已处理返回 true；其它消息返回 false
bool apply_subscription_request(const json_lite::Json& msg,
                                std::set<int>& subscriptions);

}  // namespace ws_proto
}  // namespace datatools

#endif  // DATATOOLS_CPP_WS_PROTOCOL_HPP
