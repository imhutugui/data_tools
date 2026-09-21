// datatools_cpp — WebSocket 订阅端协议编解码层（内部头文件）。
//
// 客户端视角的线上格式：
//   - 解析服务端文本消息（serverInfo / advertise / raw 的 binary 头）
//   - 解析服务端二进制帧（Foxglove / Raw / RawPrefix 三种布局）
//   - 构造 subscribe 请求
//
// 与 ws_protocol.{hpp,cpp}（发布端视角的编码）是**同一套协议的两端**，
// 修改任一侧的帧布局时必须同步另一侧；两侧共用 ws_protocol.hpp 里的
// kFoxgloveSubprotocol / kOpMessageData 常量。
//
// 纯函数、无 Asio 依赖，便于单独测试。

#ifndef DATATOOLS_CPP_WS_SUBSCRIBER_PROTOCOL_HPP
#define DATATOOLS_CPP_WS_SUBSCRIBER_PROTOCOL_HPP

#include <cstdint>
#include <string>
#include <vector>

#include <datatools_cpp/ws_subscriber.hpp>

namespace datatools {
namespace ws_sub_proto {

/// 归一化后的 advertise 条目（两种协议的 advertise 形状不同）。
struct AdvertisedChannel {
    int id = -1;
    std::string topic;
};

/// 服务端文本消息种类。
enum class TextKind {
    Unknown,       ///< 合法 JSON，但 op 不是我们处理的几种
    Malformed,     ///< JSON 解析失败
    ServerInfo,
    Advertise,
    BinaryHeader,  ///< raw 模式：下一条二进制帧属于该 channel
};

/// 文本消息解析结果。
struct ParsedText {
    TextKind kind = TextKind::Unknown;
    std::vector<AdvertisedChannel> channels;  ///< kind == Advertise
    int channel_id = -1;                      ///< kind == BinaryHeader
};

/// 解析服务端文本消息。
/// JSON 解析失败返回 kind == Malformed；合法但 op 不识别返回 kind == Unknown。
ParsedText parse_text(const std::string& text);

/// 服务端二进制帧解析结果。
struct DecodedFrame {
    bool ok = false;
    /// Raw 模式：帧本身是 {"op":"binary"} JSON 头（Python WsBackend 把它
    /// 经 json.dumps().encode() 以二进制帧发出）。channel_id 已解析，
    /// 会话层应记录 pending channel 并跳过分发。
    bool is_binary_header = false;
    /// Foxglove 取自帧头；Raw 取自 {"op":"binary"} 头；RawPrefix 为 -1
    int channel_id = -1;
    /// 仅 RawPrefix：首字节 msg_type
    int prefix_type = -1;
    int64_t timestamp_ns = 0;
    std::string payload;
};

/// 解析服务端二进制帧。
/// @param protocol        线上协议
/// @param data            帧内容
/// @param pending_channel Raw 模式下由 {"op":"binary"} 头指定的 channel
DecodedFrame decode_frame(WsSubProtocol protocol, const std::string& data,
                          int pending_channel);

/// 构造 subscribe 请求文本（RawPrefix 无握手，返回空串）。
std::string subscribe_request(WsSubProtocol protocol,
                              const std::vector<int>& channel_ids);

}  // namespace ws_sub_proto
}  // namespace datatools

#endif  // DATATOOLS_CPP_WS_SUBSCRIBER_PROTOCOL_HPP
