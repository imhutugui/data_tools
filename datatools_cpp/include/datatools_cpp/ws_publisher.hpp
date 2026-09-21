// datatools_cpp — WebSocket (Foxglove) 发布端（服务器）。
//
// 对齐 Python datatools.backend.ws_backend.WsBackend：
//   - advertise(topic, schema_desc) → channel id（从 1 开始）
//   - publish(channel_id, payload, timestamp_ns)
//   - is_healthy()
//
// 支持两种线上协议（构造时选择）：
//
//   1. WsProtocol::Foxglove（默认）— 标准 Foxglove WebSocket 协议 v1，
//      Foxglove Studio 可直接连接：
//        serverInfo : {"op":"serverInfo","name":..,"capabilities":[..],"supportedEncodings":[..]}
//        advertise  : {"op":"advertise","channels":[{"id":1,"topic":"..","encoding":"protobuf",...}]}
//        subscribe  : {"op":"subscribe","subscriptions":[{"id":1,"channelId":1}]}
//        message    : 单个二进制帧 [0x01][u32 LE channel_id][u64 LE ts_ns][payload]
//
//   2. WsProtocol::Raw — 与 Python WsBackend raw 模式逐字节一致，
//      可与 Python WsSubBackend 互通：
//        serverInfo : {"type":"serverInfo","name":..,"time":<ns>}
//        advertise  : {"op":"advertise","id":"1","channel":{"topic":"..",...}}
//        subscribe  : {"op":"subscribe","channels":["1",...]}
//        message    : 先发文本 {"op":"binary","channel":"1"}，再发二进制帧
//                     [8B 大端 ts_ns][payload]
//
// 线程模型:
//   - 内部使用 Boost.Asio/Beast，单个 io_context 在后台线程运行。
//   - advertise()/publish() 可从任意线程调用；写入会被投递到该连接的
//     strand 上串行执行，因此无需调用方加锁。
//   - 每个连接的发送队列有上限，超限丢弃最旧的帧（与 eCAL 单缓冲丢帧同理）。
//
// 实现分层（src/ 内部）：
//   - ws_protocol.{hpp,cpp}  协议编解码（serverInfo/advertise/消息帧/subscribe）
//   - ws_session.{hpp,cpp}   单个连接（握手、收发队列、订阅过滤）
//   - ws_publisher.cpp       服务器生命周期与本类公开 API

#ifndef DATATOOLS_CPP_WS_PUBLISHER_HPP
#define DATATOOLS_CPP_WS_PUBLISHER_HPP

#ifndef DATATOOLS_CPP_HAS_WS
#error "WebSocket backend not enabled. Reconfigure with: xmake f --ws=y"
#endif

#include <datatools_cpp/export.hpp>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <datatools_cpp/proto_schema.hpp>
#include <datatools_cpp/proto_utils.hpp>

namespace datatools {

/// WebSocket 线上协议选择。
enum class WsProtocol {
    Foxglove,  ///< 标准 Foxglove 协议 v1（Foxglove Studio 可直接连接）
    Raw,       ///< 兼容 Python WsBackend raw 模式（可与 Python WsSubBackend 互通）
};

/// channel 元信息（advertise 用）。
struct WsChannelInfo {
    std::string topic;
    std::string encoding = "protobuf";
    std::string schema_name;      ///< 如 "sensor_msgs.msg.pb.Imu"
    std::string schema_encoding;  ///< 空则跟随 encoding
    std::string schema;           ///< schema 内容（如序列化的 FileDescriptorSet）
};

/// 单个客户端的连接级统计。
///
/// `sent_frames/bytes` 是已成功写出的帧/字节；`dropped_frames` 是发送队列
/// 满（`kMaxQueuedFrames=4096`）而丢弃的最旧帧数 —— 非零即表示该客户端
/// 消费速度跟不上发布速度（慢客户端）。
struct WsClientStats {
    uint64_t client_id = 0;        ///< 服务器分配的连接序号（从 1 开始）
    std::string remote;            ///< 远端 "ip:port"
    size_t sent_frames = 0;        ///< 已成功写出的帧数（含 serverInfo/advertise 文本）
    size_t sent_bytes = 0;         ///< 已成功写出的字节数
    size_t dropped_frames = 0;     ///< 队列满而丢弃的帧数（慢客户端信号）
    size_t queued_frames = 0;      ///< 当前排队帧数（瞬时水位）
    size_t max_queued_frames = 0;  ///< 历史最大排队帧数
    size_t received_text = 0;      ///< 收到的文本帧数（subscribe 等控制帧）
    bool   subscribed = false;     ///< 已发过 subscribe（Foxglove 模式）
};

/// 服务器级累计指标快照。
struct WsServerStats {
    size_t clients = 0;             ///< 当前连接数
    size_t published = 0;           ///< 已调用 publish() 的消息数
    size_t accepted_clients = 0;    ///< 累计接受过的连接数（含已断开）
    size_t closed_clients = 0;      ///< 累计断开的连接数
    size_t drops_total = 0;         ///< 全部连接累计丢弃帧数（慢客户端总量）
    size_t slowest_client_id = 0;   ///< 丢弃最多帧的 client id（0 = 无丢弃）
    size_t slowest_client_drops = 0;///< 该 client 的丢弃帧数
};

class DATATOOLS_CPP_API WsPublisher {
public:
    /// @param host         监听地址，"0.0.0.0" 表示所有网卡
    /// @param port         监听端口（0 = 由系统分配，可用 port() 查询）
    /// @param protocol     线上协议（Foxglove / Raw）
    /// @param server_name  serverInfo 中的 name
    explicit WsPublisher(std::string host = "0.0.0.0", uint16_t port = 8765,
                         WsProtocol protocol = WsProtocol::Foxglove,
                         std::string server_name = "datatools");
    ~WsPublisher();

    WsPublisher(const WsPublisher&) = delete;
    WsPublisher& operator=(const WsPublisher&) = delete;

    /// 绑定端口并启动后台 IO 线程（非阻塞）。失败抛 std::runtime_error。
    void start();
    /// 停止服务器并关闭所有连接（幂等）。
    void stop();

    bool is_running() const;

    /// 注册 channel，返回 channel id（从 1 开始）。
    /// 与 Python WsBackend 一致：每次调用分配新的 id（不去重）。
    int advertise(const std::string& topic, const std::string& schema_desc = "");
    int advertise(const WsChannelInfo& info);

    /// 便捷：按生成的 proto 类型注册 channel，自动填入
    /// schemaName（消息 full name）与 base64 FileDescriptorSet schema，
    /// 使 Foxglove Studio 能直接解码 protobuf payload。
    ///
    ///     pub.advertise_proto<sensor_msgs::msg::pb::Imu>("/sensor_msgs/Imu");
    template <typename T>
    int advertise_proto(const std::string& topic) {
        WsChannelInfo info;
        info.topic = topic;
        info.encoding = "protobuf";
        info.schema_encoding = "protobuf";
        info.schema_name = schema_name<T>();
        info.schema = schema_base64<T>();
        return advertise(info);
    }

    /// 按 channel id 发布（payload 不含任何长度/时间戳前缀，函数内部附加）。
    void publish(int channel_id, const uint8_t* payload, size_t payload_size,
                 int64_t timestamp_ns);
    /// 按 topic 名发布（发布到该 topic 最近一次 advertise 得到的 channel）。
    void publish(const std::string& topic, const uint8_t* payload,
                 size_t payload_size, int64_t timestamp_ns);

    /// 便捷：序列化 proto + 附加时间戳 + 发布。
    template <typename T>
    void publish_proto(int channel_id, const T& msg, int64_t timestamp_ns) {
        const std::string bytes = msg.SerializeAsString();
        publish(channel_id,
                reinterpret_cast<const uint8_t*>(bytes.data()), bytes.size(),
                timestamp_ns);
    }
    template <typename T>
    void publish_proto(const std::string& topic, const T& msg,
                       int64_t timestamp_ns) {
        const std::string bytes = msg.SerializeAsString();
        publish(topic, reinterpret_cast<const uint8_t*>(bytes.data()),
                bytes.size(), timestamp_ns);
    }

    /// 当前已连接客户端数。
    size_t client_count() const;
    /// 已成功入队的消息数。
    size_t published_count() const;
    /// 已注册 channel 数。
    size_t channel_count() const;
    /// 实际绑定端口。
    uint16_t port() const;
    WsProtocol protocol() const;

    /// ---- 监控指标（v0.9）----

    /// 服务器级累计指标快照（含慢客户端定位）。
    WsServerStats stats() const;
    /// 每个在线客户端的连接级统计快照（顺序 = 连接建立顺序，非稳定排序）。
    std::vector<WsClientStats> client_stats() const;
    /// 按 client id 查询单个客户端的统计；不存在（已断开/未知）返回 false。
    bool client_stats(uint64_t client_id, WsClientStats* out) const;

private:
    /// 服务器实现（定义在 ws_publisher.cpp）。
    struct Impl;
    std::unique_ptr<Impl> _impl;
};

}  // namespace datatools

#endif  // DATATOOLS_CPP_WS_PUBLISHER_HPP
