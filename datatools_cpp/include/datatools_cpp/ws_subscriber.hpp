// datatools_cpp — WebSocket 订阅端（客户端）。
//
// 对齐 Python datatools.subscriber.ws_subscriber.WsSubBackend：
//   - 作为 WebSocket 客户端连接服务端，按协议完成握手后接收业务消息
//   - subscribe() 注册关心的 topic，on_message() 注册回调
//   - 支持 Python 的 raw 1B-type 前缀流模式（set_type_mapping）
//   - is_healthy() / received_count()
//
// 三种线上协议（构造时选择）：
//
//   1. WsSubProtocol::Foxglove（默认）— 标准 Foxglove WebSocket 协议 v1，
//      可连接 Foxglove Studio 或 datatools 的 WsProtocol::Foxglove 发布端：
//        server → 客户端 : {"op":"serverInfo",...} / {"op":"advertise","channels":[{"id":1,"topic":"/imu"}]}
//        客户端 → server : {"op":"subscribe","subscriptions":[{"id":1,"channelId":1}]}
//        server → 客户端 : 单个二进制帧 [0x01][u32 LE channel_id][u64 LE ts_ns][payload]
//
//   2. WsSubProtocol::Raw — 与 Python WsBackend / WsSubBackend
//      （config.ws_raw_prefix=False）逐字节一致，可与二者互通：
//        server → 客户端 : {"type":"serverInfo",...} / {"op":"advertise","id":"1","channel":{"topic":"/imu"}}
//        客户端 → server : {"op":"subscribe","channels":["1"]}
//        server → 客户端 : 文本 {"op":"binary","channel":"1"} 随后一帧二进制
//                          [8B 大端 ts_ns][payload]
//
//   3. WsSubProtocol::RawPrefix — Python config.ws_raw_prefix=True 的
//      1B-type 前缀流（run_slam_test_v2.py 风格），无握手：
//        每帧 = 二进制 [1B msg_type][protobuf payload]
//      topic 由 set_type_mapping(msg_type, topic) 提供；未映射的帧被丢弃
//      （Python 会兜底成 "raw:<n>" 并分发，这里改为计入 unknown 计数）。
//
// 说明：
//   - 支持 ws://（明文）与 **wss://（TLS）**；wss:// 需要编译期启用 OpenSSL，
//     证书校验参数用 set_tls_options() 配置（自签名测试服务器可关校验）。
//   - 默认**不自动重连**（与 ZMQ/eCAL 消费端一致）：连接断开后订阅端进入停止
//     状态、run() 返回。用 set_reconnect_options() 开启断线自动重连（指数退避，
//     重连成功后重新 advertise/subscribe）。
//
// 用法:
//
//     #include <datatools_cpp/ws_subscriber.hpp>
//     #include "sensor_msgs/msg/Imu.pb.h"
//
//     datatools::WsSubscriber sub("ws://127.0.0.1:8765");
//     sub.subscribe({"/sensor_msgs/Imu"});
//     sub.on_message([](const datatools::TopicMessage& msg) {
//         sensor_msgs::msg::pb::Imu imu;
//         if (parse_proto(msg.payload.data(), msg.payload.size(), imu)) {
//             // 使用 imu / msg.topic / msg.timestamp_ns
//         }
//     });
//     sub.run();          // 阻塞；连接断开或 stop() 后返回
//
// 线程模型:
//   - 内部 io_context 在后台线程运行（start()/run() 之后）。
//   - on_message 回调在该线程中执行，需保证线程安全且不要做重活。
//   - stop() 可跨线程调用（幂等）。

#ifndef DATATOOLS_CPP_WS_SUBSCRIBER_HPP
#define DATATOOLS_CPP_WS_SUBSCRIBER_HPP

#ifndef DATATOOLS_CPP_HAS_WS
#error "WebSocket backend not enabled. Reconfigure with: xmake f --ws=y"
#endif

#include <datatools_cpp/export.hpp>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <datatools_cpp/message_types.hpp>

namespace datatools {

/// WebSocket 订阅端线上协议。
enum class WsSubProtocol {
    Foxglove,   ///< 标准 Foxglove 协议 v1（Foxglove Studio / WsPublisher Foxglove 模式）
    Raw,        ///< Python WsBackend / WsSubBackend 兼容格式
    RawPrefix,  ///< 1B msg_type 前缀流，无握手（Python ws_raw_prefix=True）
};

/// wss://（TLS）连接参数。需在 start() 之前设置。
struct WsTlsOptions {
    /// 是否校验服务端证书。自签名/测试服务器可置 false（生产环境不建议）。
    bool verify_peer = true;
    /// 自定义 CA bundle（PEM 文件）；空则用系统默认 CA（verify_peer=false 时忽略）。
    std::string ca_file;
};

/// 断线自动重连策略。需在 start() 之前设置。
struct WsReconnectOptions {
    /// 是否开启自动重连（默认关闭）。
    bool enabled = false;
    /// 首次重试延迟（秒），之后按指数退避增长。
    double initial_delay_s = 0.5;
    /// 重试延迟上限（秒）。
    double max_delay_s = 10.0;
    /// 最多重试次数；0 = 不限制。
    int max_attempts = 0;
};

class DATATOOLS_CPP_API WsSubscriber {
public:
    /// @param url      服务端地址，形如 "ws://127.0.0.1:8765" / "ws://host:port/path"
    ///                 （省略端口则用 80）。wss:// 不支持。
    /// @param protocol 线上协议
    explicit WsSubscriber(std::string url,
                          WsSubProtocol protocol = WsSubProtocol::Foxglove);
    ~WsSubscriber();

    WsSubscriber(const WsSubscriber&) = delete;
    WsSubscriber& operator=(const WsSubscriber&) = delete;

    /// 设置关心的 topic 列表（可多次调用）。
    ///  - Foxglove / Raw：服务端 advertise 的 channel 中，topic 命中列表的才订阅；
    ///    列表为空表示订阅全部 advertise 的 channel。
    ///  - RawPrefix：无 advertise，topic 由 set_type_mapping() 提供。
    void subscribe(const std::vector<std::string>& topics);

    /// 设置消息回调（在接收线程中执行）。
    void on_message(MessageCallback cb);

    /// 设置 TLS 参数（仅 wss:// 生效；需在 start() 之前调用）。
    void set_tls_options(const WsTlsOptions& options);

    /// 设置断线自动重连策略（需在 start() 之前调用）。
    /// 开启后：连接断开不会让 run() 返回，而是在后台按指数退避重连；
    /// 重连成功后 serverInfo/advertise 会重新到达，订阅端会重新订阅。
    /// 注意：首次连接仍然由 start() 负责，失败会抛 std::runtime_error（不重试）。
    void set_reconnect_options(const WsReconnectOptions& options);

    /// RawPrefix 模式：注册 msg_type → topic 映射（对应 Python set_type_mapping）。
    void set_type_mapping(int msg_type, const std::string& topic);

    /// 连接服务端并启动后台接收线程（非阻塞）。
    /// 连接在 10s 内未建立时停止并抛 std::runtime_error。
    /// 断开 / stop() 之后可再次调用以重连（会先回收上一次的接收线程）。
    void start();

    /// 阻塞运行，直到停止或连接断开。
    /// 从未 start() 过则先 start()；已启动过则只等待（**不隐式重连**）。
    void run();

    /// 停止并断开（线程安全、幂等）。
    /// 可从 on_message 回调中调用（此时跳过接收线程的 join，由析构完成）。
    /// 不要在回调中析构 WsSubscriber。
    void stop();

    /// 是否处于启动状态（start() 之后、stop()/断开之前）。
    /// 开启自动重连后，断线期间仍为 true。
    bool is_running() const;

    /// 已启动且连接仍存活（对应 Python is_healthy()）。
    /// 自动重连等待期间为 false。
    bool is_healthy() const;

    /// 是否正在等待重连。
    bool is_reconnecting() const;

    /// 已成功建立连接的次数（含重连）。可用于确认确实发生过重连。
    size_t connect_count() const;

    /// 已解析并分发的消息数（无论是否注册了回调）。
    size_t received_count() const;
    /// 无法解析的帧数（JSON 解析失败 / 帧头非法）。
    size_t malformed_count() const;
    /// channel 或 msg_type 未登记的帧数。
    size_t unknown_channel_count() const;

    /// 已从 advertise 学到的 channel 数（RawPrefix 模式恒为 0）。
    size_t channel_count() const;

    const std::string& url() const;
    WsSubProtocol protocol() const;

private:
    struct Impl;
    std::unique_ptr<Impl> _impl;
};

}  // namespace datatools

#endif  // DATATOOLS_CPP_WS_SUBSCRIBER_HPP
