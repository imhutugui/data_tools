// datatools_cpp — WebSocket 订阅端连接层（内部头文件）。
//
// 只负责「一条客户端连接」：DNS 解析 → TCP 连接 →（TLS 握手）→ WS 握手 →
// 读循环 → 写队列。线上格式解析在 ws_subscriber_protocol.{hpp,cpp}；
// 订阅端状态（channel 表、回调、计数、重连）在 ws_subscriber.cpp。
//
// 为同时支持 ws:// 与 wss://，连接按 stream 类型模板化：
//   - boost::beast::tcp_stream                    → ws://
//   - boost::beast::ssl_stream<boost::beast::tcp_stream> → wss://（需 DATATOOLS_CPP_HAS_TLS）
// 实现放在 .cpp 里，通过显式实例化提供两种类型，避免把 Beast 的复杂度写进头文件。
//
// 协议解析结果通过 WsClientHost 回调交给订阅端，因此本层不依赖 WsSubscriber。

#ifndef DATATOOLS_CPP_WS_SUBSCRIBER_SESSION_HPP
#define DATATOOLS_CPP_WS_SUBSCRIBER_SESSION_HPP

#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

#include <boost/asio.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/websocket.hpp>

#ifdef DATATOOLS_CPP_HAS_TLS
#include <boost/beast/ssl.hpp>
#endif

#include <datatools_cpp/ws_subscriber.hpp>

#include "ws_subscriber_protocol.hpp"

namespace datatools {

/// 连接层向订阅端上报的回调。
/// 所有回调都在该连接的 io_context 线程上执行。
class WsClientHost {
public:
    virtual ~WsClientHost() = default;

    /// 线上协议（决定握手子协议与帧解析方式）。
    virtual WsSubProtocol protocol() const = 0;
    /// 收到 advertise（两种协议的形状已在协议层归一化）。
    virtual void on_advertise(
        const std::vector<ws_sub_proto::AdvertisedChannel>& channels) = 0;
    /// 收到一条业务消息（frame.ok == true）。
    virtual void on_frame(const ws_sub_proto::DecodedFrame& frame) = 0;
    /// 收到无法解析的帧（JSON 解析失败 / 二进制帧头非法）。
    virtual void on_malformed() = 0;
    /// 握手完成，连接可用。
    virtual void on_connected() = 0;
    /// 连接断开（含连接失败）。每次连接只回调一次。
    virtual void on_disconnected() = 0;
};

/// 与 stream 类型无关的连接接口（订阅端只持有这个）。
class WsClientSessionBase {
public:
    virtual ~WsClientSessionBase() = default;

    /// 发起解析/连接/握手（非阻塞）。
    virtual void run() = 0;
    /// 发送一帧文本消息（线程安全）。
    virtual void send_text(std::string text) = 0;
    /// 主动关闭（线程安全、幂等）。
    virtual void close_async() = 0;
    /// 是否已成功握手。
    virtual bool is_connected() const = 0;
};

/// 单条 WebSocket 客户端连接。
///
/// 线程模型：所有操作都在所属 io_context 的线程上串行执行。
/// send_text() / close_async() 可从任意线程调用（内部 net::post）。
template <typename Stream>
class WsClientSession : public WsClientSessionBase,
                        public std::enable_shared_from_this<WsClientSession<Stream>> {
public:
    WsClientSession(boost::asio::io_context& ioc, Stream stream, std::string host,
                    std::string port, std::string target, WsClientHost* host_cb);

    void run() override;
    void send_text(std::string text) override;
    void close_async() override;
    bool is_connected() const override { return connected_; }

private:
    void on_resolve(boost::beast::error_code ec,
                    boost::asio::ip::tcp::resolver::results_type results);
    void on_connect(
        boost::beast::error_code ec,
        const boost::asio::ip::tcp::resolver::results_type::endpoint_type& ep);
    void do_ws_handshake();
    void on_handshake(boost::beast::error_code ec);

    void do_read();
    void on_read(boost::beast::error_code ec, std::size_t bytes);
    void handle_text(const std::string& text);
    void handle_binary(const std::string& data);

    void do_write();
    void on_write(boost::beast::error_code ec, std::size_t bytes);

    void close();

    boost::asio::ip::tcp::resolver resolver_;
    boost::beast::websocket::stream<Stream> ws_;
    boost::beast::flat_buffer buffer_;

    std::string host_;
    std::string port_;
    std::string target_;
    WsClientHost* host_cb_ = nullptr;

    std::deque<std::shared_ptr<const std::string>> write_queue_;
    std::shared_ptr<const std::string> current_;
    bool writing_ = false;
    bool closed_ = false;
    bool connected_ = false;
    int pending_channel_ = -1;  ///< raw 模式下 {"op":"binary"} 头指定的 channel
};

/// ws:// 连接。
using WsPlainClientSession = WsClientSession<boost::beast::tcp_stream>;

#ifdef DATATOOLS_CPP_HAS_TLS
/// wss:// 连接（TLS）。
using WsTlsClientSession =
    WsClientSession<boost::beast::ssl_stream<boost::beast::tcp_stream>>;
#endif

}  // namespace datatools

#endif  // DATATOOLS_CPP_WS_SUBSCRIBER_SESSION_HPP
