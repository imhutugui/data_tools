// datatools_cpp — WebSocket 连接层（内部头文件）。
//
// 本文件只关心「一条连接」：握手、读循环、订阅集合、发送队列。
// 协议格式在 ws_protocol.hpp；服务器的连接管理在 ws_publisher.cpp。
//
// 为了不与发布端实现互相纠缠，WsSession 通过 WsSessionHost 接口访问服务器
// （由其 WsPublisher::Impl 实现），因此既不需要 friend，也能单独测试。

#ifndef DATATOOLS_CPP_WS_SESSION_HPP
#define DATATOOLS_CPP_WS_SESSION_HPP

#include <cstdint>
#include <deque>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <boost/asio.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/websocket.hpp>

#include <datatools_cpp/ws_publisher.hpp>

namespace datatools {

class WsSession;

// WsClientStats 定义在公开头文件 ws_publisher.hpp（连接层与服务器层共用）。

/// 连接层对服务器的最小依赖（由 WsPublisher::Impl 实现）。
class WsSessionHost {
public:
    virtual ~WsSessionHost() = default;

    /// 线上协议（决定 serverInfo / advertise / 消息帧的编码方式）。
    virtual WsProtocol protocol() const = 0;

    /// 连接握手完成。
    virtual void on_session_open(const std::shared_ptr<WsSession>& session) = 0;
    /// 连接已关闭（可从任意线程调用，幂等）。
    virtual void on_session_closed(WsSession* session) = 0;

    /// 新连接的首条 serverInfo 文本。
    virtual std::string server_info_text(uint64_t client_id) const = 0;
    /// 新连接需要下发的全部 advertise 文本。
    virtual std::vector<std::string> advertise_texts() const = 0;

    /// 某连接的发送队列已满、丢弃了最旧帧（慢客户端信号；在连接 strand 上调用）。
    virtual void on_session_dropped_frame(uint64_t client_id) = 0;
};

/// 单个 WebSocket 客户端连接。
///
/// 线程模型：所有读写都在该连接自己的 strand 上串行执行。
/// send_text() / deliver() / close_async() 可从任意线程调用（内部 net::post）。
class WsSession : public std::enable_shared_from_this<WsSession> {
public:
    WsSession(boost::asio::ip::tcp::socket&& socket, WsSessionHost* host,
              uint64_t client_id);

    /// 开始握手 + 读循环（非阻塞）。
    void run();

    /// 发送一帧文本消息（线程安全）。
    void send_text(std::string text);

    /// 投递一条业务消息（线程安全；按协议过滤/编码后入队）。
    void deliver(int channel_id, int64_t timestamp_ns,
                 const std::shared_ptr<const std::string>& payload);

    /// 由服务器主动关闭（线程安全）。
    void close_async();

    /// 连接级统计快照（线程安全；数值为近似值，读时该连接可能仍在写）。
    WsClientStats stats() const;

private:
    // ---- 握手 ----
    void do_read_request();
    void on_read_request(boost::beast::error_code ec, std::size_t bytes);
    void on_accept(boost::beast::error_code ec);

    // ---- 读 ----
    void do_read();
    void on_read(boost::beast::error_code ec, std::size_t bytes);
    void handle_text(const std::string& text);

    // ---- 写 ----
    void frame_and_enqueue(int channel_id, int64_t timestamp_ns,
                           const std::shared_ptr<const std::string>& payload);
    void enqueue_on_strand(bool binary, std::string data);
    void do_write();
    void on_write(boost::beast::error_code ec, std::size_t bytes);

    /// 通知 host 有帧因队列满被丢弃（在 strand 上调用）。
    void notify_drop();

    void close();

    boost::beast::websocket::stream<boost::asio::ip::tcp::socket> ws_;
    boost::beast::flat_buffer buffer_;
    boost::beast::http::request<boost::beast::http::string_body> req_;
    WsSessionHost* host_ = nullptr;
    uint64_t client_id_ = 0;

    std::deque<std::pair<bool, std::string>> queue_;  // (binary?, data)
    std::pair<bool, std::string> current_;
    bool writing_ = false;
    bool closed_ = false;
    std::set<int> subscriptions_;

    // ---- 连接级统计（仅 strand 访问）----
    WsClientStats stats_;
};

}  // namespace datatools

#endif  // DATATOOLS_CPP_WS_SESSION_HPP
