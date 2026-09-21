// datatools_cpp — WebSocket 订阅端连接层实现。
//
// 基于 Boost.Beast/Asio 的 WebSocket 客户端：DNS 解析 → TCP →（TLS）→ 握手 → 读循环。
// 帧解析交给 ws_subscriber_protocol，结果通过 WsClientHost 回调上报。
//
// 文件末尾对 ws:// 与 wss:// 两种 stream 类型做显式实例化。

#include "ws_subscriber_session.hpp"

#include "ws_protocol.hpp"  // kFoxgloveSubprotocol（与发布端共用）

namespace datatools {

namespace beast = boost::beast;
namespace http = beast::http;
namespace websocket = beast::websocket;
namespace net = boost::asio;
using tcp = net::ip::tcp;

template <typename Stream>
WsClientSession<Stream>::WsClientSession(net::io_context& ioc, Stream stream,
                                        std::string host, std::string port,
                                        std::string target, WsClientHost* host_cb)
    : resolver_(ioc),
      ws_(std::move(stream)),
      host_(std::move(host)),
      port_(std::move(port)),
      target_(std::move(target)),
      host_cb_(host_cb) {}

template <typename Stream>
void WsClientSession<Stream>::run() {
    resolver_.async_resolve(
        host_, port_,
        beast::bind_front_handler(&WsClientSession::on_resolve,
                                  this->shared_from_this()));
}

template <typename Stream>
void WsClientSession<Stream>::send_text(std::string text) {
    auto self = this->shared_from_this();
    net::post(ws_.get_executor(), [self, text = std::move(text)]() mutable {
        if (self->closed_) {
            return;
        }
        self->write_queue_.push_back(
            std::make_shared<const std::string>(std::move(text)));
        if (!self->writing_) {
            self->do_write();
        }
    });
}

template <typename Stream>
void WsClientSession<Stream>::close_async() {
    auto self = this->shared_from_this();
    net::post(ws_.get_executor(), [self]() { self->close(); });
}

// ------------------------------------------------------------------
// 连接建立
// ------------------------------------------------------------------
template <typename Stream>
void WsClientSession<Stream>::on_resolve(beast::error_code ec,
                                        tcp::resolver::results_type results) {
    if (ec) {
        close();
        return;
    }
    beast::get_lowest_layer(ws_).async_connect(
        results, beast::bind_front_handler(&WsClientSession::on_connect,
                                           this->shared_from_this()));
}

template <typename Stream>
void WsClientSession<Stream>::on_connect(
    beast::error_code ec,
    const tcp::resolver::results_type::endpoint_type&) {
    if (ec) {
        close();
        return;
    }
    // 客户端角色：握手超时 30s，空闲超时为 none（订阅端可能长时间无消息）
    ws_.set_option(
        websocket::stream_base::timeout::suggested(beast::role_type::client));
    ws_.read_message_max(64 * 1024 * 1024);
    if (host_cb_->protocol() == WsSubProtocol::Foxglove) {
        // Foxglove Studio 只在客户端请求子协议时才接受连接
        ws_.set_option(websocket::stream_base::decorator(
            [](websocket::request_type& req) {
                req.set(http::field::sec_websocket_protocol,
                        ws_proto::kFoxgloveSubprotocol);
            }));
    }

#if defined(DATATOOLS_CPP_HAS_TLS)
    if constexpr (std::is_same<
                      Stream,
                      beast::ssl_stream<beast::tcp_stream>>::value) {
        // TLS：先 SNI（虚拟主机必需），再做 TLS 握手
        if (SSL_set_tlsext_host_name(ws_.next_layer().native_handle(),
                                     host_.c_str()) != 1) {
            close();
            return;
        }
        auto self = this->shared_from_this();
        ws_.next_layer().async_handshake(
            net::ssl::stream_base::client, [self](beast::error_code tls_ec) {
                if (tls_ec) {
                    self->close();
                    return;
                }
                self->do_ws_handshake();
            });
        return;
    }
#endif
    do_ws_handshake();
}

template <typename Stream>
void WsClientSession<Stream>::do_ws_handshake() {
    ws_.async_handshake(host_, target_,
                        beast::bind_front_handler(&WsClientSession::on_handshake,
                                                  this->shared_from_this()));
}

template <typename Stream>
void WsClientSession<Stream>::on_handshake(beast::error_code ec) {
    if (ec) {
        close();
        return;
    }
    connected_ = true;
    host_cb_->on_connected();
    do_read();
}

// ------------------------------------------------------------------
// 读
// ------------------------------------------------------------------
template <typename Stream>
void WsClientSession<Stream>::do_read() {
    ws_.async_read(buffer_,
                   beast::bind_front_handler(&WsClientSession::on_read,
                                             this->shared_from_this()));
}

template <typename Stream>
void WsClientSession<Stream>::on_read(beast::error_code ec, std::size_t) {
    if (ec) {
        close();
        return;
    }
    const bool is_binary = ws_.got_binary();
    std::string data = beast::buffers_to_string(buffer_.data());
    buffer_.consume(buffer_.size());
    if (is_binary) {
        handle_binary(data);
    } else {
        handle_text(data);
    }
    if (!closed_) {
        do_read();
    }
}

template <typename Stream>
void WsClientSession<Stream>::handle_text(const std::string& text) {
    const ws_sub_proto::ParsedText parsed = ws_sub_proto::parse_text(text);
    switch (parsed.kind) {
        case ws_sub_proto::TextKind::Advertise:
            host_cb_->on_advertise(parsed.channels);
            break;
        case ws_sub_proto::TextKind::BinaryHeader:
            pending_channel_ = parsed.channel_id;
            break;
        case ws_sub_proto::TextKind::Malformed:
            host_cb_->on_malformed();
            break;
        case ws_sub_proto::TextKind::ServerInfo:
        case ws_sub_proto::TextKind::Unknown:
            break;
    }
}

template <typename Stream>
void WsClientSession<Stream>::handle_binary(const std::string& data) {
    const ws_sub_proto::DecodedFrame frame = ws_sub_proto::decode_frame(
        host_cb_->protocol(), data, pending_channel_);
    if (frame.is_binary_header) {
        // Python WsBackend 把 {"op":"binary"} 头以二进制帧发出；
        // 记下 channel 供随后的数据帧使用，本身不分发。
        pending_channel_ = frame.channel_id;
        return;
    }
    if (!frame.ok) {
        host_cb_->on_malformed();
        return;
    }
    host_cb_->on_frame(frame);
}

// ------------------------------------------------------------------
// 写
// ------------------------------------------------------------------
template <typename Stream>
void WsClientSession<Stream>::do_write() {
    if (closed_ || write_queue_.empty()) {
        writing_ = false;
        return;
    }
    writing_ = true;
    current_ = write_queue_.front();
    write_queue_.pop_front();
    ws_.text(true);
    ws_.async_write(net::buffer(*current_),
                    beast::bind_front_handler(&WsClientSession::on_write,
                                              this->shared_from_this()));
}

template <typename Stream>
void WsClientSession<Stream>::on_write(beast::error_code ec, std::size_t) {
    if (ec) {
        close();
        return;
    }
    do_write();
}

template <typename Stream>
void WsClientSession<Stream>::close() {
    if (closed_) {
        return;
    }
    closed_ = true;
    write_queue_.clear();
    beast::error_code ec;
    beast::get_lowest_layer(ws_).socket().shutdown(tcp::socket::shutdown_both, ec);
    beast::get_lowest_layer(ws_).socket().close(ec);
    if (host_cb_ != nullptr) {
        host_cb_->on_disconnected();
    }
}

// ------------------------------------------------------------------
// 显式实例化：ws:// 与 wss:// 各一份
// ------------------------------------------------------------------
template class WsClientSession<beast::tcp_stream>;
#ifdef DATATOOLS_CPP_HAS_TLS
template class WsClientSession<beast::ssl_stream<beast::tcp_stream>>;
#endif

}  // namespace datatools
