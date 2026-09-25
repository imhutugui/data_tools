// datatools_cpp — WebSocket 连接层实现。
//
// 基于 Boost.Beast/Asio 实现单个客户端的读循环与发送队列。
// 所有操作都投递到该连接自己的 strand 上串行执行，因此调用方无需加锁。
// 协议格式（serverInfo/advertise/消息帧/subscribe）在 ws_protocol.cpp。

#include "ws_session.hpp"

#include "ws_protocol.hpp"

#include "datatools_logging.hpp"

namespace datatools {

namespace beast = boost::beast;
namespace http = beast::http;
namespace websocket = beast::websocket;
namespace net = boost::asio;
using tcp = net::ip::tcp;

WsSession::WsSession(tcp::socket&& socket, WsSessionHost* host,
                     uint64_t client_id)
    : ws_(std::move(socket)), host_(host), client_id_(client_id) {
    stats_.client_id = client_id;
    beast::error_code ec;
    const auto ep = ws_.next_layer().remote_endpoint(ec);
    if (!ec) {
        stats_.remote = ep.address().to_string() + ":" +
                        std::to_string(ep.port());
    }
}

WsClientStats WsSession::stats() const {
    // 仅读 strand 私有的标量；为了不阻塞发布线程直接快照。
    // （stats_ 只在 strand 上写，这里读到的可能是略微过期的值。）
    return stats_;
}

void WsSession::run() {
    ws_.set_option(
        websocket::stream_base::timeout::suggested(beast::role_type::server));
    ws_.read_message_max(16 * 1024 * 1024);
    ws_.auto_fragment(false);
    net::post(ws_.get_executor(),
              beast::bind_front_handler(&WsSession::do_read_request,
                                        shared_from_this()));
}

void WsSession::send_text(std::string text) {
    auto self = shared_from_this();
    net::post(ws_.get_executor(), [self, text = std::move(text)]() mutable {
        self->enqueue_on_strand(false, std::move(text));
    });
}

void WsSession::deliver(int channel_id, int64_t timestamp_ns,
                        const std::shared_ptr<const std::string>& payload) {
    auto self = shared_from_this();
    net::post(ws_.get_executor(), [self, channel_id, timestamp_ns, payload]() {
        self->frame_and_enqueue(channel_id, timestamp_ns, payload);
    });
}

void WsSession::close_async() {
    auto self = shared_from_this();
    net::post(ws_.get_executor(), [self]() { self->close(); });
}

// ------------------------------------------------------------------
// 握手
// ------------------------------------------------------------------
void WsSession::do_read_request() {
    http::async_read(ws_.next_layer(), buffer_, req_,
                     beast::bind_front_handler(&WsSession::on_read_request,
                                               shared_from_this()));
}

void WsSession::on_read_request(beast::error_code ec, std::size_t) {
    if (ec) {
        close();
        return;
    }
    // Foxglove Studio 会请求子协议 foxglove.websocket.v1，服务器必须回选，
    // 否则浏览器会拒绝连接。我们的测试客户端不请求，因此按需回选。
    const std::string protos =
        std::string(req_[http::field::sec_websocket_protocol]);
    if (protos.find(ws_proto::kFoxgloveSubprotocol) != std::string::npos) {
        ws_.set_option(websocket::stream_base::decorator(
            [](websocket::response_type& res) {
                res.set(http::field::sec_websocket_protocol,
                        ws_proto::kFoxgloveSubprotocol);
            }));
    }
    ws_.async_accept(req_, beast::bind_front_handler(&WsSession::on_accept,
                                                     shared_from_this()));
}

void WsSession::on_accept(beast::error_code ec) {
    if (ec) {
        close();
        return;
    }
    host_->on_session_open(shared_from_this());
    enqueue_on_strand(false, host_->server_info_text(client_id_));
    for (auto& text : host_->advertise_texts()) {
        enqueue_on_strand(false, std::move(text));
    }
    do_read();
}

// ------------------------------------------------------------------
// 读
// ------------------------------------------------------------------
void WsSession::do_read() {
    ws_.async_read(buffer_, beast::bind_front_handler(&WsSession::on_read,
                                                      shared_from_this()));
}

void WsSession::on_read(beast::error_code ec, std::size_t) {
    if (ec) {
        close();
        return;
    }
    const bool is_binary = ws_.got_binary();
    std::string data = beast::buffers_to_string(buffer_.data());
    buffer_.consume(buffer_.size());
    if (!is_binary) {
        ++stats_.received_text;
        handle_text(data);
    }
    // 客户端 → 服务器的二进制帧（service response）暂不支持，忽略。
    if (!closed_) {
        do_read();
    }
}

void WsSession::handle_text(const std::string& text) {
    json_lite::Json msg;
    try {
        msg = json_lite::Json::parse(text);
    } catch (const std::exception&) {
        // 此前这里静默 return：客户端发来一段坏 JSON 时，服务端什么都不说，
        // 订阅就是"莫名其妙没生效"。至少要能看到。
        LOG(W, "[ws] 丢弃无法解析的文本帧: " << text.size() << " 字节");
        return;
    }
    const size_t before = subscriptions_.size();
    ws_proto::apply_subscription_request(msg, subscriptions_);
    if (!subscriptions_.empty()) {
        stats_.subscribed = true;
    }
    (void)before;
}

// ------------------------------------------------------------------
// 写
// ------------------------------------------------------------------
void WsSession::frame_and_enqueue(
    int channel_id, int64_t timestamp_ns,
    const std::shared_ptr<const std::string>& payload) {
    if (closed_) {
        return;
    }
    if (host_->protocol() == WsProtocol::Foxglove &&
        subscriptions_.count(channel_id) == 0) {
        // 标准 Foxglove 只发给已订阅该 channel 的客户端
        return;
    }
    for (auto& frame : ws_proto::encode_message(host_->protocol(), channel_id,
                                                timestamp_ns, *payload)) {
        enqueue_on_strand(frame.binary, std::move(frame.data));
    }
}

void WsSession::enqueue_on_strand(bool binary, std::string data) {
    if (closed_) {
        return;
    }
    if (queue_.size() >= ws_proto::kMaxQueuedFrames) {
        // 消费端跟不上时丢弃最旧的帧（与 eCAL 单缓冲丢帧同理）
        queue_.pop_front();
        ++stats_.dropped_frames;
        notify_drop();
    }
    queue_.emplace_back(binary, std::move(data));
    if (queue_.size() > stats_.max_queued_frames) {
        stats_.max_queued_frames = queue_.size();
    }
    stats_.queued_frames = queue_.size();
    if (!writing_) {
        do_write();
    }
}

void WsSession::notify_drop() {
    if (host_ != nullptr) {
        host_->on_session_dropped_frame(client_id_);
    }
}

void WsSession::do_write() {
    if (closed_ || queue_.empty()) {
        writing_ = false;
        stats_.queued_frames = queue_.size();
        return;
    }
    writing_ = true;
    current_ = std::move(queue_.front());
    queue_.pop_front();
    ws_.text(!current_.first);
    ws_.async_write(net::buffer(current_.second),
                    beast::bind_front_handler(&WsSession::on_write,
                                              shared_from_this()));
}

void WsSession::on_write(beast::error_code ec, std::size_t bytes) {
    if (ec) {
        close();
        return;
    }
    ++stats_.sent_frames;
    stats_.sent_bytes += bytes;
    do_write();
}

void WsSession::close() {
    if (closed_) {
        return;
    }
    closed_ = true;
    queue_.clear();
    beast::error_code ec;
    ws_.next_layer().shutdown(tcp::socket::shutdown_both, ec);
    ws_.next_layer().close(ec);
    if (host_ != nullptr) {
        host_->on_session_closed(this);
    }
}

}  // namespace datatools
