// datatools_cpp — WebSocket (Foxglove) 发布端：服务器生命周期与公开 API。
//
// 本文件只负责：
//   - 监听 / 接受连接（Boost.Asio acceptor）
//   - 维护 channel 表与 topic → channel 映射
//   - 把 publish() 分发给所有连接
//
// 协议编解码见 ws_protocol.{hpp,cpp}，单连接读写见 ws_session.{hpp,cpp}。

#include <datatools_cpp/ws_publisher.hpp>

#include "ws_protocol.hpp"
#include "ws_session.hpp"

#include <boost/asio.hpp>
#include <boost/beast/core.hpp>

#include <algorithm>
#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace datatools {

namespace beast = boost::beast;
namespace net = boost::asio;
using tcp = net::ip::tcp;

// ------------------------------------------------------------------
// 服务器内部状态
// ------------------------------------------------------------------
struct WsPublisher::Impl : public WsSessionHost {
    std::string host;
    uint16_t port = 8765;
    uint16_t bound_port = 0;
    WsProtocol protocol_ = WsProtocol::Foxglove;
    std::string server_name = "datatools";

    net::io_context ioc;
    std::unique_ptr<tcp::acceptor> acceptor;
    std::thread io_thread;
    std::atomic<bool> running{false};

    mutable std::mutex mutex;
    std::vector<WsChannelInfo> channels;         // channel id = index + 1
    std::map<std::string, int> topic_to_id;      // topic → 最近一次 advertise 的 id
    std::vector<std::shared_ptr<WsSession>> sessions;
    std::map<uint64_t, std::shared_ptr<WsSession>> sessions_by_id;
    std::atomic<uint64_t> next_client_id{1};
    std::atomic<size_t> published{0};

    // ---- 监控指标（连接增减 / 丢帧计数）----
    std::atomic<size_t> accepted_clients{0};
    std::atomic<size_t> closed_clients{0};
    std::map<uint64_t, size_t> drops_by_client;  // client_id → 累计丢帧

    // ---- WsSessionHost ----
    WsProtocol protocol() const override { return protocol_; }
    void on_session_open(const std::shared_ptr<WsSession>& session) override;
    void on_session_closed(WsSession* session) override;
    std::string server_info_text(uint64_t client_id) const override;
    std::vector<std::string> advertise_texts() const override;
    void on_session_dropped_frame(uint64_t client_id) override;

    void do_accept();
    void dispatch_publish(int channel_id, int64_t ts_ns,
                          const std::shared_ptr<const std::string>& payload);
    void broadcast_advertise(int channel_id);

    WsChannelInfo channel_info(int channel_id) const;
};

void WsPublisher::Impl::do_accept() {
    if (!running.load()) {
        return;
    }
    acceptor->async_accept(
        net::make_strand(ioc),
        [this](beast::error_code ec, tcp::socket socket) {
            if (!ec) {
                const uint64_t client_id =
                    next_client_id.fetch_add(1, std::memory_order_relaxed);
                auto session =
                    std::make_shared<WsSession>(std::move(socket), this, client_id);
                session->run();
            }
            do_accept();
        });
}

void WsPublisher::Impl::on_session_open(
    const std::shared_ptr<WsSession>& session) {
    std::lock_guard<std::mutex> lock(mutex);
    sessions.push_back(session);
    sessions_by_id[session->stats().client_id] = session;
    accepted_clients.fetch_add(1, std::memory_order_relaxed);
}

void WsPublisher::Impl::on_session_closed(WsSession* raw) {
    std::lock_guard<std::mutex> lock(mutex);
    sessions.erase(
        std::remove_if(sessions.begin(), sessions.end(),
                       [raw](const std::shared_ptr<WsSession>& s) {
                           return s.get() == raw;
                       }),
        sessions.end());
    for (auto it = sessions_by_id.begin(); it != sessions_by_id.end(); ++it) {
        if (it->second.get() == raw) {
            sessions_by_id.erase(it);
            break;
        }
    }
    closed_clients.fetch_add(1, std::memory_order_relaxed);
}

void WsPublisher::Impl::on_session_dropped_frame(uint64_t client_id) {
    // 在连接 strand 上调用；map 用 mutex 保护。
    std::lock_guard<std::mutex> lock(mutex);
    ++drops_by_client[client_id];
}

void WsPublisher::Impl::dispatch_publish(
    int channel_id, int64_t ts_ns,
    const std::shared_ptr<const std::string>& payload) {
    std::vector<std::shared_ptr<WsSession>> snapshot;
    {
        std::lock_guard<std::mutex> lock(mutex);
        snapshot = sessions;
    }
    for (auto& s : snapshot) {
        s->deliver(channel_id, ts_ns, payload);
    }
}

WsChannelInfo WsPublisher::Impl::channel_info(int channel_id) const {
    std::lock_guard<std::mutex> lock(mutex);
    if (channel_id < 1 || static_cast<size_t>(channel_id) > channels.size()) {
        return WsChannelInfo{};
    }
    return channels[static_cast<size_t>(channel_id) - 1];
}

std::string WsPublisher::Impl::server_info_text(uint64_t client_id) const {
    return ws_proto::server_info_text(protocol_, server_name, client_id);
}

std::vector<std::string> WsPublisher::Impl::advertise_texts() const {
    std::vector<WsChannelInfo> snapshot;
    {
        std::lock_guard<std::mutex> lock(mutex);
        snapshot = channels;
    }
    return ws_proto::advertise_text_all(protocol_, snapshot);
}

void WsPublisher::Impl::broadcast_advertise(int channel_id) {
    std::vector<std::shared_ptr<WsSession>> snapshot;
    {
        std::lock_guard<std::mutex> lock(mutex);
        snapshot = sessions;
    }
    if (snapshot.empty()) {
        return;
    }
    const WsChannelInfo info = channel_info(channel_id);
    for (auto& text : ws_proto::advertise_text(protocol_, channel_id, info)) {
        for (auto& s : snapshot) {
            s->send_text(text);
        }
    }
}

// ------------------------------------------------------------------
// WsPublisher 公开 API
// ------------------------------------------------------------------
WsPublisher::WsPublisher(std::string host, uint16_t port, WsProtocol protocol,
                         std::string server_name)
    : _impl(new Impl()) {
    _impl->host = std::move(host);
    _impl->port = port;
    _impl->protocol_ = protocol;
    _impl->server_name = std::move(server_name);
}

WsPublisher::~WsPublisher() {
    stop();
}

void WsPublisher::start() {
    if (_impl->running.load()) {
        return;
    }
    beast::error_code ec;
    net::ip::address address;
    if (_impl->host.empty()) {
        address = net::ip::make_address("0.0.0.0");
    } else {
        address = net::ip::make_address(_impl->host, ec);
        if (ec) {
            throw std::runtime_error("WsPublisher: invalid host '" +
                                     _impl->host + "'");
        }
    }
    const tcp::endpoint endpoint(address, _impl->port);

    _impl->acceptor = std::make_unique<tcp::acceptor>(_impl->ioc);
    _impl->acceptor->open(endpoint.protocol(), ec);
    if (ec) {
        throw std::runtime_error("WsPublisher: open failed: " + ec.message());
    }
    _impl->acceptor->set_option(net::socket_base::reuse_address(true), ec);
    _impl->acceptor->bind(endpoint, ec);
    if (ec) {
        throw std::runtime_error("WsPublisher: bind failed on " + _impl->host +
                                 ":" + std::to_string(_impl->port) + ": " +
                                 ec.message());
    }
    _impl->acceptor->listen(net::socket_base::max_listen_connections, ec);
    if (ec) {
        throw std::runtime_error("WsPublisher: listen failed: " + ec.message());
    }
    _impl->bound_port = _impl->acceptor->local_endpoint(ec).port();
    _impl->running.store(true);
    _impl->do_accept();
    _impl->io_thread = std::thread([this]() { _impl->ioc.run(); });
}

void WsPublisher::stop() {
    if (_impl == nullptr || !_impl->running.exchange(false)) {
        return;
    }
    beast::error_code ec;
    if (_impl->acceptor) {
        _impl->acceptor->close(ec);
    }
    std::vector<std::shared_ptr<WsSession>> snapshot;
    {
        std::lock_guard<std::mutex> lock(_impl->mutex);
        snapshot = _impl->sessions;
        _impl->sessions.clear();
    }
    for (auto& s : snapshot) {
        s->close_async();
    }
    _impl->ioc.stop();
    if (_impl->io_thread.joinable()) {
        _impl->io_thread.join();
    }
}

bool WsPublisher::is_running() const {
    return _impl != nullptr && _impl->running.load();
}

int WsPublisher::advertise(const std::string& topic,
                           const std::string& schema_desc) {
    WsChannelInfo info;
    info.topic = topic;
    info.schema = schema_desc;
    return advertise(info);
}

int WsPublisher::advertise(const WsChannelInfo& info) {
    if (_impl == nullptr) {
        return -1;
    }
    int id = -1;
    {
        std::lock_guard<std::mutex> lock(_impl->mutex);
        _impl->channels.push_back(info);
        id = static_cast<int>(_impl->channels.size());
        _impl->topic_to_id[info.topic] = id;
    }
    if (_impl->running.load()) {
        _impl->broadcast_advertise(id);
    }
    return id;
}

void WsPublisher::publish(int channel_id, const uint8_t* payload,
                          size_t payload_size, int64_t timestamp_ns) {
    if (_impl == nullptr || !_impl->running.load() || channel_id < 1) {
        return;
    }
    auto body = std::make_shared<const std::string>(
        payload == nullptr ? std::string()
                           : std::string(reinterpret_cast<const char*>(payload),
                                         payload_size));
    _impl->dispatch_publish(channel_id, timestamp_ns, body);
    _impl->published.fetch_add(1, std::memory_order_relaxed);
}

void WsPublisher::publish(const std::string& topic, const uint8_t* payload,
                          size_t payload_size, int64_t timestamp_ns) {
    if (_impl == nullptr) {
        return;
    }
    int channel_id = -1;
    {
        std::lock_guard<std::mutex> lock(_impl->mutex);
        const auto it = _impl->topic_to_id.find(topic);
        if (it != _impl->topic_to_id.end()) {
            channel_id = it->second;
        }
    }
    if (channel_id > 0) {
        publish(channel_id, payload, payload_size, timestamp_ns);
    }
}

size_t WsPublisher::client_count() const {
    std::lock_guard<std::mutex> lock(_impl->mutex);
    return _impl->sessions.size();
}

WsServerStats WsPublisher::stats() const {
    WsServerStats s;
    if (_impl == nullptr) {
        return s;
    }
    s.published = _impl->published.load(std::memory_order_relaxed);
    s.accepted_clients =
        _impl->accepted_clients.load(std::memory_order_relaxed);
    s.closed_clients = _impl->closed_clients.load(std::memory_order_relaxed);

    std::lock_guard<std::mutex> lock(_impl->mutex);
    s.clients = _impl->sessions.size();
    for (const auto& kv : _impl->drops_by_client) {
        s.drops_total += kv.second;
        if (kv.second > s.slowest_client_drops) {
            s.slowest_client_drops = kv.second;
            s.slowest_client_id = kv.first;
        }
    }
    return s;
}

std::vector<WsClientStats> WsPublisher::client_stats() const {
    std::vector<WsClientStats> out;
    if (_impl == nullptr) {
        return out;
    }
    std::lock_guard<std::mutex> lock(_impl->mutex);
    out.reserve(_impl->sessions.size());
    for (const auto& s : _impl->sessions) {
        out.push_back(s->stats());
    }
    return out;
}

bool WsPublisher::client_stats(uint64_t client_id, WsClientStats* out) const {
    if (_impl == nullptr || out == nullptr) {
        return false;
    }
    std::shared_ptr<WsSession> session;
    {
        std::lock_guard<std::mutex> lock(_impl->mutex);
        const auto it = _impl->sessions_by_id.find(client_id);
        if (it == _impl->sessions_by_id.end()) {
            return false;
        }
        session = it->second;
    }
    *out = session->stats();
    return true;
}

size_t WsPublisher::published_count() const {
    return _impl == nullptr ? 0 : _impl->published.load(std::memory_order_relaxed);
}

size_t WsPublisher::channel_count() const {
    std::lock_guard<std::mutex> lock(_impl->mutex);
    return _impl->channels.size();
}

uint16_t WsPublisher::port() const {
    return _impl == nullptr ? 0 : _impl->bound_port;
}

WsProtocol WsPublisher::protocol() const {
    return _impl == nullptr ? WsProtocol::Foxglove : _impl->protocol_;
}

}  // namespace datatools
