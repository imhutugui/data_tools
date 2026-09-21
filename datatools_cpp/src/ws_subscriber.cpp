// datatools_cpp — WebSocket 订阅端实现。
//
// 本文件只负责订阅端状态：URL 解析、io_context 线程、channel/type → topic 表、
// 订阅请求的发出时机、回调分发与计数、断线自动重连、TLS 上下文。
// 线上格式见 ws_subscriber_protocol.{hpp,cpp}，连接见 ws_subscriber_session.{hpp,cpp}。

#include <datatools_cpp/ws_subscriber.hpp>

#include "ws_subscriber_protocol.hpp"
#include "ws_subscriber_session.hpp"

#include <boost/asio.hpp>
#ifdef DATATOOLS_CPP_HAS_TLS
#include <boost/asio/ssl.hpp>
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace datatools {

namespace net = boost::asio;

namespace {

/// start() 等待（首次）连接建立的最长时间（与 Python WsSubBackend 的 10s 一致）。
constexpr int kConnectTimeoutS = 10;

struct ParsedUrl {
    std::string host;
    std::string port;
    std::string target;
    bool tls = false;
};

/// 解析 "ws://host[:port][/path]" 或 "wss://host[:port][/path]"。
bool parse_ws_url(const std::string& url, ParsedUrl& out, std::string& error) {
    std::string rest = url;
    if (rest.rfind("wss://", 0) == 0) {
        out.tls = true;
        rest = rest.substr(6);
    } else if (rest.rfind("ws://", 0) == 0) {
        rest = rest.substr(5);
    }
    out.port = out.tls ? "443" : "80";

    std::string authority = rest;
    const size_t slash = rest.find('/');
    if (slash != std::string::npos) {
        authority = rest.substr(0, slash);
        out.target = rest.substr(slash);
    } else {
        out.target = "/";
    }
    if (authority.empty()) {
        error = "missing host";
        return false;
    }

    const size_t colon = authority.rfind(':');
    if (colon != std::string::npos) {
        out.host = authority.substr(0, colon);
        out.port = authority.substr(colon + 1);
    } else {
        out.host = authority;
    }
    if (out.host.empty()) {
        error = "missing host";
        return false;
    }
    if (out.port.empty()) {
        out.port = out.tls ? "443" : "80";
    }
    return true;
}

}  // namespace

// ------------------------------------------------------------------
// 订阅端内部状态
// ------------------------------------------------------------------
struct WsSubscriber::Impl : public WsClientHost {
    std::string url;
    WsSubProtocol protocol_ = WsSubProtocol::Foxglove;
    std::string host;
    std::string port;
    std::string target;
    bool tls = false;
    WsTlsOptions tls_options;

    net::io_context ioc;
    std::unique_ptr<net::executor_work_guard<net::io_context::executor_type>> work;
#ifdef DATATOOLS_CPP_HAS_TLS
    std::unique_ptr<net::ssl::context> ssl_ctx;
#endif
    std::shared_ptr<WsClientSessionBase> session;
    net::steady_timer reconnect_timer{ioc};
    std::thread thread;
    std::atomic<bool> running{false};
    std::atomic<bool> connected{false};
    std::atomic<bool> reconnecting{false};
    std::atomic<bool> started_once{false};
    std::atomic<size_t> connects{0};
    int reconnect_attempts = 0;  ///< 仅 io 线程访问（受 mutex 保护）

    // start() 等待（首次）连接结果
    std::mutex wait_mutex;
    std::condition_variable wait_cv;

    mutable std::mutex mutex;  // 保护下面这些成员
    std::vector<std::string> wanted_topics;
    std::map<int, std::string> channel_topic;  // advertise 学到（Foxglove / Raw）
    std::map<int, std::string> type_topic;     // set_type_mapping（RawPrefix）
    std::set<int> subscribed;                  // 已发出 subscribe 的 channel
    MessageCallback callback;
    WsReconnectOptions reconnect;

    std::atomic<size_t> received{0};
    std::atomic<size_t> malformed{0};
    std::atomic<size_t> unknown{0};

    // ---- WsClientHost ----
    WsSubProtocol protocol() const override { return protocol_; }
    void on_advertise(
        const std::vector<ws_sub_proto::AdvertisedChannel>& channels) override;
    void on_frame(const ws_sub_proto::DecodedFrame& frame) override;
    void on_malformed() override;
    void on_connected() override;
    void on_disconnected() override;

    /// 建立一条新连接（在 io 线程上调用）。
    void create_session();
    /// 安排下一次重连（在 io 线程上调用）。
    void schedule_reconnect();
    bool reconnect_enabled();
    void subscribe_new_channels();
    void dispatch(const std::string& topic, int64_t timestamp_ns,
                  const std::string& payload);
};

void WsSubscriber::Impl::create_session() {
    if (!running.load()) {
        return;
    }
    if (tls) {
#ifdef DATATOOLS_CPP_HAS_TLS
        using TlsStream = boost::beast::ssl_stream<boost::beast::tcp_stream>;
        if (!ssl_ctx) {
            return;
        }
        session = std::make_shared<WsTlsClientSession>(
            ioc, TlsStream(ioc, *ssl_ctx), host, port, target, this);
#endif
    } else {
        session = std::make_shared<WsPlainClientSession>(
            ioc, boost::beast::tcp_stream(ioc), host, port, target, this);
    }
    if (session) {
        session->run();
    }
}

void WsSubscriber::Impl::schedule_reconnect() {
    double delay_s = 0.5;
    double max_delay_s = 10.0;
    {
        std::lock_guard<std::mutex> lock(mutex);
        delay_s = reconnect.initial_delay_s *
                  std::pow(2.0, static_cast<double>(reconnect_attempts));
        max_delay_s = reconnect.max_delay_s;
        ++reconnect_attempts;
    }
    if (!(delay_s > 0.0)) {  // 含 NaN
        delay_s = 0.0;
    }
    if (delay_s > max_delay_s) {
        delay_s = max_delay_s;
    }

    reconnecting.store(true);
    reconnect_timer.expires_after(
        std::chrono::milliseconds(static_cast<long long>(delay_s * 1000.0)));
    reconnect_timer.async_wait([this](boost::beast::error_code ec) {
        if (ec || !running.load()) {
            return;
        }
        reconnecting.store(false);
        create_session();
    });
}

bool WsSubscriber::Impl::reconnect_enabled() {
    std::lock_guard<std::mutex> lock(mutex);
    return reconnect.enabled;
}

void WsSubscriber::Impl::on_advertise(
    const std::vector<ws_sub_proto::AdvertisedChannel>& channels) {
    bool changed = false;
    {
        std::lock_guard<std::mutex> lock(mutex);
        for (const auto& c : channels) {
            if (channel_topic.count(c.id) != 0) {
                continue;
            }
            channel_topic[c.id] = c.topic;
            changed = true;
        }
    }
    if (changed) {
        subscribe_new_channels();
    }
}

void WsSubscriber::Impl::subscribe_new_channels() {
    std::string text;
    {
        std::lock_guard<std::mutex> lock(mutex);
        std::vector<int> newly;
        for (const auto& kv : channel_topic) {
            if (subscribed.count(kv.first) != 0) {
                continue;
            }
            if (!wanted_topics.empty() &&
                std::find(wanted_topics.begin(), wanted_topics.end(), kv.second) ==
                    wanted_topics.end()) {
                // 用户没订阅这个 topic；channel 仍记下来，subscribe() 之后可补订
                continue;
            }
            subscribed.insert(kv.first);
            newly.push_back(kv.first);
        }
        if (newly.empty()) {
            return;
        }
        text = ws_sub_proto::subscribe_request(protocol_, newly);
    }
    if (!text.empty() && session) {
        session->send_text(std::move(text));
    }
}

void WsSubscriber::Impl::on_frame(const ws_sub_proto::DecodedFrame& frame) {
    std::string topic;
    if (protocol_ == WsSubProtocol::RawPrefix) {
        std::lock_guard<std::mutex> lock(mutex);
        const auto it = type_topic.find(frame.prefix_type);
        if (it == type_topic.end()) {
            unknown.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        topic = it->second;
    } else {
        std::lock_guard<std::mutex> lock(mutex);
        const auto it = channel_topic.find(frame.channel_id);
        if (it == channel_topic.end()) {
            unknown.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        topic = it->second;
    }
    dispatch(topic, frame.timestamp_ns, frame.payload);
}

void WsSubscriber::Impl::on_malformed() {
    malformed.fetch_add(1, std::memory_order_relaxed);
}

void WsSubscriber::Impl::on_connected() {
    connected.store(true);
    reconnecting.store(false);
    reconnect_attempts = 0;
    connects.fetch_add(1, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lock(mutex);
        // 重连后服务端会重新 advertise（channel id 可能变化），
        // 清掉旧映射与订阅记录，收到 advertise 后会重新订阅
        channel_topic.clear();
        subscribed.clear();
    }
    wait_cv.notify_all();
}

void WsSubscriber::Impl::on_disconnected() {
    connected.store(false);

    if (!running.load() || !reconnect_enabled()) {
        // 未开启自动重连：与 ZMQ/eCAL 消费端一致，进入停止状态
        running.store(false);
        if (work) {
            work->reset();  // 回调在 io 线程上，安全
        }
        wait_cv.notify_all();
        return;
    }

    {
        std::lock_guard<std::mutex> lock(mutex);
        if (reconnect.max_attempts > 0 &&
            reconnect_attempts >= reconnect.max_attempts) {
            running.store(false);
            if (work) {
                work->reset();
            }
            wait_cv.notify_all();
            return;
        }
    }

    schedule_reconnect();
    wait_cv.notify_all();
}

void WsSubscriber::Impl::dispatch(const std::string& topic,
                                  int64_t timestamp_ns,
                                  const std::string& payload) {
    MessageCallback cb;
    {
        std::lock_guard<std::mutex> lock(mutex);
        cb = callback;
    }
    received.fetch_add(1, std::memory_order_relaxed);
    if (!cb) {
        return;
    }
    TopicMessage msg;
    msg.topic = topic;
    msg.timestamp_ns = timestamp_ns;
    msg.payload.assign(payload.begin(), payload.end());
    cb(msg);
}

// ------------------------------------------------------------------
// WsSubscriber 公开 API
// ------------------------------------------------------------------
WsSubscriber::WsSubscriber(std::string url, WsSubProtocol protocol)
    : _impl(new Impl()) {
    _impl->url = std::move(url);
    _impl->protocol_ = protocol;
}

WsSubscriber::~WsSubscriber() { stop(); }

void WsSubscriber::subscribe(const std::vector<std::string>& topics) {
    {
        std::lock_guard<std::mutex> lock(_impl->mutex);
        _impl->wanted_topics = topics;
    }
    if (_impl->running.load()) {
        _impl->subscribe_new_channels();
    }
}

void WsSubscriber::on_message(MessageCallback cb) {
    std::lock_guard<std::mutex> lock(_impl->mutex);
    _impl->callback = std::move(cb);
}

void WsSubscriber::set_tls_options(const WsTlsOptions& options) {
    _impl->tls_options = options;
}

void WsSubscriber::set_reconnect_options(const WsReconnectOptions& options) {
    std::lock_guard<std::mutex> lock(_impl->mutex);
    _impl->reconnect = options;
}

void WsSubscriber::set_type_mapping(int msg_type, const std::string& topic) {
    std::lock_guard<std::mutex> lock(_impl->mutex);
    _impl->type_topic[msg_type] = topic;
}

void WsSubscriber::start() {
    if (_impl->running.load()) {
        return;
    }

    // 上一次运行的接收线程可能已退出但尚未 join（连接断开后会自行退出），
    // 先回收；否则给 joinable 的 std::thread 赋值会直接 terminate。
    if (_impl->thread.joinable()) {
        _impl->thread.join();
        _impl->session.reset();
        if (_impl->work) {
            _impl->work->reset();
            _impl->work.reset();
        }
    }

    ParsedUrl parsed;
    std::string error;
    if (!parse_ws_url(_impl->url, parsed, error)) {
        throw std::runtime_error("WsSubscriber: invalid url '" + _impl->url +
                                 "': " + error);
    }
    _impl->host = parsed.host;
    _impl->port = parsed.port;
    _impl->target = parsed.target;
    _impl->tls = parsed.tls;

    if (_impl->tls) {
#ifndef DATATOOLS_CPP_HAS_TLS
        throw std::runtime_error(
            "WsSubscriber: '" + _impl->url +
            "' requires TLS (wss://) but this build has no OpenSSL support; "
            "install libssl-dev and reconfigure CMake");
#else
        boost::beast::error_code ec;
        _impl->ssl_ctx =
            std::make_unique<net::ssl::context>(net::ssl::context::tls_client);
        net::ssl::context& ctx = *_impl->ssl_ctx;
        if (_impl->tls_options.verify_peer) {
            ctx.set_verify_mode(net::ssl::verify_peer, ec);
            if (!ec && !_impl->tls_options.ca_file.empty()) {
                ctx.load_verify_file(_impl->tls_options.ca_file, ec);
            } else if (!ec) {
                ctx.set_default_verify_paths(ec);
            }
        } else {
            ctx.set_verify_mode(net::ssl::verify_none, ec);
        }
        if (ec) {
            _impl->ssl_ctx.reset();
            throw std::runtime_error("WsSubscriber: TLS setup failed: " +
                                     ec.message());
        }
#endif
    }

    _impl->started_once.store(true);
    _impl->ioc.restart();
    _impl->work = std::make_unique<
        net::executor_work_guard<net::io_context::executor_type>>(
        net::make_work_guard(_impl->ioc));
    _impl->connected.store(false);
    _impl->reconnecting.store(false);
    _impl->reconnect_attempts = 0;
    _impl->running.store(true);

    Impl* impl = _impl.get();
    net::post(_impl->ioc, [impl]() { impl->create_session(); });
    _impl->thread = std::thread([impl]() { impl->ioc.run(); });

    // 等待首次握手结果（对齐 Python：超时未建立连接即失败）
    {
        std::unique_lock<std::mutex> lock(_impl->wait_mutex);
        _impl->wait_cv.wait_for(lock, std::chrono::seconds(kConnectTimeoutS),
                                [impl]() {
                                    return impl->connected.load() ||
                                           !impl->running.load();
                                });
    }

    if (!_impl->connected.load()) {
        stop();
        throw std::runtime_error("WsSubscriber: cannot connect to " +
                                 _impl->url + " within " +
                                 std::to_string(kConnectTimeoutS) + "s");
    }
}

void WsSubscriber::run() {
    // 从未启动过才自动 start()；已经启动过（包括已断开、已 stop()）则只等待，
    // 不隐式重连——要重连请显式再调 start()。
    if (!_impl->started_once.load()) {
        start();
    }
    while (is_running()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
}

void WsSubscriber::stop() {
    if (_impl == nullptr) {
        return;
    }
    _impl->running.store(false);
    _impl->reconnecting.store(false);
    if (_impl->session) {
        _impl->session->close_async();
    }
    _impl->ioc.stop();
    // 从 on_message 回调（即接收线程）里调用 stop() 时不能 join 自己，
    // 此时只标记停止——io_context 已 stop，接收线程会自行退出，
    // 后续 stop()/析构再完成 join。
    if (_impl->thread.joinable() &&
        _impl->thread.get_id() != std::this_thread::get_id()) {
        _impl->thread.join();
    }
    _impl->session.reset();
    if (_impl->work) {
        _impl->work->reset();
        _impl->work.reset();
    }
    _impl->connected.store(false);
}

bool WsSubscriber::is_running() const {
    return _impl != nullptr && _impl->running.load();
}

bool WsSubscriber::is_healthy() const {
    return _impl != nullptr && _impl->running.load() && _impl->connected.load();
}

bool WsSubscriber::is_reconnecting() const {
    return _impl != nullptr && _impl->reconnecting.load();
}

size_t WsSubscriber::connect_count() const {
    return _impl == nullptr ? 0 : _impl->connects.load(std::memory_order_relaxed);
}

size_t WsSubscriber::received_count() const {
    return _impl == nullptr ? 0
                            : _impl->received.load(std::memory_order_relaxed);
}

size_t WsSubscriber::malformed_count() const {
    return _impl == nullptr ? 0
                            : _impl->malformed.load(std::memory_order_relaxed);
}

size_t WsSubscriber::unknown_channel_count() const {
    return _impl == nullptr ? 0
                            : _impl->unknown.load(std::memory_order_relaxed);
}

size_t WsSubscriber::channel_count() const {
    std::lock_guard<std::mutex> lock(_impl->mutex);
    return _impl->channel_topic.size();
}

const std::string& WsSubscriber::url() const { return _impl->url; }

WsSubProtocol WsSubscriber::protocol() const { return _impl->protocol_; }

}  // namespace datatools
