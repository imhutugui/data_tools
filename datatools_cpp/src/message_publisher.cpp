// datatools_cpp — ZMQ 发布端实现。

#include <datatools_cpp/message_publisher.hpp>

#include <zmq.hpp>

#include <memory>
#include <stdexcept>

namespace datatools {

struct MessagePublisher::Impl {
    std::string endpoint;
    int hwm;
    std::unique_ptr<zmq::context_t> ctx;
    std::unique_ptr<zmq::socket_t> sock;
    bool running;

    Impl(std::string ep, int hwm_val)
        : endpoint(std::move(ep)), hwm(hwm_val), running(false) {}
};

MessagePublisher::MessagePublisher(std::string endpoint, int hwm)
    : _impl(new Impl(std::move(endpoint), hwm)) {
    _impl->ctx = std::make_unique<zmq::context_t>(1);
    _impl->sock = std::make_unique<zmq::socket_t>(*_impl->ctx, ZMQ_PUB);
    _impl->sock->setsockopt(ZMQ_SNDHWM, &_impl->hwm, sizeof(_impl->hwm));
    _impl->sock->bind(_impl->endpoint);
    _impl->running = true;
}

MessagePublisher::~MessagePublisher() {
    stop();
    delete _impl;
}

void MessagePublisher::publish(const std::string& topic,
                               const uint8_t* payload, size_t payload_size,
                               uint8_t schema_version) {
    if (!_impl->running) {
        throw std::runtime_error("Publisher not running");
    }
    // R3: frame[1] = [8B BE ts=0][1B schema_ver][payload]。
    // C++ 发布端无时钟入参（时间戳在 proto header 里），填 0 表示"未提供"；
    // 需要 ts 时请改用 publish(topic, payload, size, ts, ver) 重载。
    publish(topic, payload, payload_size, /*timestamp_ns=*/0, schema_version);
}

void MessagePublisher::publish(const std::string& topic,
                               const uint8_t* payload, size_t payload_size,
                               int64_t timestamp_ns, uint8_t schema_version) {
    if (!_impl->running) {
        throw std::runtime_error("Publisher not running");
    }
    // 载荷级格式（2026-10-14）：
    //   frame[0] = topic —— 这是**寻址**，不是载荷信封（同端口靠它区分 topic）
    //   frame[1] = **裸 proto 字节**，没有任何帧头
    // 理由见 Python 侧 backend/frame_format.py 的模块 docstring。
    (void)timestamp_ns;    // 不再上线：时间戳在消息自己的 header.stamp 里
    (void)schema_version;  // 帧头没了，schema_ver 唯一的作用（EOF）也已取消

    zmq::message_t f0(topic.size());
    std::memcpy(static_cast<uint8_t*>(f0.data()), topic.data(), topic.size());
    zmq::message_t f1(payload_size);
    if (payload_size > 0) {
        std::memcpy(static_cast<uint8_t*>(f1.data()), payload, payload_size);
    }

    // ZMQ PUB send_multipart
    auto ok = _impl->sock->send(f0, zmq::send_flags::sndmore)
             && _impl->sock->send(f1, zmq::send_flags::none);
    if (!ok) {
        throw std::runtime_error("ZMQ publish failed: socket not connected");
    }
}

bool MessagePublisher::is_running() const {
    return _impl->running;
}

void MessagePublisher::stop() {
    if (_impl->running) {
        _impl->sock->close();
        _impl->ctx->close();
        _impl->running = false;
    }
}

}  // namespace datatools
