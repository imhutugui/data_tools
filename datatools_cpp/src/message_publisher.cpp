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
    // R3 统一帧格式: frame[1] = [8B BE ts][1B schema_ver][payload]
    std::vector<uint8_t> frame1;
    frame1.reserve(FRAME_HEADER_SIZE + payload_size);
    uint64_t be_val = static_cast<uint64_t>(timestamp_ns);
    for (int i = 7; i >= 0; --i) {
        frame1.push_back(static_cast<uint8_t>((be_val >> (i * 8)) & 0xFF));
    }
    frame1.push_back(schema_version);
    if (payload_size > 0) {
        frame1.insert(frame1.end(), payload, payload + payload_size);
    }

    zmq::message_t f0(topic.size());
    std::memcpy(static_cast<uint8_t*>(f0.data()), topic.data(), topic.size());
    zmq::message_t f1(frame1.size());
    std::memcpy(static_cast<uint8_t*>(f1.data()), frame1.data(), frame1.size());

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
