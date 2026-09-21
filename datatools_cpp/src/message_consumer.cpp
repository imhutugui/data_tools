// datatools_cpp — MessageConsumer 实现。
//
// 内部依赖 ZMQ C++ API（zmq.h）。

#include "datatools_cpp/message_consumer.hpp"

#include <atomic>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <zmq.h>
#include <cstring>
#include <stdexcept>

namespace datatools {

struct MessageConsumer::Impl {
    std::string endpoint;
    int hwm;

    void* ctx = nullptr;
    void* socket = nullptr;
    bool socket_ready = false;

    std::vector<std::string> topics;
    MessageCallback callback;

    std::atomic<bool> running{false};
    std::thread thread;

    // 解析 ZMQ multipart message
    static void parse_frames(std::vector<uint8_t>& frames, const unsigned char* data, size_t len);
};

// ------------------------------------------------------------------
// MessageConsumer
// ------------------------------------------------------------------

MessageConsumer::MessageConsumer(std::string endpoint, int hwm)
    : _impl(new Impl())
{
    _impl->endpoint = std::move(endpoint);
    _impl->hwm = hwm;
}

MessageConsumer::~MessageConsumer()
{
    stop();
    if (_impl->socket) zmq_close(_impl->socket);
    if (_impl->ctx)    zmq_ctx_term(_impl->ctx);
    delete _impl;
}

void MessageConsumer::subscribe(const std::vector<std::string>& topics)
{
    _impl->topics = topics;
}

void MessageConsumer::on_message(MessageCallback cb)
{
    _impl->callback = std::move(cb);
}

void MessageConsumer::start()
{
    if (_impl->running) return;

    // 建立 ZMQ SUB socket
    _impl->ctx = zmq_ctx_new();
    if (!_impl->ctx)
        throw std::runtime_error("zmq_ctx_new failed");

    _impl->socket = zmq_socket(_impl->ctx, ZMQ_SUB);
    if (!_impl->socket)
        throw std::runtime_error("zmq_socket(ZMQ_SUB) failed");

    int hwm = _impl->hwm;
    zmq_setsockopt(_impl->socket, ZMQ_RCVHWM, &hwm, sizeof(hwm));

    if (zmq_connect(_impl->socket, _impl->endpoint.c_str()) != 0)
        throw std::runtime_error("zmq_connect failed: " + _impl->endpoint);

    // 订阅（前缀匹配；空 topic 列表 = 订阅全部）
    for (const auto& t : _impl->topics)
        zmq_setsockopt(_impl->socket, ZMQ_SUBSCRIBE, t.c_str(), t.size());

    if (_impl->topics.empty())
        zmq_setsockopt(_impl->socket, ZMQ_SUBSCRIBE, "", 0);

    _impl->socket_ready = true;
    _impl->running = true;
}

void MessageConsumer::run()
{
    if (!_impl->socket_ready)
        throw std::runtime_error("MessageConsumer not started (call start() first)");

    // 同步模式：在当前线程中直接消费，直到 stop() 被调用
    auto* sock = _impl->socket;
    auto timeout_ms = 200;  // 轮询间隔（ms）

    while (_impl->running) {
        // 非阻塞接收
        zmq_msg_t frame;
        zmq_msg_init_size(&frame, 0);

        while (zmq_msg_recv(&frame, sock, ZMQ_DONTWAIT) == 0) {
            // 第一帧 = topic
            auto topic_data = zmq_msg_data(&frame);
            auto topic_len = zmq_msg_size(&frame);
            std::string topic(static_cast<char*>(topic_data), topic_len);
            zmq_msg_close(&frame);

            // 第二帧 = [1B schema_version] + [protobuf payload]
            zmq_msg_t payload_frame;
            zmq_msg_init_size(&payload_frame, 0);
            if (zmq_msg_recv(&payload_frame, sock, ZMQ_DONTWAIT) != 0) {
                zmq_msg_close(&payload_frame);
                break;  // 不完整消息，跳过
            }

            auto pdata = zmq_msg_data(&payload_frame);
            auto plen  = zmq_msg_size(&payload_frame);

            TopicMessage msg;
            msg.topic = topic;
            if (plen > 1) {
                // 跳过 1 字节 schema_version 前缀
                msg.payload.assign(static_cast<uint8_t*>(pdata) + 1,
                                   static_cast<uint8_t*>(pdata) + plen);
            } else {
                msg.payload.clear();
            }

            // 时间戳在 eCAL 后端中以 8B 大端附加在 payload 前部；
            // ZMQ 后端的时间戳由 publish() 传入，但此处暂默认 0
            // （C++ 端需要自己从 protobuf 的 header 字段获取时间戳）
            msg.timestamp_ns = 0;

            zmq_msg_close(&payload_frame);

            if (_impl->callback)
                _impl->callback(msg);
        }

        // 短暂 sleep 避免忙轮询
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

void MessageConsumer::stop()
{
    _impl->running = false;
}

bool MessageConsumer::is_running() const
{
    return _impl->running;
}

}  // namespace datatools
