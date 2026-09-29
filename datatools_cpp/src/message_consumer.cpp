// datatools_cpp — MessageConsumer 实现。
//
// 内部依赖 ZMQ C++ API（zmq.h）。

#include "datatools_cpp/message_consumer.hpp"
// R3 帧格式常量（FRAME_HEADER_SIZE / TS_PREFIX_SIZE / SCHEMA_VERSION_* / EOF_TOPIC）。
// MSVC 下此前靠其它头文件的传递包含侥幸可见，GCC 严格按 include 列表——补上。
#include "datatools_cpp/proto_utils.hpp"
// R5 背压消费端 ack（与 Python subscriber/ack_client.py 同协议）
#include "datatools_cpp/ack_client.hpp"

#include <atomic>
#include <thread>
#include <mutex>
#include <memory>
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

    // R5 背压：connect 发布端 ack 通道，数据帧处理完回一条（EOF 不回）
    bool ack_enabled = true;
    std::unique_ptr<AckClient> ack;

    std::atomic<bool> running{false};
    std::thread thread;

    // 解析 ZMQ multipart message
    static void parse_frames(std::vector<uint8_t>& frames, const unsigned char* data, size_t len);
};

// ------------------------------------------------------------------
// MessageConsumer
// ------------------------------------------------------------------

MessageConsumer::MessageConsumer(std::string endpoint, int hwm, bool ack_enabled)
    : _impl(new Impl())
{
    _impl->endpoint = std::move(endpoint);
    _impl->hwm = hwm;
    _impl->ack_enabled = ack_enabled;
}

MessageConsumer::~MessageConsumer()
{
    stop();
    // ack 先于数据 socket/context 拆：它持有独立 context，但顺序上仍要先停
    // 发送路径，避免停机窗口里再发出一条 ack。
    if (_impl->ack) _impl->ack->stop();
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

    // R5：connect ack 通道并发 hello ack，必须在收到数据之前完成 ——
    // 发布端可能已经在阻塞等首个 ack 解锁慢加入。
    if (_impl->ack_enabled) {
        _impl->ack = std::make_unique<AckClient>(
            derive_ack_connect_addr(_impl->endpoint), true);
        _impl->ack->start();
    }

    _impl->socket_ready = true;
    _impl->running = true;
}

void MessageConsumer::run()
{
    if (!_impl->socket_ready)
        throw std::runtime_error("MessageConsumer not started (call start() first)");

    // 同步模式：在当前线程中消费，直到 stop() 被调用。
    //
    // 用 zmq_poll 等待（timeout_ms）而不是 tight-loop DONTWAIT recv —— 后者会
    // 空转烧 CPU，而 poll 顺带处理 socket 命令。
    //
    // 判成功必须用 `zmq_msg_recv(...) < 0`：本项目链的 libzmq 成功时返回
    // >=0（实际是帧字节数），不是 0。历史上这里写的是 `== 0` / `!= 0`，于是
    // 每次成功的 recv 都被判成失败 —— 帧被消费却不分发、不回 ack，外部看是
    // "连着、订阅在、POLLIN 也有，却一条都收不到"。而 tests 里的探针用的是
    // `>= 0`，所以对照组一直正常，掩盖了这个 bug。
    auto* sock = _impl->socket;
    const int timeout_ms = 200;

    while (_impl->running) {
        zmq_pollitem_t item{};
        item.socket = sock;
        item.events = ZMQ_POLLIN;
        const int prc = zmq_poll(&item, 1, timeout_ms);
        if (prc <= 0) continue;
        if (!(item.revents & ZMQ_POLLIN)) continue;

        // POLLIN 后把 socket 上已就绪的消息全部 drain 掉（multipart 各帧整体
        // 就绪，用 DONTWAIT 读不会读到一半）。
        while (true) {
            zmq_msg_t frame;
            zmq_msg_init(&frame);
            // 注意：zmq_msg_recv 成功时返回 >=0（本构建返回字节数），失败才 <0。
            // 判 ==0 会把成功当失败 —— 帧被消费却不处理，表现为"连着、订阅在、
            // POLLIN 有，却一条都收不到"。
            if (zmq_msg_recv(&frame, sock, ZMQ_DONTWAIT) < 0) {
                zmq_msg_close(&frame);
                break;
            }
            auto topic_data = zmq_msg_data(&frame);
            auto topic_len = zmq_msg_size(&frame);
            std::string topic(static_cast<char*>(topic_data), topic_len);
            zmq_msg_close(&frame);

            // 还有后继帧吗（协议上是 [1B schema_version] + [protobuf payload]）
            int more = 0;
            std::size_t more_len = sizeof(more);
            zmq_getsockopt(sock, ZMQ_RCVMORE, &more, &more_len);

            zmq_msg_t payload_frame;
            zmq_msg_init(&payload_frame);
            if (more) {
                if (zmq_msg_recv(&payload_frame, sock, ZMQ_DONTWAIT) < 0) {
                    zmq_msg_close(&payload_frame);
                    break;  // 不完整消息，跳过
                }
            }

            auto pdata = static_cast<const uint8_t*>(zmq_msg_data(&payload_frame));
            auto plen  = zmq_msg_size(&payload_frame);

            TopicMessage msg;
            msg.topic = topic;
            // R3 统一帧格式: [8B BE ts][1B schema_ver][payload]
            if (plen >= FRAME_HEADER_SIZE) {
                uint64_t be_val = 0;
                for (int i = 0; i < 8; ++i) {
                    be_val = (be_val << 8) | pdata[i];
                }
                msg.timestamp_ns = static_cast<int64_t>(be_val);
                const uint8_t schema_ver = pdata[TS_PREFIX_SIZE];
                msg.payload.assign(pdata + FRAME_HEADER_SIZE, pdata + plen);
                if (schema_ver == SCHEMA_VERSION_EOF || topic == EOF_TOPIC) {
                    // R4: EOF 控制帧 → 以约定 topic 分发空 payload
                    msg.topic = EOF_TOPIC;
                    msg.payload.clear();
                }
            } else {
                msg.timestamp_ns = 0;
                msg.payload.clear();
            }

            zmq_msg_close(&payload_frame);

            if (_impl->callback)
                _impl->callback(msg);

            // R5：数据帧"处理完"（回调返回）后回一条 ack。
            // EOF 控制帧不回 —— 发布端 publish_eof() 不经过 acquire()，
            // 多回一条会让在途计数多减 1。
            if (_impl->ack && msg.topic != EOF_TOPIC)
                _impl->ack->ack();
        }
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

AckClient* MessageConsumer::ack_client() const
{
    return _impl->ack.get();
}

}  // namespace datatools
