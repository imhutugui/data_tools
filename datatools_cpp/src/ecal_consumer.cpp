// datatools_cpp — eCAL 消费端实现。

#include <datatools_cpp/ecal_consumer.hpp>
#include <datatools_cpp/ecal_runtime.hpp>
#include <datatools_cpp/proto_utils.hpp>
// R5 背压消费端 ack：eCAL 数据通道之外的独立 ZMQ 通道（对齐 Python
// subscriber/ack_client.py）。非 zmq 构建下没有这条通道，直接编译期挡住。
#ifdef DATATOOLS_CPP_HAS_ZMQ
#include <datatools_cpp/ack_client.hpp>
#endif

#include <ecal/ecal.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace datatools {

struct EcalConsumer::Impl {
    std::string process_name;
    bool running = false;

    std::vector<std::string> topics;
    MessageCallback callback;

    bool ack_enabled = true;
#ifdef DATATOOLS_CPP_HAS_ZMQ
    std::unique_ptr<AckClient> ack;
#endif

    mutable std::mutex mutex;  // 保护 callback
    std::vector<std::unique_ptr<eCAL::CSubscriber>> subscribers;

    std::atomic<size_t> received{0};

    /// eCAL 接收回调：解析统一帧格式 [8B BE ts][1B ver][payload] → 分发。
    /// 本机 eCAL（5.12+/6.x）签名为
    /// (const STopicId&, const SDataTypeInformation&, const SReceiveCallbackData&)，
    /// 字段名为 buffer / buffer_size（旧版是 buf / size）。
    void handle(const std::string& topic,
                const eCAL::SReceiveCallbackData* data) {
        if (data == nullptr || data->buffer == nullptr) {
            return;
        }
        const auto* raw = static_cast<const uint8_t*>(data->buffer);
        const size_t size = static_cast<size_t>(data->buffer_size);
        if (size < FRAME_HEADER_SIZE) {
            return;  // 非法帧（帧头不完整）
        }

        // 8B big-endian int64 时间戳 + 1B schema_ver
        uint64_t be = 0;
        for (int i = 0; i < 8; ++i) {
            be = (be << 8) | raw[i];
        }
        const uint8_t schema_ver = raw[TS_PREFIX_SIZE];

        TopicMessage msg;
        msg.timestamp_ns = static_cast<int64_t>(be);
        msg.payload.assign(raw + FRAME_HEADER_SIZE, raw + size);
        if (schema_ver == SCHEMA_VERSION_EOF) {
            // R4: EOF 控制帧 → 以约定 topic 分发空 payload
            msg.topic = EOF_TOPIC;
        } else {
            msg.topic = topic;
        }

        received.fetch_add(1, std::memory_order_relaxed);

        MessageCallback cb;
        {
            std::lock_guard<std::mutex> lock(mutex);
            cb = callback;
        }
        if (cb) {
            cb(msg);
        }

#ifdef DATATOOLS_CPP_HAS_ZMQ
        // R5：数据帧"处理完"（回调返回）后回一条 ack。
        // EOF 控制帧不回 —— 发布端 publish_eof() 不经过 acquire()。
        if (ack && msg.topic != EOF_TOPIC) {
            ack->ack();
        }
#endif
    }
};

EcalConsumer::EcalConsumer(std::string process_name, bool ack_enabled)
    : _impl(new Impl()) {
    _impl->process_name = std::move(process_name);
    _impl->ack_enabled = ack_enabled;
}

EcalConsumer::~EcalConsumer() {
    stop();
    delete _impl;
}

void EcalConsumer::subscribe(const std::vector<std::string>& topics) {
    _impl->topics = topics;
}

void EcalConsumer::on_message(MessageCallback cb) {
    std::lock_guard<std::mutex> lock(_impl->mutex);
    _impl->callback = std::move(cb);
}

void EcalConsumer::start() {
    if (_impl->running) {
        return;
    }
    if (!ecal_acquire(_impl->process_name)) {
        throw std::runtime_error("EcalConsumer: eCAL initialize failed");
    }

    for (const auto& topic : _impl->topics) {
        auto sub = std::make_unique<eCAL::CSubscriber>(to_ecal_topic(topic),
                                                       eCAL::SDataTypeInformation());
        // 捕获原始 topic 名（而非 eCAL 的 "proto:xxx"）。
        // 本机 eCAL（5.12+/6.x）回调签名为三参形式（含 STopicId + SDataTypeInformation）。
        sub->SetReceiveCallback(
            [this, topic](const eCAL::STopicId& /*publisher_id*/,
                          const eCAL::SDataTypeInformation& /*info*/,
                          const eCAL::SReceiveCallbackData& data) {
                _impl->handle(topic, &data);
            });
        _impl->subscribers.push_back(std::move(sub));
    }

#ifdef DATATOOLS_CPP_HAS_ZMQ
    // R5：eCAL 没有「数据端口 +1」可推导，ack 通道用发布端默认地址
    // （Python backpressure.py::DEFAULT_ACK_ADDR = tcp://*:5556）。
    if (_impl->ack_enabled) {
        _impl->ack = std::make_unique<AckClient>("", true);
        _impl->ack->start();
    }
#endif

    _impl->running = true;
}

void EcalConsumer::run() {
    while (_impl->running) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

void EcalConsumer::stop() {
    // ack 拆除放在 running 判断之前：start() 中途抛异常时 running 仍为 false，
    // 若放在后面会漏掉清理（ACK context/socket 泄漏）。
#ifdef DATATOOLS_CPP_HAS_ZMQ
    if (_impl->ack) {
        _impl->ack->stop();
        _impl->ack.reset();
    }
#endif
    if (!_impl->running) {
        return;
    }
    _impl->running = false;
    _impl->subscribers.clear();  // 销毁订阅 → eCAL 停止回调分发
    ecal_release();
}

bool EcalConsumer::is_running() const {
    return _impl->running;
}

size_t EcalConsumer::received_count() const {
    return _impl->received.load(std::memory_order_relaxed);
}

AckClient* EcalConsumer::ack_client() const {
#ifdef DATATOOLS_CPP_HAS_ZMQ
    return _impl->ack.get();
#else
    return nullptr;
#endif
}

}  // namespace datatools
