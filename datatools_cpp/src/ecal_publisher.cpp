// datatools_cpp — eCAL 发布端实现。

#include <datatools_cpp/ecal_publisher.hpp>
#include <datatools_cpp/ecal_runtime.hpp>

#include <ecal/ecal.h>

#include <atomic>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <vector>

namespace datatools {

struct EcalPublisher::Impl {
    std::string process_name;
    bool running = false;

    mutable std::mutex mutex;  // 保护通道表（首次 publish 时可能创建 CPublisher）
    std::map<std::string, std::unique_ptr<eCAL::CPublisher>> publishers;
    std::vector<std::string> channels;  // channel_id → topic

    std::atomic<size_t> published{0};

    eCAL::CPublisher* ensure(const std::string& topic) {
        std::lock_guard<std::mutex> lock(mutex);
        auto it = publishers.find(topic);
        if (it != publishers.end()) {
            return it->second.get();
        }
        const std::string ecal_topic = to_ecal_topic(topic);
        // 本机 eCAL（5.12+/6.x）第二个参数是 SDataTypeInformation（不再是 const char*）。
        eCAL::SDataTypeInformation info;
        info.name = ECAL_TOPIC_TYPE;
        info.encoding = "protobuf";
        auto pub = std::make_unique<eCAL::CPublisher>(ecal_topic, info);
        eCAL::CPublisher* raw = pub.get();
        publishers.emplace(topic, std::move(pub));
        channels.push_back(topic);
        return raw;
    }

    /// 返回 true 且 out 填为对应 topic；越界返回 false。
    bool topic_by_channel(int channel_id, std::string& out) {
        std::lock_guard<std::mutex> lock(mutex);
        if (channel_id < 0 || static_cast<size_t>(channel_id) >= channels.size()) {
            return false;
        }
        out = channels[static_cast<size_t>(channel_id)];
        return true;
    }
};

EcalPublisher::EcalPublisher(std::string process_name) : _impl(new Impl()) {
    _impl->process_name = std::move(process_name);
    _impl->running = ecal_acquire(_impl->process_name);
    if (!_impl->running) {
        delete _impl;
        _impl = nullptr;
        throw std::runtime_error("EcalPublisher: eCAL initialize failed");
    }
}

EcalPublisher::~EcalPublisher() {
    if (_impl == nullptr) {
        return;
    }
    stop();
    delete _impl;
}

int EcalPublisher::advertise(const std::string& topic, const std::string& /*schema_desc*/) {
    if (_impl == nullptr || !_impl->running) {
        throw std::runtime_error("EcalPublisher not running");
    }
    _impl->ensure(topic);
    std::lock_guard<std::mutex> lock(_impl->mutex);
    for (size_t i = 0; i < _impl->channels.size(); ++i) {
        if (_impl->channels[i] == topic) {
            return static_cast<int>(i);
        }
    }
    return -1;  // 不可达
}

void EcalPublisher::publish(int channel_id,
                            const uint8_t* payload, size_t payload_size,
                            int64_t timestamp_ns) {
    std::string topic;
    if (!_impl->topic_by_channel(channel_id, topic)) {
        throw std::runtime_error("EcalPublisher: unknown channel " +
                                 std::to_string(channel_id));
    }
    publish(topic, payload, payload_size, timestamp_ns);
}

void EcalPublisher::publish(const std::string& topic,
                            const uint8_t* payload, size_t payload_size,
                            int64_t timestamp_ns) {
    if (_impl == nullptr || !_impl->running) {
        throw std::runtime_error("EcalPublisher not running");
    }
    eCAL::CPublisher* pub = _impl->ensure(topic);

    // R3 统一帧格式: [8B BE ts][1B schema_ver][payload]
    // （与 Python EcalBackend.publish / frame_format.pack_frame 一致）
    std::vector<uint8_t> frame;
    frame.reserve(FRAME_HEADER_SIZE + payload_size);
    uint64_t be = static_cast<uint64_t>(timestamp_ns);
    for (int i = 7; i >= 0; --i) {
        frame.push_back(static_cast<uint8_t>((be >> (i * 8)) & 0xFF));
    }
    frame.push_back(SCHEMA_VERSION_PROTO);
    if (payload != nullptr && payload_size > 0) {
        frame.insert(frame.end(), payload, payload + payload_size);
    }

    // Send 在 eCAL 5.12+/6.x 返回 bool（旧版返回发送字节数）。
    if (pub->Send(frame.data(), frame.size())) {
        _impl->published.fetch_add(1, std::memory_order_relaxed);
    }
}

size_t EcalPublisher::subscriber_count(const std::string& topic) const {
    if (_impl == nullptr || !_impl->running) {
        return 0;
    }
    std::lock_guard<std::mutex> lock(_impl->mutex);
    auto it = _impl->publishers.find(topic);
    if (it == _impl->publishers.end()) {
        return 0;
    }
    return it->second->GetSubscriberCount();
}

bool EcalPublisher::is_running() const {
    return _impl != nullptr && _impl->running;
}

size_t EcalPublisher::published_count() const {
    return _impl == nullptr ? 0 : _impl->published.load(std::memory_order_relaxed);
}

size_t EcalPublisher::topic_count() const {
    if (_impl == nullptr) {
        return 0;
    }
    std::lock_guard<std::mutex> lock(_impl->mutex);
    return _impl->publishers.size();
}

void EcalPublisher::stop() {
    if (_impl == nullptr || !_impl->running) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(_impl->mutex);
        _impl->publishers.clear();
        _impl->channels.clear();
    }
    ecal_release();
    _impl->running = false;
}

}  // namespace datatools
