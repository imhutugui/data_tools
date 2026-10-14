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

    // 载荷级格式（2026-10-14）：**整帧就是 proto 字节，零帧头**。
    // 与 Python EcalBackend.publish 一致（两边同时切换，否则互相解不开）。
    //
    // 为什么拿掉那个 9 字节头：它让任何外部工具（eCAL Monitor / PlotJuggler /
    // 任何按 schema 解 proto 的东西）都解不开这段数据 —— 前 9 个字节不是合法
    // proto 字段。而且它是冗余的：时间戳本来就在消息自己的 header.stamp 里，
    // 那是**数据时刻**；这里的 timestamp_ns 是**发布时刻**，回放场景下两者
    // 无关，用后者归并多传感器反而会错。
    if (payload == nullptr || payload_size == 0) {
        // 空载荷不是"发了一条空消息"：它对端解不出任何类型。不静默发。
        throw std::runtime_error("EcalPublisher: empty payload for topic " + topic);
    }
    (void)timestamp_ns;  // 不再上线（见上）；保留入参以免破调用方

    // Send 在 eCAL 5.12+/6.x 返回 bool（旧版返回发送字节数）。
    if (pub->Send(payload, payload_size)) {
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
