// datatools_cpp — WebSocket 订阅端（WsSubscriber）示例。
//
// 演示公开 API 用法：连接 → subscribe() → on_message() → run()。
//
// 运行:
//   ./build/datatools_ws_consumer_example [url] [topics] [protocol] [max_msgs] [timeout_s]
//
//   url        默认 ws://127.0.0.1:8765
//   topics     逗号分隔的 topic（默认 "/sensor_msgs/Imu"）
//   protocol   foxglove | raw | rawprefix（默认 foxglove）
//   max_msgs   收到多少条后退出（0 = 等到断开或超时，默认 0）
//   timeout_s  最长等待时间（默认 10）
//
// 退出码: 0 = 至少收到 1 条；1 = 连接失败 / 一条都没收到

#include <datatools_cpp/ws_subscriber.hpp>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

std::vector<std::string> split_topics(const std::string& arg) {
    std::vector<std::string> out;
    size_t start = 0;
    while (start <= arg.size()) {
        const size_t pos = arg.find(',', start);
        const std::string tok =
            arg.substr(start, pos == std::string::npos ? std::string::npos
                                                       : pos - start);
        if (!tok.empty()) {
            out.push_back(tok);
        }
        if (pos == std::string::npos) {
            break;
        }
        start = pos + 1;
    }
    return out;
}

bool parse_protocol(const std::string& name, datatools::WsSubProtocol& out) {
    if (name == "foxglove") {
        out = datatools::WsSubProtocol::Foxglove;
        return true;
    }
    if (name == "raw") {
        out = datatools::WsSubProtocol::Raw;
        return true;
    }
    if (name == "rawprefix") {
        out = datatools::WsSubProtocol::RawPrefix;
        return true;
    }
    return false;
}

const char* protocol_name(datatools::WsSubProtocol p) {
    switch (p) {
        case datatools::WsSubProtocol::Foxglove: return "foxglove";
        case datatools::WsSubProtocol::Raw: return "raw";
        case datatools::WsSubProtocol::RawPrefix: return "rawprefix";
    }
    return "?";
}

}  // namespace

int main(int argc, char* argv[]) {
    std::string url = "ws://127.0.0.1:8765";
    std::string topics_arg = "/sensor_msgs/Imu";
    std::string protocol_arg = "foxglove";
    int max_msgs = 0;
    double timeout_s = 10.0;

    if (argc > 1) url = argv[1];
    if (argc > 2) topics_arg = argv[2];
    if (argc > 3) protocol_arg = argv[3];
    if (argc > 4) max_msgs = std::atoi(argv[4]);
    if (argc > 5) timeout_s = std::atof(argv[5]);

    datatools::WsSubProtocol protocol = datatools::WsSubProtocol::Foxglove;
    if (!parse_protocol(protocol_arg, protocol)) {
        std::fprintf(stderr, "[ws-consumer] unknown protocol '%s'\n",
                     protocol_arg.c_str());
        return 2;
    }

    const std::vector<std::string> topics = split_topics(topics_arg);

    datatools::WsSubscriber sub(url, protocol);
    sub.subscribe(topics);
    if (protocol == datatools::WsSubProtocol::RawPrefix) {
        // 前缀流没有 advertise，topic 由 msg_type 映射提供
        sub.set_type_mapping(0x01, topics.empty() ? "/imu" : topics.front());
    }

    std::atomic<size_t> count{0};
    std::atomic<bool> reached{false};
    // raw 模式的帧不带 channel id，服务器向所有已订阅 topic 广播同一帧；
    // 只统计首个出现的 topic，使 max_msgs 按"去重后的物理帧"计。
    std::mutex seen_mutex;
    std::string first_topic;
    sub.on_message([&](const datatools::TopicMessage& msg) {
        {
            std::lock_guard<std::mutex> lk(seen_mutex);
            if (first_topic.empty()) {
                first_topic = msg.topic;
            }
            if (msg.topic != first_topic) {
                return;
            }
        }
        const size_t n = count.fetch_add(1) + 1;
        if (n <= 10) {
            std::printf("[ws-consumer] #%zu topic='%s' ts=%lld payload=%zuB\n", n,
                        msg.topic.c_str(),
                        static_cast<long long>(msg.timestamp_ns),
                        msg.payload.size());
            std::fflush(stdout);
        }
        if (max_msgs > 0 && n >= static_cast<size_t>(max_msgs)) {
            reached.store(true);
        }
    });

    std::printf("[ws-consumer] connecting %s (protocol=%s, topics=%zu)\n",
                url.c_str(), protocol_name(protocol), topics.size());
    std::fflush(stdout);

    try {
        sub.start();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[ws-consumer] FAIL: %s\n", e.what());
        return 1;
    }
    std::printf("[ws-consumer] connected (channels=%zu)\n", sub.channel_count());
    std::fflush(stdout);

    // 收到足够的消息或超时后停止。注意不要在 on_message 回调里直接 stop()，
    // 这里用独立的看门狗线程（库本身支持在回调里调用 stop()，但示例演示更一般的做法）。
    std::atomic<bool> finished{false};
    std::thread watchdog([&]() {
        const auto deadline =
            std::chrono::steady_clock::now() +
            std::chrono::milliseconds(static_cast<long long>(timeout_s * 1000));
        while (!finished.load()) {
            if (reached.load() || std::chrono::steady_clock::now() >= deadline) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        if (!finished.load()) {
            sub.stop();
        }
    });

    sub.run();  // 阻塞：直到连接断开 / stop()
    finished.store(true);
    watchdog.join();

    std::printf(
        "[ws-consumer] RESULT received=%zu malformed=%zu unknown_channel=%zu "
        "channels=%zu protocol=%s healthy=%d\n",
        sub.received_count(), sub.malformed_count(),
        sub.unknown_channel_count(), sub.channel_count(), protocol_name(protocol),
        sub.is_healthy() ? 1 : 0);
    std::fflush(stdout);

    return sub.received_count() > 0 ? 0 : 1;
}
