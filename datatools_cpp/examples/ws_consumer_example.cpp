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
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include "datatools_logging.hpp"

#include "sensor_msgs/msg/Imu.pb.h"
#include "sensor_msgs/msg/PointCloud2.pb.h"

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

// ---------------------------------------------------------------------------
// --validate：protobuf 字段值校验（对应 ARCHITECTURE.md P0-2）
//
// 只数消息数证明不了数据没被转换/传输环节改坏，因此这里真解析 proto 并校验
// 字段值。消息类型按 topic 名启发式判定（E2E 验证工具，够用且不依赖额外配置）。
// ---------------------------------------------------------------------------

bool finite3(double x, double y, double z) {
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

const char* kind_of_topic(const std::string& topic) {
    const std::string lower = [&] {
        std::string s = topic;
        for (char& c : s) {
            if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
        }
        return s;
    }();
    if (lower.find("imu") != std::string::npos) return "imu";
    if (lower.find("lidar") != std::string::npos ||
        lower.find("points") != std::string::npos ||
        lower.find("cloud") != std::string::npos) {
        return "cloud";
    }
    return nullptr;
}

/// 校验一条消息；reason 在失败时被填充。
bool validate_message(const std::string& topic, const std::vector<uint8_t>& payload,
                      std::string& reason) {
    const std::string bytes(reinterpret_cast<const char*>(payload.data()),
                            payload.size());
    const char* kind = kind_of_topic(topic);
    if (kind == nullptr) {
        reason = "unknown topic kind (name has no imu/lidar/points/cloud)";
        return false;
    }

    if (std::string(kind) == "imu") {
        sensor_msgs::msg::pb::Imu imu;
        if (!imu.ParseFromString(bytes)) {
            reason = "Imu ParseFromString failed";
            return false;
        }
        const auto& stamp = imu.header().stamp();
        if (stamp.sec() == 0 && stamp.nanosec() == 0) {
            reason = "Imu header.stamp is zero";
            return false;
        }
        const double ax = imu.linear_acceleration().x();
        const double ay = imu.linear_acceleration().y();
        const double az = imu.linear_acceleration().z();
        const double gx = imu.angular_velocity().x();
        const double gy = imu.angular_velocity().y();
        const double gz = imu.angular_velocity().z();
        if (!finite3(ax, ay, az)) {
            reason = "Imu linear_acceleration has NaN/Inf";
            return false;
        }
        if (!finite3(gx, gy, gz)) {
            reason = "Imu angular_velocity has NaN/Inf";
            return false;
        }
        // 静止时 |a|≈9.81；给 0.5~100 的宽区间，既能抓到"被清零/未换算单位"，
        // 又不至于因为运动加速度而误报。
        const double norm = std::sqrt(ax * ax + ay * ay + az * az);
        if (norm < 0.5 || norm > 100.0) {
            reason = "Imu |acc| out of range: " + std::to_string(norm);
            return false;
        }
        return true;
    }

    // cloud
    sensor_msgs::msg::pb::PointCloud2 pcl;
    if (!pcl.ParseFromString(bytes)) {
        reason = "PointCloud2 ParseFromString failed";
        return false;
    }
    if (pcl.width() == 0 || pcl.height() == 0) {
        reason = "PointCloud2 width/height is zero";
        return false;
    }
    if (pcl.point_step() == 0) {
        reason = "PointCloud2 point_step is zero";
        return false;
    }
    bool has_x = false, has_y = false, has_z = false;
    for (int i = 0; i < pcl.fields_size(); ++i) {
        const auto& f = pcl.fields(i);
        if (f.name() == "x") has_x = true;
        else if (f.name() == "y") has_y = true;
        else if (f.name() == "z") has_z = true;
    }
    if (!has_x || !has_y || !has_z) {
        reason = "PointCloud2 missing x/y/z field";
        return false;
    }
    // data 至少放得下 width*height 个点（用 >= 而非 ==，容忍尾部 padding）
    const size_t need =
        static_cast<size_t>(pcl.point_step()) * pcl.width() * pcl.height();
    if (pcl.data().size() < need) {
        reason = "PointCloud2 data too small: " +
                 std::to_string(pcl.data().size()) + " < " + std::to_string(need);
        return false;
    }
    return true;
}

}  // namespace

int main(int argc, char* argv[]) {
    std::string url = "ws://127.0.0.1:8765";
    std::string topics_arg = "/sensor_msgs/Imu";
    std::string protocol_arg = "foxglove";
    int max_msgs = 0;
    double timeout_s = 10.0;
    int validate = 0;  // 1 = 解析 proto 并校验字段值（ARCHITECTURE.md P0-2）

    if (argc > 1) url = argv[1];
    if (argc > 2) topics_arg = argv[2];
    if (argc > 3) protocol_arg = argv[3];
    if (argc > 4) max_msgs = std::atoi(argv[4]);
    if (argc > 5) timeout_s = std::atof(argv[5]);
    if (argc > 6) validate = std::atoi(argv[6]);

    datatools::WsSubProtocol protocol = datatools::WsSubProtocol::Foxglove;
    if (!parse_protocol(protocol_arg, protocol)) {
        LOGF(E, "[ws-consumer] unknown protocol '%s'", protocol_arg.c_str());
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

    // --validate 统计（对所有 topic 都校验，不受 first_topic 去重影响）
    std::atomic<size_t> v_ok{0};
    std::atomic<size_t> v_fail{0};
    std::mutex v_mutex;
    std::string v_first_error;
    std::set<std::string> v_topics;

    sub.on_message([&](const datatools::TopicMessage& msg) {
        if (validate) {
            std::string reason;
            const bool ok = validate_message(msg.topic, msg.payload, reason);
            std::lock_guard<std::mutex> lk(v_mutex);
            v_topics.insert(msg.topic);
            if (ok) {
                v_ok.fetch_add(1);
            } else {
                const size_t nf = v_fail.fetch_add(1) + 1;
                if (nf <= 3) {
                    LOGF(E, "[ws-consumer] VALIDATE FAIL #%zu topic='%s' %s", nf,
                                msg.topic.c_str(), reason.c_str());
                }
                if (nf == 1) {
                    v_first_error = msg.topic + ": " + reason;
                }
            }
        }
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
            LOGF(I, "[ws-consumer] #%zu topic='%s' ts=%lld payload=%zuB", n,
                        msg.topic.c_str(),
                        static_cast<long long>(msg.timestamp_ns),
                        msg.payload.size());
            std::fflush(stdout);
        }
        if (max_msgs > 0 && n >= static_cast<size_t>(max_msgs)) {
            reached.store(true);
        }
    });

    LOGF(I, "[ws-consumer] connecting %s (protocol=%s, topics=%zu)",
                url.c_str(), protocol_name(protocol), topics.size());
    std::fflush(stdout);

    try {
        sub.start();
    } catch (const std::exception& e) {
        LOGF(E, "[ws-consumer] FAIL: %s", e.what());
        return 1;
    }
    LOGF(I, "[ws-consumer] connected (channels=%zu)", sub.channel_count());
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

    LOGF(I, 
        "[ws-consumer] RESULT received=%zu malformed=%zu unknown_channel=%zu "
        "channels=%zu protocol=%s healthy=%d",
        sub.received_count(), sub.malformed_count(),
        sub.unknown_channel_count(), sub.channel_count(), protocol_name(protocol),
        sub.is_healthy() ? 1 : 0);

    if (validate) {
        std::lock_guard<std::mutex> lk(v_mutex);
        LOGF(I, "[ws-consumer] VALIDATE ok=%zu fail=%zu topics_validated=%zu/%zu",
             v_ok.load(), v_fail.load(), v_topics.size(), topics.size());
        for (const auto& t : v_topics) {
            LOGF(I, "[ws-consumer] VALIDATE topic='%s'", t.c_str());
        }
        if (v_fail.load() > 0) {
            LOGF(E, "[ws-consumer] VALIDATE first_error='%s'", v_first_error.c_str());
        }
    }
    std::fflush(stdout);

    if (sub.received_count() == 0) {
        return 1;
    }
    if (validate) {
        std::lock_guard<std::mutex> lk(v_mutex);
        if (v_fail.load() > 0 || v_ok.load() == 0) {
            return 1;  // 字段值校验没过
        }
        if (v_topics.size() < topics.size()) {
            LOGF(W, "[ws-consumer] 只校验到 %zu/%zu 个订阅 topic",
                        v_topics.size(), topics.size());
            return 1;  // 有 topic 一条都没收到，覆盖不全
        }
    }
    return 0;
}
