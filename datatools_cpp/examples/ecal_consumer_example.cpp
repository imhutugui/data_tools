// datatools_cpp — eCAL 消费端示例 / 自检程序。
//
// 订阅与 Python EcalSubBackend 一致的 eCAL topic，剥离 8B 大端时间戳前缀，
// 解析 protobuf 并统计。支持同时订阅多个 topic，并按 topic 分别校验
// 序号连续性与时间戳单调性。用于跨进程 round-trip 测试。
//
// 运行:
//   ./build/datatools_ecal_consumer_example [topics] [expected] [timeout_s] [--exit-after N]
//
//   topics        逗号分隔的 topic 列表（默认 "/sensor_msgs/Imu"）。
//                 名字含 "Odometry" 的按 nav_msgs/Odometry 解析，其余按 Imu。
//   expected      期望收到的总有效帧数（所有 topic 合计，默认 100）
//   timeout_s     等待超时（默认 10s）
//   --exit-after N  收到 N 帧后主动退出（用于「订阅端中途离线」场景：
//                   消费者优雅 stop() 后退出，验证发布端不受影响）
//
// 退出码:
//   0 = 收到 >= target 帧且全部为合法 protobuf（target = --exit-after 或 expected）
//   1 = 超时 / 收到非法帧 / topic 与消息类型不匹配
//
// RESULT 输出（供 shell 断言）:
//   RESULT received=<got>/<target> invalid=<n> wrong_topic=<n> discontinuity=<0|1> ...
//   TOPIC <name> n=<n> disc=<0|1> ts_mono=<0|1> invalid=<n> max_payload=<n>

#include <datatools_cpp/ecal_consumer.hpp>
#include <datatools_cpp/proto_utils.hpp>

#include "nav_msgs/msg/Odometry.pb.h"
#include "sensor_msgs/msg/Imu.pb.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {

struct TopicStats {
    long long count = 0;
    long long invalid = 0;
    long long wrong_topic = 0;
    long long last_seq = -1;
    bool discontinuity = false;
    long long first_ts = 0;
    long long last_ts = 0;
    bool ts_nonzero = false;
    bool ts_monotonic = true;
    size_t max_payload = 0;
};

std::vector<std::string> split_topics(const std::string& s) {
    std::vector<std::string> out;
    size_t start = 0;
    while (start <= s.size()) {
        const size_t pos = s.find(',', start);
        const std::string tok = s.substr(
            start, pos == std::string::npos ? std::string::npos : pos - start);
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

}  // namespace

int main(int argc, char* argv[]) {
    std::string topics_arg = "/sensor_msgs/Imu";
    int expected = 100;
    double timeout_s = 10.0;
    int exit_after = 0;

    std::vector<std::string> positional;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--exit-after") {
            if (i + 1 < argc) {
                exit_after = std::atoi(argv[++i]);
            }
        } else {
            positional.push_back(arg);
        }
    }
    if (positional.size() > 0) topics_arg = positional[0];
    if (positional.size() > 1) expected = std::atoi(positional[1].c_str());
    if (positional.size() > 2) timeout_s = std::atof(positional[2].c_str());

    const std::vector<std::string> topics = split_topics(topics_arg);
    if (topics.empty()) {
        std::printf("[ecal-consumer] FAIL: no topics\n");
        return 1;
    }
    const int target = exit_after > 0 ? exit_after : expected;

    std::printf("[ecal-consumer] subscribing %zu topic(s) (target=%d, timeout=%.1fs)\n",
                topics.size(), target, timeout_s);
    for (const auto& t : topics) {
        std::printf("[ecal-consumer]   %s -> eCAL '%s'\n",
                    t.c_str(), datatools::to_ecal_topic(t).c_str());
    }

    std::mutex stats_mu;
    std::map<std::string, TopicStats> stats;

    std::atomic<int> total_valid{0};
    std::atomic<int> total_invalid{0};
    std::atomic<int> total_wrong{0};
    std::atomic<size_t> max_payload{0};
    std::atomic<int64_t> first_ts{0};
    std::atomic<bool> ts_nonzero{false};
    std::atomic<bool> ts_monotonic{true};
    std::atomic<bool> saw_discontinuity{false};

    datatools::EcalConsumer sub("datatools_ecal_consumer");
    sub.subscribe(topics);
    sub.on_message([&](const datatools::TopicMessage& msg) {
        const bool expect_odometry =
            msg.topic.find("Odometry") != std::string::npos;

        // 按 topic 决定消息类型；同时校验 frame_id，确保多 topic 下没有串流
        long long seq = -1;
        bool parsed = false;
        bool frame_ok = true;
        if (expect_odometry) {
            nav_msgs::msg::pb::Odometry odom;
            if (datatools::parse_proto(msg.payload.data(), msg.payload.size(), odom)) {
                parsed = true;
                seq = static_cast<long long>(std::llround(
                    odom.pose().pose().position().x()));
                frame_ok = odom.child_frame_id() == "base_link";
            }
        } else {
            sensor_msgs::msg::pb::Imu imu;
            if (datatools::parse_proto(msg.payload.data(), msg.payload.size(), imu)) {
                parsed = true;
                seq = static_cast<long long>(imu.angular_velocity().x());
                frame_ok = imu.header().frame_id() == "imu";
            }
        }

        std::lock_guard<std::mutex> lock(stats_mu);
        TopicStats& st = stats[msg.topic];

        if (!parsed) {
            st.invalid += 1;
            total_invalid.fetch_add(1);
            return;
        }
        if (!frame_ok) {
            st.wrong_topic += 1;
            total_wrong.fetch_add(1);
            return;
        }

        if (st.last_seq >= 0 && seq != st.last_seq + 1) {
            st.discontinuity = true;
            saw_discontinuity.store(true);
        }
        st.last_seq = seq;

        if (msg.timestamp_ns != 0) {
            ts_nonzero.store(true);
            st.ts_nonzero = true;
            if (st.first_ts == 0) {
                st.first_ts = msg.timestamp_ns;
                int64_t expected_zero = 0;
                first_ts.compare_exchange_strong(expected_zero, msg.timestamp_ns);
            }
            if (st.last_ts != 0 && msg.timestamp_ns <= st.last_ts) {
                st.ts_monotonic = false;
                ts_monotonic.store(false);
            }
            st.last_ts = msg.timestamp_ns;
        }
        if (msg.payload.size() > st.max_payload) {
            st.max_payload = msg.payload.size();
        }
        size_t prev_max = max_payload.load();
        while (msg.payload.size() > prev_max &&
               !max_payload.compare_exchange_weak(prev_max, msg.payload.size())) {
        }

        st.count += 1;
        const int n = total_valid.fetch_add(1) + 1;
        if (n % 20 == 0 || n == target) {
            std::printf("[ecal-consumer] #%d topic='%s' seq=%lld ts=%lld\n", n,
                        msg.topic.c_str(), seq,
                        static_cast<long long>(msg.timestamp_ns));
            std::fflush(stdout);
        }
    });
    sub.start();

    const auto deadline =
        std::chrono::steady_clock::now() +
        std::chrono::milliseconds(static_cast<long long>(timeout_s * 1000));
    while (total_valid.load() < target &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    const int got = total_valid.load();
    sub.stop();

    std::printf("[ecal-consumer] RESULT received=%d/%d invalid=%d wrong_topic=%d "
                "discontinuity=%d counter=%zu first_ts=%lld ts_nonzero=%d "
                "ts_monotonic=%d max_payload=%zu topics=%zu\n",
                got, target, total_invalid.load(), total_wrong.load(),
                saw_discontinuity.load() ? 1 : 0, sub.received_count(),
                static_cast<long long>(first_ts.load()),
                ts_nonzero.load() ? 1 : 0, ts_monotonic.load() ? 1 : 0,
                max_payload.load(), stats.size());

    bool per_topic_ok = true;
    for (const auto& kv : stats) {
        const TopicStats& st = kv.second;
        std::printf("[ecal-consumer] TOPIC %s n=%lld disc=%d ts_mono=%d "
                    "invalid=%lld wrong_topic=%lld max_payload=%zu\n",
                    kv.first.c_str(), st.count, st.discontinuity ? 1 : 0,
                    st.ts_monotonic ? 1 : 0, st.invalid, st.wrong_topic,
                    st.max_payload);
        if (st.invalid > 0 || st.wrong_topic > 0 || st.discontinuity ||
            !st.ts_monotonic) {
            per_topic_ok = false;
        }
    }

    if (total_invalid.load() > 0) {
        std::printf("[ecal-consumer] FAIL: %d invalid protobuf frames\n",
                    total_invalid.load());
        return 1;
    }
    if (total_wrong.load() > 0) {
        std::printf("[ecal-consumer] FAIL: %d frames with unexpected frame_id "
                    "(topic/message mismatch)\n",
                    total_wrong.load());
        return 1;
    }
    if (!ts_nonzero.load() || !ts_monotonic.load()) {
        std::printf("[ecal-consumer] FAIL: timestamp prefix not decoded correctly "
                    "(nonzero=%d monotonic=%d)\n",
                    ts_nonzero.load() ? 1 : 0, ts_monotonic.load() ? 1 : 0);
        return 1;
    }
    if (got < target) {
        std::printf("[ecal-consumer] FAIL: only %d/%d frames received\n", got,
                    target);
        return 1;
    }
    if (!per_topic_ok) {
        std::printf("[ecal-consumer] FAIL: per-topic validation failed\n");
        return 1;
    }
    std::printf("[ecal-consumer] PASS\n");
    return 0;
}
