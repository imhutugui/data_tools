// datatools_cpp — WebSocket (Foxglove) 发布端示例。
//
// 启动一个 WebSocket 服务器，以 Foxglove 协议 v1（或 Python WsBackend 兼容的
// raw 格式）发布 sensor_msgs/Imu（以及可选的 nav_msgs/Odometry）。
//
// 编译（需 Boost.Beast）:
//   xmake f --ws=y && xmake build
//   cmake --build build -j
//
// 运行:
//   ./build/datatools_ws_publisher_example [count] [topics] [protocol] [port]
//
//   count     每个 topic 发布的帧数（默认 100）
//   topics    逗号分隔的 topic 列表（默认 "/sensor_msgs/Imu"）；
//             名字含 "Odometry" 的发 nav_msgs/Odometry，其余发 Imu。
//   protocol  "foxglove"（默认，Foxglove Studio 可直连）| "raw"（对齐 Python WsBackend）
//   port      监听端口（默认 8765）
//
// 用 Foxglove Studio 连接: 打开 WS 连接 ws://<host>:8765

#include <datatools_cpp/ws_publisher.hpp>

#include "nav_msgs/msg/Odometry.pb.h"
#include "sensor_msgs/msg/Imu.pb.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>
#include <vector>

namespace {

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

bool is_odometry_topic(const std::string& topic) {
    return topic.find("Odometry") != std::string::npos;
}

void fill_header(std_msgs::msg::pb::Header* header, const std::string& frame_id,
                 int64_t ts_ns) {
    header->set_frame_id(frame_id);
    header->mutable_stamp()->set_sec(static_cast<int64_t>(ts_ns / 1000000000LL));
    header->mutable_stamp()->set_nanosec(
        static_cast<uint32_t>(ts_ns % 1000000000LL));
}

}  // namespace

int main(int argc, char* argv[]) {
    int count = 100;
    std::string topics_arg = "/sensor_msgs/Imu";
    std::string protocol_arg = "foxglove";
    int port = 8765;
    if (argc > 1) count = std::atoi(argv[1]);
    if (argc > 2) topics_arg = argv[2];
    if (argc > 3) protocol_arg = argv[3];
    if (argc > 4) port = std::atoi(argv[4]);

    const bool raw = protocol_arg == "raw";
    const std::vector<std::string> topics = split_topics(topics_arg);
    if (topics.empty()) {
        std::printf("[ws-publisher] FAIL: no topics\n");
        return 1;
    }

    datatools::WsPublisher pub("0.0.0.0", static_cast<uint16_t>(port),
                               raw ? datatools::WsProtocol::Raw
                                   : datatools::WsProtocol::Foxglove,
                               "datatools");
    try {
        pub.start();
    } catch (const std::exception& e) {
        std::printf("[ws-publisher] FAIL: %s\n", e.what());
        return 1;
    }

    std::printf("[ws-publisher] listening on ws://0.0.0.0:%u (protocol=%s)\n",
                static_cast<unsigned>(pub.port()), raw ? "raw" : "foxglove");
    std::printf("[ws-publisher] publishing %d frames/topic to %zu topic(s)\n",
                count, topics.size());

    for (const auto& t : topics) {
        // advertise_proto<T>() 自动填入 schemaName（消息 full name）与
        // base64 FileDescriptorSet → Foxglove Studio 连上即可直接解码 protobuf
        const bool odom = is_odometry_topic(t);
        const std::string schema_name =
            odom ? datatools::schema_name<nav_msgs::msg::pb::Odometry>()
                 : datatools::schema_name<sensor_msgs::msg::pb::Imu>();
        const std::size_t fds_size =
            odom ? datatools::schema_bytes<nav_msgs::msg::pb::Odometry>().size()
                 : datatools::schema_bytes<sensor_msgs::msg::pb::Imu>().size();
        const int channel_id =
            odom ? pub.advertise_proto<nav_msgs::msg::pb::Odometry>(t)
                 : pub.advertise_proto<sensor_msgs::msg::pb::Imu>(t);
        std::printf(
            "[ws-publisher]   advertised %s → channel %d (schema=%s, FDS %zuB)\n",
            t.c_str(), channel_id, schema_name.c_str(), fds_size);
    }
    std::fflush(stdout);

    // 等待客户端连接（Foxglove 模式还需要它发 subscribe）
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(15);
    while (pub.client_count() == 0 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    std::printf("[ws-publisher] clients=%zu\n", pub.client_count());
    std::fflush(stdout);
    if (pub.client_count() == 0) {
        std::printf("[ws-publisher] WARN: no client connected within 15s\n");
    }
    // 留一点时间让客户端完成 subscribe 握手
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    const auto t0 = std::chrono::system_clock::now();
    for (int i = 0; i < count; ++i) {
        const auto ts_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                               std::chrono::system_clock::now().time_since_epoch())
                               .count();
        const auto ms_since_start =
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::system_clock::now() - t0)
                .count();

        for (const auto& topic : topics) {
            if (is_odometry_topic(topic)) {
                nav_msgs::msg::pb::Odometry odom;
                fill_header(odom.mutable_header(), "odom", ts_ns);
                odom.set_child_frame_id("base_link");
                odom.mutable_pose()->mutable_pose()->mutable_position()->set_x(
                    static_cast<double>(i));
                pub.publish_proto(topic, odom, ts_ns);
            } else {
                sensor_msgs::msg::pb::Imu imu;
                fill_header(imu.mutable_header(), "imu", ts_ns);
                imu.mutable_angular_velocity()->set_x(static_cast<float>(i));
                imu.mutable_angular_velocity()->set_y(0.002f * i);
                imu.mutable_linear_acceleration()->set_z(9.81f);
                pub.publish_proto(topic, imu, ts_ns);
            }
        }

        if (i % 20 == 0 || i == count - 1) {
            std::printf("[ws-publisher] published %d/%d (t=%lldms)\n", i + 1,
                        count, static_cast<long long>(ms_since_start));
            std::fflush(stdout);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    // 留时间让客户端收完最后一帧
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    std::printf("[ws-publisher] DONE published=%zu channels=%zu clients=%zu\n",
                pub.published_count(), pub.channel_count(), pub.client_count());

    // 连接/慢客户端监控指标
    const auto srv = pub.stats();
    std::printf(
        "[ws-publisher] STATS accepted=%zu closed=%zu drops_total=%zu"
        " slowest_client=%zu(%zu drops)\n",
        srv.accepted_clients, srv.closed_clients, srv.drops_total,
        srv.slowest_client_id, srv.slowest_client_drops);
    for (const auto& cs : pub.client_stats()) {
        std::printf(
            "[ws-publisher] CLIENT id=%llu remote=%s sent=%zu/%zuB"
            " queued=%zu maxq=%zu dropped=%zu text=%zu sub=%d\n",
            static_cast<unsigned long long>(cs.client_id), cs.remote.c_str(),
            cs.sent_frames, cs.sent_bytes, cs.queued_frames,
            cs.max_queued_frames, cs.dropped_frames, cs.received_text,
            cs.subscribed ? 1 : 0);
    }
    std::fflush(stdout);

    pub.stop();
    return 0;
}
