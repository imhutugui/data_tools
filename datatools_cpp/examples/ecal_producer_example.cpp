// datatools_cpp — eCAL 发布端示例。
//
// 通过 eCAL 共享内存发布 sensor_msgs/Imu（以及可选的 nav_msgs/Odometry）到
// 一个或多个 topic，供 Python EcalSubBackend 或 C++ EcalConsumer 接收。
// 线上格式与 Python EcalBackend 完全一致：
//
//   eCAL topic "proto:sensor_msgs/Imu", 类型 "proto"
//   payload = 裸 protobuf Imu（载荷级格式，2026-10-14 起无帧头；
//             时间戳在消息自己的 header.stamp 里）
//
// 编译（需 eCAL）:
//   xmake f --ecal=y && xmake build
//   cmake --build build -j
//
// 运行:
//   ./build/datatools_ecal_producer_example [count] [topics] [pad]
//
//   count   每个 topic 发布的帧数（默认 100）
//   topics  逗号分隔的 topic 列表（默认 "/sensor_msgs/Imu"）。
//           名字含 "Odometry" 的 topic 发 nav_msgs/Odometry，
//           其余发 sensor_msgs/Imu。多 topic 时按帧轮转交错发布。
//   pad > 0 时向 Imu 的 orientation_covariance 填充 pad 个 double（用于构造
//           大载荷，模拟 PointCloud2 等大消息，验证 eCAL 共享内存大帧传输）。

#include <datatools_cpp/ecal_publisher.hpp>

#include "nav_msgs/msg/Odometry.pb.h"
#include "sensor_msgs/msg/Imu.pb.h"
#include "datatools_logging.hpp"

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
    int pad = 0;
    if (argc > 1) count = std::atoi(argv[1]);
    if (argc > 2) topics_arg = argv[2];
    if (argc > 3) pad = std::atoi(argv[3]);

    const std::vector<std::string> topics = split_topics(topics_arg);
    if (topics.empty()) {
        LOGF(E, "[ecal-producer] FAIL: no topics");
        return 1;
    }

    LOGF(I, "[ecal-producer] publishing %d frames/topic to %zu topic(s):",
                count, topics.size());
    for (const auto& t : topics) {
        LOGF(I, "[ecal-producer]   %s -> eCAL '%s'",
                    t.c_str(), datatools::to_ecal_topic(t).c_str());
    }

    datatools::EcalPublisher pub("datatools_ecal_producer");

    // eCAL 通过 UDP 做本地发现，且没有"连接"概念：发布端必须等订阅端注册完成后
    // 再开始发送，否则最初的若干帧会丢失。这里对每个 topic 轮询等待订阅端就绪。
    for (const auto& t : topics) {
        pub.advertise(t);
    }
    const auto connect_deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < connect_deadline) {
        bool all_ready = true;
        for (const auto& t : topics) {
            if (pub.subscriber_count(t) == 0) {
                all_ready = false;
                break;
            }
        }
        if (all_ready) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    for (const auto& t : topics) {
        LOGF(I, "[ecal-producer] connected subscribers=%zu for '%s'",
                    pub.subscriber_count(t), t.c_str());
    }
    std::fflush(stdout);
    // 发现完成后再留一点时间让 SHM 通道就绪
    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    const auto t0 = std::chrono::system_clock::now();
    for (int i = 0; i < count; ++i) {
        const auto ts_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                               std::chrono::system_clock::now().time_since_epoch())
                               .count();
        const auto ms_since_start =
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::system_clock::now() - t0)
                .count();

        // 每个 topic 用同一帧序号 i（便于接收端按 topic 校验连续性）
        for (const auto& topic : topics) {
            if (is_odometry_topic(topic)) {
                nav_msgs::msg::pb::Odometry odom;
                fill_header(odom.mutable_header(), "odom", ts_ns);
                odom.set_child_frame_id("base_link");
                // 用 pose.pose.position.x 编码序号，便于接收端校验连续性
                odom.mutable_pose()->mutable_pose()->mutable_position()->set_x(
                    static_cast<double>(i));
                odom.mutable_pose()->mutable_pose()->mutable_position()->set_y(
                    0.01 * i);
                pub.publish_proto(topic, odom, ts_ns);
            } else {
                sensor_msgs::msg::pb::Imu imu;
                fill_header(imu.mutable_header(), "imu", ts_ns);
                // 用 angular_velocity.x 编码序号，便于接收端校验连续性
                imu.mutable_angular_velocity()->set_x(static_cast<float>(i));
                imu.mutable_angular_velocity()->set_y(0.002f * i);
                imu.mutable_angular_velocity()->set_z(0.003f * i);
                imu.mutable_linear_acceleration()->set_z(9.81f);
                // 构造大载荷（pad 个 double）
                for (int p = 0; p < pad; ++p) {
                    imu.add_orientation_covariance(static_cast<double>(p));
                }
                pub.publish_proto(topic, imu, ts_ns);
            }
        }

        if (i % 20 == 0 || i == count - 1) {
            LOGF(I, "[ecal-producer] published %d/%d (t=%lldms)",
                        i + 1, count, static_cast<long long>(ms_since_start));
            std::fflush(stdout);
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    LOGF(I, "[ecal-producer] DONE published=%zu topics=%zu",
                pub.published_count(), pub.topic_count());
    pub.stop();
    return 0;
}
