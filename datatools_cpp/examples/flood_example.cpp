// datatools_cpp — 快速灌帧工具：验证 WsPublisher 的慢客户端丢帧路径。
//
// 用法:
//   datatools_cpp_flood_example [count] [port] [pad]
//
//   count  总帧数（默认 5000）
//   port   监听端口（默认 18790）
//   pad    每帧追加的 double 数量（默认 8000 → ~64KB/帧）
//
// 与 ws_publisher_example 的区别：**帧间无 sleep**，以最快速度发布，
// 用于把慢客户端的发送队列推到 kMaxQueuedFrames 上限、触发丢帧计数。
// 发布结束后打印 STATS（drops_total 应 > 0）与每连接 CLIENT 明细。

#include <datatools_cpp/ws_publisher.hpp>
#include <datatools_cpp/proto_schema.hpp>

#include <sensor_msgs/msg/Imu.pb.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>

namespace {

void fill_header(std_msgs::msg::pb::Header* header, const std::string& frame_id,
                 int64_t ts_ns) {
    header->set_frame_id(frame_id);
    header->mutable_stamp()->set_sec(static_cast<int64_t>(ts_ns / 1000000000LL));
    header->mutable_stamp()->set_nanosec(
        static_cast<uint32_t>(ts_ns % 1000000000LL));
}

}  // namespace

int main(int argc, char* argv[]) {
    int count = 5000;
    uint16_t port = 18790;
    int pad = 8000;
    if (argc > 1) count = std::atoi(argv[1]);
    if (argc > 2) port = static_cast<uint16_t>(std::atoi(argv[2]));
    if (argc > 3) pad = std::atoi(argv[3]);
    if (count <= 0) count = 5000;

    const std::string topic = "/sensor_msgs/Imu";
    datatools::WsPublisher pub("0.0.0.0", port,
                               datatools::WsProtocol::Foxglove, "flood");
    try {
        pub.start();
    } catch (const std::exception& e) {
        std::printf("[flood] FAIL: %s\n", e.what());
        return 1;
    }
    const int channel_id = pub.advertise_proto<sensor_msgs::msg::pb::Imu>(topic);
    std::printf("[flood] listening on port %u, channel=%d, pad=%d (%zu B/帧)\n",
                static_cast<unsigned>(pub.port()), channel_id, pad,
                datatools::schema_bytes<sensor_msgs::msg::pb::Imu>().size() + pad * 8);
    std::fflush(stdout);

    // 等客户端接入并完成 subscribe
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(15);
    while (pub.client_count() == 0 &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    std::printf("[flood] clients=%zu, start flooding %d frames\n",
                pub.client_count(), count);
    std::fflush(stdout);

    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < count; ++i) {
        const auto ts_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                               std::chrono::system_clock::now().time_since_epoch())
                               .count();
        sensor_msgs::msg::pb::Imu imu;
        fill_header(imu.mutable_header(), "imu", ts_ns);
        imu.mutable_angular_velocity()->set_x(static_cast<float>(i));
        for (int p = 0; p < pad; ++p) {
            imu.add_orientation_covariance(static_cast<double>(p));
        }
        pub.publish_proto(channel_id, imu, ts_ns);
    }
    const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::steady_clock::now() - t0)
                                .count();

    // 给写队列一点时间消化/暴露水位
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    std::printf("[flood] DONE published=%zu in %lldms\n",
                pub.published_count(), static_cast<long long>(elapsed_ms));
    const auto srv = pub.stats();
    std::printf(
        "[flood] STATS accepted=%zu closed=%zu drops_total=%zu"
        " slowest_client=%zu(%zu drops)\n",
        srv.accepted_clients, srv.closed_clients, srv.drops_total,
        srv.slowest_client_id, srv.slowest_client_drops);
    for (const auto& cs : pub.client_stats()) {
        std::printf(
            "[flood] CLIENT id=%llu remote=%s sent=%zu/%zuB queued=%zu"
            " maxq=%zu dropped=%zu text=%zu sub=%d\n",
            static_cast<unsigned long long>(cs.client_id), cs.remote.c_str(),
            cs.sent_frames, cs.sent_bytes, cs.queued_frames,
            cs.max_queued_frames, cs.dropped_frames, cs.received_text,
            cs.subscribed ? 1 : 0);
    }
    std::fflush(stdout);
    pub.stop();
    return 0;
}
