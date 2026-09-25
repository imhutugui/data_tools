// datatools_cpp — C++ 发布端示例。
//
// 发布 100 帧 IMU 到 ZMQ PUB 地址，供 Python 端 datatools MessageConsumer 接收。
//
// 编译:
//   cmake -DCMAKE_PREFIX_PATH=/opt/homebrew -DCMAKE_BUILD_TYPE=Release ..
//   make
//
// 运行（先确保 Python 端已启动订阅）:
//   ./daatools_producer_example tcp://*:5555

#include <datatools_cpp/message_publisher.hpp>

// 引入生成的 proto 头文件
// CMake 需在 target_include_directories 中加入 proto_gen/cpp/ros2_std/gen/
#include "sensor_msgs/msg/Imu.pb.h"
#include "std_msgs/msg/Header.pb.h"
#include "geometry_msgs/msg/Vector3.pb.h"
#include "datatools_logging.hpp"

#include <chrono>
#include <cstdio>
#include <iostream>
#include <thread>

using namespace datatools;

int main(int argc, char* argv[]) {
    std::string endpoint = "tcp://*:5555";
    if (argc >= 2) {
        endpoint = argv[1];
    }

    LOGF(I, "Publisher starting on %s...", endpoint.c_str());

    MessagePublisher pub(endpoint);

    // 等 1 秒让 ZMQ SUB 连接就绪
    std::this_thread::sleep_for(std::chrono::seconds(1));

    for (int i = 0; i < 100; ++i) {
        // 构造 Imu proto 消息
        sensor_msgs::msg::pb::Imu imu;

        // header
        auto* header = imu.mutable_header();
        header->set_frame_id("imu");
        header->mutable_stamp()->set_sec(100 + i / 100);
        header->mutable_stamp()->set_nanosec((i % 100) * 10'000'000);

        // angular_velocity
        imu.mutable_angular_velocity()->set_x(0.001f * i);
        imu.mutable_angular_velocity()->set_y(0.002f * i);
        imu.mutable_angular_velocity()->set_z(0.003f * i);

        // linear_acceleration
        imu.mutable_linear_acceleration()->set_x(0.0f);
        imu.mutable_linear_acceleration()->set_y(0.0f);
        imu.mutable_linear_acceleration()->set_z(9.81f);

        // 发布（topic 与 Python 端约定一致）
        pub.publish_proto("/sensor_msgs/Imu", imu);

        if (i % 20 == 0) {
            LOGF(I, "Published %d/100 frames...", i + 1);
        }

        // 模拟 50ms 间隔（原先这行被前面的 // 注释吞掉了，等于没有节流）
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    LOGF(I, "Published 100 frames. Done.");
    return 0;
}
