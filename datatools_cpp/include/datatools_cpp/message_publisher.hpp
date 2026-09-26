// datatools_cpp — C++ ZMQ 发布端。
//
// 对齐 Python datatools.backend.zmq_backend.ZmqBackend：
// 使用 ZMQ PUB socket，多帧 [topic_utf8, 帧] 格式发布 protobuf 消息。
// 帧格式（R3 统一）: [8B BE timestamp_ns][1B schema_ver][protobuf payload]
//
// 用法:
//
//     #include <datatools_cpp/message_publisher.hpp>
//     #include <ros2_std/gen/sensor_msgs/msg/Imu.pb.h>
//
//     datatools::MessagePublisher pub("tcp://*:5555");
//
//     sensor_msgs::Imu imu;
//     imu.mutable_header()->mutable_stamp()->set_sec(100);
//     imu.mutable_linear_acceleration()->set_z(9.81);
//     pub.publish_proto("/sensor_msgs/Imu", imu, /*timestamp_ns=*/ts);

#ifndef DATATOOLS_CPP_MESSAGE_PUBLISHER_HPP
#define DATATOOLS_CPP_MESSAGE_PUBLISHER_HPP

#include <datatools_cpp/export.hpp>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include <datatools_cpp/proto_utils.hpp>

namespace datatools {

class DATATOOLS_CPP_API MessagePublisher {
public:
    /// @param endpoint  ZMQ PUB 绑定地址，如 "tcp://*:5555" 或 "ipc:///tmp/datatools_pub.ipc"
    /// @param hwm       socket high-water mark（消息缓冲），默认 10000
    explicit MessagePublisher(std::string endpoint = "tcp://*:5555",
                              int hwm = 10000);
    ~MessagePublisher();

    MessagePublisher(const MessagePublisher&) = delete;
    MessagePublisher& operator=(const MessagePublisher&) = delete;

    /// 发布单条消息（ZMQ 多帧 [topic, 8B_ts + 1B_ver + payload]，ts=0 表示未提供）
    void publish(const std::string& topic,
                 const uint8_t* payload, size_t payload_size,
                 uint8_t schema_version = SCHEMA_VERSION_PROTO);

    /// 发布单条消息（带时间戳；R3 统一帧格式）
    void publish(const std::string& topic,
                 const uint8_t* payload, size_t payload_size,
                 int64_t timestamp_ns,
                 uint8_t schema_version = SCHEMA_VERSION_PROTO);

    /// 便捷：发布 proto 消息（自动 pack + 帧头 + topic 组装）
    template <typename T>
    void publish_proto(const std::string& topic, const T& msg,
                       int64_t timestamp_ns = 0) {
        auto packed = pack_proto(msg, timestamp_ns);
        publish(topic, packed.data(), packed.size());
    }

    /// 便捷：发布 proto 消息并指定 schema 版本号
    template <typename T>
    void publish_proto(const std::string& topic, const T& msg,
                       int64_t timestamp_ns, uint8_t schema_version) {
        auto packed = pack_proto(msg, timestamp_ns, schema_version);
        publish(topic, packed.data(), packed.size(), timestamp_ns, schema_version);
    }

    /// 是否已启动
    bool is_running() const;

    /// 请求停止
    void stop();

private:
    struct Impl;
    Impl* _impl;
};

}  // namespace datatools

#endif  // DATATOOLS_CPP_MESSAGE_PUBLISHER_HPP
