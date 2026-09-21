// datatools_cpp — C++ ZMQ 发布端。
//
// 对齐 Python datatools.backend.zmq_backend.ZmqBackend：
// 使用 ZMQ PUB socket，多帧 [topic_utf8, 1B_schema + payload] 格式发布 protobuf 消息。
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
//     pub.publish_proto("/sensor_msgs/Imu", imu);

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

    /// 发布单条消息（ZMQ 多帧 [topic, 1B_schema + payload]）
    /// @param topic    topic 名，如 "/sensor_msgs/Imu"
    /// @param payload  protobuf 序列化 bytes（不含 1B schema 前缀）
    /// @param schema_version  默认 0x01（protobuf）
    void publish(const std::string& topic,
                 const uint8_t* payload, size_t payload_size,
                 uint8_t schema_version = SCHEMA_VERSION_PROTO);

    /// 便捷：发布 proto 消息（自动 pack + 1B 前缀 + topic 组装）
    template <typename T>
    void publish_proto(const std::string& topic, const T& msg) {
        auto packed = pack_proto(msg);
        publish(topic, packed.data(), packed.size());
    }

    /// 便捷：发布 proto 消息并指定 schema 版本号
    template <typename T>
    void publish_proto(const std::string& topic, const T& msg,
                       uint8_t schema_version) {
        auto packed = pack_proto(msg, schema_version);
        publish(topic, packed.data(), packed.size(), schema_version);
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
