// datatools_cpp — C++ ZMQ 发布端。
//
// 对齐 Python datatools.backend.zmq_backend.ZmqBackend：
// 使用 ZMQ PUB socket，多帧 [topic_utf8, 帧] 格式发布 protobuf 消息。
// 帧格式（载荷级裸 proto，2026-10-14 起）: 多帧 [topic_utf8, 裸 protobuf payload]，无帧头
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

    /// 发布单条消息：ZMQ 多帧 `[topic, 裸 proto payload]`。
    ///
    /// 载荷级格式（2026-10-14）：`payload` 直接上线，
    /// **不要**先过 `pack_proto`（那个会加 9 字节帧头，在这里会变成消息内容）。
    /// `schema_version` 保留仅为兼容调用方，现已不产生任何线上字节。
    void publish(const std::string& topic,
                 const uint8_t* payload, size_t payload_size,
                 uint8_t schema_version = SCHEMA_VERSION_PROTO);

    /// 发布单条消息（带时间戳参数，现已不上线：时间戳在 proto 的 header.stamp 里）
    void publish(const std::string& topic,
                 const uint8_t* payload, size_t payload_size,
                 int64_t timestamp_ns,
                 uint8_t schema_version = SCHEMA_VERSION_PROTO);

    /// 便捷：发布 proto 消息（序列化 + topic 组装）
    template <typename T>
    void publish_proto(const std::string& topic, const T& msg,
                       int64_t timestamp_ns = 0) {
        // ⚠️ 这里**不能**再走 `pack_proto`：那个会加 9 字节帧头，而 publish()
        // 现在把入参当裸 payload 发，于是帧头会变成消息内容的一部分 —— 对端
        // 解出来是"字段错位的 proto"或一片 unknown field，而不是报错。
        // 载荷级格式下载荷就是 msg 的序列化字节本身。
        (void)timestamp_ns;
        const std::string bytes = msg.SerializeAsString();
        publish(topic, reinterpret_cast<const uint8_t*>(bytes.data()),
                bytes.size());
    }

    /// 便捷：发布 proto 消息并指定 schema 版本号（现已不上线，保留签名）
    template <typename T>
    void publish_proto(const std::string& topic, const T& msg,
                       int64_t timestamp_ns, uint8_t schema_version) {
        (void)schema_version;
        publish_proto(topic, msg, timestamp_ns);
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
