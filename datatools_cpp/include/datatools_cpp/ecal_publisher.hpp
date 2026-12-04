// datatools_cpp — C++ eCAL 发布端。
//
// 对齐 Python datatools.backend.ecal_backend.EcalBackend：
//   - topic 名映射: "/sensor_msgs/Imu" → eCAL topic "proto:sensor_msgs/Imu"
//   - topic 类型名: advertise 带 schema_desc 时通告其中的真实 ROS 类型
//                   （如 "sensor_msgs/msg/Imu"），否则退回占位符 "proto"
//   - 单帧格式:     裸 protobuf payload（无 8B 时间戳前缀；时间戳在 header.stamp）
//
// 一个 EcalPublisher 实例可以发布多个 topic（按 topic 名自动创建 CPublisher）。
//
// 用法:
//
//     #include <datatools_cpp/ecal_publisher.hpp>
//     #include "sensor_msgs/msg/Imu.pb.h"
//
//     datatools::EcalPublisher pub("datatools_pub");
//
//     sensor_msgs::Imu imu;
//     imu.mutable_angular_velocity()->set_z(0.003f);
//     pub.publish_proto("/sensor_msgs/Imu", imu, /*ts_ns=*/ts);
//
// 线程模型:
//   - CPublisher::Send 内部线程安全，可从任意线程调用。
//   - 首次向某个 topic 发布时自动 advertise（加锁），之后为无锁查表。

#ifndef DATATOOLS_CPP_ECAL_PUBLISHER_HPP
#define DATATOOLS_CPP_ECAL_PUBLISHER_HPP

#ifndef DATATOOLS_CPP_HAS_ECAL
#error "eCAL backend not enabled. Reconfigure with: xmake f --ecal=y"
#endif

#include <datatools_cpp/export.hpp>
#include <cstdint>
#include <string>

#include <datatools_cpp/ecal_runtime.hpp>
#include <datatools_cpp/proto_utils.hpp>

namespace datatools {

class DATATOOLS_CPP_API EcalPublisher {
public:
    /// @param process_name  eCAL 进程名（进程级，仅在首次初始化时生效）
    explicit EcalPublisher(std::string process_name = "datatools_pub");
    ~EcalPublisher();

    EcalPublisher(const EcalPublisher&) = delete;
    EcalPublisher& operator=(const EcalPublisher&) = delete;

    /// 显式注册 topic，返回 channel id（重复注册返回已存在的 id）。
    ///
    /// @param schema_desc base64(FileDescriptorSet)。可解析时用它填 eCAL 的
    ///        datatype name（ROS 风格类型名）并附带原始 descriptor；解析失败
    ///        则通告占位类型 "proto"，由消费端按载荷嗅探。
    int advertise(const std::string& topic, const std::string& schema_desc = "");

    /// 按 channel id 发布（payload 不含 8B 时间戳前缀，函数内部附加）。
    void publish(int channel_id,
                 const uint8_t* payload, size_t payload_size,
                 int64_t timestamp_ns);

    /// 按 topic 名发布（首次调用自动 advertise）。
    void publish(const std::string& topic,
                 const uint8_t* payload, size_t payload_size,
                 int64_t timestamp_ns);

    /// 便捷：SerializeAsString 后裸发布（按 channel id）。
    /// 载荷级格式（2026-10-14）：publish() 不附加任何前缀，timestamp_ns 不上线
    /// （时间戳在消息自己的 header.stamp 里）。
    template <typename T>
    void publish_proto(int channel_id, const T& msg, int64_t timestamp_ns) {
        const std::string bytes = msg.SerializeAsString();
        publish(channel_id,
                reinterpret_cast<const uint8_t*>(bytes.data()), bytes.size(),
                timestamp_ns);
    }

    /// 便捷：SerializeAsString 后裸发布（按 topic 名；无前缀，ts_ns 不上线）。
    template <typename T>
    void publish_proto(const std::string& topic, const T& msg, int64_t timestamp_ns) {
        const std::string bytes = msg.SerializeAsString();
        publish(topic,
                reinterpret_cast<const uint8_t*>(bytes.data()), bytes.size(),
                timestamp_ns);
    }

    /// 某个 topic 当前的 eCAL 订阅者数量（未注册的 topic 返回 0）。
    /// 可用于发布前等待订阅端连接（eCAL 发现是异步的）。
    size_t subscriber_count(const std::string& topic) const;

    /// eCAL 运行时是否就绪。
    bool is_running() const;

    /// 已成功发出的消息数。
    size_t published_count() const;

    /// 已注册的 topic 数。
    size_t topic_count() const;

    void stop();

private:
    struct Impl;
    Impl* _impl;
};

}  // namespace datatools

#endif  // DATATOOLS_CPP_ECAL_PUBLISHER_HPP
