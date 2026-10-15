// datatools_cpp — C++ eCAL 消费端。
//
// 对齐 Python datatools.subscriber.ecal_subscriber.EcalSubBackend：
//   - 订阅 eCAL topic "proto:{topic去掉前导/}"，类型 "proto"
//   - 单帧格式 裸 protobuf payload（载荷级，2026-10-14；timestamp_ns 恒为 0，
//     时间戳在消息自己的 header.stamp 里）
//   - 回调由 eCAL 内部接收线程驱动（无需 Python 侧那种轮询）
//
// 用法:
//
//     #include <datatools_cpp/ecal_consumer.hpp>
//     #include "sensor_msgs/msg/Imu.pb.h"
//
//     datatools::EcalConsumer sub("datatools_sub");
//     sub.subscribe({"/sensor_msgs/Imu"});
//     sub.on_message([](const datatools::TopicMessage& msg) {
//         sensor_msgs::Imu imu;
//         if (parse_proto(msg.payload.data(), msg.payload.size(), imu)) {
//             // 使用 imu / msg.timestamp_ns
//         }
//     });
//     sub.start();       // 非阻塞，注册 eCAL 接收回调
//     sub.run();         // 阻塞，直到 stop()
//
// 线程模型:
//   - on_message 回调在 eCAL 接收线程中执行，需保证线程安全、不要做重活。
//   - stop() 可跨线程调用（幂等）。

#ifndef DATATOOLS_CPP_ECAL_CONSUMER_HPP
#define DATATOOLS_CPP_ECAL_CONSUMER_HPP

#ifndef DATATOOLS_CPP_HAS_ECAL
#error "eCAL backend not enabled. Reconfigure with: xmake f --ecal=y"
#endif

#include <datatools_cpp/export.hpp>
#include <cstdint>
#include <string>
#include <vector>

#include <datatools_cpp/ecal_runtime.hpp>
#include <datatools_cpp/message_types.hpp>

namespace datatools {

class AckClient;  // 前置声明（ack_client.hpp 需要 DATATOOLS_CPP_HAS_ZMQ）

class DATATOOLS_CPP_API EcalConsumer {
public:
    /// @param process_name  eCAL 进程名（进程级，仅在首次初始化时生效）
    /// @param ack_enabled   R5 背压：是否 connect 发布端 ack 通道并逐条回执。
    ///                      **eCAL 这条链路尤其需要** —— eCAL 的 Python/C++ QOS
    ///                      都表达不了"在途超限就阻塞发布端"，实际默认行为是
    ///                      慢消费端下大量丢帧（实测 3000 条只活 2 条），
    ///                      只有外挂 ack 通道能拿到与 ZMQ 一致的语义。
    explicit EcalConsumer(std::string process_name = "datatools_sub",
                          bool ack_enabled = true);
    ~EcalConsumer();

    EcalConsumer(const EcalConsumer&) = delete;
    EcalConsumer& operator=(const EcalConsumer&) = delete;

    /// 设置订阅的 topic 列表（需在 start() 之前调用）。
    void subscribe(const std::vector<std::string>& topics);

    /// 设置消息回调（需在 start() 之前调用）。
    void on_message(MessageCallback cb);

    /// 创建 eCAL 订阅并注册接收回调（非阻塞）。
    void start();

    /// 阻塞运行，直到 stop() 被调用。
    void run();

    /// 请求停止（线程安全、幂等）。
    void stop();

    /// 是否处于运行状态。
    bool is_running() const;

    /// 已收到的消息数（已通过前缀校验）。
    size_t received_count() const;

    /// R5 背压 ack 客户端（start() 时装配）。未启用/未构建 ZMQ 时为 nullptr。
    /// 访问者需自行 #include <datatools_cpp/ack_client.hpp>。
    AckClient* ack_client() const;

private:
    struct Impl;
    Impl* _impl;
};

}  // namespace datatools

#endif  // DATATOOLS_CPP_ECAL_CONSUMER_HPP
