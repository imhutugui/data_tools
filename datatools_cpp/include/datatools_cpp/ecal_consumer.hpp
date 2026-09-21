// datatools_cpp — C++ eCAL 消费端。
//
// 对齐 Python datatools.subscriber.ecal_subscriber.EcalSubBackend：
//   - 订阅 eCAL topic "proto:{topic去掉前导/}"，类型 "proto"
//   - 单帧格式 [8B big-endian timestamp_ns] + [protobuf payload]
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

class DATATOOLS_CPP_API EcalConsumer {
public:
    /// @param process_name  eCAL 进程名（进程级，仅在首次初始化时生效）
    explicit EcalConsumer(std::string process_name = "datatools_sub");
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

private:
    struct Impl;
    Impl* _impl;
};

}  // namespace datatools

#endif  // DATATOOLS_CPP_ECAL_CONSUMER_HPP
