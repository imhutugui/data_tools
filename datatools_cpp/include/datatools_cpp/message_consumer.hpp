// datatools_cpp — C++ 消费端库。
//
// 用法::
//
//     #include <datatools_cpp/message_consumer.hpp>
//
//     datatools::MessageConsumer consumer("tcp://localhost:5555");
//     consumer.connect({"/imu", "/odometry", "/lidar"});
//
//     consumer.run([=](const datatools::TopicMessage& msg) {
//         // msg.topic, msg.payload, msg.timestamp_ns
//         auto imu = parse_imu(msg.payload);
//     });
//
// 线程模型:
//   - run() 阻塞，内部线程读 ZMQ SUB socket
//   - stop() 可调用，安全退出

#ifndef DATATOOLS_CPP_MESSAGE_CONSUMER_HPP
#define DATATOOLS_CPP_MESSAGE_CONSUMER_HPP

#include <datatools_cpp/export.hpp>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include <datatools_cpp/message_types.hpp>

namespace datatools {

// ------------------------------------------------------------------
// MessageConsumer
// ------------------------------------------------------------------

class DATATOOLS_CPP_API MessageConsumer {
public:
    /// @param endpoint  ZMQ SUB connect 地址，如 "tcp://localhost:5555" 或 "ipc:///tmp/datatools_pub.ipc"
    /// @param hwm       socket high-water mark（消息缓冲），默认 10000
    explicit MessageConsumer(std::string endpoint = "tcp://localhost:5555",
                            int hwm = 10000);

    ~MessageConsumer();

    MessageConsumer(const MessageConsumer&) = delete;
    MessageConsumer& operator=(const MessageConsumer&) = delete;

    /// 设置订阅的 topic 列表。connect 地址已包含在构造参数里。
    void subscribe(const std::vector<std::string>& topics);

    /// 设置消息回调。run() 之前调用。
    void on_message(MessageCallback cb);

    /// 启动消费线程（非阻塞）。消息到达时触发 on_message。
    void start();

    /// 阻塞运行，直到 stop() 被调用。
    /// 如果在独立线程中调用 start()，可以直接 stop()。
    void run();

    /// 请求停止（线程安全）。run() 阻塞时会在下次消息检查后退出。
    void stop();

    /// 是否已连接并运行中。
    bool is_running() const;

private:
    struct Impl;
    Impl* _impl;
};

}  // namespace datatools

#endif  // DATATOOLS_CPP_MESSAGE_CONSUMER_HPP
