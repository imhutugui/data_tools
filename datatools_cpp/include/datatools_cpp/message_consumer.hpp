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

class AckClient;  // 前置声明（ack_client.hpp 需要 DATATOOLS_CPP_HAS_ZMQ，
                  // 而本头不加该守卫，所以不直接 include）

// ------------------------------------------------------------------
// MessageConsumer
// ------------------------------------------------------------------

class DATATOOLS_CPP_API MessageConsumer {
public:
    /// @param endpoint  ZMQ SUB connect 地址，如 "tcp://localhost:5555" 或 "ipc:///tmp/datatools_pub.ipc"
    /// @param hwm       socket high-water mark（消息缓冲），默认 10000
    /// @param ack_enabled  R5 背压：是否 connect 发布端 ack 通道并逐条回执。
    ///                  默认开 —— 发布端一旦用 --max-inflight 启动就会阻塞等 ack，
    ///                  不回的失败形态是"看起来配了背压、其实发布端超时后已 fail-open"。
    ///                  显式关掉只应在"确认发布端没开背压"时使用。
    explicit MessageConsumer(std::string endpoint = "tcp://localhost:5555",
                            int hwm = 10000,
                            bool ack_enabled = true);

    ~MessageConsumer();

    MessageConsumer(const MessageConsumer&) = delete;
    MessageConsumer& operator=(const MessageConsumer&) = delete;

    /// 设置订阅的 topic 列表。connect 地址已包含在构造参数里。
    void subscribe(const std::vector<std::string>& topics);

    /// 设置消息回调。run() 之前调用。
    void on_message(MessageCallback cb);

    /// 建立 SUB socket、完成订阅并装配 ack 客户端（非阻塞）。
    /// **不会**接收任何消息 —— 收包由 run() 负责。
    void start();

    /// 阻塞接收循环：poll 等待 → 分发 on_message → 每一条帧回一条 ack
    /// （2026-10-14 载荷级格式起无 EOF 特例，少回一条会永久占住发布端在途额度）。
    /// 直到 stop() 被调用才返回。要让 start() 之后消息真正流动，必须调用它；
    /// 通常在独立线程里跑，主线程干别的，再从别处 stop()。
    void run();

    /// 请求停止（线程安全）。run() 阻塞时会在下次消息检查后退出。
    void stop();

    /// 是否已连接并运行中。
    bool is_running() const;

    /// R5 背压 ack 客户端（start() 时装配）。未启用时为 nullptr。
    /// 访问者需要自行 #include <datatools_cpp/ack_client.hpp>（本头不带它，
    /// 因为该头对非 zmq 构建是 #error）。
    AckClient* ack_client() const;

private:
    struct Impl;
    Impl* _impl;
};

}  // namespace datatools

#endif  // DATATOOLS_CPP_MESSAGE_CONSUMER_HPP
