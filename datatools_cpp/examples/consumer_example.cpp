// 示例：从 ZMQ 订阅 datatools 发布端的消息
//
// 编译前提：先启动 datatools serve（Python 端）
//   python -m datatools serve /path/to/data.mcap --backend zmq

#include <datatools_cpp/message_consumer.hpp>
#include <cstdio>
#include <atomic>
#include <csignal>
#include <chrono>
#include <thread>
#include "datatools_logging.hpp"

static std::atomic<bool> g_stop{false};

void on_signal(int) { g_stop = true; }

int main(int argc, char* argv[]) {
    std::string endpoint = "tcp://localhost:5555";
    if (argc > 1)
        endpoint = argv[1];

    datatools::MessageConsumer consumer(endpoint, /*hwm=*/10000);
    consumer.subscribe({"/imu", "/odometry", "/lidar"});

    std::atomic<int> count{0};
    consumer.on_message([&count](const datatools::TopicMessage& msg) {
        count.fetch_add(1);
        if (count.load() % 100 == 1) {
            LOGF(I, "[consumer] #%d  topic=%s  payload_size=%zu",
                        count.load(), msg.topic.c_str(), msg.payload.size());
        }
    });

    std::signal(SIGINT, on_signal);
    consumer.start();
    LOGF(I, "Waiting for messages on %s ... (Ctrl+C to stop)", endpoint.c_str());

    // run() 是阻塞接收循环，start() 不会替你跑它 —— 放独立线程，主线程等信号。
    std::thread runner([&] { consumer.run(); });

    while (!g_stop.load())
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

    consumer.stop();
    runner.join();
    LOGF(I, "\nReceived %d messages total.", count.load());
    return 0;
}
