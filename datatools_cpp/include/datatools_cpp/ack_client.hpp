// datatools_cpp — R5 背压消费端 ack 客户端（协议另一半）。
//
// 对齐 Python datatools.subscriber.ack_client.AckClient。协议与帧格式由
// data_tools 发布端一侧定义（Python backend/backpressure.py），**C++ 是复用方，
// 不是另一套实现** —— 任何一侧改协议另一侧必须同步，否则会静默分叉。
//
// 为什么必须有这个组件
// --------------------
// 发布端在在途数达到 --max-inflight 后会一直阻塞，等 ack 才继续。消费端不回
// ack 的失败形态是**最坏的一种**：启动参数写着 --max-inflight N、看起来配了
// 背压，实际发布端撑到 ack_timeout 就 fail-open 关闭背压、退化成传输层 HWM
// 行为（丢帧），而且只在 ERROR 日志里留一句话。
//
// 协议（消费端必读，见 backend/backpressure.py 模块文档）
// --------------------------------------------------------
//   1. connect 发布端 ack 通道；
//   2. 连接建立后立刻发一条 hello ack（pack_ack(0)，8B 大端 0）—— 这是消费端
//      晚于发布端启动（PUB 慢加入）时能解锁的唯一机制；
//   3. 此后每处理完一条数据帧回一条 [8B BE seq]（seq 只是本地自增的计数令牌，
//      发布端不校验值）；
//   4. **每一条帧都回 ack**（2026-10-14 起没有 EOF 特例，d1aa4ef）—— 载荷级
//      格式把 EOF 控制帧整个拿掉了（它的载体是被去掉的 9 字节帧头）。少回一条
//      会让发布端在途额度永久少一格，积够 max_inflight 就死锁；订阅表里查不到
//      的 topic 同样占额度，也要回。
//
// 用法:
//
//     #include <datatools_cpp/ack_client.hpp>
//
//     datatools::AckClient ack(
//         datatools::derive_ack_connect_addr("tcp://localhost:5555"));
//     ack.start();        // connect + hello
//     ...                 // 收到并处理完一条数据帧
//     ack.ack();
//     ... ack.stop();
//
// 线程模型:
//   - ack() 可从任意线程调用（eCAL 接收线程、ZMQ 消费线程等），内部加锁；
//   - ack() **必须非阻塞**：它跑在接收路径上，阻塞等于不再读数据帧 = 自己
//     制造死锁；
//   - stop() 之后 ack() 自动降级为 no-op。

#ifndef DATATOOLS_CPP_ACK_CLIENT_HPP
#define DATATOOLS_CPP_ACK_CLIENT_HPP

#ifndef DATATOOLS_CPP_HAS_ZMQ
#error "AckClient requires ZMQ. Reconfigure with: xmake f --zmq=y"
#endif

#include <datatools_cpp/export.hpp>

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>

namespace datatools {

/// ack 帧大小：[8B 大端 seq]
constexpr std::size_t ACK_FRAME_SIZE = 8;

/// 未显式给地址时的兜底端口（与 Python backpressure.py::DEFAULT_ACK_ADDR 对齐）。
constexpr int DEFAULT_ACK_PORT = 5556;

/// 由数据通道 connect 地址推导 ack connect 地址。
///
/// 发布端的 bind 规则是「数据端口 +1」（Python zmq_backend.py::_ack_addr），
/// 所以 tcp://host:5555 → tcp://host:5556。非 tcp 地址（如 ipc://）无端口可
/// 推导时退回 tcp://127.0.0.1:5556（默认端口）。
DATATOOLS_CPP_API std::string derive_ack_connect_addr(const std::string& data_connect_addr);

class DATATOOLS_CPP_API AckClient {
public:
    /// @param ack_addr  发布端 ack 通道 connect 地址；空串 = 数据端口 +1 无从推导，
    ///                  退回 tcp://127.0.0.1:5556
    /// @param enabled   false = 明确不参与背压（start() 直接返回 false）
    explicit AckClient(std::string ack_addr = "", bool enabled = true);

    ~AckClient();

    AckClient(const AckClient&) = delete;
    AckClient& operator=(const AckClient&) = delete;

    /// connect ack 通道并立刻发 hello ack。
    /// @return 是否成功发出 hello。失败只降级不抛 —— 消费端不能因为
    ///         ack 通道没开就起不来（发布端会走 ack_timeout fail-open）。
    bool start();

    /// 回一条 ack。@param seq < 0 时本地自增。**非阻塞。**
    void ack(int64_t seq = -1);

    /// 显式补发一条 hello ack（start() 已自动发过一次）。
    bool hello();

    /// 关闭 ack 通道（幂等，可跨线程调用）。之后 ack() 为 no-op。
    void stop();

    bool started() const;
    bool enabled() const;
    const std::string& ack_addr() const;

    /// 累计成功入队的 ack 条数（含 hello）
    int64_t sent() const;
    /// 累计入队失败的 ack 条数（对端未 bind / 本地队列满）
    int64_t dropped() const;
    /// 累计发出的 hello 条数
    int64_t hello_sent() const;

private:
    // 下面两个都要求调用方已持有 mutex_
    bool send_frame_locked(bool is_hello);                                   // hello = seq 0
    bool send_frame_locked(const void* data, std::size_t len, bool is_hello);

    mutable std::mutex mutex_;
    std::string ack_addr_;
    bool enabled_ = true;
    bool started_ = false;
    void* ctx_ = nullptr;    // 自建自管（DEALER 需要自己的 context）
    void* sock_ = nullptr;   // zmq DEALER
    int64_t seq_ = 0;
    int64_t sent_ = 0;
    int64_t hello_sent_ = 0;
    int64_t dropped_ = 0;
};

}  // namespace datatools

#endif  // DATATOOLS_CPP_ACK_CLIENT_HPP
