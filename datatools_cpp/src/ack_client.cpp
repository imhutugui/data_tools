// datatools_cpp — R5 背压消费端 ack 客户端实现。
//
// 内部依赖 ZMQ C API（zmq.h）。协议见 include/datatools_cpp/ack_client.hpp 顶部注释。

#include "datatools_cpp/ack_client.hpp"

#include <datatools_logging.hpp>

#include <zmq.h>

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <utility>

namespace datatools {

namespace {

// 与 Python backpressure.py::DEFAULT_ACK_ADDR（tcp://*:5556）对齐的兜底 connect 地址。
constexpr const char* kFallbackAckAddr = "tcp://127.0.0.1:5556";

// 与 Python backpressure.py 一致的宽松高水位：
// ack 只有 8 字节，绝不能因为本地缓冲满而丢 —— 丢 ack 的后果是发布端在途
// 计数降不回来，卡到 ack_timeout 才降级。
constexpr int kSndHwm = 10000;

}  // namespace

// ------------------------------------------------------------------
// 地址推导
// ------------------------------------------------------------------

std::string derive_ack_connect_addr(const std::string& data_connect_addr) {
    // 对齐 Python zmq_backend.py::_ack_addr 的「数据端口 +1」：
    // tcp://host:5555 → tcp://host:5556
    static const std::string kPrefix = "tcp://";
    if (data_connect_addr.compare(0, kPrefix.size(), kPrefix) == 0) {
        const auto colon = data_connect_addr.rfind(':');
        if (colon != std::string::npos && colon + 1 < data_connect_addr.size()) {
            try {
                const int port = std::stoi(data_connect_addr.substr(colon + 1));
                return data_connect_addr.substr(0, colon + 1) +
                       std::to_string(port + 1);
            } catch (...) {
                // 端口不是数字 → 落到兜底
            }
        }
    }
    // ipc:// 等非 tcp 地址无端口可推导（发布端此时仍按 zmq_bind_addr 推 TCP
    // ack 地址，消费端无从得知）→ 退回默认端口。
    return kFallbackAckAddr;
}

// ------------------------------------------------------------------
// AckClient
// ------------------------------------------------------------------

AckClient::AckClient(std::string ack_addr, bool enabled)
    : ack_addr_(ack_addr.empty() ? kFallbackAckAddr : std::move(ack_addr)),
      enabled_(enabled) {}

AckClient::~AckClient() {
    stop();
}

bool AckClient::start() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!enabled_) return false;
    if (started_) return true;

    void* ctx = zmq_ctx_new();
    if (!ctx) {
        LOGF(E, "[ack-client] zmq_ctx_new failed (%s)", ack_addr_.c_str());
        enabled_ = false;
        return false;
    }
    void* sock = zmq_socket(ctx, ZMQ_DEALER);
    if (!sock) {
        zmq_ctx_term(ctx);
        LOGF(E, "[ack-client] zmq_socket(ZMQ_DEALER) failed (%s)", ack_addr_.c_str());
        enabled_ = false;
        return false;
    }

    const int hwm = kSndHwm;
    zmq_setsockopt(sock, ZMQ_SNDHWM, &hwm, sizeof(hwm));
    // 关闭时不等未送出的帧：消费端停机不该被一个已经停掉的发布端卡住。
    int linger = 0;
    zmq_setsockopt(sock, ZMQ_LINGER, &linger, sizeof(linger));

    if (zmq_connect(sock, ack_addr_.c_str()) != 0) {
        LOGF(E, "[ack-client] connect %s failed: %s", ack_addr_.c_str(),
             zmq_strerror(zmq_errno()));
        zmq_close(sock);
        zmq_ctx_term(ctx);
        enabled_ = false;
        return false;
    }

    ctx_ = ctx;
    sock_ = sock;
    started_ = true;

    // 解锁慢加入：消费端晚于发布端启动时，发布端已经阻塞、不再发数据帧 ——
    // 消费端收不到任何东西也就无从回 ack，hello 是唯一的解锁机制。
    const bool ok = send_frame_locked(true);
    if (ok) {
        LOGF(I, "[ack-client] connected %s, hello ack sent "
                "(ack every frame after processing; no EOF exception "
                "since payload-level wire format, d1aa4ef)",
             ack_addr_.c_str());
    } else {
        LOGF(E, "[ack-client] hello ack send failed (%s) — publisher will "
                "block until ack_timeout then fail-open; backpressure WILL "
                "NOT work", ack_addr_.c_str());
    }
    return ok;
}

void AckClient::ack(int64_t seq) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!started_) return;
    if (seq < 0) {
        seq = ++seq_;
    } else {
        seq_ = seq;
    }
    uint8_t buf[ACK_FRAME_SIZE];
    for (int i = 7; i >= 0; --i) {
        buf[i] = static_cast<uint8_t>(seq & 0xFF);
        seq >>= 8;
    }
    send_frame_locked(buf, sizeof(buf), false);
}

bool AckClient::hello() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!started_) return false;
    return send_frame_locked(true);
}

void AckClient::stop() {
    std::lock_guard<std::mutex> lock(mutex_);
    started_ = false;
    if (sock_) {
        zmq_close(static_cast<void*>(sock_));
        sock_ = nullptr;
    }
    if (ctx_) {
        zmq_ctx_term(static_cast<void*>(ctx_));
        ctx_ = nullptr;
    }
}

bool AckClient::started() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return started_;
}

bool AckClient::enabled() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return enabled_;
}

const std::string& AckClient::ack_addr() const {
    return ack_addr_;
}

int64_t AckClient::sent() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return sent_;
}

int64_t AckClient::dropped() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return dropped_;
}

int64_t AckClient::hello_sent() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return hello_sent_;
}

// ------------------------------------------------------------------
// 发送（调用方必须已持锁）
// ------------------------------------------------------------------

bool AckClient::send_frame_locked(bool is_hello) {
    uint8_t buf[ACK_FRAME_SIZE] = {0};  // hello 恒为 seq=0
    return send_frame_locked(buf, sizeof(buf), is_hello);
}

bool AckClient::send_frame_locked(const void* data, std::size_t len, bool is_hello) {
    if (!sock_) return false;
    // 必须 DONTWAIT：本方法跑在消费端的接收/回调线程上，一旦阻塞就不再读
    // 数据帧，等于自己制造死锁（比不接 ack 更糟）。
    const int rc = zmq_send(sock_, data, len, ZMQ_DONTWAIT);
    if (rc < 0) {
        ++dropped_;
        // 对端没 bind（发布端没开背压）或本地队列满时都是这条路。
        // 失败不抛：ack 是可选通道，消费端不能因为它崩掉；但要留痕。
        if (zmq_errno() != EAGAIN) {
            LOGF(W, "[ack-client] send error: %s", zmq_strerror(zmq_errno()));
        }
        return false;
    }
    ++sent_;
    if (is_hello) ++hello_sent_;
    return true;
}

}  // namespace datatools
