// datatools_cpp — R5 背压·消费端 ack 客户端自检。
//
// 对应 Python 侧 datatools/tests/test_ack_client.py（同协议、同判据）。
// test_backpressure.py / 上游发布端验的是**发布端**的闸；本文件验**消费端**
// 这半边 —— 在此之前 C++ 侧 consumer（MessageConsumer / EcalConsumer）
// 完全没有 ack 逻辑，协议只在发布端实现，等于履约缺一半。
//
// 覆盖：
//   1. 地址推导（数据端口 +1；非 tcp 退回默认端口）
//   2. hello ack 是 start() 发出的第一条帧
//   3. 对端没开 ack 通道时 ack() 不阻塞（跑在接收路径上，阻塞 = 自己制造死锁）
//   4. stop() 之后 ack() 降级为 no-op、重复 stop 安全
//   5. MessageConsumer 自动装配 ack，且**每一条帧各回一条**（2026-10-14 起
//      无 EOF 特例：载荷级格式去掉 EOF 控制帧后，少回一条会永久占住发布端
//      在途额度，见 ack_client.hpp 协议第 4 条与 Python 侧
//      test_ack_sent_after_callbacks_for_every_frame）
//   6. ack_enabled=false 时明确不装配（对照：确认默认值确实生效）
//
// 退出码：0 全部通过；1 有失败

#include <datatools_cpp/ack_client.hpp>
#include <datatools_cpp/message_consumer.hpp>
#include <datatools_cpp/message_publisher.hpp>
#include <datatools_cpp/proto_utils.hpp>

#include "datatools_logging.hpp"

#include <zmq.h>

#include <chrono>
#include <cstdint>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

namespace {

int g_failed = 0;
int g_total = 0;

void check(bool ok, const std::string& what) {
    ++g_total;
    if (!ok) {
        ++g_failed;
        LOGF(E, "  FAIL: %s", what.c_str());
    }
}

void check_eq(const std::string& got, const std::string& want,
              const std::string& what) {
    ++g_total;
    if (got != want) {
        ++g_failed;
        LOGF(E, "  FAIL: %s\n    got : %s\n    want: %s", what.c_str(),
             got.c_str(), want.c_str());
    }
}

// 8B 大端 seq 解析（与 Python frame_format.parse_ack 同规则）
int64_t parse_ack_seq(const std::string& frame) {
    if (frame.size() < datatools::ACK_FRAME_SIZE) return -1;
    uint64_t v = 0;
    for (std::size_t i = 0; i < datatools::ACK_FRAME_SIZE; ++i) {
        v = (v << 8) | static_cast<uint8_t>(frame[i]);
    }
    return static_cast<int64_t>(v);
}

// 取一对相邻空闲端口（数据 port / ack port = port+1）。
// 发布端 ack 地址是「数据端口 +1」推导的，两个必须都空闲，否则 ack bind
// 会失败 → 背压静默关闭。
bool pick_port_pair(int* data_port, int* ack_port) {
    for (int attempt = 0; attempt < 50; ++attempt) {
        void* ctx = zmq_ctx_new();
        void* probe = zmq_socket(ctx, ZMQ_DEALER);
        const char* bind_addr = "tcp://127.0.0.1:*";
        if (zmq_bind(probe, bind_addr) != 0) {
            zmq_close(probe);
            zmq_ctx_term(ctx);
            continue;
        }
        char last[256];
        size_t last_len = sizeof(last);
        zmq_getsockopt(probe, ZMQ_LAST_ENDPOINT, last, &last_len);
        zmq_close(probe);
        zmq_ctx_term(ctx);

        const std::string s(last);
        const auto colon = s.rfind(':');
        if (colon == std::string::npos) continue;
        const int p = std::stoi(s.substr(colon + 1));

        // 再探一下 port+1 是否可用
        void* ctx2 = zmq_ctx_new();
        void* probe2 = zmq_socket(ctx2, ZMQ_DEALER);
        std::string next = "tcp://127.0.0.1:" + std::to_string(p + 1);
        if (zmq_bind(probe2, next.c_str()) != 0) {
            zmq_close(probe2);
            zmq_ctx_term(ctx2);
            continue;
        }
        zmq_close(probe2);
        zmq_ctx_term(ctx2);

        *data_port = p;
        *ack_port = p + 1;
        return true;
    }
    return false;
}

// 收一条 ack 帧；超时返回 false
bool recv_ack_frame(void* sock, std::string* out, int timeout_ms) {
    zmq_pollitem_t item{};
    item.socket = sock;
    item.events = ZMQ_POLLIN;
    if (zmq_poll(&item, 1, timeout_ms) <= 0) return false;
    zmq_msg_t msg;
    zmq_msg_init(&msg);
    if (zmq_msg_recv(&msg, sock, 0) < 0) {
        zmq_msg_close(&msg);
        return false;
    }
    out->assign(static_cast<const char*>(zmq_msg_data(&msg)), zmq_msg_size(&msg));
    zmq_msg_close(&msg);
    return true;
}

// 模拟发布端的 ack 通道（DEALER bind），与 Python backpressure.py 同形态
void* bind_ack_receiver(int port) {
    void* sock = zmq_socket(zmq_ctx_new(), ZMQ_DEALER);  // 泄漏 ctx 仅存在于测试进程
    int linger = 0;
    zmq_setsockopt(sock, ZMQ_LINGER, &linger, sizeof(linger));
    std::string addr = "tcp://127.0.0.1:" + std::to_string(port);
    if (zmq_bind(sock, addr.c_str()) != 0) {
        zmq_close(sock);
        return nullptr;
    }
    return sock;
}

void msleep(int ms) {
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

}  // namespace

// ═══════════════════════════════════════════════════════════════
// Part 1 — 地址推导
// ═══════════════════════════════════════════════════════════════

static void test_derive_ack_connect_addr() {
    LOGF(I, "[1] derive_ack_connect_addr（对齐发布端「数据端口 +1」）");
    check_eq(datatools::derive_ack_connect_addr("tcp://localhost:5555"),
             "tcp://localhost:5556", "tcp 数据地址 → 下一个端口");
    check_eq(datatools::derive_ack_connect_addr("tcp://10.0.0.7:6000"),
             "tcp://10.0.0.7:6001", "tcp 数据地址 → 下一个端口（任意主机）");
    check_eq(datatools::derive_ack_connect_addr("ipc:///tmp/datatools_pub.ipc"),
             "tcp://127.0.0.1:5556", "ipc 无端口可推 → 默认端口");
    check_eq(datatools::derive_ack_connect_addr(""),
             "tcp://127.0.0.1:5556", "空地址 → 默认端口");
}

// ═══════════════════════════════════════════════════════════════
// Part 2 — AckClient 生命周期
// ═══════════════════════════════════════════════════════════════

static void test_hello_is_first_frame() {
    LOGF(I, "[2] start() 先发 hello ack（pack_ack(0)）");
    int data_port = 0, ack_port = 0;
    if (!pick_port_pair(&data_port, &ack_port)) {
        check(false, "取不到一对空闲端口");
        return;
    }
    void* rx = bind_ack_receiver(ack_port);
    if (rx == nullptr) {
        check(false, "bind ack 接收端失败");
        return;
    }

    datatools::AckClient client(
        datatools::derive_ack_connect_addr("tcp://127.0.0.1:" +
                                           std::to_string(data_port)));
    const bool started = client.start();
    check(started, "start() 应成功");
    check(client.started(), "started() 应为 true");
    check_eq(client.ack_addr(),
             "tcp://127.0.0.1:" + std::to_string(ack_port),
             "ack 地址应为数据端口 +1");

    std::string frame;
    const bool got = recv_ack_frame(rx, &frame, 3000);
    check(got, "hello ack 应在 3s 内到达");
    if (got) {
        check(parse_ack_seq(frame) == 0,
              "第一条帧必须是 pack_ack(0)（seq=0）");
    }
    check(client.hello_sent() == 1, "hello_sent 应为 1");
    check(client.sent() >= 1, "sent 应 ≥ 1");

    client.stop();
    zmq_close(rx);
}

static void test_ack_is_nonblocking_without_peer() {
    LOGF(I, "[3] 对端没 bind ack 通道时 ack() 不阻塞");
    int data_port = 0, ack_port = 0;
    if (!pick_port_pair(&data_port, &ack_port)) {
        check(false, "取不到一对空闲端口");
        return;
    }
    // 这里**故意不 bind** ack_port
    datatools::AckClient client(
        "tcp://127.0.0.1:" + std::to_string(ack_port));
    check(client.start(), "对端没人时 connect 本身不应报错");

    constexpr int kN = 2000;
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < kN; ++i) client.ack();
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                             std::chrono::steady_clock::now() - t0)
                             .count();
    check(elapsed < 2000, "2000 次无对端 ack 耗时 " + std::to_string(elapsed) +
                              "ms，明显阻塞了");
    // sent + dropped 必须对得上（不凭空多出/少掉）；含 start() 的那条 hello
    check(client.sent() + client.dropped() == kN + 1,
          "sent(" + std::to_string(client.sent()) + ") + dropped(" +
              std::to_string(client.dropped()) + ") 应等于 " +
              std::to_string(kN + 1));
    client.stop();
}

static void test_stop_makes_ack_noop() {
    LOGF(I, "[4] stop() 之后 ack() 降级为 no-op");
    int data_port = 0, ack_port = 0;
    if (!pick_port_pair(&data_port, &ack_port)) {
        check(false, "取不到一对空闲端口");
        return;
    }
    datatools::AckClient client("tcp://127.0.0.1:" + std::to_string(ack_port));
    client.start();
    client.stop();
    check(!client.started(), "started() 应为 false");
    client.ack();   // 不应崩
    client.stop();  // 重复 stop 应安全
    check(!client.started(), "重复 stop 后仍为 false");
}

static void test_disabled_client() {
    LOGF(I, "[5] enabled=false 时 start() 直接降级");
    datatools::AckClient client("tcp://127.0.0.1:1", /*enabled=*/false);
    check(!client.start(), "禁用时 start() 应返回 false");
    check(!client.enabled(), "enabled() 应为 false");
    client.ack();
    check(client.sent() == 0, "禁用时不应发出任何 ack");
}

// ═══════════════════════════════════════════════════════════════
// Part 3 — MessageConsumer 端到端：每一条帧各回一条 ack（2026-10-14 起无 EOF 特例）
// ═══════════════════════════════════════════════════════════════

static void test_consumer_acks_every_frame() {
    LOGF(I, "[6] MessageConsumer：每一条帧（含 __eof topic 的普通帧）各回一条 ack");
    int data_port = 0, ack_port = 0;
    if (!pick_port_pair(&data_port, &ack_port)) {
        check(false, "取不到一对空闲端口");
        return;
    }
    const std::string data_ep = "tcp://127.0.0.1:" + std::to_string(data_port);

    void* rx = bind_ack_receiver(ack_port);
    if (rx == nullptr) {
        check(false, "bind ack 接收端失败");
        return;
    }

    // 发布端先 bind，订阅端后连 —— C3 的实际顺序（slam_runner 后连 serve）。
    datatools::MessagePublisher pub("tcp://*:" + std::to_string(data_port));

    datatools::MessageConsumer consumer(data_ep, 10000, /*ack_enabled=*/true);
    consumer.subscribe({});  // 空列表 = 订阅全部（含 __eof）
    std::vector<std::string> got_topics;
    consumer.on_message([&](const datatools::TopicMessage& msg) {
        got_topics.push_back(msg.topic);
    });
    consumer.start();

    check(consumer.ack_client() != nullptr, "ack_enabled=true 时应装配 ack 客户端");
    if (consumer.ack_client() == nullptr) {
        zmq_close(rx);
        return;
    }

    // hello ack 必须在数据之前到（发布端可能正靠它解锁慢加入）。
    std::string frame;
    check(recv_ack_frame(rx, &frame, 3000), "hello ack 应在 3s 内到达");
    if (!frame.empty()) check(parse_ack_seq(frame) == 0, "首帧应为 hello(seq=0)");

    // 消费循环跑独立线程（真实用法），主线程发布。
    std::thread runner([&] { consumer.run(); });

    // 给 SUB 订阅在发布端生效的时间
    msleep(600);

    // 独立 raw SUB 探针：若它也收不到，问题在发布端/时序；
    // 若它收得到而 MessageConsumer 收不到，问题在消费端接收路径。
    void* probe_ctx = zmq_ctx_new();
    void* probe = zmq_socket(probe_ctx, ZMQ_SUB);
    int probe_hwm = 100000;
    zmq_setsockopt(probe, ZMQ_RCVHWM, &probe_hwm, sizeof(probe_hwm));
    zmq_connect(probe, data_ep.c_str());
    zmq_setsockopt(probe, ZMQ_SUBSCRIBE, "", 0);
    msleep(400);

    constexpr int kData = 5;
    const uint8_t payload[] = {'x', 'x', 'x', 'x'};
    for (int i = 0; i < kData; ++i) {
        // 显式 int64_t：否则与 publish(..., uint8_t schema_version) 重载歧义
        pub.publish("/imu", payload, sizeof(payload),
                    static_cast<int64_t>(1000 + i));
    }
    // topic=__eof 的普通帧：载荷级格式（d1aa4ef）下 EOF 控制帧已不存在，
    // 这里发一条 __eof topic 的普通数据帧 —— 它同样占用发布端一格在途额度，
    // 消费端也必须回 ack（少回一条额度就永久少一格）。
    pub.publish(datatools::EOF_TOPIC, nullptr, 0,
                /*timestamp_ns=*/9999, datatools::SCHEMA_VERSION_EOF);

    int probe_got = 0;
    for (int i = 0; i < 40 && probe_got < kData + 1; ++i) {
        zmq_pollitem_t it{}; it.socket = probe; it.events = ZMQ_POLLIN;
        if (zmq_poll(&it, 1, 50) <= 0) continue;
        zmq_msg_t m; zmq_msg_init(&m);
        if (zmq_msg_recv(&m, probe, ZMQ_DONTWAIT) >= 0) ++probe_got;
        zmq_msg_close(&m);
        zmq_msg_t m2; zmq_msg_init(&m2);
        zmq_msg_recv(&m2, probe, ZMQ_DONTWAIT);
        zmq_msg_close(&m2);
    }
    check(probe_got == kData + 1,
          "探针应收到 " + std::to_string(kData + 1) + " 条（发布端正常），实际 " +
              std::to_string(probe_got));
    zmq_close(probe);
    zmq_ctx_term(probe_ctx);

    // 收 kData 条数据 ack（hello 已在上面收走）
    int data_acks = 0;
    for (int i = 0; i < kData; ++i) {
        std::string f;
        if (recv_ack_frame(rx, &f, 5000)) ++data_acks;
    }
    check(data_acks == kData,
          "应收到 " + std::to_string(kData) + " 条数据帧 ack，实际 " +
              std::to_string(data_acks));

    // 第 6 条帧（__eof topic）的 ack 也必须到：载荷级格式下没有 EOF 特例，
    // 每一条帧各回一条（对齐 Python test_ack_sent_after_callbacks_for_every_frame，
    // d1aa4ef）。正向判据给足到货窗口，避免把时序抖动误判成丢 ack。
    std::string extra;
    const bool got_extra = recv_ack_frame(rx, &extra, 2000);
    check(got_extra, "__eof topic 的普通帧也必须回 ack（每一条帧各回一条）");

    // 消费端应收到全部 kData+1 条（含 __eof topic 帧）
    for (int i = 0; i < 50 && (int)got_topics.size() < kData + 1; ++i) msleep(20);
    check((int)got_topics.size() == kData + 1,
          "消费端应收到 " + std::to_string(kData + 1) + " 条（含 __eof topic 帧），实际 " +
              std::to_string(got_topics.size()));
    if (!got_topics.empty()) {
        check(got_topics.back() == datatools::EOF_TOPIC,
              "最后一条应被改写为 __eof topic");
    }

    consumer.stop();
    runner.join();
    pub.stop();
    zmq_close(rx);
}

static void test_consumer_ack_disabled() {
    LOGF(I, "[7] ack_enabled=false 时不装配（对照，证明默认值确实生效）");
    int data_port = 0, ack_port = 0;
    if (!pick_port_pair(&data_port, &ack_port)) {
        check(false, "取不到一对空闲端口");
        return;
    }
    datatools::MessageConsumer consumer(
        "tcp://127.0.0.1:" + std::to_string(data_port), 10000,
        /*ack_enabled=*/false);
    consumer.subscribe({});
    consumer.start();
    check(consumer.ack_client() == nullptr,
          "ack_enabled=false 时不应装配 ack 客户端");
    consumer.stop();
}


int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    LOGF(I, "[ack-test] R5 消费端 ack 客户端自检（与 Python test_ack_client.py 同判据）");

    test_derive_ack_connect_addr();
    test_hello_is_first_frame();
    test_ack_is_nonblocking_without_peer();
    test_stop_makes_ack_noop();
    test_disabled_client();
    test_consumer_acks_every_frame();
    test_consumer_ack_disabled();

    LOGF(I, "------------------------------------------------------------");
    if (g_failed == 0) {
        LOGF(I, "[ack-test] PASS (%d checks)", g_total);
        return 0;
    }
    LOGF(E, "[ack-test] FAIL (%d/%d checks failed)", g_failed, g_total);
    return 1;
}
