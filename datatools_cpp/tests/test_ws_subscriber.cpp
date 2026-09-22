// datatools_cpp — WebSocket 订阅端（WsSubscriber）功能测试。
//
// 三个角色（同一可执行文件）：
//
//   1. 订阅端（默认）—— 用 WsSubscriber 连接服务端，校验收到的消息：
//        datatools_cpp_ws_subscriber_test <url> <protocol> <topics> <expected>
//                                         [timeout_s] [--tls-insecure] [--reconnect]
//      protocol = foxglove | raw | rawprefix；topics 逗号分隔。
//
//   2. 1B 前缀流服务端 —— 模拟 run_slam_test_v2.py 的简易 WS server，
//      供 rawprefix 模式测试（C++ 侧没有该协议的发布端）：
//        ... --serve-prefix         <port> <frames>
//        ... --serve-tls-prefix     <port> <frames> <cert> <key>   # wss://
//        ... --serve-restart-prefix <port> <frames1> <frames2>     # 中间断开一次
//
//   3. 能力查询（供测试脚本判断是否编译了 TLS）：
//        ... --caps        → 输出 "tls=0|1"
//
// 退出码: 0 = 通过；1 = 失败；2 = 参数错误

#include <datatools_cpp/proto_utils.hpp>
#include <datatools_cpp/ws_subscriber.hpp>

#include <boost/asio.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/websocket.hpp>
#ifdef DATATOOLS_CPP_HAS_TLS
#include <boost/asio/ssl.hpp>
#include <boost/beast/ssl.hpp>
#endif

#include "nav_msgs/msg/Odometry.pb.h"
#include "sensor_msgs/msg/Imu.pb.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

namespace beast = boost::beast;
namespace websocket = beast::websocket;
namespace net = boost::asio;
using tcp = net::ip::tcp;

constexpr uint8_t kPrefixImu = 0x01;

struct TopicStats {
    long long count = 0;
    long long last_seq = -1;
    bool discontinuity = false;
    long long last_ts = 0;
    bool ts_monotonic = true;
};

std::vector<std::string> split_topics(const std::string& arg) {
    std::vector<std::string> out;
    size_t start = 0;
    while (start <= arg.size()) {
        const size_t pos = arg.find(',', start);
        const std::string tok =
            arg.substr(start, pos == std::string::npos ? std::string::npos
                                                       : pos - start);
        if (!tok.empty()) {
            out.push_back(tok);
        }
        if (pos == std::string::npos) {
            break;
        }
        start = pos + 1;
    }
    return out;
}

bool parse_protocol(const std::string& name, datatools::WsSubProtocol& out) {
    if (name == "foxglove") {
        out = datatools::WsSubProtocol::Foxglove;
        return true;
    }
    if (name == "raw") {
        out = datatools::WsSubProtocol::Raw;
        return true;
    }
    if (name == "rawprefix") {
        out = datatools::WsSubProtocol::RawPrefix;
        return true;
    }
    return false;
}

bool is_odometry_topic(const std::string& topic) {
    return topic.find("Odometry") != std::string::npos;
}

// ------------------------------------------------------------------
// 1B 前缀流服务端（同步 Beast，仅在测试中使用）
// ------------------------------------------------------------------

/// 在已握手的连接上发送 [1B msg_type][Imu payload] 帧。
/// seq 从 start_seq 开始，便于「断开重连后仍然连续」。
template <typename Ws>
void send_prefix_frames(Ws& ws, int start_seq, int frames) {
    ws.binary(true);  // 前缀流一律二进制帧（text 帧会被 Beast 做 UTF-8 校验）
    for (int i = 0; i < frames; ++i) {
        sensor_msgs::msg::pb::Imu imu;
        imu.mutable_header()->set_frame_id("imu");
        imu.mutable_angular_velocity()->set_x(
            static_cast<float>(start_seq + i));
        imu.mutable_linear_acceleration()->set_z(9.81f);
        std::string frame;
        frame.push_back(static_cast<char>(kPrefixImu));
        frame += imu.SerializeAsString();
        ws.write(net::buffer(frame));
    }
}

/// 前缀流服务端。
/// @param frames2  > 0 表示发完第一段后断开、等一会再接受一次连接并补发第二段
///                 （用于验证客户端断线自动重连）；< 0 表示单次会话
int run_prefix_server(uint16_t port, int frames, int frames2, bool tls,
                      const std::string& cert, const std::string& key) {
    try {
        net::io_context ioc;
        tcp::acceptor acceptor(ioc);
        acceptor.open(tcp::v4());
        acceptor.set_option(net::socket_base::reuse_address(true));
        acceptor.bind(tcp::endpoint(tcp::v4(), port));
        acceptor.listen();
#ifdef DATATOOLS_CPP_HAS_TLS
        net::ssl::context tls_ctx(net::ssl::context::tls_server);
        if (tls) {
            tls_ctx.use_certificate_chain_file(cert);
            tls_ctx.use_private_key_file(key, net::ssl::context::pem);
        }
#endif
        std::printf("[prefix-server] listening on %u (tls=%d)\n",
                    static_cast<unsigned>(port), tls ? 1 : 0);
        std::fflush(stdout);

        int offset = 0;
        int sessions = frames2 > 0 ? 2 : 1;
        for (int s = 0; s < sessions; ++s) {
            const int count = (s == 0) ? frames : frames2;

            tcp::socket socket(ioc);
            acceptor.accept(socket);

            if (tls) {
#ifdef DATATOOLS_CPP_HAS_TLS
                websocket::stream<beast::ssl_stream<beast::tcp_stream>> ws(
                    std::move(socket), tls_ctx);
                ws.next_layer().handshake(net::ssl::stream_base::server);
                ws.accept();
                std::printf("[prefix-server] session %d: TLS client connected\n",
                            s + 1);
                std::fflush(stdout);
                send_prefix_frames(ws, offset, count);
                std::this_thread::sleep_for(std::chrono::milliseconds(300));
                beast::error_code ec;
                ws.close(websocket::close_code::normal, ec);
#else
                (void)cert;
                (void)key;
                std::printf("[prefix-server] FAIL: TLS not compiled in\n");
                return 1;
#endif
            } else {
                websocket::stream<tcp::socket> ws(std::move(socket));
                ws.accept();
                std::printf("[prefix-server] session %d: client connected\n",
                            s + 1);
                std::fflush(stdout);
                send_prefix_frames(ws, offset, count);
                std::this_thread::sleep_for(std::chrono::milliseconds(300));
                beast::error_code ec;
                ws.close(websocket::close_code::normal, ec);
            }

            offset += count;
            if (s + 1 < sessions) {
                // 断开与下一次 accept 之间的窗口，逼客户端走重连路径
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
            }
        }

        std::printf("[prefix-server] DONE sent=%d\n", offset);
        return 0;
    } catch (const std::exception& e) {
        std::printf("[prefix-server] FAIL: %s\n", e.what());
        return 1;
    }
}

// ------------------------------------------------------------------
// 订阅端
// ------------------------------------------------------------------
int run_client(const std::string& url, const std::string& protocol_arg,
               const std::string& topics_arg, int expected, double timeout_s,
               bool tls_insecure, bool reconnect) {
    datatools::WsSubProtocol protocol = datatools::WsSubProtocol::Foxglove;
    if (!parse_protocol(protocol_arg, protocol)) {
        std::printf("[sub-test] FAIL: unknown protocol '%s'\n",
                    protocol_arg.c_str());
        return 1;
    }
    const std::vector<std::string> topics = split_topics(topics_arg);
    if (topics.empty()) {
        std::printf("[sub-test] FAIL: no topics\n");
        return 1;
    }
    const bool has_ts = protocol != datatools::WsSubProtocol::RawPrefix;

    datatools::WsSubscriber sub(url, protocol);
    sub.subscribe(topics);
    if (protocol == datatools::WsSubProtocol::RawPrefix) {
        sub.set_type_mapping(kPrefixImu, topics.front());
    }
    if (tls_insecure) {
        datatools::WsTlsOptions tls_options;
        tls_options.verify_peer = false;  // 测试用自签名证书
        sub.set_tls_options(tls_options);
    }
    if (reconnect) {
        datatools::WsReconnectOptions options;
        options.enabled = true;
        options.initial_delay_s = 0.2;
        options.max_delay_s = 1.0;
        sub.set_reconnect_options(options);
    }

    std::map<std::string, TopicStats> stats;
    std::atomic<int> valid{0};
    std::atomic<int> invalid{0};
    std::atomic<int> wrong_topic{0};
    size_t last_connects = 0;  // 仅回调（io 线程）访问

    sub.on_message([&](const datatools::TopicMessage& msg) {
        // 服务端重启后序号会从头开始：新连接时重置连续性基线，
        // 使 disc 只反映「同一条连接内」的丢帧
        const size_t connects = sub.connect_count();
        if (connects != last_connects) {
            last_connects = connects;
            for (auto& kv : stats) {
                kv.second.last_seq = -1;
            }
        }

        const bool expect_odom = is_odometry_topic(msg.topic);
        long long seq = -1;
        bool parsed = false;
        bool frame_ok = true;
        const auto* bytes = msg.payload.data();
        if (expect_odom) {
            nav_msgs::msg::pb::Odometry odom;
            if (datatools::parse_proto(bytes, msg.payload.size(), odom)) {
                parsed = true;
                seq = static_cast<long long>(
                    std::llround(odom.pose().pose().position().x()));
                frame_ok = odom.child_frame_id() == "base_link";
            }
        } else {
            sensor_msgs::msg::pb::Imu imu;
            if (datatools::parse_proto(bytes, msg.payload.size(), imu)) {
                parsed = true;
                seq = static_cast<long long>(imu.angular_velocity().x());
                frame_ok = imu.header().frame_id() == "imu";
            }
        }
        if (!parsed) {
            invalid.fetch_add(1);
            return;
        }
        if (!frame_ok) {
            wrong_topic.fetch_add(1);
            return;
        }

        TopicStats& st = stats[msg.topic];
        if (st.last_seq >= 0 && seq != st.last_seq + 1) {
            st.discontinuity = true;
        }
        st.last_seq = seq;
        if (has_ts) {
            if (st.last_ts != 0 && msg.timestamp_ns <= st.last_ts) {
                st.ts_monotonic = false;
            }
            st.last_ts = msg.timestamp_ns;
        }
        ++st.count;
        valid.fetch_add(1);
    });

    std::printf(
        "[sub-test] connecting %s (protocol=%s, topics=%zu, tls_insecure=%d, "
        "reconnect=%d)\n",
        url.c_str(), protocol_arg.c_str(), topics.size(), tls_insecure ? 1 : 0,
        reconnect ? 1 : 0);
    std::fflush(stdout);
    try {
        sub.start();
    } catch (const std::exception& e) {
        std::printf("[sub-test] FAIL: %s\n", e.what());
        return 1;
    }
    std::printf("[sub-test] connected channels=%zu\n", sub.channel_count());
    std::fflush(stdout);

    // 收满 expected 或超时后停止（不在回调里 stop，避免依赖该行为）
    std::atomic<bool> finished{false};
    std::thread watchdog([&]() {
        const auto deadline =
            std::chrono::steady_clock::now() +
            std::chrono::milliseconds(static_cast<long long>(timeout_s * 1000));
        while (!finished.load()) {
            if (valid.load() >= expected ||
                std::chrono::steady_clock::now() >= deadline) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        if (!finished.load()) {
            sub.stop();
        }
    });

    sub.run();  // 阻塞：直到断开（未开重连）/ stop()
    finished.store(true);
    watchdog.join();

    const size_t malformed = sub.malformed_count();
    const size_t unknown = sub.unknown_channel_count();
    std::printf(
        "[sub-test] RESULT received=%d/%d invalid=%d wrong_topic=%d malformed=%zu "
        "unknown_channel=%zu lib_received=%zu channels=%zu topics=%zu connects=%zu "
        "protocol=%s\n",
        valid.load(), expected, invalid.load(), wrong_topic.load(), malformed,
        unknown, sub.received_count(), sub.channel_count(), stats.size(),
        sub.connect_count(), protocol_arg.c_str());

    bool ok = true;
    for (const auto& kv : stats) {
        const TopicStats& st = kv.second;
        std::printf("[sub-test] TOPIC %s n=%lld disc=%d ts_mono=%d last_ts=%lld\n",
                    kv.first.c_str(), st.count, st.discontinuity ? 1 : 0,
                    st.ts_monotonic ? 1 : 0, st.last_ts);
        if (st.discontinuity || !st.ts_monotonic) {
            ok = false;
        }
    }

    if (invalid.load() > 0 || malformed > 0 || wrong_topic.load() > 0 ||
        unknown > 0) {
        std::printf("[sub-test] FAIL: %d invalid / %zu malformed / %d wrong_topic "
                    "/ %zu unknown channel\n",
                    invalid.load(), malformed, wrong_topic.load(), unknown);
        return 1;
    }
    if (valid.load() < expected) {
        std::printf("[sub-test] FAIL: only %d/%d frames received\n", valid.load(),
                    expected);
        return 1;
    }
    if (static_cast<size_t>(valid.load()) != sub.received_count()) {
        std::printf("[sub-test] FAIL: library counter mismatch (%d vs %zu)\n",
                    valid.load(), sub.received_count());
        return 1;
    }
    if (!ok) {
        std::printf("[sub-test] FAIL: per-topic validation failed\n");
        return 1;
    }
    std::printf("[sub-test] PASS\n");
    return 0;
}

}  // namespace

int main(int argc, char* argv[]) {
    if (argc >= 2 && std::string(argv[1]) == "--caps") {
#ifdef DATATOOLS_CPP_HAS_TLS
        std::printf("tls=1\n");
#else
        std::printf("tls=0\n");
#endif
        return 0;
    }

    if (argc >= 4 && std::string(argv[1]) == "--serve-prefix") {
        return run_prefix_server(static_cast<uint16_t>(std::atoi(argv[2])),
                                 std::atoi(argv[3]), -1, false, "", "");
    }
    if (argc >= 6 && std::string(argv[1]) == "--serve-tls-prefix") {
        return run_prefix_server(static_cast<uint16_t>(std::atoi(argv[2])),
                                 std::atoi(argv[3]), -1, true, argv[4], argv[5]);
    }
    if (argc >= 5 && std::string(argv[1]) == "--serve-restart-prefix") {
        return run_prefix_server(static_cast<uint16_t>(std::atoi(argv[2])),
                                 std::atoi(argv[3]), std::atoi(argv[4]), false,
                                 "", "");
    }

    // 两套参数约定都支持：
    //   1) flag 形式 —— tests/run_tests.py 的 ws / ws_sub 套件用这套
    //      （--url/--protocol/--topic/--expect/--timeout），与 examples/
    //      ws_subscriber_example.cpp 的 --protocol 风格保持一致。
    //   2) 位置参数 —— 手工调试时的老用法，继续保留。
    //
    // 为什么必须支持 flag：此前这里只认位置参数，而 run_tests.py 传的是 flag，
    // 于是 "--url" 被塞进 positional[0]、URL 落到 positional[1] 被当成 protocol，
    // 报 "unknown protocol 'ws://127.0.0.1:PORT'" —— 看起来像协议/网络问题，
    // 实际纯粹是参数解析没对齐。
    std::vector<std::string> positional;
    bool tls_insecure = false;
    bool reconnect = false;
    std::string flag_url, flag_protocol, flag_topics;
    int flag_expect = -1;
    double flag_timeout = -1.0;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto next = [&]() -> std::string {
            return (i + 1 < argc) ? std::string(argv[++i]) : std::string();
        };
        if (arg == "--tls-insecure") {
            tls_insecure = true;
        } else if (arg == "--reconnect") {
            reconnect = true;
        } else if (arg == "--url") {
            flag_url = next();
        } else if (arg == "--protocol") {
            flag_protocol = next();
        } else if (arg == "--topic" || arg == "--topics") {
            // 可重复传入，按逗号拼接成 run_client 期望的 topics_csv
            const std::string v = next();
            if (!flag_topics.empty()) flag_topics += ",";
            flag_topics += v;
        } else if (arg == "--expect") {
            flag_expect = std::atoi(next().c_str());
        } else if (arg == "--timeout") {
            flag_timeout = std::atof(next().c_str());
        } else if (arg == "--selftest") {
            // ⚠️ 未实现：run_tests.py 的 ws_sub 套件期望"内嵌服务端 + 同进程
            // 客户端"自检，本文件目前只有跨进程的 --serve-* 服务端与 run_client。
            // 需要先起一个后台线程跑 run_prefix_server，再本线程跑 run_client。
            std::printf("[sub-test] FAIL: --selftest not implemented yet\n");
            return 2;
        } else {
            positional.push_back(arg);
        }
    }

    std::string url, protocol_arg, topics_arg;
    int expected = 0;
    double timeout_s = 15.0;
    const bool have_flags = !flag_url.empty() && !flag_protocol.empty() &&
                            !flag_topics.empty() && flag_expect >= 0;
    if (have_flags) {
        url = flag_url;
        protocol_arg = flag_protocol;
        topics_arg = flag_topics;
        expected = flag_expect;
        if (flag_timeout > 0) timeout_s = flag_timeout;
    } else if (positional.size() >= 4) {
        url = positional[0];
        protocol_arg = positional[1];
        topics_arg = positional[2];
        expected = std::atoi(positional[3].c_str());
        if (positional.size() > 4) timeout_s = std::atof(positional[4].c_str());
    } else {
        std::printf(
            "usage:\n"
            "  %s <url> <foxglove|raw|rawprefix> <topics_csv> <expected> "
            "[timeout_s] [--tls-insecure] [--reconnect]\n"
            "  %s --url <url> --protocol <foxglove|raw|rawprefix> "
            "--topic <t> [--topic <t2>] --expect <n> [--timeout <s>] "
            "[--tls-insecure] [--reconnect]\n"
            "  %s --serve-prefix          <port> <frames>\n"
            "  %s --serve-tls-prefix      <port> <frames> <cert> <key>\n"
            "  %s --serve-restart-prefix  <port> <frames1> <frames2>\n"
            "  %s --caps\n",
            argv[0], argv[0], argv[0], argv[0], argv[0], argv[0]);
        return 2;
    }
    return run_client(url, protocol_arg, topics_arg, expected, timeout_s,
                      tls_insecure, reconnect);
}
