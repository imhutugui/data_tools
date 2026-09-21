// datatools_cpp — WebSocket (Foxglove) 订阅端示例 / 自检程序。
//
// 作为 WebSocket 客户端连接 WsPublisher，按协议完成握手（serverInfo →
// advertise → subscribe → binary），解析消息并校验。用作跨进程测试的客户端，
// 语义与 Python datatools.subscriber.ws_subscriber.WsSubBackend 对齐。
//
// 运行:
//   ./build/datatools_ws_subscriber_example [url] [topics] [expected] [timeout_s] [--protocol foxglove|raw]
//
//   url        ws://host:port（默认 ws://127.0.0.1:8765）
//   topics     逗号分隔的 topic 列表（默认 "/sensor_msgs/Imu"）；
//              名字含 "Odometry" 的按 nav_msgs/Odometry 解析，其余按 Imu。
//   expected   期望收到的总有效帧数（默认 100）
//   timeout_s  等待超时（默认 10s）
//
// 退出码:
//   0 = 收到 >= expected 帧且全部校验通过
//   1 = 超时 / 非法帧 / frame_id 与 topic 不匹配 / 序号或时间戳异常

#include <datatools_cpp/json_lite.hpp>
#include <datatools_cpp/proto_utils.hpp>

#include <boost/asio.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/websocket.hpp>

#include "nav_msgs/msg/Odometry.pb.h"
#include "sensor_msgs/msg/Imu.pb.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace {

namespace beast = boost::beast;
namespace http = beast::http;
namespace websocket = beast::websocket;
namespace net = boost::asio;
using tcp = net::ip::tcp;
using datatools::json_lite::Json;

constexpr uint8_t kOpMessageData = 0x01;

struct TopicStats {
    long long count = 0;
    long long last_seq = -1;
    bool discontinuity = false;
    long long first_ts = 0;
    long long last_ts = 0;
    bool ts_nonzero = false;
    bool ts_monotonic = true;
};

class WsTestClient : public std::enable_shared_from_this<WsTestClient> {
public:
    WsTestClient(std::string host, std::string port, std::string topics_arg,
                 bool raw, int expected, double timeout_s)
        : resolver_(ioc_),
          ws_(ioc_),
          timer_(ioc_),
          host_(std::move(host)),
          port_(std::move(port)),
          raw_(raw),
          expected_(expected),
          timeout_s_(timeout_s) {
        // topics 仅用于打印，实际分派按 advertise 的 topic 名
        size_t start = 0;
        while (start <= topics_arg.size()) {
            const size_t pos = topics_arg.find(',', start);
            const std::string tok = topics_arg.substr(
                start, pos == std::string::npos ? std::string::npos : pos - start);
            if (!tok.empty()) topics_.push_back(tok);
            if (pos == std::string::npos) break;
            start = pos + 1;
        }
    }

    int run() {
        std::printf("[ws-subscriber] connecting ws://%s:%s (protocol=%s, target=%d)\n",
                    host_.c_str(), port_.c_str(), raw_ ? "raw" : "foxglove",
                    target());
        if (!topics_.empty()) {
            std::printf("[ws-subscriber] topics:");
            for (const auto& t : topics_) std::printf(" %s", t.c_str());
            std::printf("\n");
        }
        std::fflush(stdout);

        resolver_.async_resolve(
            host_, port_,
            beast::bind_front_handler(&WsTestClient::on_resolve,
                                      shared_from_this()));
        timer_.expires_after(
            std::chrono::milliseconds(static_cast<long long>(timeout_s_ * 1000)));
        timer_.async_wait([self = shared_from_this()](beast::error_code ec) {
            if (ec == net::error::operation_aborted) return;
            self->timed_out_ = !self->done_;
            self->ioc_.stop();
        });
        ioc_.run();

        return report();
    }

private:
    int target() const { return expected_; }

    int report() {
        std::printf("[ws-subscriber] RESULT received=%d/%d invalid=%d wrong_topic=%d "
                    "unknown_channel=%d discontinuity=%d ts_nonzero=%d "
                    "ts_monotonic=%d topics=%zu protocol=%s\n",
                    total_valid_, target(), total_invalid_, total_wrong_,
                    total_unknown_, saw_discontinuity_ ? 1 : 0,
                    ts_nonzero_ ? 1 : 0, ts_monotonic_ ? 1 : 0, stats_.size(),
                    raw_ ? "raw" : "foxglove");
        bool per_topic_ok = true;
        for (const auto& kv : stats_) {
            const TopicStats& st = kv.second;
            std::printf("[ws-subscriber] TOPIC %s n=%lld disc=%d ts_mono=%d\n",
                        kv.first.c_str(), st.count, st.discontinuity ? 1 : 0,
                        st.ts_monotonic ? 1 : 0);
            if (st.discontinuity || !st.ts_monotonic) per_topic_ok = false;
        }
        if (failed_) {
            std::printf("[ws-subscriber] FAIL: connection error\n");
            return 1;
        }
        if (timed_out_) {
            std::printf("[ws-subscriber] FAIL: timed out after %.1fs\n", timeout_s_);
            return 1;
        }
        if (total_invalid_ > 0) {
            std::printf("[ws-subscriber] FAIL: %d malformed frames\n", total_invalid_);
            return 1;
        }
        if (total_wrong_ > 0) {
            std::printf("[ws-subscriber] FAIL: %d frames with unexpected frame_id\n",
                        total_wrong_);
            return 1;
        }
        if (!ts_nonzero_ || !ts_monotonic_) {
            std::printf("[ws-subscriber] FAIL: timestamp not decoded correctly "
                        "(nonzero=%d monotonic=%d)\n",
                        ts_nonzero_ ? 1 : 0, ts_monotonic_ ? 1 : 0);
            return 1;
        }
        if (total_valid_ < target()) {
            std::printf("[ws-subscriber] FAIL: only %d/%d frames received\n",
                        total_valid_, target());
            return 1;
        }
        if (!per_topic_ok) {
            std::printf("[ws-subscriber] FAIL: per-topic validation failed\n");
            return 1;
        }
        std::printf("[ws-subscriber] PASS\n");
        return 0;
    }

    // ---- 连接建立 ----
    void on_resolve(beast::error_code ec, tcp::resolver::results_type results) {
        if (ec) return fail("resolve", ec);
        beast::get_lowest_layer(ws_).async_connect(
            results,
            beast::bind_front_handler(&WsTestClient::on_connect,
                                      shared_from_this()));
    }

    void on_connect(beast::error_code ec,
                    const tcp::resolver::results_type::endpoint_type&) {
        if (ec) return fail("connect", ec);
        ws_.set_option(websocket::stream_base::timeout::suggested(
            beast::role_type::client));
        if (!raw_) {
            ws_.set_option(websocket::stream_base::decorator(
                [](websocket::request_type& req) {
                    req.set(http::field::sec_websocket_protocol,
                            "foxglove.websocket.v1");
                }));
        }
        ws_.async_handshake(host_, "/",
                            beast::bind_front_handler(&WsTestClient::on_handshake,
                                                      shared_from_this()));
    }

    void on_handshake(beast::error_code ec) {
        if (ec) return fail("handshake", ec);
        do_read();
    }

    void fail(const char* what, beast::error_code ec) {
        if (ec == net::error::operation_aborted) return;
        std::printf("[ws-subscriber] FAIL: %s: %s\n", what, ec.message().c_str());
        failed_ = true;
        done_ = true;
        ioc_.stop();
    }

    // ---- 读 ----
    void do_read() {
        ws_.async_read(buffer_, beast::bind_front_handler(&WsTestClient::on_read,
                                                          shared_from_this()));
    }

    void on_read(beast::error_code ec, std::size_t) {
        if (ec) {
            if (ec != websocket::error::closed) {
                std::printf("[ws-subscriber] read: %s\n", ec.message().c_str());
            }
            done_ = true;
            ioc_.stop();
            return;
        }
        const bool is_binary = ws_.got_binary();
        const std::string data = beast::buffers_to_string(buffer_.data());
        buffer_.consume(buffer_.size());
        if (is_binary) {
            handle_binary(data);
        } else {
            handle_text(data);
        }
        if (!done_) {
            do_read();
        }
    }

    // ---- 文本消息：serverInfo / advertise / binary 头 ----
    void handle_text(const std::string& text) {
        Json msg;
        try {
            msg = Json::parse(text);
        } catch (const std::exception&) {
            return;
        }
        const std::string op = msg.at("op").as_string();
        bool new_channel = false;
        if (op == "advertise") {
            // 标准 Foxglove: channels 数组
            const Json& chs = msg.at("channels");
            for (size_t i = 0; i < chs.size(); ++i) {
                const int id = static_cast<int>(chs[i].at("id").as_int64());
                const std::string topic = chs[i].at("topic").as_string();
                if (register_channel(id, topic)) new_channel = true;
            }
            // Python WsBackend raw: id + channel
            if (msg.has("channel")) {
                const int id = std::atoi(msg.at("id").as_string().c_str());
                const std::string topic = msg.at("channel").at("topic").as_string();
                if (register_channel(id, topic)) new_channel = true;
            }
            if (new_channel) send_subscribe();
        } else if (op == "binary") {
            // raw 模式：下一条二进制帧属于该 channel
            pending_channel_ = std::atoi(msg.at("channel").as_string().c_str());
        }
    }

    bool register_channel(int id, const std::string& topic) {
        if (id <= 0 || topic.empty()) return false;
        auto it = channel_topic_.find(id);
        if (it != channel_topic_.end()) return false;
        channel_topic_[id] = topic;
        std::printf("[ws-subscriber]   advertise channel %d -> %s\n", id,
                    topic.c_str());
        std::fflush(stdout);
        return true;
    }

    void send_subscribe() {
        Json req = Json::make_object();
        req.set("op", "subscribe");
        if (raw_) {
            Json chs = Json::make_array();
            for (const auto& kv : channel_topic_) {
                chs.push(std::to_string(kv.first));
            }
            req.set("channels", std::move(chs));
        } else {
            Json subs = Json::make_array();
            int sub_id = 1;
            for (const auto& kv : channel_topic_) {
                Json s = Json::make_object();
                s.set("id", sub_id++);
                s.set("channelId", kv.first);
                subs.push(std::move(s));
            }
            req.set("subscriptions", std::move(subs));
        }
        write_queue_.push_back(
            std::make_shared<const std::string>(req.dump()));
        if (!writing_) do_write();
    }

    void do_write() {
        if (write_queue_.empty()) {
            writing_ = false;
            return;
        }
        writing_ = true;
        current_ = write_queue_.front();
        write_queue_.pop_front();
        ws_.text(true);
        ws_.async_write(net::buffer(*current_),
                        beast::bind_front_handler(&WsTestClient::on_write,
                                                  shared_from_this()));
    }

    void on_write(beast::error_code ec, std::size_t) {
        if (ec) return fail("subscribe write", ec);
        do_write();
    }

    // ---- 二进制消息 ----
    void handle_binary(const std::string& data) {
        int channel = -1;
        int64_t ts = 0;
        std::string payload;
        if (raw_) {
            // [8B 大端 ts][payload]
            if (data.size() < 8) {
                ++total_invalid_;
                return;
            }
            uint64_t be = 0;
            for (int i = 0; i < 8; ++i) {
                be = (be << 8) | static_cast<uint8_t>(data[i]);
            }
            ts = static_cast<int64_t>(be);
            payload = data.substr(8);
            channel = pending_channel_;
        } else {
            // [0x01][u32 LE channel][u64 LE ts][payload]
            if (data.size() < 13 || static_cast<uint8_t>(data[0]) != kOpMessageData) {
                ++total_invalid_;
                return;
            }
            uint32_t ch = 0;
            for (int i = 0; i < 4; ++i) {
                ch |= static_cast<uint32_t>(static_cast<uint8_t>(data[1 + i]))
                      << (8 * i);
            }
            uint64_t t = 0;
            for (int i = 0; i < 8; ++i) {
                t |= static_cast<uint64_t>(static_cast<uint8_t>(data[5 + i]))
                     << (8 * i);
            }
            channel = static_cast<int>(ch);
            ts = static_cast<int64_t>(t);
            payload = data.substr(13);
        }

        const auto it = channel_topic_.find(channel);
        if (it == channel_topic_.end()) {
            ++total_unknown_;
            return;
        }
        validate(it->second, ts, payload);
    }

    void validate(const std::string& topic, int64_t ts,
                  const std::string& payload) {
        const auto* bytes = reinterpret_cast<const uint8_t*>(payload.data());
        const bool expect_odom = topic.find("Odometry") != std::string::npos;
        long long seq = -1;
        bool parsed = false;
        bool frame_ok = true;
        if (expect_odom) {
            nav_msgs::msg::pb::Odometry msg;
            if (datatools::parse_proto(bytes, payload.size(), msg)) {
                parsed = true;
                seq = static_cast<long long>(
                    std::llround(msg.pose().pose().position().x()));
                frame_ok = msg.child_frame_id() == "base_link";
            }
        } else {
            sensor_msgs::msg::pb::Imu msg;
            if (datatools::parse_proto(bytes, payload.size(), msg)) {
                parsed = true;
                seq = static_cast<long long>(msg.angular_velocity().x());
                frame_ok = msg.header().frame_id() == "imu";
            }
        }
        if (!parsed) {
            ++total_invalid_;
            return;
        }
        if (!frame_ok) {
            ++total_wrong_;
            return;
        }

        TopicStats& st = stats_[topic];
        if (st.last_seq >= 0 && seq != st.last_seq + 1) {
            st.discontinuity = true;
            saw_discontinuity_ = true;
        }
        st.last_seq = seq;
        if (ts != 0) {
            ts_nonzero_ = true;
            st.ts_nonzero = true;
            if (st.first_ts == 0) st.first_ts = ts;
            if (st.last_ts != 0 && ts <= st.last_ts) {
                st.ts_monotonic = false;
                ts_monotonic_ = false;
            }
            st.last_ts = ts;
        }
        ++st.count;
        const int n = ++total_valid_;
        if (n % 20 == 0 || n >= target()) {
            std::printf("[ws-subscriber] #%d topic='%s' seq=%lld ts=%lld\n", n,
                        topic.c_str(), seq, static_cast<long long>(ts));
            std::fflush(stdout);
        }
        if (total_valid_ >= target()) {
            finish();
        }
    }

    void finish() {
        if (done_) return;
        done_ = true;
        // 优雅关闭；timer 仍作为兜底，close 完成即停止事件循环
        ws_.async_close(websocket::close_code::normal,
                        [self = shared_from_this()](beast::error_code) {
                            self->ioc_.stop();
                        });
    }

    net::io_context ioc_;
    tcp::resolver resolver_;
    websocket::stream<beast::tcp_stream> ws_;
    net::steady_timer timer_;
    beast::flat_buffer buffer_;

    std::string host_;
    std::string port_;
    std::vector<std::string> topics_;
    bool raw_ = false;
    int expected_ = 100;
    double timeout_s_ = 10.0;

    std::map<int, std::string> channel_topic_;
    int pending_channel_ = -1;

    std::deque<std::shared_ptr<const std::string>> write_queue_;
    std::shared_ptr<const std::string> current_;
    bool writing_ = false;

    std::map<std::string, TopicStats> stats_;
    int total_valid_ = 0;
    int total_invalid_ = 0;
    int total_wrong_ = 0;
    int total_unknown_ = 0;
    bool saw_discontinuity_ = false;
    bool ts_nonzero_ = false;
    bool ts_monotonic_ = true;

    bool done_ = false;
    bool timed_out_ = false;
    bool failed_ = false;
};

}  // namespace

int main(int argc, char* argv[]) {
    std::string url = "ws://127.0.0.1:8765";
    std::string topics = "/sensor_msgs/Imu";
    int expected = 100;
    double timeout_s = 10.0;
    std::string protocol = "foxglove";

    std::vector<std::string> positional;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--protocol" && i + 1 < argc) {
            protocol = argv[++i];
        } else {
            positional.push_back(arg);
        }
    }
    if (positional.size() > 0) url = positional[0];
    if (positional.size() > 1) topics = positional[1];
    if (positional.size() > 2) expected = std::atoi(positional[2].c_str());
    if (positional.size() > 3) timeout_s = std::atof(positional[3].c_str());

    std::string host_port = url;
    const std::string prefix = "ws://";
    if (host_port.rfind(prefix, 0) == 0) {
        host_port = host_port.substr(prefix.size());
    }
    const size_t slash = host_port.find('/');
    if (slash != std::string::npos) {
        host_port = host_port.substr(0, slash);
    }
    std::string host = "127.0.0.1";
    std::string port = "8765";
    const size_t colon = host_port.rfind(':');
    if (colon != std::string::npos) {
        host = host_port.substr(0, colon);
        port = host_port.substr(colon + 1);
    } else if (!host_port.empty()) {
        host = host_port;
    }

    auto client = std::make_shared<WsTestClient>(host, port, topics,
                                                 protocol == "raw", expected,
                                                 timeout_s);
    return client->run();
}
