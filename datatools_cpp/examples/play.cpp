// datatools_cpp — 通用转换 play 主循环（对齐 Python datatools/context.py 的 run()）。
//
// 数据源 → RawMessage → ConverterRegistry::convert（fast path 优先 + 通用兜底）
// → 纯 proto bytes + ts → MessagePublisher / EcalPublisher（发裸 proto 载荷，无帧头）。
// 整条链路零手写类型代码：任何有 gencode + .msg 定义的数据类型都能自动转换发布。
//
// 用法:
//   datatools_cpp_play <file.mcap | file.db3> [options]
// 选项:
//   --backend <b>      发布后端 zmq / ecal / auto（默认 auto：ZMQ 优先）
//   --endpoint <addr>  ZMQ PUB 绑定地址（默认 tcp://*:5556；仅 zmq 后端）
//   --topic <name>     只回放指定 topic（可重复）
//   --limit N          最多发布 N 条后退出（0 = 不限）
//   --speed X          回放倍速（默认 1.0 = 按录制频率实时回放；
//                      0 = 尽快跑不限速；>1 快进；<1 慢放）
//   --hwm N            ZMQ high-water mark（默认 10000）
//
// 实时回放（speed=1.0）语义：所有 topic 共享同一条录制时间轴（首条消息
// log_time 为基准），逐条 sleep_until(基准墙钟 + (log_time-base)/speed)。
// 录制时 10Hz 雷达 / 200Hz IMU 交替写入 → 回放时 1 秒内均匀发出 10 帧雷达
// + 200 条 IMU，各 topic 频率与录制频率一致。绝对时间对齐，单条误差不累计。
// 前提：消息流按 log_time 全局有序（mcap 录制器保证；db3 有 ORDER BY timestamp）。
//
// ⚠️ 链接契约：本 binary 按字符串名查任意 proto 类型，
//    xmake 里必须走 datatools_add_target(..., whole_archive_protos=true)。

#ifdef DATATOOLS_CPP_HAS_ZMQ
#include <datatools_cpp/message_publisher.hpp>
#endif
#ifdef DATATOOLS_CPP_HAS_ECAL
#include <datatools_cpp/ecal_publisher.hpp>
#include <datatools_cpp/proto_schema.hpp>
#endif
#include <datatools_cpp/source/mcap_reader.hpp>
#include <datatools_cpp/source/rosbag2_reader.hpp>
#include <datatools_cpp/transform/generic.hpp>
#include <datatools_logging.hpp>

#if defined(DATATOOLS_CPP_PLATFORM_WINDOWS)
#include <windows.h>
#endif

#include <chrono>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace datatools;

namespace {

struct Options {
    std::string file;
    std::string backend = "auto";  // zmq / ecal / auto
    std::string endpoint = "tcp://*:5556";
    std::vector<std::string> topics;
    long long limit = 0;   // 0 = 不限
    double speed = 1.0;    // 1.0 = 实时（录制频率）；0 = 尽快
    int hwm = 10000;
};

// Python RunStats 的对齐物。
struct RunStats {
    long long read = 0;
    long long converted = 0;
    long long published = 0;
    long long skipped = 0;
    std::chrono::steady_clock::time_point t0{};
    double duration_s() const {
        return std::chrono::duration<double>(
                   std::chrono::steady_clock::now() - t0)
            .count();
    }
    double throughput() const {
        double d = duration_s();
        return d > 0 ? static_cast<double>(published) / d : 0.0;
    }
    std::string summary() const {
        char buf[256];
        std::snprintf(buf, sizeof(buf),
                      "read=%lld converted=%lld published=%lld skipped=%lld "
                      "elapsed=%.2fs throughput=%.1f msg/s",
                      read, converted, published, skipped, duration_s(),
                      throughput());
        return buf;
    }
};

void usage(const char* argv0) {
    std::fprintf(stderr,
                 "用法: %s <file.mcap | file.db3> [--backend zmq|ecal|auto] "
                 "[--endpoint tcp://*:5556] [--topic T]... [--limit N] "
                 "[--speed X] [--hwm N]\n",
                 argv0);
}

Options parse_args(int argc, char* argv[]) {
    Options o;
    if (argc < 2) {
        usage(argv[0]);
        std::exit(2);
    }
    o.file = argv[1];
    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        auto need = [&](const char* name) -> std::string {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "缺少 %s 的参数\n", name);
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "--backend") o.backend = need("--backend");
        else if (a == "--endpoint") o.endpoint = need("--endpoint");
        else if (a == "--topic") o.topics.push_back(need("--topic"));
        else if (a == "--limit") o.limit = std::atoll(need("--limit").c_str());
        else if (a == "--speed") o.speed = std::atof(need("--speed").c_str());
        else if (a == "--hwm") o.hwm = std::atoi(need("--hwm").c_str());
        else {
            std::fprintf(stderr, "未知参数: %s\n", a.c_str());
            usage(argv[0]);
            std::exit(2);
        }
    }
    return o;
}

}  // namespace

int main(int argc, char* argv[]) {
    Options opt = parse_args(argc, argv);

    // ── 1. 数据源自动探测（mcap / rosbag2 db3）──
    source::McapReader mcap(opt.file);
    source::Ros2BagReader db3(opt.file);
    bool use_mcap = source::is_mcap(opt.file);
    bool use_db3 = !use_mcap && source::is_rosbag2_sqlite(opt.file);
    if (!use_mcap && !use_db3) {
        LOGF(E, "无法识别的数据文件: %s（支持 .mcap / rosbag2 .db3）",
             opt.file.c_str());
        return 1;
    }

    if (use_mcap) {
        mcap.open();
    } else {
        db3.open();
    }

    std::printf("=== 数据源: %s (%s)\n", opt.file.c_str(),
                use_mcap ? "mcap" : "rosbag2 db3");
    long long total_est = 0;
    std::vector<std::string> all_topics;  // eCAL advertise 用
    for (const auto& t : (use_mcap ? mcap.discover() : db3.discover())) {
        std::printf("  topic %-40s [%s] x%lld\n", t.name.c_str(),
                    t.schema_name.c_str(), t.message_count);
        total_est += t.message_count > 0 ? t.message_count : 0;
        all_topics.push_back(t.name);
    }
    if (!opt.topics.empty()) {
        std::printf("  过滤: %zu 个 topic\n", opt.topics.size());
    }
    (void)total_est;

    // ── 2. 转换注册表（fast path 优先 + 通用兜底，§3.4）──
    transform::ConverterRegistry registry;
    registry.register_builtin_fast_paths();

    // ── 3. 发布端：zmq / ecal 双后端（按构建期宏可用性裁剪），统一签名
    //    (topic, 纯_proto_bytes, size, ts) —— 两个 publisher 都裸发，无帧头 ──
    using SendFn = std::function<void(const std::string&, const uint8_t*,
                                      size_t, int64_t)>;
    SendFn send;
    std::string backend = opt.backend;
#if !defined(DATATOOLS_CPP_HAS_ZMQ) && !defined(DATATOOLS_CPP_HAS_ECAL)
#error "play 需要至少一个发布后端（--zmq=y 或 --ecal=y）"
#endif
#if defined(DATATOOLS_CPP_HAS_ZMQ) && defined(DATATOOLS_CPP_HAS_ECAL)
    if (backend == "auto") backend = "zmq";
#endif
#if !defined(DATATOOLS_CPP_HAS_ZMQ)
    if (backend == "auto" || backend == "zmq") backend = "ecal";
#endif
#if !defined(DATATOOLS_CPP_HAS_ECAL)
    if (backend == "auto" || backend == "ecal") backend = "zmq";
#endif

#ifdef DATATOOLS_CPP_HAS_ZMQ
    std::unique_ptr<MessagePublisher> zmq_pub;
    if (backend == "zmq") {
        zmq_pub = std::make_unique<MessagePublisher>(opt.endpoint, opt.hwm);
        send = [&zmq_pub](const std::string& t, const uint8_t* d, size_t n,
                          int64_t ts) {
            zmq_pub->publish(t, d, n, ts);
        };
    }
#endif
#ifdef DATATOOLS_CPP_HAS_ECAL
    std::unique_ptr<EcalPublisher> ecal_pub;
    std::map<std::string, std::string> advertised_schemas;
    if (backend == "ecal") {
        ecal_pub = std::make_unique<EcalPublisher>("datatools_cpp_play");
        send = [&ecal_pub](const std::string& t, const uint8_t* d, size_t n,
                           int64_t ts) {
            ecal_pub->publish(t, d, n, ts);
        };
        // eCAL 本地发现走 UDP 多播且无重试确认：发布端必须等订阅端注册完成，
        // 否则注册前发出的帧全部静默丢失（producer_example 的既有结论）。
        // 这里提前 advertise 全部待发 topic，并轮询等待至少一个订阅端连上。
        const std::vector<std::string>& to_advertise =
            opt.topics.empty() ? all_topics : opt.topics;
        std::printf("=== eCAL advertise %zu topic(s)\n", to_advertise.size());
        std::fflush(stdout);
        for (const auto& t : to_advertise) {
            ecal_pub->advertise(t);
        }
        const auto connect_deadline =
            std::chrono::steady_clock::now() + std::chrono::seconds(10);
        bool any_connected = false;
        while (std::chrono::steady_clock::now() < connect_deadline) {
            bool connected = false;
            for (const auto& t : to_advertise) {
                if (ecal_pub->subscriber_count(t) > 0) { connected = true; break; }
            }
            if (connected) { any_connected = true; break; }
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
        if (any_connected) {
            std::printf("=== eCAL 订阅端已连接\n");
        } else {
            LOGF(W, "10s 内未见订阅端连接，按原样继续发送（帧可能丢失）");
        }
        std::fflush(stdout);
    }
#endif
    if (!send) {
        LOGF(E, "未知后端: %s（可选 zmq / ecal）", opt.backend.c_str());
        return 1;
    }
    std::printf("=== 发布端: %s%s%s\n", backend.c_str(),
                backend == "zmq" ? " " : "",
                backend == "zmq" ? opt.endpoint.c_str() : "");
    std::fflush(stdout);

    source::MessageFilter filter;
    filter.topics = opt.topics;

    RunStats stats;
    stats.t0 = std::chrono::steady_clock::now();
    int64_t base_log_ns = 0;          // 首条消息 log_time = 时间轴基准
    long long published_this_run = 0;
    long long ts_regressions = 0;     // log_time 回退计数（乱序保护）

#if defined(DATATOOLS_CPP_PLATFORM_WINDOWS)
    // Windows 默认定时器粒度 ~15.6ms，200Hz（5ms 间隔）回放会成簇抖动；
    // timeBeginPeriod(1) 提到 ~1-2ms。RAII 保证进程退出前恢复。
    struct TimePeriodGuard {
        TimePeriodGuard() {
            HMODULE winmm = LoadLibraryA("winmm.dll");
            if (winmm) {
                auto fn = reinterpret_cast<HRESULT(WINAPI*)(UINT)>(
                    reinterpret_cast<void*>(
                        GetProcAddress(winmm, "timeBeginPeriod")));
                if (fn) fn(1);
                // 不 FreeLibrary：精度需保持到进程结束
            }
        }
    };
    TimePeriodGuard tp_guard;
#endif

    auto handler = [&](const source::RawMessage& raw) -> bool {
        ++stats.read;

        // ── 时间轴回放：所有 topic 共享同一条录制时间轴 ──
        // target_wall = t0 + (log_time - base_log_ns) / 1e9 / speed。
        // 绝对时间对齐（sleep_until），单条误差不累计；speed=0 跳过节流。
        if (opt.speed > 0.0 && raw.log_time_ns > 0) {
            if (base_log_ns == 0) {
                base_log_ns = raw.log_time_ns;
            } else if (raw.log_time_ns < base_log_ns) {
                // 时间戳早于基准（首条前乱序写入的小概率脏数据）→ 立即补发
                ++ts_regressions;
            } else {
                auto target = stats.t0 +
                    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                        std::chrono::duration<double>(
                            static_cast<double>(raw.log_time_ns - base_log_ns) /
                            1e9 / opt.speed));
                if (target > std::chrono::steady_clock::now()) {
                    std::this_thread::sleep_until(target);
                }
            }
        }

        // ── 转换（命中不等于成功；全失败 registry 内部去重 WARN）──
        std::unique_ptr<google::protobuf::Message> msg;
        if (!registry.convert(raw, msg) || !msg) {
            ++stats.skipped;
            return true;
        }
        ++stats.converted;

#ifdef DATATOOLS_CPP_HAS_ECAL
        // 上面的提前 advertise 用的是占位类型（当时还没有 payload 可解）。
        // 首个成功转换的消息带着完整 descriptor，这里补发真实类型；EcalPublisher
        // 发现 schema 变化会重建 CPublisher，早于它的订阅端靠周期注册自动跟上。
        if (backend == "ecal" && ecal_pub) {
            const std::string topic(raw.topic);
            if (advertised_schemas.find(topic) == advertised_schemas.end()) {
                const std::string schema = schema_base64(msg->GetDescriptor());
                ecal_pub->advertise(topic, schema);
                advertised_schemas[topic] = schema;
            }
        }
#endif

        // ── 发布：publish() 把入参直接当线上载荷发（载荷级格式，无帧头），
        //    时间戳靠 msg 自己的 header.stamp；勿传 pack_proto 产物 —— 它仍带
        //    9B 帧头，会被当成 payload 内容发出去 ──
        std::string serialized = msg->SerializeAsString();
        send(std::string(raw.topic),
             reinterpret_cast<const uint8_t*>(serialized.data()),
             serialized.size(), raw.timestamp_ns);
        ++stats.published;
        ++published_this_run;

        if (opt.limit > 0 && published_this_run >= opt.limit) {
            return false;  // 提前停止迭代
        }
        return true;
    };

    size_t n = use_mcap ? mcap.for_each_message(filter, handler)
                        : db3.for_each_message(filter, handler);
    (void)n;

    if (use_mcap) {
        mcap.close();
    } else {
        db3.close();
    }

    std::printf("=== 完成: %s\n", stats.summary().c_str());
    if (ts_regressions > 0) {
        LOGF(W, "%lld 条消息 log_time 早于时间轴基准（乱序），已立即补发；"
                "1 秒窗口内的均匀性对这些条目不保证",
             ts_regressions);
    }
    std::fflush(stdout);
    LOGF(I, "play 结束: %s", stats.summary().c_str());
    return 0;
}
