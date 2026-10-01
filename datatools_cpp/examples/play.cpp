// datatools_cpp — 通用转换 play 主循环（对齐 Python datatools/context.py 的 run()）。
//
// 数据源 → RawMessage → ConverterRegistry::convert（fast path 优先 + 通用兜底）
// → pack_proto([8B BE ts][1B ver][payload]) → ZMQ MessagePublisher。
// 整条链路零手写类型代码：任何有 gencode + .msg 定义的数据类型都能自动转换发布。
//
// 用法:
//   datatools_cpp_play <file.mcap | file.db3> [options]
// 选项:
//   --endpoint <addr>  ZMQ PUB 绑定地址（默认 tcp://*:5556）
//   --topic <name>     只回放指定 topic（可重复）
//   --limit N          最多发布 N 条后退出（0 = 不限）
//   --speed X          回放倍速（0 = 尽快跑，默认 0；>0 按数据 log_time 时间轴）
//   --hwm N            ZMQ high-water mark（默认 10000）
//
// ⚠️ 链接契约：本 binary 按字符串名查任意 proto 类型，
//    xmake 里必须走 datatools_add_target(..., whole_archive_protos=true)。

#include <datatools_cpp/message_publisher.hpp>
#include <datatools_cpp/source/mcap_reader.hpp>
#include <datatools_cpp/source/rosbag2_reader.hpp>
#include <datatools_cpp/transform/generic.hpp>
#include <datatools_logging.hpp>

#include <chrono>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace datatools;

namespace {

struct Options {
    std::string file;
    std::string endpoint = "tcp://*:5556";
    std::vector<std::string> topics;
    long long limit = 0;   // 0 = 不限
    double speed = 0.0;    // 0 = 尽快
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
                 "用法: %s <file.mcap | file.db3> [--endpoint tcp://*:5556] "
                 "[--topic T]... [--limit N] [--speed X] [--hwm N]\n",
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
        if (a == "--endpoint") o.endpoint = need("--endpoint");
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
    for (const auto& t : (use_mcap ? mcap.discover() : db3.discover())) {
        std::printf("  topic %-40s [%s] x%lld\n", t.name.c_str(),
                    t.schema_name.c_str(), t.message_count);
        total_est += t.message_count > 0 ? t.message_count : 0;
    }
    if (!opt.topics.empty()) {
        std::printf("  过滤: %zu 个 topic\n", opt.topics.size());
    }
    (void)total_est;

    // ── 2. 转换注册表（fast path 优先 + 通用兜底，§3.4）──
    transform::ConverterRegistry registry;
    registry.register_builtin_fast_paths();

    // ── 3. 发布端 ──
    MessagePublisher pub(opt.endpoint, opt.hwm);
    std::printf("=== 发布端: %s (hwm=%d)\n", opt.endpoint.c_str(), opt.hwm);
    std::fflush(stdout);

    source::MessageFilter filter;
    filter.topics = opt.topics;

    RunStats stats;
    stats.t0 = std::chrono::steady_clock::now();
    int64_t first_log_ns = std::numeric_limits<int64_t>::min();
    long long published_this_run = 0;

    auto handler = [&](const source::RawMessage& raw) -> bool {
        ++stats.read;

        // 时间轴回放（speed>0 时按数据 log_time 节流）
        if (opt.speed > 0.0 && raw.log_time_ns > 0) {
            if (first_log_ns == std::numeric_limits<int64_t>::min()) {
                first_log_ns = raw.log_time_ns;
            } else if (opt.speed > 0) {
                double data_s =
                    static_cast<double>(raw.log_time_ns - first_log_ns) / 1e9;
                double wall_s = stats.duration_s();
                double target = data_s / opt.speed;
                if (target > wall_s) {
                    std::this_thread::sleep_for(
                        std::chrono::duration<double>(target - wall_s));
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

        // ── 发布：publish() 内部负责 R3 帧头 [8B BE ts][1B ver][payload]，
        //    这里只给纯 proto bytes + 时间戳（勿传 pack_proto 产物 → 双层头）──
        std::string serialized = msg->SerializeAsString();
        pub.publish(std::string(raw.topic),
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
    std::fflush(stdout);
    LOGF(I, "play 结束: %s", stats.summary().c_str());
    return 0;
}
