// datatools_cpp — 数据源层自检（ROS1 bag / MCAP 容器 + ROS1 解码 + 转换）。
//
// 用法::
//
//   datatools_cpp_source_test                       # 内置合成 bag 自检（无需外部数据）
//   datatools_cpp_source_test bag  <file.bag>  [--expect-lidar N] [--expect-imu M]
//   datatools_cpp_source_test mcap <file.mcap> [--expect-lidar N] [--expect-imu M]
//                                                   [--expect-points P]
//
// 其中 `--expect-points P` 断言「首个 LiDAR 帧解析出的点数」（例如
// 231224-B3 数据为 19968），用来验证 ROS1 紧凑布局逐字段解析正确；
// `--expect-lidar/--expect-imu` 断言各 topic 消息数（容器计数）。
//
// 退出码: 0 全部通过；1 有失败。
//
// 内置用例覆盖：
//   * bag 容器：CONNECTION / CHUNK(none + lz4) / CHUNK_INFO / MSG_DATA
//   * 计数来自 CHUNK_INFO 的 (conn_id, msg_count) 对（不是条目数）
//   * 时间字段为 secs+nsecs 组合（不是 uint64 纳秒）
//   * message_encoding == "ros1" 且 schema_definition 随消息带出
//   * topic / 时间窗（闭区间）/ max_messages 过滤，文件顺序
//   * ROS1 CustomMsg 解码 → PointCloud2 proto（点数、步长、首点坐标）
//   * ROS1 Imu 解码 → Imu proto（|a| ≈ 1 g 量级）

#include <datatools_cpp/source/mcap_reader.hpp>
#include <datatools_cpp/source/rosbag1_reader.hpp>
#include <datatools_cpp/transform/convert.hpp>
#include <datatools_cpp/transform/ros1_decode.hpp>

#include <lz4frame.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using datatools::source::MessageFilter;
using datatools::source::RawMessage;

int g_failures = 0;

void check(const std::string& name, bool ok, const std::string& detail = "") {
    if (ok) {
        std::printf("    OK   %s\n", name.c_str());
        return;
    }
    if (detail.empty()) {
        std::printf("    FAIL %s\n", name.c_str());
    } else {
        std::printf("    FAIL %s  (%s)\n", name.c_str(), detail.c_str());
    }
    ++g_failures;
}

// ═══════════════════════════════════════════════════════════
// 合成 ROS1 bag（与 Python 测试同一套布局）
// ═══════════════════════════════════════════════════════════
using Bytes = std::vector<uint8_t>;

void put_u32(Bytes& out, uint32_t v) {
    for (int i = 0; i < 4; ++i) {
        out.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFF));
    }
}
void put_u64(Bytes& out, uint64_t v) {
    for (int i = 0; i < 8; ++i) {
        out.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFF));
    }
}
/// ROS1 bag 的时间字段：uint32 secs + uint32 nsecs。
void put_time(Bytes& out, uint32_t secs, uint32_t nsecs) {
    put_u32(out, secs);
    put_u32(out, nsecs);
}

using Fields = std::vector<std::pair<std::string, std::string>>;

Bytes encode_fields(const Fields& fields) {
    Bytes out;
    for (const auto& kv : fields) {
        const std::string text = kv.first + "=" + kv.second;
        put_u32(out, static_cast<uint32_t>(text.size()));
        out.insert(out.end(), text.begin(), text.end());
    }
    return out;
}

Bytes record(uint8_t op, const Fields& header, const Bytes& data = {}) {
    // rosbag v2.0 的每条记录 header 都带 "op" 字段（单字节 opcode）。
    // 实包格式如此；省略会让读取端无法识别记录类型。
    Fields with_op = {{"op", std::string(1, static_cast<char>(op))}};
    with_op.insert(with_op.end(), header.begin(), header.end());
    Bytes fields = encode_fields(with_op);
    Bytes out;
    put_u32(out, static_cast<uint32_t>(fields.size()));
    out.insert(out.end(), fields.begin(), fields.end());
    put_u32(out, static_cast<uint32_t>(data.size()));
    out.insert(out.end(), data.begin(), data.end());
    return out;
}

Bytes connection_record(uint32_t conn_id, const std::string& topic,
                        const std::string& msgtype, const std::string& definition) {
    Bytes conn_bytes;
    put_u32(conn_bytes, conn_id);
    const std::string conn_str(conn_bytes.begin(), conn_bytes.end());

    const Bytes data = encode_fields({
        {"topic", topic},
        {"type", msgtype},
        {"md5sum", "0123456789abcdef0123456789abcdef"},
        {"message_definition", definition},
        {"callerid", "/test_writer"},
        {"latching", "0"},
    });
    return record(0x07, {{"conn", conn_str}, {"topic", topic}}, data);
}

Bytes msg_record(uint32_t conn_id, uint32_t secs, uint32_t nsecs, const Bytes& payload) {
    Bytes conn_bytes;
    put_u32(conn_bytes, conn_id);
    const std::string conn_str(conn_bytes.begin(), conn_bytes.end());
    Bytes time_bytes;
    put_time(time_bytes, secs, nsecs);
    const std::string time_str(time_bytes.begin(), time_bytes.end());
    return record(0x02, {{"conn", conn_str}, {"time", time_str}}, payload);
}

Bytes lz4_compress(const Bytes& src) {
    const size_t bound = LZ4F_compressFrameBound(src.size(), nullptr);
    Bytes out(bound);
    const size_t written = LZ4F_compressFrame(out.data(), out.size(), src.data(),
                                              src.size(), nullptr);
    if (LZ4F_isError(written)) {
        throw std::runtime_error(std::string("LZ4F_compressFrame: ") +
                                 LZ4F_getErrorName(written));
    }
    out.resize(written);
    return out;
}

Bytes chunk_record(const Bytes& records, const std::string& compression) {
    const Bytes payload = (compression == "lz4") ? lz4_compress(records) : records;
    Bytes size_bytes;
    put_u32(size_bytes, static_cast<uint32_t>(records.size()));
    const std::string size_str(size_bytes.begin(), size_bytes.end());
    return record(0x05, {{"compression", compression}, {"size", size_str}}, payload);
}

Bytes chunk_info_record(uint32_t /*chunk_pos*/, uint32_t secs, uint32_t nsecs,
                        const std::vector<std::pair<uint32_t, uint32_t>>& entries) {
    Bytes data;
    for (const auto& e : entries) {
        put_u32(data, e.first);
        put_u32(data, e.second);
    }
    Bytes ver, pos, start, end, count;
    put_u32(ver, 1);
    put_u64(pos, 0);
    put_time(start, secs, nsecs);
    put_time(end, secs, nsecs);
    put_u32(count, static_cast<uint32_t>(entries.size()));
    const auto s = [](const Bytes& b) { return std::string(b.begin(), b.end()); };
    return record(0x06,
                  {{"ver", s(ver)}, {"chunk_pos", s(pos)}, {"start_time", s(start)},
                   {"end_time", s(end)}, {"count", s(count)}},
                  data);
}

Bytes bag_header_record(uint32_t conn_count, uint32_t chunk_count) {
    Bytes pos, conns, chunks;
    put_u64(pos, 0);
    put_u32(conns, conn_count);
    put_u32(chunks, chunk_count);
    const auto s = [](const Bytes& b) { return std::string(b.begin(), b.end()); };
    return record(0x03,
                  {{"index_pos", s(pos)}, {"conn_count", s(conns)},
                   {"chunk_count", s(chunks)}},
                  Bytes(4096, ' '));
}

const char* kSimpleDef = "uint32 a\nfloat32[2] b\nstring s\n";
constexpr const char* kSimpleType = "my_pkg/Simple";

const char* kLivoxDef =
    "std_msgs/Header header\nuint64 timebase\nuint32 point_num\nuint8  lidar_id\n"
    "uint8[3]  rsvd\nCustomPoint[] points\n"
    "================================================================================\n"
    "MSG: std_msgs/Header\nuint32 seq\ntime stamp\nstring frame_id\n"
    "================================================================================\n"
    "MSG: livox_ros_driver2/CustomPoint\nuint32 offset_time\nfloat32 x\nfloat32 y\n"
    "float32 z\nuint8 reflectivity\nuint8 tag\nuint8 line\n";
constexpr const char* kLivoxType = "livox_ros_driver2/CustomMsg";

Bytes simple_payload(uint32_t value) {
    Bytes out;
    put_u32(out, value);
    const float f[2] = {1.5f, 2.5f};
    for (float v : f) {
        uint32_t bits;
        std::memcpy(&bits, &v, 4);
        put_u32(out, bits);
    }
    const std::string s = "x";
    put_u32(out, static_cast<uint32_t>(s.size()));
    out.insert(out.end(), s.begin(), s.end());
    return out;
}

/// 3 点 CustomMsg（ROS1 紧凑，19 字节/点）。
Bytes livox_payload(uint32_t n_points) {
    const uint32_t secs = 1700000000, nsecs = 500000;
    Bytes out;
    put_u32(out, 7);  // seq
    put_u32(out, secs);
    put_u32(out, nsecs);
    const std::string frame = "livox_frame";
    put_u32(out, static_cast<uint32_t>(frame.size()));
    out.insert(out.end(), frame.begin(), frame.end());
    put_u64(out, static_cast<uint64_t>(secs) * 1000000000ULL + nsecs);  // timebase
    put_u32(out, n_points);                                             // point_num
    out.push_back(0x01);                                                // lidar_id
    out.insert(out.end(), 3, 0);                                        // rsvd[3]
    put_u32(out, n_points);                                             // points[]
    for (uint32_t i = 0; i < n_points; ++i) {
        put_u32(out, i * 100);  // offset_time
        const float xyz[3] = {1.0f + i, 2.0f + i, 3.0f + i};
        for (float v : xyz) {
            uint32_t bits;
            std::memcpy(&bits, &v, 4);
            put_u32(out, bits);
        }
        out.push_back(static_cast<uint8_t>(10 + i));  // reflectivity
        out.push_back(0);                             // tag
        out.push_back(static_cast<uint8_t>(i));       // line
    }
    return out;
}

constexpr uint32_t kEpochSec = 1700000000;
const std::vector<uint32_t> kSimpleNsec = {0, 1000000, 2000000};
const std::vector<uint32_t> kLivoxNsec = {500000, 1500000, 2500000};

int64_t ns_of(uint32_t nsec) {
    return static_cast<int64_t>(kEpochSec) * 1000000000LL + nsec;
}

std::string temp_path(const char* name) {
    return (std::filesystem::temp_directory_path() / name).string();
}

void write_bag(const std::string& path) {
    Bytes out;
    const std::string magic = "#ROSBAG V2.0\n";
    out.insert(out.end(), magic.begin(), magic.end());
    const Bytes header = bag_header_record(2, 2);
    out.insert(out.end(), header.begin(), header.end());
    for (const auto& c : {connection_record(0, "/simple", kSimpleType, kSimpleDef),
                          connection_record(1, "/livox/lidar", kLivoxType, kLivoxDef)}) {
        out.insert(out.end(), c.begin(), c.end());
    }

    // chunk1 (none): simple0, simple1, lidar0
    Bytes c1;
    for (const auto& rec : {msg_record(0, kEpochSec, kSimpleNsec[0], simple_payload(42)),
                            msg_record(0, kEpochSec, kSimpleNsec[1], simple_payload(43)),
                            msg_record(1, kEpochSec, kLivoxNsec[0], livox_payload(3))}) {
        c1.insert(c1.end(), rec.begin(), rec.end());
    }
    // chunk2 (lz4): lidar1, lidar2, simple2
    Bytes c2;
    for (const auto& rec : {msg_record(1, kEpochSec, kLivoxNsec[1], livox_payload(4)),
                            msg_record(1, kEpochSec, kLivoxNsec[2], livox_payload(5)),
                            msg_record(0, kEpochSec, kSimpleNsec[2], simple_payload(44))}) {
        c2.insert(c2.end(), rec.begin(), rec.end());
    }
    const Bytes chunk1 = chunk_record(c1, "none");
    const Bytes chunk2 = chunk_record(c2, "lz4");
    out.insert(out.end(), chunk1.begin(), chunk1.end());
    out.insert(out.end(), chunk2.begin(), chunk2.end());

    // CHUNK_INFO: 条目数 2，但计数分别是 2/1 与 1/2（总和 3/3）
    for (const auto& rec : {chunk_info_record(0, kEpochSec, kSimpleNsec[0], {{0, 2}, {1, 1}}),
                            chunk_info_record(1, kEpochSec, kLivoxNsec[0], {{1, 2}, {0, 1}})}) {
        out.insert(out.end(), rec.begin(), rec.end());
    }

    std::ofstream f(path, std::ios::binary);
    if (!f) {
        throw std::runtime_error("无法写入临时 bag: " + path);
    }
    f.write(reinterpret_cast<const char*>(out.data()), static_cast<std::streamsize>(out.size()));
}

// ═══════════════════════════════════════════════════════════
// 内置自检
// ═══════════════════════════════════════════════════════════
int run_builtin() {
    const std::string path = temp_path("datatools_cpp_source_builtin.bag");
    write_bag(path);
    std::printf("\n[内置合成 bag] %s\n", path.c_str());

    datatools::source::Ros1BagReader reader(path);
    reader.open();

    // --- discover ---
    const auto topics = reader.discover();
    check("discover: 2 个 topic", topics.size() == 2, std::to_string(topics.size()));
    std::map<std::string, datatools::source::TopicInfo> by_name;
    for (const auto& t : topics) {
        by_name[t.name] = t;
    }
    check("discover: /simple 类型", by_name.count("/simple") &&
                                        by_name["/simple"].schema_name == kSimpleType);
    check("discover: /livox/lidar 类型",
          by_name.count("/livox/lidar") &&
              by_name["/livox/lidar"].schema_name == kLivoxType);
    check("discover: schema_encoding == ros1msg",
          by_name.count("/simple") &&
              by_name["/simple"].schema_encoding == "ros1msg");
    check("discover: 携带定义文本（含依赖段）",
          by_name.count("/livox/lidar") &&
              by_name["/livox/lidar"].schema_definition.find(
                  "MSG: livox_ros_driver2/CustomPoint") != std::string::npos);
    check("discover: 计数 /simple == 3（来自 CHUNK_INFO 对，不是条目数）",
          by_name.count("/simple") && by_name["/simple"].message_count == 3,
          by_name.count("/simple") ? std::to_string(by_name["/simple"].message_count) : "");
    check("discover: 计数 /livox/lidar == 3",
          by_name.count("/livox/lidar") && by_name["/livox/lidar"].message_count == 3);

    // --- iter（文件顺序 + 时间戳 + 编码 + payload）---
    struct Seen {
        std::string topic;
        int64_t ts = 0;
        Bytes data;
        std::string encoding;
        std::string definition;
    };
    std::vector<Seen> seen;
    reader.for_each_message({}, [&](const RawMessage& raw) {
        Seen s;
        s.topic = std::string(raw.topic);
        s.ts = raw.timestamp_ns;
        s.data.assign(raw.data, raw.data + raw.size);
        s.encoding = std::string(raw.message_encoding);
        s.definition = std::string(raw.schema_definition);
        seen.push_back(std::move(s));
        return true;
    });
    check("iter: 共 6 条消息", seen.size() == 6, std::to_string(seen.size()));

    const std::vector<std::string> expected_topics = {
        "/simple", "/simple", "/livox/lidar", "/livox/lidar", "/livox/lidar", "/simple"};
    bool order_ok = seen.size() == expected_topics.size();
    for (size_t i = 0; order_ok && i < seen.size(); ++i) {
        order_ok = seen[i].topic == expected_topics[i];
    }
    check("iter: 文件顺序（跨 chunk）", order_ok);

    check("iter: 首条 payload 字节一致",
          !seen.empty() && seen[0].data == simple_payload(42));
    check("iter: time(secs+nsecs) → 纳秒正确",
          seen.size() >= 3 && seen[0].ts == ns_of(kSimpleNsec[0]) &&
              seen[1].ts == ns_of(kSimpleNsec[1]) && seen[2].ts == ns_of(kLivoxNsec[0]),
          seen.size() >= 3 ? std::to_string(seen[2].ts) : "");
    bool enc_ok = !seen.empty(), def_ok = !seen.empty();
    for (const auto& s : seen) {
        enc_ok = enc_ok && s.encoding == "ros1";
        def_ok = def_ok && !s.definition.empty();
    }
    check("iter: message_encoding == ros1", enc_ok);
    check("iter: 每条携带 schema_definition", def_ok);

    // --- 过滤 ---
    MessageFilter only;
    only.topics = {"/livox/lidar"};
    size_t n_only = 0;
    reader.for_each_message(only, [&](const RawMessage& raw) {
        n_only += (raw.topic == "/livox/lidar") ? 1 : 0;
        return true;
    });
    check("filter: topic 过滤只返回 livox（3 条）", n_only == 3, std::to_string(n_only));

    MessageFilter capped;
    capped.max_messages = 2;
    size_t n_capped = reader.for_each_message(capped, [](const RawMessage&) { return true; });
    check("filter: max_messages = 2", n_capped == 2, std::to_string(n_capped));

    MessageFilter window;
    window.start_time_ns = ns_of(kLivoxNsec[0]);
    window.end_time_ns = ns_of(kSimpleNsec[1]);
    std::vector<int64_t> window_ts;
    reader.for_each_message(window, [&](const RawMessage& raw) {
        window_ts.push_back(raw.timestamp_ns);
        return true;
    });
    check("filter: 时间窗（闭区间，含端点）",
          window_ts.size() == 2 && window_ts[0] == ns_of(kSimpleNsec[1]) &&
              window_ts[1] == ns_of(kLivoxNsec[0]),
          std::to_string(window_ts.size()));

    // --- 解码 + 转换 ---
    int lidar_seen = 0;
    bool decode_ok = true, convert_ok = true, blob_ok = true;
    reader.for_each_message(only, [&](const RawMessage& raw) {
        datatools::transform::Ros1CustomMsg msg;
        if (!datatools::transform::decode_custom_msg(raw.data, raw.size, msg)) {
            decode_ok = false;
            return true;
        }
        sensor_msgs::msg::pb::PointCloud2 pcl;
        const uint32_t expect_points = 3 + static_cast<uint32_t>(lidar_seen);
        if (!datatools::transform::custom_msg_to_pointcloud2(msg, pcl)) {
            convert_ok = false;
            return true;
        }
        convert_ok = convert_ok && pcl.width() == expect_points &&
                     pcl.point_step() == 20 && pcl.height() == 1 && pcl.is_dense() &&
                     pcl.fields_size() == 5;
        // 首点：x=1,y=2,z=3,intensity=10,time=0
        if (lidar_seen == 0) {
            check("decode: point_num == 3", msg.point_num == 3, std::to_string(msg.point_num));
            check("decode: frame_id", msg.header.frame_id == "livox_frame", msg.header.frame_id);
            check("decode: 首点 x/y/z",
                  msg.points[0].x == 1.0f && msg.points[0].y == 2.0f && msg.points[0].z == 3.0f);
            check("decode: 第 2 点 offset_time", msg.points[1].offset_time_ns == 100);
            check("convert: header.stamp", pcl.header().stamp().sec() == 1700000000 &&
                                               pcl.header().stamp().nanosec() == 500000);
            const std::string& blob = pcl.data();
            blob_ok = blob.size() == 60;
            if (blob_ok) {
                float vals[5] = {0, 0, 0, 0, 0};
                std::memcpy(vals, blob.data(), sizeof(vals));
                blob_ok = vals[0] == 1.0f && vals[1] == 2.0f && vals[2] == 3.0f &&
                          vals[3] == 10.0f && vals[4] == 0.0f;
            }
        }
        ++lidar_seen;
        return true;
    });
    check("decode: 三帧全部解码成功", decode_ok);
    check("convert: 三帧宽点云（3/4/5）与步长 20", convert_ok);
    check("convert: 首帧 blob 数值正确（x/y/z/intensity/time）", blob_ok);

    reader.close();

    // --- Imu 解码（合成 323 字节载荷：|a| = 1 g）---
    Bytes imu_payload;
    {
        const uint32_t secs = 1700000000, nsecs = 123456789;
        Bytes head;
        put_u32(head, 1);
        put_u32(head, secs);
        put_u32(head, nsecs);
        const std::string frame = "livox_frame";
        put_u32(head, static_cast<uint32_t>(frame.size()));
        head.insert(head.end(), frame.begin(), frame.end());
        for (int i = 0; i < 4; ++i) put_u64(head, 0);   // orientation
        for (int i = 0; i < 9; ++i) put_u64(head, 0);   // orientation_covariance
        for (double v : {0.01, 0.02, 0.03}) {           // angular_velocity
            uint64_t bits; std::memcpy(&bits, &v, 8); put_u64(head, bits);
        }
        for (int i = 0; i < 9; ++i) put_u64(head, 0);   // angular_velocity_covariance
        for (double v : {0.0, 0.0, 1.0}) {              // linear_acceleration
            uint64_t bits; std::memcpy(&bits, &v, 8); put_u64(head, bits);
        }
        for (int i = 0; i < 9; ++i) put_u64(head, 0);   // linear_acceleration_covariance
        imu_payload = head;
    }
    datatools::transform::Ros1Imu imu;
    check("imu: 解码成功", datatools::transform::decode_imu(imu_payload.data(),
                                                            imu_payload.size(), imu));
    check("imu: 时间戳", imu.header.stamp_ns() == ns_of(123456789),
          std::to_string(imu.header.stamp_ns()));
    check("imu: |a| ≈ 1 g", std::fabs(imu.az - 1.0) < 1e-9 &&
                                std::fabs(imu.ax) < 1e-9 && std::fabs(imu.ay) < 1e-9);
    check("imu: 角速度", std::fabs(imu.wx - 0.01) < 1e-12 &&
                             std::fabs(imu.wy - 0.02) < 1e-12 &&
                             std::fabs(imu.wz - 0.03) < 1e-12);
    sensor_msgs::msg::pb::Imu imu_proto;
    datatools::transform::imu_to_proto(imu, imu_proto);
    check("imu: 转换后 proto 数值",
          std::fabs(imu_proto.linear_acceleration().z() - 1.0) < 1e-9 &&
              std::fabs(imu_proto.angular_velocity().x() - 0.01) < 1e-12 &&
              imu_proto.header().stamp().sec() == 1700000000 &&
              imu_proto.header().stamp().nanosec() == 123456789);

    std::error_code ec;
    std::filesystem::remove(path, ec);
    return g_failures;
}

// ═══════════════════════════════════════════════════════════
// 真实文件校验
// ═══════════════════════════════════════════════════════════
struct RealOptions {
    int64_t expect_lidar = -1;
    int64_t expect_imu = -1;
    int64_t expect_points = -1;
};

template <typename Reader>
int run_real(const std::string& path, const RealOptions& opt, const char* kind) {
    std::printf("\n[真实文件 · %s] %s\n", kind, path.c_str());
    Reader reader(path);
    reader.open();

    std::map<std::string, int64_t> counts;
    int64_t first_points = -1;
    double first_accel = 0.0;
    std::string first_lidar_topic, first_imu_topic;

    for (const auto& t : reader.discover()) {
        std::printf("    topic=%s type=%s count=%lld definition=%zuB encoding=%s\n",
                    t.name.c_str(), t.schema_name.c_str(),
                    static_cast<long long>(t.message_count),
                    t.schema_definition.size(), t.schema_encoding.c_str());
        counts[t.name] = t.message_count;
    }

    size_t total = 0, lidar_frames = 0, imu_frames = 0, convert_failures = 0;
    reader.for_each_message({}, [&](const RawMessage& raw) {
        ++total;
        const std::string topic(raw.topic);
        if (raw.schema_name.find("CustomMsg") != std::string_view::npos) {
            datatools::transform::Ros1CustomMsg msg;
            if (!datatools::transform::decode_custom_msg(raw.data, raw.size, msg)) {
                ++convert_failures;
                return true;
            }
            sensor_msgs::msg::pb::PointCloud2 pcl;
            if (!datatools::transform::custom_msg_to_pointcloud2(msg, pcl)) {
                ++convert_failures;
                return true;
            }
            if (first_points < 0) {
                first_points = pcl.width();
                first_lidar_topic = topic;
            }
            ++lidar_frames;
        } else if (raw.schema_name.find("Imu") != std::string_view::npos) {
            datatools::transform::Ros1Imu imu;
            if (!datatools::transform::decode_imu(raw.data, raw.size, imu)) {
                ++convert_failures;
                return true;
            }
            if (first_accel == 0.0) {
                first_accel = std::sqrt(imu.ax * imu.ax + imu.ay * imu.ay + imu.az * imu.az);
                first_imu_topic = topic;
            }
            ++imu_frames;
        }
        return true;
    });
    reader.close();

    std::printf("    iterated: total=%zu lidar=%zu imu=%zu decode_failures=%zu\n", total,
                lidar_frames, imu_frames, convert_failures);
    std::printf("    first lidar frame: topic=%s width(points)=%lld\n",
                first_lidar_topic.c_str(), static_cast<long long>(first_points));
    std::printf("    first imu |a| = %.6f (m/s^2 或 g，取决于上游)\n", first_accel);

    check("真实数据: 无解码/转换失败", convert_failures == 0, std::to_string(convert_failures));
    check("真实数据: 至少解出一帧 LiDAR 点云", first_points > 0);
    check("真实数据: IMU |a| 在合理量级 (0.5 ~ 15)", first_accel > 0.5 && first_accel < 15.0,
          std::to_string(first_accel));
    if (opt.expect_lidar >= 0) {
        check("真实数据: LiDAR 消息数 == " + std::to_string(opt.expect_lidar),
              lidar_frames == static_cast<size_t>(opt.expect_lidar),
              std::to_string(lidar_frames));
    }
    if (opt.expect_imu >= 0) {
        check("真实数据: IMU 消息数 == " + std::to_string(opt.expect_imu),
              imu_frames == static_cast<size_t>(opt.expect_imu), std::to_string(imu_frames));
    }
    if (opt.expect_points >= 0) {
        check("真实数据: 首帧点数 == " + std::to_string(opt.expect_points),
              first_points == opt.expect_points, std::to_string(first_points));
    }
    (void)counts;
    return g_failures;
}

}  // namespace

int main(int argc, char** argv) {
    std::printf("================================================================\n");
    std::printf("  datatools_cpp source layer test (ROS1 bag / MCAP)\n");
    std::printf("================================================================\n");

    if (argc <= 1) {
        run_builtin();
    } else {
        const std::string mode = argv[1];
        RealOptions opt;
        for (int i = 2; i < argc; ++i) {
            const std::string arg = argv[i];
            const bool has_value = (i + 1) < argc;
            if (arg == "--expect-lidar" && has_value) {
                opt.expect_lidar = std::stoll(argv[++i]);
            } else if (arg == "--expect-imu" && has_value) {
                opt.expect_imu = std::stoll(argv[++i]);
            } else if (arg == "--expect-points" && has_value) {
                opt.expect_points = std::stoll(argv[++i]);
            }
        }
        if (mode == "builtin") {
            run_builtin();
        } else if (mode == "bag" || mode == "mcap") {
            if (argc < 3) {
                std::printf("用法: %s %s <file> [--expect-lidar N] [--expect-imu M] "
                            "[--expect-points P]\n", argv[0], mode.c_str());
                return 2;
            }
            try {
                const std::string file = argv[2];
                if (mode == "bag") {
                    run_real<datatools::source::Ros1BagReader>(file, opt, "ROS1 bag");
                } else {
                    run_real<datatools::source::McapReader>(file, opt, "MCAP");
                }
            } catch (const std::exception& e) {
                std::printf("    FAIL 异常: %s\n", e.what());
                return 1;
            }
        } else {
            std::printf("未知子命令: %s\n", mode.c_str());
            return 2;
        }
    }

    std::printf("----------------------------------------------------------------\n");
    if (g_failures > 0) {
        std::printf("FAILED: %d check(s)\n", g_failures);
        return 1;
    }
    std::printf("ALL SOURCE LAYER TESTS PASSED\n");
    return 0;
}
