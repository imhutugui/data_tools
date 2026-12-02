// datatools_cpp — ConverterRegistry / convert_generic 自检（生产链路入口）。
//
// 覆盖：
//   * ros1 Livox CustomMsg → 内置 fast path → PointCloud2 proto
//   * cdr  Livox CustomMsg → 通用兜底产出原类型 → registry 转 PointCloud2 proto
//                            （db3 / ros2 mcap 直读的主帧路径）
//   * ros1 Imu             → 内置 fast path → Imu proto
//   * cdr Header           → 无人认领 → 通用兜底 → Header proto
//   * cdr Imu              → fast path 不认领（仅 ros1）→ 通用兜底（含 orientation）
//   * "命中不等于成功"：假 fast path 认领后失败 → 继续走后续路径
//   * 不支持的类型：convert 返回 false（两次），clear_warned 可调
//
// 退出码: 0 全部通过；1 有失败。
//
// ⚠️ 判定"产出的是哪个 proto 类型"一律走 **描述符全名**
//    （`msg->GetDescriptor()->full_name()`），不要 dynamic_cast 到生成类
//    （sensor_msgs::msg::pb::Imu 等），字段一律走 protobuf 反射读。
//    原因（2026-10-24 动态库化后实测）：MSVC 的导入库对**数据**符号只有
//    `__imp_xxx` —— 生成类的 vtable（`??_7...`）与 typeinfo（`??_R0?AV...`）
//    都是数据。消费方不写 __declspec(dllimport) 就解析到导入地址表槽位本身，
//    于是构造对象 / dynamic_cast / 虚调用拿到的是垃圾指针 → AV。
//    而 protoc 生成的类没有导出宏可用（xmake 内置 protobuf.cpp rule 插不进
//    --cpp_out=dllexport_decl=），详见 datatools_cpp/xmake.lua 里的"已知限制"。
//    反射路径完全不接触生成类的 vtable/typeinfo，跨 DLL 安全。
//    本文件因此**不再 include 任何 .pb.h**（只依赖 protobuf 运行时头）。

#include <datatools_cpp/transform/generic.hpp>
#include <datatools_cpp/transform/convert.hpp>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include <google/protobuf/descriptor.h>
#include <google/protobuf/message.h>

namespace {

using namespace datatools;  // 使 source::RawMessage 可用（对齐真实调用方写法）

int g_failed = 0;
int g_total = 0;

void check(bool ok, const std::string& what) {
    ++g_total;
    if (!ok) {
        ++g_failed;
        std::fprintf(stderr, "  FAIL: %s\n", what.c_str());
    }
}

// ---- 定位 msg_from_ros2 目录并写入 DATATOOLS_MSG_ROOT（同 test_generic.cpp）----
void setup_msg_root() {
    std::filesystem::path cur = std::filesystem::current_path();
    while (!cur.empty()) {
        std::filesystem::path cand =
            cur / "proto" / "interfaces" / "msg_from_ros2";
        std::error_code ec;
        if (std::filesystem::is_directory(cand, ec)) {
#ifdef _WIN32
            _putenv_s("DATATOOLS_MSG_ROOT", cand.string().c_str());
#else
            setenv("DATATOOLS_MSG_ROOT", cand.string().c_str(), 1);
#endif
            return;
        }
        std::filesystem::path parent = cur.parent_path();
        if (parent == cur) break;
        cur = parent;
    }
    std::fprintf(stderr, "  WARN: msg_from_ros2 目录未找到，兜底解码可能失败\n");
}

// ---- little-endian 写入助手 ----
using Bytes = std::vector<uint8_t>;
void put_u32(Bytes& b, uint32_t v) {
    b.push_back(static_cast<uint8_t>(v & 0xFF));
    b.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
    b.push_back(static_cast<uint8_t>((v >> 16) & 0xFF));
    b.push_back(static_cast<uint8_t>((v >> 24) & 0xFF));
}
void put_u64(Bytes& b, uint64_t v) {
    for (int i = 0; i < 8; ++i) b.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFF));
}
void put_f64(Bytes& b, double v) {
    uint64_t bits = 0;
    std::memcpy(&bits, &v, 8);
    put_u64(b, bits);
}

// ---- RawMessage 便捷构造 ----
// RawMessage 里全是 string_view，指向的存储必须活得比 raw 久：
// schema/encoding 是按值传参的临时 string，必须存到 thread_local 里。
source::RawMessage make_raw(std::string schema, std::string encoding,
                            const Bytes& payload) {
    thread_local std::string schema_store, encoding_store;
    schema_store = std::move(schema);
    encoding_store = std::move(encoding);
    source::RawMessage raw;
    raw.topic = "/t";
    raw.schema_name = schema_store;
    raw.message_encoding = encoding_store;
    raw.schema_definition = "";  // 走本地 .msg 索引
    raw.timestamp_ns = 1700000000500000LL;
    raw.data = payload.data();
    raw.size = payload.size();
    return raw;
}

// ---- 反射读 double（"orientation.x" / "linear_acceleration.z"）----
const google::protobuf::FieldDescriptor* resolve_leaf(
    const google::protobuf::Message* root, const std::string& path,
    const google::protobuf::Message*& leaf_msg) {
    leaf_msg = root;
    std::vector<std::string> parts;
    std::string cur;
    for (char ch : path) {
        if (ch == '.') {
            if (!cur.empty()) { parts.push_back(cur); cur.clear(); }
        } else {
            cur += ch;
        }
    }
    if (!cur.empty()) parts.push_back(cur);
    for (size_t i = 0; i + 1 < parts.size(); ++i) {
        const auto* fd =
            leaf_msg->GetDescriptor()->FindFieldByName(parts[i]);
        if (!fd || fd->cpp_type() != google::protobuf::FieldDescriptor::CPPTYPE_MESSAGE)
            return nullptr;
        leaf_msg = &leaf_msg->GetReflection()->GetMessage(*leaf_msg, fd);
    }
    return leaf_msg->GetDescriptor()->FindFieldByName(parts.back());
}

bool get_double(const google::protobuf::Message* m, const std::string& path,
                double* out) {
    const google::protobuf::Message* lm = nullptr;
    const auto* fd = resolve_leaf(m, path, lm);
    if (!fd) return false;
    *out = lm->GetReflection()->GetDouble(*lm, fd);
    return true;
}

// ---- 类型判定：按描述符全名，不做 dynamic_cast（理由见文件头注释）----
bool is_type(const google::protobuf::Message* m, const std::string& full_name) {
    return m != nullptr && m->GetDescriptor()->full_name() == full_name;
}

bool get_u32(const google::protobuf::Message* m, const std::string& path,
             uint32_t* out) {
    const google::protobuf::Message* lm = nullptr;
    const auto* fd = resolve_leaf(m, path, lm);
    if (!fd) return false;
    *out = lm->GetReflection()->GetUInt32(*lm, fd);
    return true;
}

bool get_i32(const google::protobuf::Message* m, const std::string& path,
             int32_t* out) {
    const google::protobuf::Message* lm = nullptr;
    const auto* fd = resolve_leaf(m, path, lm);
    if (!fd) return false;
    *out = lm->GetReflection()->GetInt32(*lm, fd);
    return true;
}

bool get_str(const google::protobuf::Message* m, const std::string& path,
             std::string* out) {
    const google::protobuf::Message* lm = nullptr;
    const auto* fd = resolve_leaf(m, path, lm);
    if (!fd || fd->cpp_type() != google::protobuf::FieldDescriptor::CPPTYPE_STRING)
        return false;
    *out = lm->GetReflection()->GetString(*lm, fd);
    return true;
}

/// repeated 字段长度；不是 repeated 或路径不存在 → -1。
int repeated_size(const google::protobuf::Message* m, const std::string& path) {
    const google::protobuf::Message* lm = nullptr;
    const auto* fd = resolve_leaf(m, path, lm);
    if (!fd || !fd->is_repeated()) return -1;
    return lm->GetReflection()->FieldSize(*lm, fd);
}

// ═══════════════════════════════════════════════════════════
// 合成载荷
// ═══════════════════════════════════════════════════════════

/// ros1 livox_ros_driver2/CustomMsg：2 个有效点。
Bytes make_ros1_custommsg() {
    Bytes b;
    put_u32(b, 1);              // seq
    put_u32(b, 1700000000u);    // stamp.secs
    put_u32(b, 500000u);        // stamp.nsecs
    const std::string frame = "livox_frame";
    put_u32(b, static_cast<uint32_t>(frame.size()));
    b.insert(b.end(), frame.begin(), frame.end());
    put_u64(b, 1700000000500000ULL);  // timebase
    put_u32(b, 2);              // point_num
    b.push_back(0);             // lidar_id
    b.push_back(0); b.push_back(0); b.push_back(0);  // rsvd[3]
    put_u32(b, 2);              // count（points 数组长度，decode 会读）
    const double pts[2][3] = {{1.0, 2.0, 3.0}, {4.0, 5.0, 6.0}};
    const uint32_t off[2] = {0, 100};
    const uint8_t refl[2] = {10, 20};
    for (int i = 0; i < 2; ++i) {
        put_u32(b, off[i]);
        float xyz[3] = {static_cast<float>(pts[i][0]),
                        static_cast<float>(pts[i][1]),
                        static_cast<float>(pts[i][2])};
        uint32_t bits[3];
        std::memcpy(bits, xyz, sizeof(bits));
        for (int k = 0; k < 3; ++k) put_u32(b, bits[k]);
        b.push_back(refl[i]);  // reflectivity
        b.push_back(0);        // tag
        b.push_back(static_cast<uint8_t>(i));  // line
    }
    return b;
}

/// ros1 sensor_msgs/Imu：|a| = 1 g，角速度 0.01/0.02/0.03。
Bytes make_ros1_imu() {
    Bytes b;
    put_u32(b, 1);              // seq
    put_u32(b, 1700000000u);
    put_u32(b, 123456789u);
    const std::string frame = "livox_frame";
    put_u32(b, static_cast<uint32_t>(frame.size()));
    b.insert(b.end(), frame.begin(), frame.end());
    for (int i = 0; i < 4; ++i) put_u64(b, 0);   // orientation
    for (int i = 0; i < 9; ++i) put_u64(b, 0);   // orientation_covariance
    for (double v : {0.01, 0.02, 0.03}) put_f64(b, v);
    for (int i = 0; i < 9; ++i) put_u64(b, 0);   // angular_velocity_covariance
    for (double v : {0.0, 0.0, 1.0}) put_f64(b, v);
    for (int i = 0; i < 9; ++i) put_u64(b, 0);   // linear_acceleration_covariance
    return b;
}

/// cdr std_msgs/msg/Header：stamp.sec=1, nanosec=2, frame_id="abc"。
Bytes make_cdr_header() {
    return {0x00, 0x01, 0x00, 0x00,
            0x01, 0x00, 0x00, 0x00,
            0x02, 0x00, 0x00, 0x00,
            0x04, 0x00, 0x00, 0x00,
            'a',  'b',  'c',  0x00};
}

/// cdr sensor_msgs/Imu：header + orientation(4 double) + 9 + angular(3) + 9 +
/// linear(3) + 9，全部按 8 字节对齐拼装。
Bytes make_cdr_imu() {
    Bytes b;
    b.insert(b.end(), {0x00, 0x01, 0x00, 0x00});  // 封装头
    put_u32(b, 1700000000u);                      // stamp.sec
    put_u32(b, 500000u);                          // stamp.nanosec
    const std::string frame = "abc";
    put_u32(b, static_cast<uint32_t>(frame.size() + 1));  // CDR len 含 \0
    b.insert(b.end(), frame.begin(), frame.end());
    b.push_back(0);
    // ⚠️ 对齐相对**payload 起点**（封装头之后），不相对绝对偏移！
    // payload 16 已 8 对齐 → orientation 前不补 pad。
    // （曾按绝对偏移 20 补了 4 字节 pad，解码端 payload 相对对齐不认，
    //   orientation.x 读到 pad 的 0x00000000_99999999 → 垃圾值。）
    for (double v : {0.1, 0.2, 0.3, 0.4}) put_f64(b, v);  // orientation
    for (int i = 0; i < 9; ++i) put_f64(b, 0.0);
    for (double v : {0.01, 0.02, 0.03}) put_f64(b, v);    // angular_velocity
    for (int i = 0; i < 9; ++i) put_f64(b, 0.0);
    for (double v : {0.0, 0.0, 1.0}) put_f64(b, v);       // linear_acceleration
    for (int i = 0; i < 9; ++i) put_f64(b, 0.0);
    return b;
}

// ═══════════════════════════════════════════════════════════
// 用例
// ═══════════════════════════════════════════════════════════

/// cdr livox_ros_driver2/msg/CustomMsg：3 点，其中 (0,0,0) 应被过滤。
/// 对齐按 payload 起点算：封装头 4B → Header(4+4+4+12)=24B → timebase 8B
/// → point_num 4B → lidar_id+rsvd 4B → count 4B → 每点 20B（19B+1B pad）。
Bytes make_cdr_custommsg() {
    Bytes b;
    b.insert(b.end(), {0x00, 0x01, 0x00, 0x00});  // 封装头
    put_u32(b, 1700000000u);                      // stamp.sec
    put_u32(b, 500000u);                          // stamp.nanosec
    const std::string frame = "livox_frame";
    put_u32(b, static_cast<uint32_t>(frame.size() + 1));
    b.insert(b.end(), frame.begin(), frame.end());
    b.push_back(0);
    put_u64(b, 1700000000500000ULL);              // timebase
    put_u32(b, 3);                                // point_num
    b.push_back(0);                               // lidar_id
    b.insert(b.end(), {0, 0, 0});                 // rsvd[3]
    put_u32(b, 3);                                // points count
    const float xyz[3][3] = {{1.f, 2.f, 3.f}, {4.f, 5.f, 6.f}, {0.f, 0.f, 0.f}};
    const uint32_t off[3] = {0, 100, 200};
    const uint8_t refl[3] = {10, 20, 30};
    for (int i = 0; i < 3; ++i) {
        put_u32(b, off[i]);
        for (float v : xyz[i]) {
            uint32_t bits = 0;
            std::memcpy(&bits, &v, sizeof(bits));
            put_u32(b, bits);
        }
        b.push_back(refl[i]);
        b.push_back(0);                           // tag
        b.push_back(static_cast<uint8_t>(i));     // line
        b.push_back(0);                           // CDR 4 字节对齐 pad
    }
    return b;
}

/// 假 fast path：认领一切含 "Imu" 的类型但恒失败（验证"命中不等于成功"）。
bool fake_can(std::string_view schema_name, std::string_view) {
    return schema_name.find("Imu") != std::string_view::npos;
}
bool fake_fail(const source::RawMessage&, std::unique_ptr<google::protobuf::Message>&) {
    return false;
}

int run_registry_tests() {
    using namespace datatools::transform;
    setup_msg_root();

    // --- 1. ros1 Livox CustomMsg → 内置 fast path ---
    {
        ConverterRegistry registry;
        registry.register_builtin_fast_paths();
        Bytes payload = make_ros1_custommsg();
        source::RawMessage raw =
            make_raw("livox_ros_driver2/CustomMsg", "ros1", payload);
        std::unique_ptr<google::protobuf::Message> out;
        check(registry.convert(raw, out), "registry: ros1 CustomMsg 转换成功");
        check(is_type(out.get(), "sensor_msgs.msg.pb.PointCloud2"),
              "registry: ros1 CustomMsg → PointCloud2");
        if (is_type(out.get(), "sensor_msgs.msg.pb.PointCloud2")) {
            uint32_t width = 0, point_step = 0, nanosec = 0;
            int32_t sec = 0;
            check(get_u32(out.get(), "width", &width) && width == 2 &&
                      get_u32(out.get(), "point_step", &point_step) &&
                      point_step == 20 &&
                      repeated_size(out.get(), "fields") == 5,
                  "registry: PointCloud2 宽度/步长/fields");
            check(get_i32(out.get(), "header.stamp.sec", &sec) &&
                      sec == 1700000000 &&
                      get_u32(out.get(), "header.stamp.nanosec", &nanosec) &&
                      nanosec == 500000,
                  "registry: PointCloud2 header.stamp");
            std::string blob;
            float vals[3] = {0, 0, 0};
            if (get_str(out.get(), "data", &blob) && blob.size() >= sizeof(vals))
                std::memcpy(vals, blob.data(), sizeof(vals));
            check(blob.size() == 40 && vals[0] == 1.0f && vals[1] == 2.0f &&
                      vals[2] == 3.0f,
                  "registry: PointCloud2 首点 xyz");
        }
    }

    // --- 1b. cdr Livox CustomMsg → 通用兜底产出原类型 → registry 转 PointCloud2 ---
    {
        ConverterRegistry registry;
        registry.register_builtin_fast_paths();
        Bytes payload = make_cdr_custommsg();
        source::RawMessage raw =
            make_raw("livox_ros_driver2/msg/CustomMsg", "cdr", payload);
        std::unique_ptr<google::protobuf::Message> out;
        check(registry.convert(raw, out), "registry: cdr CustomMsg 转换成功");
        check(is_type(out.get(), "sensor_msgs.msg.pb.PointCloud2"),
              "registry: cdr CustomMsg → PointCloud2（非原类型）");
        if (is_type(out.get(), "sensor_msgs.msg.pb.PointCloud2")) {
            uint32_t width = 0, point_step = 0, nanosec = 0;
            int32_t sec = 0;
            check(get_u32(out.get(), "width", &width) && width == 2 &&
                      get_u32(out.get(), "point_step", &point_step) &&
                      point_step == 20 &&
                      repeated_size(out.get(), "fields") == 5,
                  "registry: cdr CustomMsg 过滤 (0,0,0) 后宽度/步长/fields");
            check(get_i32(out.get(), "header.stamp.sec", &sec) &&
                      sec == 1700000000 &&
                      get_u32(out.get(), "header.stamp.nanosec", &nanosec) &&
                      nanosec == 500000,
                  "registry: cdr CustomMsg PointCloud2 header.stamp");
            std::string blob;
            float vals[10] = {0};
            if (get_str(out.get(), "data", &blob) && blob.size() >= sizeof(vals))
                std::memcpy(vals, blob.data(), sizeof(vals));
            // 每点 20B = x/y/z/intensity/time：点 0 在 vals[0..4]，点 1 在 vals[5..9]。
            check(blob.size() == 40 && vals[0] == 1.0f && vals[1] == 2.0f &&
                      vals[2] == 3.0f && vals[5] == 4.0f && vals[6] == 5.0f &&
                      vals[7] == 6.0f,
                  "registry: cdr CustomMsg PointCloud2 前两点 xyz");
        }
    }

    // --- 2. ros1 Imu → 内置 fast path ---
    {
        ConverterRegistry registry;
        registry.register_builtin_fast_paths();
        Bytes payload = make_ros1_imu();
        source::RawMessage raw = make_raw("sensor_msgs/Imu", "ros1", payload);
        std::unique_ptr<google::protobuf::Message> out;
        check(registry.convert(raw, out), "registry: ros1 Imu 转换成功");
        check(is_type(out.get(), "sensor_msgs.msg.pb.Imu"),
              "registry: ros1 Imu → Imu proto");
        if (is_type(out.get(), "sensor_msgs.msg.pb.Imu")) {
            double avx = 0, laz = 0;
            check(get_double(out.get(), "angular_velocity.x", &avx) &&
                      avx == 0.01 &&
                      get_double(out.get(), "linear_acceleration.z", &laz) &&
                      laz == 1.0,
                  "registry: Imu fast path 数值");
        }
    }

    // --- 3. cdr Header → 无人认领 → 通用兜底 ---
    {
        ConverterRegistry registry;
        registry.register_builtin_fast_paths();
        Bytes payload = make_cdr_header();
        source::RawMessage raw = make_raw("std_msgs/msg/Header", "cdr", payload);
        std::unique_ptr<google::protobuf::Message> out;
        check(registry.convert(raw, out), "registry: cdr Header 走兜底成功");
        check(is_type(out.get(), "std_msgs.msg.pb.Header"),
              "registry: cdr Header → Header proto");
        if (is_type(out.get(), "std_msgs.msg.pb.Header")) {
            int32_t sec = 0;
            std::string fid;
            check(get_i32(out.get(), "stamp.sec", &sec) && sec == 1 &&
                      get_str(out.get(), "frame_id", &fid) && fid == "abc",
                  "registry: Header 兜底字段值");
        }
    }

    // --- 4. cdr Imu → fast path 不认领（仅 ros1）→ 通用兜底（含 orientation）---
    {
        ConverterRegistry registry;
        registry.register_builtin_fast_paths();
        Bytes payload = make_cdr_imu();
        source::RawMessage raw = make_raw("sensor_msgs/msg/Imu", "cdr", payload);
        std::unique_ptr<google::protobuf::Message> out;
        check(registry.convert(raw, out), "registry: cdr Imu 走兜底成功");
        check(is_type(out.get(), "sensor_msgs.msg.pb.Imu"),
              "registry: cdr Imu → Imu proto");
        if (is_type(out.get(), "sensor_msgs.msg.pb.Imu")) {
            double ox = 0, oz = 0;
            check(get_double(out.get(), "orientation.x", &ox) && ox == 0.1,
                  "registry: cdr Imu 兜底含 orientation.x==0.1（fast path 不填）");
            check(get_double(out.get(), "linear_acceleration.z", &oz) && oz == 1.0,
                  "registry: cdr Imu 兜底 linear_acceleration.z==1.0");
        }
    }

    // --- 5. "命中不等于成功"：假 fast path 认领 Imu 但恒失败 ---
    {
        ConverterRegistry registry;
        registry.register_fast_path(&fake_can, &fake_fail);  // 抢在 builtin 之前
        registry.register_builtin_fast_paths();

        source::RawMessage raw1 =
            make_raw("sensor_msgs/Imu", "ros1", make_ros1_imu());
        // ⚠️ make_raw 里的 data 指向 payload；临时 Bytes 出了完整表达式就析构。
        // raw1/raw2 必须各自持有一份命名 payload，否则 data 悬空（曾踩：合成
        // 数据碰巧还在堆上导致偶发通过/失败，必须命名持有）。
        Bytes payload1 = make_ros1_imu();
        raw1.data = payload1.data();
        raw1.size = payload1.size();
        std::unique_ptr<google::protobuf::Message> out1;
        check(registry.convert(raw1, out1) &&
                  is_type(out1.get(), "sensor_msgs.msg.pb.Imu"),
              "registry: 假 fast path 失败后 builtin 接手（ros1 Imu）");

        source::RawMessage raw2 =
            make_raw("sensor_msgs/msg/Imu", "cdr", make_cdr_imu());
        Bytes payload2 = make_cdr_imu();
        raw2.data = payload2.data();
        raw2.size = payload2.size();
        std::unique_ptr<google::protobuf::Message> out2;
        check(registry.convert(raw2, out2) &&
                  is_type(out2.get(), "sensor_msgs.msg.pb.Imu"),
              "registry: 假 fast path 失败后兜底接手（cdr Imu）");
    }

    // --- 6. 不支持的类型：false（两次）+ clear_warned ---
    {
        ConverterRegistry registry;
        registry.register_builtin_fast_paths();
        source::RawMessage raw =
            make_raw("foo/bar/Baz", "cdr", make_cdr_header());
        std::unique_ptr<google::protobuf::Message> out;
        check(!registry.convert(raw, out), "registry: 不支持类型返回 false");
        check(!registry.convert(raw, out), "registry: 不支持类型第二次仍 false");
        check(out == nullptr, "registry: 失败时 out 保持空（不半填充）");
        registry.clear_warned();
    }

    // --- 7. convert_generic 单独入口 ---
    {
        source::RawMessage raw =
            make_raw("std_msgs/msg/Header", "cdr", make_cdr_header());
        std::unique_ptr<google::protobuf::Message> out;
        check(convert_generic(raw, out), "convert_generic: 一句话入口成功");
        check(out != nullptr &&
                  out->GetDescriptor()->full_name() == "std_msgs.msg.pb.Header",
              "convert_generic: 类型 full name");
    }

    if (g_failed == 0) {
        std::printf("[registry] PASS (%d checks)\n", g_total);
        return 0;
    }
    std::fprintf(stderr, "[registry] FAIL (%d/%d)\n", g_failed, g_total);
    return 1;
}

}  // namespace

int main() {
    return run_registry_tests();
}
