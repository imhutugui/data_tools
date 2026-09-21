// datatools_cpp — 单元自检合集（json_lite + proto schema）。
//
// 两个原本独立的单进程自检合并为一个可执行文件，用子命令选择：
//   ./build/datatools_cpp_unit_test json     # json_lite：解析/序列化/不可信输入
//   ./build/datatools_cpp_unit_test schema   # proto schema：FDS 拓扑 + DynamicMessage 解码
//   ./build/datatools_cpp_unit_test          # 默认：依次跑全部
//
// CTest 名称保持不变（proto_schema / json_lite），注册时分别传子命令。
// 退出码: 0 全部通过；1 有失败
//
// ═══════════════════════════════════════════════════════════
// Part 1: json_lite（原 tests/test_json_lite.cpp）
//
// json_lite 会解析来自网络（WebSocket 客户端）的 JSON，属于不可信输入，
// 因此单独做一轮解析/序列化/异常用例的自检。
//
// ═══════════════════════════════════════════════════════════
// Part 2: proto schema（原 tests/test_proto_schema.cpp）
//
// 验证 proto_schema.hpp 生成的 schema 能被标准 protobuf 加载并解码，
// 也就是 Foxglove Studio 拿到 advertise 里的 schema 后要做的事：
//   1. base64 编码符合 RFC 4648（含二进制字节往返）
//   2. FileDescriptorSet 含消息的**全部递归依赖**，且依赖排在消息之前（拓扑序）
//   3. 用 DescriptorPool 按 schemaName 解析出消息描述符
//   4. 用 DynamicMessage 按描述符解码真实 payload，并用反射读回字段
//      （包括跨文件依赖里的字段，如 header.frame_id）

#include <datatools_cpp/json_lite.hpp>
#include <datatools_cpp/proto_schema.hpp>

#include "nav_msgs/msg/Odometry.pb.h"
#include "sensor_msgs/msg/Imu.pb.h"

#include <google/protobuf/descriptor.pb.h>
#include <google/protobuf/dynamic_message.h>
#include <google/protobuf/message.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace {

int g_failed = 0;
int g_total = 0;

void check(bool ok, const std::string& what) {
    ++g_total;
    if (!ok) {
        ++g_failed;
        std::printf("  FAIL: %s\n", what.c_str());
    }
}

void check_eq(const std::string& got, const std::string& want,
              const std::string& what) {
    ++g_total;
    if (got != want) {
        ++g_failed;
        std::printf("  FAIL: %s\n    got : %s\n    want: %s\n", what.c_str(),
                    got.c_str(), want.c_str());
    }
}

}  // namespace

// ═══════════════════════════════════════════════════════════
// Part 1: json_lite 自检
// ═══════════════════════════════════════════════════════════

static int run_json_tests() {
    using datatools::json_lite::Json;
    g_failed = 0;
    g_total = 0;

    // --- 解析基本类型 ---
    check(Json::parse("null").is_null(), "parse null");
    check(Json::parse("true").as_bool(), "parse true");
    check(Json::parse("false").as_bool() == false, "parse false");
    check(Json::parse("42").as_int64() == 42, "parse int");
    check(Json::parse("-7").as_int64() == -7, "parse negative int");
    check(Json::parse("3.5").as_double() == 3.5, "parse double");
    check_eq(Json::parse("\"hi\"").as_string(), "hi", "parse string");

    // --- 解析对象/数组 ---
    const Json adv = Json::parse(
        R"({"op":"subscribe","subscriptions":[{"id":1,"channelId":3}]})");
    check_eq(adv.at("op").as_string(), "subscribe", "object op");
    const Json& subs = adv.at("subscriptions");
    check(subs.is_array() && subs.size() == 1, "subscriptions array size");
    check(subs[0].at("channelId").as_int64() == 3, "nested channelId");
    check(!adv.has("missing"), "has() false for missing key");
    check(adv.at("missing").is_null(), "missing key → null");

    check_eq(Json::parse("[]").dump(), "[]", "empty array roundtrip");
    check_eq(Json::parse("{}").dump(), "{}", "empty object roundtrip");

    // --- 空白与嵌套 ---
    check(Json::parse("  \n\t {\"a\" : [ 1 , 2 ] }  ").at("a").size() == 2,
          "whitespace + nested array");

    // --- 转义 ---
    check_eq(Json::parse(R"("a\"b\\c\nd")").as_string(), "a\"b\\c\nd",
             "string escapes");
    check_eq(Json::parse(R"("\u0041")").as_string(), "A", "\\u escape");

    // --- 序列化 ---
    Json obj = Json::make_object();
    obj.set("op", "advertise");
    obj.set("id", 7);
    obj.set("ok", true);
    obj.set("none", nullptr);
    Json arr = Json::make_array();
    arr.push(1);
    arr.push("x");
    obj.set("list", std::move(arr));
    // 对象键按 std::map 字典序输出
    check_eq(obj.dump(),
             R"({"id":7,"list":[1,"x"],"none":null,"ok":true,"op":"advertise"})",
             "dump object");

    // --- 序列化 → 解析 round-trip ---
    const Json round = Json::parse(obj.dump());
    check(round.at("id").as_int64() == 7, "roundtrip int");
    check_eq(round.at("list")[1].as_string(), "x", "roundtrip nested string");

    // --- int64 精度（纳秒时间戳）---
    const int64_t ts = 1789704334839069040LL;
    Json tsobj = Json::make_object();
    tsobj.set("time", ts);
    check_eq(tsobj.dump(), "{\"time\":1789704334839069040}", "int64 exact dump");
    check(Json::parse(tsobj.dump()).at("time").as_int64() == ts,
          "int64 exact roundtrip");

    // --- 非法输入必须抛异常（不可信输入不能崩）---
    const std::vector<std::string> bad = {
        "",       "{",        "[1,",      "{\"a\":}",   "\"unterminated",
        "tru",    "01x",      "{\"a\" 1}", "[1 2]",     "}"};
    for (const auto& s : bad) {
        bool threw = false;
        try {
            Json::parse(s);
        } catch (const std::exception&) {
            threw = true;
        }
        ++g_total;
        if (!threw) {
            ++g_failed;
            std::printf("  FAIL: expected throw for input: '%s'\n", s.c_str());
        }
    }

    if (g_failed == 0) {
        std::printf("[json-selftest] PASS (%d checks)\n", g_total);
        return 0;
    }
    std::printf("[json-selftest] FAIL (%d/%d checks failed)\n", g_failed, g_total);
    return 1;
}

// ═══════════════════════════════════════════════════════════
// Part 2: proto schema 自检
// ═══════════════════════════════════════════════════════════

namespace {

/// 简单 base64 解码（仅测试用，用于验证 schema_base64 的输出）。
bool b64_decode(const std::string& in, std::string& out) {
    static const std::string kAlphabet =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    out.clear();
    int val = 0;
    int bits = 0;
    for (const char c : in) {
        if (c == '=') {
            break;
        }
        const size_t idx = kAlphabet.find(c);
        if (idx == std::string::npos) {
            return false;  // 含非法字符（如换行）
        }
        val = (val << 6) | static_cast<int>(idx);
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            out.push_back(static_cast<char>((val >> bits) & 0xFF));
        }
    }
    return true;
}

/// 按拓扑序把 FileDescriptorSet 装进 DescriptorPool。
bool build_pool(const google::protobuf::FileDescriptorSet& fds,
                google::protobuf::DescriptorPool& pool) {
    for (int i = 0; i < fds.file_size(); ++i) {
        if (pool.BuildFile(fds.file(i)) == nullptr) {
            std::printf("  [debug] BuildFile failed for %s\n",
                        fds.file(i).name().c_str());
            return false;
        }
    }
    return true;
}

int index_of(const std::vector<std::string>& names, const std::string& name) {
    for (size_t i = 0; i < names.size(); ++i) {
        if (names[i] == name) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

}  // namespace

static int run_schema_tests() {
    using datatools::base64_encode;
    using datatools::schema_base64;
    using datatools::schema_bytes;
    using datatools::schema_name;

    g_failed = 0;
    g_total = 0;

    // --- 1. base64：RFC 4648 测试向量 ---
    check_eq(base64_encode(""), "", "base64(\"\")");
    check_eq(base64_encode("f"), "Zg==", "base64(\"f\")");
    check_eq(base64_encode("fo"), "Zm8=", "base64(\"fo\")");
    check_eq(base64_encode("foo"), "Zm9v", "base64(\"foo\")");
    check_eq(base64_encode("foob"), "Zm9vYg==", "base64(\"foob\")");
    check_eq(base64_encode("fooba"), "Zm9vYmE=", "base64(\"fooba\")");
    check_eq(base64_encode("foobar"), "Zm9vYmFy", "base64(\"foobar\")");

    const std::string raw_bytes("\x00\x01\xfe\xff\x7f\x80", 6);
    std::string round;
    check(b64_decode(base64_encode(raw_bytes), round) && round == raw_bytes,
          "base64 往返（含 \\x00 / 高位）");

    // --- 2. schemaName ---
    check_eq(schema_name<sensor_msgs::msg::pb::Imu>(),
             "sensor_msgs.msg.pb.Imu", "schema_name<Imu>");
    check_eq(schema_name<nav_msgs::msg::pb::Odometry>(),
             "nav_msgs.msg.pb.Odometry", "schema_name<Odometry>");

    // --- 3. FileDescriptorSet 内容与依赖顺序 ---
    const std::string fds_bytes = schema_bytes<sensor_msgs::msg::pb::Imu>();
    check(!fds_bytes.empty(), "Imu schema_bytes 非空（schema 已生成）");

    google::protobuf::FileDescriptorSet fds;
    check(fds.ParseFromString(fds_bytes), "Imu schema_bytes 可解析为 FileDescriptorSet");
    check(fds.file_size() >= 5,
          "Imu FDS 含 Imu + 全部依赖（实际 " +
              std::to_string(fds.file_size()) + " 个文件）");

    std::vector<std::string> names;
    for (int i = 0; i < fds.file_size(); ++i) {
        names.push_back(fds.file(i).name());
    }
    const int imu_index = index_of(names, "sensor_msgs/msg/Imu.proto");
    check(imu_index >= 0, "FDS 含 sensor_msgs/msg/Imu.proto");
    check(imu_index == static_cast<int>(names.size()) - 1,
          "Imu.proto 排在最后（被依赖的文件在前）");

    for (const char* dep : {"std_msgs/msg/Header.proto",
                            "builtin_interfaces/msg/Time.proto",
                            "geometry_msgs/msg/Vector3.proto",
                            "geometry_msgs/msg/Quaternion.proto"}) {
        const int idx = index_of(names, dep);
        check(idx >= 0, std::string("FDS 含依赖 ") + dep);
        check(idx >= 0 && imu_index >= 0 && idx < imu_index,
              std::string(dep) + " 排在 Imu.proto 之前");
    }

    std::string decoded;
    check(b64_decode(schema_base64<sensor_msgs::msg::pb::Imu>(), decoded) &&
              decoded == fds_bytes,
          "schema_base64<Imu>() == base64(schema_bytes<Imu>())");

    // --- 4. DescriptorPool 按 schemaName 解析 + DynamicMessage 解码 ---
    google::protobuf::DescriptorPool pool;
    check(build_pool(fds, pool), "Imu FDS 按顺序 BuildFile 成功");

    const google::protobuf::Descriptor* desc =
        pool.FindMessageTypeByName("sensor_msgs.msg.pb.Imu");
    check(desc != nullptr, "池中可按 schemaName 找到 sensor_msgs.msg.pb.Imu");

    if (desc != nullptr) {
        check(desc->field_count() >= 6,
              "Imu 描述符字段数合理（" +
                  std::to_string(desc->field_count()) + "）");

        google::protobuf::DynamicMessageFactory factory(&pool);
        std::unique_ptr<google::protobuf::Message> dyn(
            factory.GetPrototype(desc)->New());

        sensor_msgs::msg::pb::Imu imu;
        imu.mutable_header()->set_frame_id("imu");
        imu.mutable_angular_velocity()->set_x(1.5f);
        imu.mutable_linear_acceleration()->set_z(9.81f);
        const std::string payload = imu.SerializeAsString();

        check(dyn->ParseFromString(payload), "DynamicMessage 按 schema 解析 payload");

        const google::protobuf::Reflection* refl = dyn->GetReflection();
        const google::protobuf::FieldDescriptor* f_av =
            desc->FindFieldByName("angular_velocity");
        check(f_av != nullptr, "描述符含 angular_velocity 字段");
        if (f_av != nullptr) {
            const google::protobuf::Message& av = refl->GetMessage(*dyn, f_av);
            const google::protobuf::FieldDescriptor* f_x =
                av.GetDescriptor()->FindFieldByName("x");
            check(f_x != nullptr, "Vector3 描述符含 x 字段");
            if (f_x != nullptr) {
                // x 在 proto 里是 double（生成代码的 set_x 接受 float 会隐式转换），
                // 因此按 cpp_type 选择反射取值方法
                const double vx =
                    f_x->cpp_type() == google::protobuf::FieldDescriptor::CPPTYPE_DOUBLE
                        ? av.GetReflection()->GetDouble(av, f_x)
                        : static_cast<double>(av.GetReflection()->GetFloat(av, f_x));
                check(std::fabs(vx - 1.5) < 1e-9,
                      "反射读到 angular_velocity.x == 1.5");
            }
        }

        const google::protobuf::FieldDescriptor* f_hdr =
            desc->FindFieldByName("header");
        check(f_hdr != nullptr, "描述符含 header 字段（跨文件依赖）");
        if (f_hdr != nullptr) {
            const google::protobuf::Message& hdr = refl->GetMessage(*dyn, f_hdr);
            const google::protobuf::FieldDescriptor* f_fid =
                hdr.GetDescriptor()->FindFieldByName("frame_id");
            check(f_fid != nullptr &&
                      hdr.GetReflection()->GetString(hdr, f_fid) == "imu",
                  "反射读到 header.frame_id == \"imu\"（依赖类型可解析）");
        }
    }

    // --- 5. Odometry（依赖链更深） ---
    google::protobuf::FileDescriptorSet odom_fds;
    check(odom_fds.ParseFromString(schema_bytes<nav_msgs::msg::pb::Odometry>()),
          "Odometry FDS 可解析");
    google::protobuf::DescriptorPool odom_pool;
    check(build_pool(odom_fds, odom_pool), "Odometry FDS 按顺序 BuildFile 成功");
    check(odom_pool.FindMessageTypeByName("nav_msgs.msg.pb.Odometry") != nullptr,
          "池中可按 schemaName 找到 nav_msgs.msg.pb.Odometry");

    std::printf("[proto-schema] %d/%d checks passed\n", g_total - g_failed,
                g_total);
    if (g_failed != 0) {
        std::printf("[proto-schema] FAIL (%d failures)\n", g_failed);
        return 1;
    }
    std::printf("[proto-schema] PASS\n");
    return 0;
}

// ═══════════════════════════════════════════════════════════
// 入口
// ═══════════════════════════════════════════════════════════

int main(int argc, char** argv) {
    if (argc >= 2 && std::strcmp(argv[1], "json") == 0) {
        return run_json_tests();
    }
    if (argc >= 2 && std::strcmp(argv[1], "schema") == 0) {
        return run_schema_tests();
    }
    // 默认：全部
    const int r1 = run_json_tests();
    const int r2 = run_schema_tests();
    return (r1 == 0 && r2 == 0) ? 0 : 1;
}
