// datatools_cpp — 通用转换器自检：rosmsg_defs（类型解析）+ cdr_reader（通用解码）。
//
// 子命令:
//   ./datatools_cpp_generic_test rosmsg   # rosmsg 类型解析（parse/normalize/resolve/index）
//   ./datatools_cpp_generic_test cdr      # 通用 CDR / ROS1 解码
//   ./datatools_cpp_generic_test          # 默认：依次跑全部
//
// 退出码: 0 全部通过；1 有失败。

#include <datatools_cpp/transform/generic/rosmsg_defs.hpp>
#include <datatools_cpp/transform/generic/cdr_reader.hpp>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#include <google/protobuf/descriptor.h>
#include <google/protobuf/descriptor.pb.h>
#include <google/protobuf/dynamic_message.h>
#include <google/protobuf/message.h>

#include <datatools_cpp/transform/generic/proto_fill.hpp>

namespace {

int g_failed = 0;
int g_total = 0;

void check(bool ok, const std::string& what) {
    ++g_total;
    if (!ok) {
        ++g_failed;
        std::fprintf(stderr, "  FAIL: %s\n", what.c_str());
    }
}

void check_eq(const std::string& got, const std::string& want,
              const std::string& what = "") {
    ++g_total;
    if (got != want) {
        ++g_failed;
        std::fprintf(stderr, "  FAIL: %s\n    got : %s\n    want: %s\n",
                     what.c_str(), got.c_str(), want.c_str());
    }
}

void check_num(double got, double want, const std::string& what) {
    ++g_total;
    const double tol = 1e-9;
    if (!(std::fabs(got - want) <= tol)) {
        ++g_failed;
        std::fprintf(stderr, "  FAIL: %s\n    got : %g\n    want: %g\n",
                     what.c_str(), got, want);
    }
}

// ---- 定位 msg_from_ros2 目录并写入 DATATOOLS_MSG_ROOT ----
void setup_msg_root(int argc, char** argv) {
    std::filesystem::path cur = (argc > 0)
        ? std::filesystem::path(argv[0]).parent_path()
        : std::filesystem::current_path();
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
    std::fprintf(stderr, "  WARN: msg_from_ros2 目录未找到，索引相关测试可能失败\n");
}

// ---- 字段查找 ----
const datatools::transform::FieldValue* find_field(
    const datatools::transform::FieldValues& fv, const std::string& p) {
    for (const auto& f : fv) {
        if (f.dotted_path == p) return &f;
    }
    return nullptr;
}

// ═══════════════════════════════════════════════════════════
// Part 1: rosmsg 类型解析
// ═══════════════════════════════════════════════════════════

static int run_rosmsg_tests() {
    using namespace datatools::transform::rosmsg;

    // --- 1. 两处语法陷阱 + 注释 ---
    const char* txt =
        "float64 x 0\n"        // 陷阱1：第三列默认值是 0，字段名只能是 "x"
        "# this is a comment\n"
        "int32 y\n"
        "float64 FOO=1.0\n"     // 陷阱2：常量（= 紧跟标识符）
        "uint8[<=3] b\n";       // 陷阱2：有界数组含 =，但不是常量
    MessageType mt = parse_msg_text(txt, "test/msg/M");
    check(mt.fields.size() == 4, "parse 4 字段（含 1 常量）");

    const Field* fx = mt.find("x");
    check(fx != nullptr && fx->base == "float64" && !fx->is_constant,
          "字段 x：base=float64，非常量（陷阱1：名字不含默认值）");

    const Field* ffoo = mt.find("FOO");
    check(ffoo != nullptr && ffoo->is_constant && ffoo->constant == "1.0",
          "字段 FOO：常量，值 1.0（陷阱2：= 紧跟标识符）");

    const Field* fb = mt.find("b");
    check(fb != nullptr && fb->is_array && fb->array_len == -1 && fb->base == "uint8",
          "字段 b：有界数组 → 变长读法（陷阱2：含 = 但不是常量）");

    // --- 2. 类型名规范化 ---
    check_eq(normalize_ref("Header"), "std_msgs/msg/Header");
    check_eq(normalize_ref("sensor_msgs/Imu"), "sensor_msgs/msg/Imu");
    check_eq(normalize_ref("Time"), "builtin_interfaces/msg/Time");
    check_eq(normalize_ref("builtin_interfaces/Time"), "builtin_interfaces/msg/Time");
    check_eq(normalize_ref("geometry_msgs/Vector3"), "geometry_msgs/msg/Vector3");
    check_eq(normalize_ref("string"), "string");  // 标量原样

    // --- 3. proto full name ---
    check_eq(proto_full_name("sensor_msgs/msg/Imu"), "sensor_msgs.msg.pb.Imu");
    check_eq(proto_full_name("std_msgs/msg/Header"), "std_msgs.msg.pb.Header");
    check_eq(proto_full_name("garbage"), "");  // 非三段式 → 空

    // --- 4. resolve_type 依赖闭包（内联定义，不依赖索引）---
    const char* custom =
        "int32 seq\n"
        "string name\n"
        "uint8[4] data\n"
        "builtin_interfaces/Time stamp\n";
    TypeTree tree;
    check(resolve_type("mypkg/msg/Custom", custom, tree),
          "resolve_type 内联 Custom");
    check(tree.defs.count("mypkg/msg/Custom") > 0, "tree 含根 Custom");
    check(tree.defs.count("builtin_interfaces/msg/Time") > 0,
          "tree 含依赖闭包 builtin Time");

    // --- 5. 真实索引 + 内置 Time 兜底（Header 依赖本地文件 + builtin）---
    TypeTree hdr;
    check(resolve_type("std_msgs/msg/Header", "", hdr),
          "resolve_type Header（来自本地索引）");
    check(hdr.defs.count("std_msgs/msg/Header") > 0, "tree 含 Header");
    check(hdr.defs.count("builtin_interfaces/msg/Time") > 0,
          "tree 含内置 Time（Header.stamp 依赖闭包）");

    if (g_failed == 0) {
        std::printf("[rosmsg] PASS (%d checks)\n", g_total);
        return 0;
    }
    std::fprintf(stderr, "[rosmsg] FAIL (%d/%d)\n", g_failed, g_total);
    return 1;
}

// ═══════════════════════════════════════════════════════════
// Part 2: 通用 CDR / ROS1 解码
// ═══════════════════════════════════════════════════════════

static int run_cdr_tests() {
    using namespace datatools::transform;
    using namespace datatools::transform::rosmsg;

    const char* custom =
        "int32 seq\n"
        "string name\n"
        "uint8[4] data\n"
        "builtin_interfaces/Time stamp\n";

    // --- 2a. CDR 解码（含 4 字节封装头 + 对齐 padding + 字符串结尾 \0）---
    // 手工按 OMG CDR 规则拼接（小端），布局见 build 注释。
    const std::vector<uint8_t> cdr = {
        0x00, 0x01, 0x00, 0x00,   // CDR1 封装头（解码器跳过）
        0x07, 0x00, 0x00, 0x00,   // seq = 7
        0x03, 0x00, 0x00, 0x00,   // name 长度 = 3（CDR 含结尾 \0）
        'h',  'i',  0x00,         // "hi" + \0
        0x01, 0x02, 0x03, 0x04,   // data[4] = [1,2,3,4]
        0x00,                     // 对齐 stamp（align 4）的 padding
        0x64, 0x00, 0x00, 0x00,   // stamp.sec = 100
        0xC8, 0x00, 0x00, 0x00};  // stamp.nanosec = 200

    TypeTree ctree;
    check(resolve_type("mypkg/msg/Custom", custom, ctree), "CDR: resolve Custom");
    FieldValues fv;
    check(decode_to_fields(cdr.data(), cdr.size(), ctree, "cdr", fv),
          "CDR: decode 成功");
    if (g_failed == 0) {
        check_num(find_field(fv, "seq")->number, 7.0, "CDR seq==7");
        const FieldValue* name = find_field(fv, "name");
        check(name != nullptr && name->is_string && name->str == "hi",
              "CDR name==\"hi\"（字符串，含结尾 \\0 已剥离）");
        // uint8[N] 整体读成 bytes（对齐 Python: rosidl uint8[]→proto bytes）
        const FieldValue* blob = find_field(fv, "data");
        check(blob != nullptr && blob->is_string &&
                  blob->str == std::string("\x01\x02\x03\x04", 4),
              "CDR data==bytes{01 02 03 04}（uint8[N] 整体成 bytes）");
        check_num(find_field(fv, "stamp.sec")->number, 100.0, "CDR stamp.sec==100");
        check_num(find_field(fv, "stamp.nanosec")->number, 200.0, "CDR stamp.nanosec==200");
    }

    // --- 2b. ROS1 解码（紧凑、无头、无对齐、string 无结尾 \0）---
    const std::vector<uint8_t> ros1 = {
        0x07, 0x00, 0x00, 0x00,   // seq = 7
        0x02, 0x00, 0x00, 0x00,   // name 长度 = 2
        'h',  'i',                // "hi"（无 \0）
        0x01, 0x02, 0x03, 0x04,   // data[4] = [1,2,3,4]
        0x64, 0x00, 0x00, 0x00,   // stamp.sec = 100
        0xC8, 0x00, 0x00, 0x00};  // stamp.nanosec = 200

    FieldValues fv1;
    check(decode_to_fields(ros1.data(), ros1.size(), ctree, "ros1", fv1),
          "ROS1: decode 成功");
    if (g_failed == 0) {
        check_num(find_field(fv1, "seq")->number, 7.0, "ROS1 seq==7");
        const FieldValue* name1 = find_field(fv1, "name");
        check(name1 != nullptr && name1->str == "hi", "ROS1 name==\"hi\"");
        const FieldValue* blob1 = find_field(fv1, "data");
        check(blob1 != nullptr && blob1->is_string &&
                  blob1->str == std::string("\x01\x02\x03\x04", 4),
              "ROS1 data==bytes{01 02 03 04}（uint8[N] 整体成 bytes）");
        check_num(find_field(fv1, "stamp.sec")->number, 100.0, "ROS1 stamp.sec==100");
    }

    // --- 2c. 真实 Header（来自本地索引）解码 ---
    const std::vector<uint8_t> hdr_cdr = {
        0x00, 0x01, 0x00, 0x00,   // 封装头
        0x01, 0x00, 0x00, 0x00,   // stamp.sec = 1
        0x02, 0x00, 0x00, 0x00,   // stamp.nanosec = 2
        0x04, 0x00, 0x00, 0x00,   // frame_id 长度 = 4（CDR 含结尾 \0）
        'a',  'b',  'c',  0x00};  // "abc\0"

    TypeTree htree;
    check(resolve_type("std_msgs/msg/Header", "", htree), "Header: resolve");
    FieldValues fv2;
    check(decode_to_fields(hdr_cdr.data(), hdr_cdr.size(), htree, "cdr", fv2),
          "Header: CDR decode 成功");
    if (g_failed == 0) {
        check_num(find_field(fv2, "stamp.sec")->number, 1.0, "Header stamp.sec==1");
        check_num(find_field(fv2, "stamp.nanosec")->number, 2.0, "Header stamp.nanosec==2");
        const FieldValue* fid = find_field(fv2, "frame_id");
        check(fid != nullptr && fid->str == "abc", "Header frame_id==\"abc\"");
    }

    // --- 2d. 字节不足 → 返回 false（不静默）---
    FieldValues fv3;
    check(!decode_to_fields(cdr.data(), 10, ctree, "cdr", fv3),
          "CDR: 截断输入返回 false");

    if (g_failed == 0) {
        std::printf("[cdr] PASS (%d checks)\n", g_total);
        return 0;
    }
    std::fprintf(stderr, "[cdr] FAIL (%d/%d)\n", g_failed, g_total);
    return 1;
}

// ═════════════════════════════════════════════════════════
// Part 3: Reflection fill（中间表示 → 动态 Message）
// ═════════════════════════════════════════════════════════

// 按 dotted_path 下钻到叶子字段描述（中间段必须是 message）。
static const google::protobuf::FieldDescriptor* resolve_leaf(
    const google::protobuf::Message* root, const std::string& path,
    const google::protobuf::Message*& leaf_msg) {
    leaf_msg = root;
    std::string cur;
    std::vector<std::string> parts;
    for (char ch : path) {
        if (ch == '.') {
            if (!cur.empty()) { parts.push_back(cur); cur.clear(); }
        } else {
            cur += ch;
        }
    }
    if (!cur.empty()) parts.push_back(cur);
    for (size_t i = 0; i + 1 < parts.size(); ++i) {
        const auto* fd = leaf_msg->GetDescriptor()->FindFieldByName(parts[i]);
        if (!fd || fd->cpp_type() != google::protobuf::FieldDescriptor::CPPTYPE_MESSAGE)
            return nullptr;
        leaf_msg = &leaf_msg->GetReflection()->GetMessage(*leaf_msg, fd);
    }
    return leaf_msg->GetDescriptor()->FindFieldByName(parts.back());
}

static int32_t read_i32(const google::protobuf::Message* m, const std::string& p) {
    const google::protobuf::Message* lm = nullptr;
    const auto* fd = resolve_leaf(m, p, lm);
    return lm->GetReflection()->GetInt32(*lm, fd);
}
static uint32_t read_u32(const google::protobuf::Message* m, const std::string& p) {
    const google::protobuf::Message* lm = nullptr;
    const auto* fd = resolve_leaf(m, p, lm);
    return lm->GetReflection()->GetUInt32(*lm, fd);
}
static std::string read_str(const google::protobuf::Message* m, const std::string& p) {
    const google::protobuf::Message* lm = nullptr;
    const auto* fd = resolve_leaf(m, p, lm);
    return lm->GetReflection()->GetString(*lm, fd);
}

static int run_fill_tests() {
    using namespace datatools::transform;

    // --- 3a. 真实链路：Header CDR 解码 → fill 进 std_msgs.msg.pb.Header ---
    const std::vector<uint8_t> hdr_cdr = {
        0x00, 0x01, 0x00, 0x00,   // 封装头
        0x01, 0x00, 0x00, 0x00,   // stamp.sec = 1
        0x02, 0x00, 0x00, 0x00,   // stamp.nanosec = 2
        0x04, 0x00, 0x00, 0x00,   // frame_id 长度 = 4（CDR 含结尾 \0）
        'a',  'b',  'c',  0x00};  // "abc\0"

    rosmsg::TypeTree htree;
    check(rosmsg::resolve_type("std_msgs/msg/Header", "", htree), "fill: Header resolve");
    std::string pfn = rosmsg::proto_full_name("std_msgs/msg/Header");
    check(pfn == "std_msgs.msg.pb.Header", "fill: Header proto full name");

    std::unique_ptr<google::protobuf::Message> out;
    check(convert_generic(pfn, htree, hdr_cdr.data(), hdr_cdr.size(), "cdr", out),
          "fill: convert_generic 成功");
    if (out) {
        check(read_i32(out.get(), "stamp.sec") == 1, "fill: Header stamp.sec==1");
        check(read_u32(out.get(), "stamp.nanosec") == 2, "fill: Header stamp.nanosec==2");
        check(read_str(out.get(), "frame_id") == "abc", "fill: Header frame_id==\"abc\"");
    }

    // --- 3b. 运行时 DynamicMessage：覆盖 repeated scalar / string / message 路径 ---
    google::protobuf::FileDescriptorProto fdp;
    fdp.set_name("fill_test.proto");
    auto* msgd = fdp.add_message_type();
    msgd->set_name("Msg");
    auto* f_arr = msgd->add_field();
    f_arr->set_name("arr"); f_arr->set_number(1);
    f_arr->set_label(google::protobuf::FieldDescriptorProto::LABEL_REPEATED);
    f_arr->set_type(google::protobuf::FieldDescriptorProto::TYPE_INT32);
    auto* f_name = msgd->add_field();
    f_name->set_name("name"); f_name->set_number(2);
    f_name->set_label(google::protobuf::FieldDescriptorProto::LABEL_OPTIONAL);
    f_name->set_type(google::protobuf::FieldDescriptorProto::TYPE_STRING);
    auto* inner = fdp.add_message_type();
    inner->set_name("Inner");
    auto* f_x = inner->add_field();
    f_x->set_name("x"); f_x->set_number(1);
    f_x->set_label(google::protobuf::FieldDescriptorProto::LABEL_OPTIONAL);
    f_x->set_type(google::protobuf::FieldDescriptorProto::TYPE_INT32);
    auto* f_inners = msgd->add_field();
    f_inners->set_name("inners"); f_inners->set_number(3);
    f_inners->set_label(google::protobuf::FieldDescriptorProto::LABEL_REPEATED);
    f_inners->set_type(google::protobuf::FieldDescriptorProto::TYPE_MESSAGE);
    f_inners->set_type_name("Inner");

    google::protobuf::DescriptorPool pool;
    const auto* file_d = pool.BuildFile(fdp);
    check(file_d != nullptr, "fill: DynamicMessage schema 构建成功");
    const auto* d = file_d ? file_d->FindMessageTypeByName("Msg") : nullptr;
    if (d) {
        google::protobuf::DynamicMessageFactory dmf;
        const auto* proto = dmf.GetPrototype(d);
        std::unique_ptr<google::protobuf::Message> m(proto->New());
        FieldValues fv;
        for (int i = 0; i < 3; ++i) {
            FieldValue e; e.dotted_path = "arr[" + std::to_string(i) + "]";
            e.number = static_cast<double>(i + 1); fv.push_back(e);
        }
        FieldValue s; s.dotted_path = "name"; s.str = "hi"; s.is_string = true;
        fv.push_back(s);
        FieldValue ix; ix.dotted_path = "inners[0].x"; ix.number = 5.0;
        fv.push_back(ix);

        check(fill_message(m.get(), fv), "fill: DynamicMessage fill 成功");
        const auto* fd_arr = m->GetDescriptor()->FindFieldByName("arr");
        const auto* fd_name = m->GetDescriptor()->FindFieldByName("name");
        const auto* fd_inners = m->GetDescriptor()->FindFieldByName("inners");
        const auto* r = m->GetReflection();
        check(r->FieldSize(*m, fd_arr) == 3, "fill: arr 长度==3");
        check(r->GetRepeatedInt32(*m, fd_arr, 0) == 1 &&
              r->GetRepeatedInt32(*m, fd_arr, 2) == 3, "fill: arr 元素值正确");
        check(r->GetString(*m, fd_name) == "hi", "fill: name==\"hi\"");
        check(r->FieldSize(*m, fd_inners) == 1, "fill: inners 长度==1");
        check(r->GetRepeatedMessage(*m, fd_inners, 0)
                  .GetReflection()
                  ->GetInt32(r->GetRepeatedMessage(*m, fd_inners, 0),
                             r->GetRepeatedMessage(*m, fd_inners, 0)
                                 .GetDescriptor()->FindFieldByName("x")) == 5,
              "fill: inners[0].x==5");
    }

    if (g_failed == 0) {
        std::printf("[fill] PASS (%d checks)\n", g_total);
        return 0;
    }
    std::fprintf(stderr, "[fill] FAIL (%d/%d)\n", g_failed, g_total);
    return 1;
}

}  // namespace

int main(int argc, char** argv) {
    setup_msg_root(argc, argv);
    if (argc >= 2 && std::strcmp(argv[1], "rosmsg") == 0) {
        return run_rosmsg_tests();
    }
    if (argc >= 2 && std::strcmp(argv[1], "cdr") == 0) {
        return run_cdr_tests();
    }
    if (argc >= 2 && std::strcmp(argv[1], "fill") == 0) {
        return run_fill_tests();
    }
    const int r1 = run_rosmsg_tests();
    const int r2 = run_cdr_tests();
    const int r3 = run_fill_tests();
    return (r1 == 0 && r2 == 0 && r3 == 0) ? 0 : 1;
}
