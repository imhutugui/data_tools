// datatools_cpp — proto → ROS2 CDR 编码器自检（proto_to_cdr + cdr_reader 双向）。
//
// 真值夹具来自 rosbags（Ternaris，与 Fast-CDR / ROS2 线格式兼容）序列化的字节，
// 生成脚本见 tests/gen_proto_to_cdr_refs.py —— 夹具是**外部真值**，不是自家编码器
// 自说自话，因此同时锁住两件事：
//   1. encode_to_cdr 产出的字节 = ROS2 认的字节（逐字节）；
//   2. decode_to_fields 能读回这些字节（回归：曾经的"结构级对齐"会让 NavSatStatus
//      这类首成员 1 字节的结构在奇数偏移处多垫 1 字节、后续字段全错位）。
//
// 子命令:
//   ./datatools_cpp_proto_to_cdr_test encode     # proto → CDR 逐字节比对
//   ./datatools_cpp_proto_to_cdr_test decode     # CDR → 字段值（真值回归）
//   ./datatools_cpp_proto_to_cdr_test roundtrip  # CDR → proto → CDR 闭环
//   ./datatools_cpp_proto_to_cdr_test            # 默认：依次全部
//
// 退出码: 0 全部通过；1 有失败。

#include <datatools_cpp/transform/generic/rosmsg_defs.hpp>
#include <datatools_cpp/transform/generic/cdr_reader.hpp>
#include <datatools_cpp/transform/generic/proto_fill.hpp>
#include <datatools_cpp/transform/generic/proto_to_cdr.hpp>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

#include <google/protobuf/message.h>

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

void check_num(double got, double want, const std::string& what,
               double tol = 1e-9) {
    ++g_total;
    if (!(std::fabs(got - want) <= tol)) {
        ++g_failed;
        std::fprintf(stderr, "  FAIL: %s\n    got : %g\n    want: %g\n",
                     what.c_str(), got, want);
    }
}

void check_bytes(const std::vector<uint8_t>& got,
                 const std::vector<uint8_t>& want, const std::string& what) {
    ++g_total;
    if (got == want) return;
    ++g_failed;
    size_t i = 0;
    while (i < got.size() && i < want.size() && got[i] == want[i]) ++i;
    std::fprintf(stderr,
                 "  FAIL: %s\n    首个差异 @%zu（got %zu 字节 / want %zu 字节）\n",
                 what.c_str(), i, got.size(), want.size());
}

// ---- 定位 msg_from_ros2 目录并写入 DATATOOLS_MSG_ROOT（同 test_generic.cpp）----
void setup_msg_root(int argc, char** argv) {
    // absolute() 必要：argv[0] 常是相对路径（./build/.../test），parent_path()
    // 链走到 "." 就断了，从子目录跑会误报“目录未找到”。
    std::filesystem::path cur = (argc > 0)
        ? std::filesystem::absolute(argv[0]).parent_path()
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

const datatools::transform::FieldValue* find_field(
    const datatools::transform::FieldValues& fv, const std::string& p) {
    for (const auto& f : fv) {
        if (f.dotted_path == p) return &f;
    }
    return nullptr;
}

using datatools::transform::FieldValue;
using datatools::transform::FieldValues;

FieldValue num(const std::string& path, double v) {
    FieldValue fv;
    fv.dotted_path = path;
    fv.number = v;
    return fv;
}

FieldValue str(const std::string& path, const std::string& s) {
    FieldValue fv;
    fv.dotted_path = path;
    fv.str = s;
    fv.is_string = true;
    return fv;
}

// ═══════════════════════════════════════════════════════════
// rosbags 真值夹具（由 tests/gen_proto_to_cdr_refs.py 生成，勿手改）
// ═══════════════════════════════════════════════════════════

// std_msgs/msg/Header — 基础：Time 嵌套 + string
// 共 20 字节（4B 封装头 + 16B 消息体）
const std::vector<uint8_t> ref_header = {
    0x00, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00,
    0x04, 0x00, 0x00, 0x00, 0x61, 0x62, 0x63, 0x00,
};

// sensor_msgs/msg/NavSatFix — ★判别用例：frame_id=gp(2字符) → NavSatStatus.int8 落在 body 偏移 15（奇数位）
// 共 125 字节（4B 封装头 + 121B 消息体）
const std::vector<uint8_t> ref_navsatfix = {
    0x00, 0x01, 0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0xC8, 0x00, 0x00, 0x00,
    0x03, 0x00, 0x00, 0x00, 0x67, 0x70, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x88, 0x85, 0x5A, 0xD3, 0xBC, 0xF3, 0x43, 0x40,
    0xFC, 0x18, 0x73, 0xD7, 0x12, 0x1A, 0x5D, 0x40, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x40, 0x49, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF0, 0x3F,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF0, 0x3F, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0xF0, 0x3F, 0x02,
};

// sensor_msgs/msg/Imu — 嵌套 Vector3/Quaternion + 3 组 float64[9]
// 共 324 字节（4B 封装头 + 320B 消息体）
const std::vector<uint8_t> ref_imu = {
    0x00, 0x01, 0x00, 0x00, 0x00, 0xF1, 0x53, 0x65, 0x2A, 0x00, 0x00, 0x00,
    0x09, 0x00, 0x00, 0x00, 0x69, 0x6D, 0x75, 0x5F, 0x6C, 0x69, 0x6E, 0x6B,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF0, 0x3F,
    0x7B, 0x14, 0xAE, 0x47, 0xE1, 0x7A, 0x84, 0x3F, 0x7B, 0x14, 0xAE, 0x47,
    0xE1, 0x7A, 0x84, 0x3F, 0x7B, 0x14, 0xAE, 0x47, 0xE1, 0x7A, 0x84, 0x3F,
    0x7B, 0x14, 0xAE, 0x47, 0xE1, 0x7A, 0x84, 0x3F, 0x7B, 0x14, 0xAE, 0x47,
    0xE1, 0x7A, 0x84, 0x3F, 0x7B, 0x14, 0xAE, 0x47, 0xE1, 0x7A, 0x84, 0x3F,
    0x7B, 0x14, 0xAE, 0x47, 0xE1, 0x7A, 0x84, 0x3F, 0x7B, 0x14, 0xAE, 0x47,
    0xE1, 0x7A, 0x84, 0x3F, 0x7B, 0x14, 0xAE, 0x47, 0xE1, 0x7A, 0x84, 0x3F,
    0x7B, 0x14, 0xAE, 0x47, 0xE1, 0x7A, 0x84, 0x3F, 0x7B, 0x14, 0xAE, 0x47,
    0xE1, 0x7A, 0x94, 0x3F, 0xB8, 0x1E, 0x85, 0xEB, 0x51, 0xB8, 0x9E, 0x3F,
    0xFC, 0xA9, 0xF1, 0xD2, 0x4D, 0x62, 0x50, 0x3F, 0xFC, 0xA9, 0xF1, 0xD2,
    0x4D, 0x62, 0x50, 0x3F, 0xFC, 0xA9, 0xF1, 0xD2, 0x4D, 0x62, 0x50, 0x3F,
    0xFC, 0xA9, 0xF1, 0xD2, 0x4D, 0x62, 0x50, 0x3F, 0xFC, 0xA9, 0xF1, 0xD2,
    0x4D, 0x62, 0x50, 0x3F, 0xFC, 0xA9, 0xF1, 0xD2, 0x4D, 0x62, 0x50, 0x3F,
    0xFC, 0xA9, 0xF1, 0xD2, 0x4D, 0x62, 0x50, 0x3F, 0xFC, 0xA9, 0xF1, 0xD2,
    0x4D, 0x62, 0x50, 0x3F, 0xFC, 0xA9, 0xF1, 0xD2, 0x4D, 0x62, 0x50, 0x3F,
    0x1F, 0x85, 0xEB, 0x51, 0xB8, 0x9E, 0x23, 0x40, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x2D, 0x43, 0x1C, 0xEB, 0xE2, 0x36, 0x1A, 0x3F, 0x2D, 0x43, 0x1C, 0xEB,
    0xE2, 0x36, 0x1A, 0x3F, 0x2D, 0x43, 0x1C, 0xEB, 0xE2, 0x36, 0x1A, 0x3F,
    0x2D, 0x43, 0x1C, 0xEB, 0xE2, 0x36, 0x1A, 0x3F, 0x2D, 0x43, 0x1C, 0xEB,
    0xE2, 0x36, 0x1A, 0x3F, 0x2D, 0x43, 0x1C, 0xEB, 0xE2, 0x36, 0x1A, 0x3F,
    0x2D, 0x43, 0x1C, 0xEB, 0xE2, 0x36, 0x1A, 0x3F, 0x2D, 0x43, 0x1C, 0xEB,
    0xE2, 0x36, 0x1A, 0x3F, 0x2D, 0x43, 0x1C, 0xEB, 0xE2, 0x36, 0x1A, 0x3F,
};

// nav_msgs/msg/Odometry — 三层嵌套 + 2×36 float64 covariance（SLAM 主用消息）
// 共 724 字节（4B 封装头 + 720B 消息体）
const std::vector<uint8_t> ref_odometry = {
    0x00, 0x01, 0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0xC8, 0x00, 0x00, 0x00,
    0x05, 0x00, 0x00, 0x00, 0x6F, 0x64, 0x6F, 0x6D, 0x00, 0x00, 0x00, 0x00,
    0x0A, 0x00, 0x00, 0x00, 0x62, 0x61, 0x73, 0x65, 0x5F, 0x6C, 0x69, 0x6E,
    0x6B, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x25, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0A, 0xC0,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xE0, 0x3F, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0xF0, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xB9, 0x3F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF0, 0x3F,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xB9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xC9, 0x3F, 0x9A, 0x99, 0x99, 0x99,
    0x99, 0x99, 0xC9, 0x3F,
};

// sensor_msgs/msg/PointCloud2 — 变长 uint8[] blob + repeated 子消息（含 enum 字段）
// 共 137 字节（4B 封装头 + 133B 消息体）
const std::vector<uint8_t> ref_pointcloud2 = {
    0x00, 0x01, 0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0xC8, 0x00, 0x00, 0x00,
    0x06, 0x00, 0x00, 0x00, 0x6C, 0x69, 0x64, 0x61, 0x72, 0x00, 0x00, 0x00,
    0x01, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00,
    0x02, 0x00, 0x00, 0x00, 0x78, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x07, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00,
    0x79, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00,
    0x01, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x69, 0x00, 0x00, 0x00,
    0x08, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x0C, 0x00, 0x00, 0x00, 0x18, 0x00, 0x00, 0x00,
    0x18, 0x00, 0x00, 0x00, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
    0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11, 0x12, 0x13,
    0x14, 0x15, 0x16, 0x17, 0x01,
};

// sensor_msgs/msg/LaserScan — float32 标量 + 变长 float32[]
// 共 80 字节（4B 封装头 + 76B 消息体）
const std::vector<uint8_t> ref_laserscan = {
    0x00, 0x01, 0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0xC8, 0x00, 0x00, 0x00,
    0x05, 0x00, 0x00, 0x00, 0x73, 0x63, 0x61, 0x6E, 0x00, 0x00, 0x00, 0x00,
    0xC3, 0xF5, 0x48, 0xC0, 0xC3, 0xF5, 0x48, 0x40, 0x0A, 0xD7, 0x23, 0x3C,
    0x6F, 0x12, 0x83, 0x3A, 0x0A, 0xD7, 0xA3, 0x3C, 0xCD, 0xCC, 0xCC, 0x3D,
    0x00, 0x00, 0xC8, 0x42, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC0, 0x3F,
    0x00, 0x00, 0x10, 0x40, 0x00, 0x00, 0x48, 0x40, 0x02, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x3F, 0x00, 0x00, 0x40, 0x3F,
};

// nav_msgs/msg/Path — repeated 子消息（元素内含嵌套 Header）
// 共 172 字节（4B 封装头 + 168B 消息体）
const std::vector<uint8_t> ref_path = {
    0x00, 0x01, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00,
    0x04, 0x00, 0x00, 0x00, 0x6D, 0x61, 0x70, 0x00, 0x02, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00,
    0x6D, 0x61, 0x70, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0xF0, 0x3F, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x04, 0x00, 0x00, 0x00, 0x6D, 0x61, 0x70, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0xF0, 0x3F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0xF0, 0x3F,
};

// tf2_msgs/msg/TFMessage — repeated TransformStamped + Transform 嵌套
// 共 92 字节（4B 封装头 + 88B 消息体）
const std::vector<uint8_t> ref_tfmessage = {
    0x00, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00,
    0x06, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x6D, 0x61, 0x70, 0x00,
    0x05, 0x00, 0x00, 0x00, 0x62, 0x61, 0x73, 0x65, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF8, 0x3F, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x04, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x40,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF0, 0x3F,
};

// sensor_msgs/msg/JointState — string[] 序列 + 空 float64[]（count=0）
// 共 96 字节（4B 封装头 + 92B 消息体）
const std::vector<uint8_t> ref_jointstate = {
    0x00, 0x01, 0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0xC8, 0x00, 0x00, 0x00,
    0x06, 0x00, 0x00, 0x00, 0x72, 0x6F, 0x62, 0x6F, 0x74, 0x00, 0x00, 0x00,
    0x02, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x6A, 0x6F, 0x69, 0x6E,
    0x74, 0x5F, 0x61, 0x00, 0x09, 0x00, 0x00, 0x00, 0x6A, 0x6F, 0x69, 0x6E,
    0x74, 0x5F, 0x62, 0x62, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF0, 0x3F, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x40, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x9A, 0x99, 0x99, 0x99, 0x99, 0x99, 0xB9, 0x3F, 0x00, 0x00, 0x00, 0x00,
};

// ---- 内嵌 .msg 定义（rosbags ROS2_Humble 语料生成，含依赖段）----
constexpr const char* kdef_header = R"====(
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
)====";

constexpr const char* kdef_navsatfix = R"====(
uint8 COVARIANCE_TYPE_UNKNOWN=0
uint8 COVARIANCE_TYPE_APPROXIMATED=1
uint8 COVARIANCE_TYPE_DIAGONAL_KNOWN=2
uint8 COVARIANCE_TYPE_KNOWN=3
std_msgs/Header header
sensor_msgs/NavSatStatus status
float64 latitude
float64 longitude
float64 altitude
float64[9] position_covariance
uint8 position_covariance_type
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
================================================================================
MSG: sensor_msgs/NavSatStatus
int8 STATUS_NO_FIX=-1
int8 STATUS_FIX=0
int8 STATUS_SBAS_FIX=1
int8 STATUS_GBAS_FIX=2
uint16 SERVICE_GPS=1
uint16 SERVICE_GLONASS=2
uint16 SERVICE_COMPASS=4
uint16 SERVICE_GALILEO=8
int8 status
uint16 service
)====";

constexpr const char* kdef_imu = R"====(
std_msgs/Header header
geometry_msgs/Quaternion orientation
float64[9] orientation_covariance
geometry_msgs/Vector3 angular_velocity
float64[9] angular_velocity_covariance
geometry_msgs/Vector3 linear_acceleration
float64[9] linear_acceleration_covariance
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
================================================================================
MSG: geometry_msgs/Quaternion
float64 x
float64 y
float64 z
float64 w
================================================================================
MSG: geometry_msgs/Vector3
float64 x
float64 y
float64 z
)====";

constexpr const char* kdef_odometry = R"====(
std_msgs/Header header
string child_frame_id
geometry_msgs/PoseWithCovariance pose
geometry_msgs/TwistWithCovariance twist
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
================================================================================
MSG: geometry_msgs/PoseWithCovariance
geometry_msgs/Pose pose
float64[36] covariance
================================================================================
MSG: geometry_msgs/Pose
geometry_msgs/Point position
geometry_msgs/Quaternion orientation
================================================================================
MSG: geometry_msgs/Point
float64 x
float64 y
float64 z
================================================================================
MSG: geometry_msgs/Quaternion
float64 x
float64 y
float64 z
float64 w
================================================================================
MSG: geometry_msgs/TwistWithCovariance
geometry_msgs/Twist twist
float64[36] covariance
================================================================================
MSG: geometry_msgs/Twist
geometry_msgs/Vector3 linear
geometry_msgs/Vector3 angular
================================================================================
MSG: geometry_msgs/Vector3
float64 x
float64 y
float64 z
)====";

constexpr const char* kdef_pointcloud2 = R"====(
std_msgs/Header header
uint32 height
uint32 width
sensor_msgs/PointField[] fields
bool is_bigendian
uint32 point_step
uint32 row_step
uint8[] data
bool is_dense
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
================================================================================
MSG: sensor_msgs/PointField
uint8 INT8=1
uint8 UINT8=2
uint8 INT16=3
uint8 UINT16=4
uint8 INT32=5
uint8 UINT32=6
uint8 FLOAT32=7
uint8 FLOAT64=8
string name
uint32 offset
uint8 datatype
uint32 count
)====";

constexpr const char* kdef_laserscan = R"====(
std_msgs/Header header
float32 angle_min
float32 angle_max
float32 angle_increment
float32 time_increment
float32 scan_time
float32 range_min
float32 range_max
float32[] ranges
float32[] intensities
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
)====";

constexpr const char* kdef_path = R"====(
std_msgs/Header header
geometry_msgs/PoseStamped[] poses
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
================================================================================
MSG: geometry_msgs/PoseStamped
std_msgs/Header header
geometry_msgs/Pose pose
================================================================================
MSG: geometry_msgs/Pose
geometry_msgs/Point position
geometry_msgs/Quaternion orientation
================================================================================
MSG: geometry_msgs/Point
float64 x
float64 y
float64 z
================================================================================
MSG: geometry_msgs/Quaternion
float64 x
float64 y
float64 z
float64 w
)====";

constexpr const char* kdef_tfmessage = R"====(
geometry_msgs/TransformStamped[] transforms
================================================================================
MSG: geometry_msgs/TransformStamped
std_msgs/Header header
string child_frame_id
geometry_msgs/Transform transform
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
================================================================================
MSG: geometry_msgs/Transform
geometry_msgs/Vector3 translation
geometry_msgs/Quaternion rotation
================================================================================
MSG: geometry_msgs/Vector3
float64 x
float64 y
float64 z
================================================================================
MSG: geometry_msgs/Quaternion
float64 x
float64 y
float64 z
float64 w
)====";

constexpr const char* kdef_jointstate = R"====(
std_msgs/Header header
string[] name
float64[] position
float64[] velocity
float64[] effort
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
)====";


// ═══════════════════════════════════════════════════════════
// 各夹具对应的字段值（与 gen 脚本取值一一对应；sparse 下标由 fill_message 补零）
// ═══════════════════════════════════════════════════════════

void check_eq(const std::string& got, const std::string& want,
              const std::string& what) {
    ++g_total;
    if (got != want) {
        ++g_failed;
        std::fprintf(stderr, "  FAIL: %s\n    got : %s\n    want: %s\n",
                     what.c_str(), got.c_str(), want.c_str());
    }
}

std::string blob_0_23() {
    std::string s;
    for (int i = 0; i < 24; ++i) s.push_back(static_cast<char>(i));
    return s;
}

FieldValues vals_header() {
    return {num("stamp.sec", 1), num("stamp.nanosec", 2), str("frame_id", "abc")};
}

FieldValues vals_navsatfix() {
    return {
        num("header.stamp.sec", 100), num("header.stamp.nanosec", 200),
        str("header.frame_id", "gp"),
        num("status.status", 1), num("status.service", 3),
        num("latitude", 39.9042), num("longitude", 116.4074), num("altitude", 50.5),
        num("position_covariance[0]", 1.0), num("position_covariance[4]", 1.0),
        num("position_covariance[8]", 1.0),
        num("position_covariance_type", 2),
    };
}

FieldValues vals_imu() {
    FieldValues v = {
        num("header.stamp.sec", 1700000000), num("header.stamp.nanosec", 42),
        str("header.frame_id", "imu_link"),
        num("orientation.w", 1.0),
        num("angular_velocity.x", 0.01), num("angular_velocity.y", 0.02),
        num("angular_velocity.z", 0.03),
        num("linear_acceleration.x", 9.81),
    };
    for (int i = 0; i < 9; ++i) {
        v.push_back(num("orientation_covariance[" + std::to_string(i) + "]", 0.01));
        v.push_back(
            num("angular_velocity_covariance[" + std::to_string(i) + "]", 0.001));
        v.push_back(num("linear_acceleration_covariance[" + std::to_string(i) + "]",
                        0.0001));
    }
    return v;
}

FieldValues vals_odometry() {
    FieldValues v = {
        num("header.stamp.sec", 100), num("header.stamp.nanosec", 200),
        str("header.frame_id", "odom"), str("child_frame_id", "base_link"),
        num("pose.pose.position.x", 10.5), num("pose.pose.position.y", -3.25),
        num("pose.pose.position.z", 0.5), num("pose.pose.orientation.w", 1.0),
        num("twist.twist.linear.x", 1.0), num("twist.twist.angular.z", 0.1),
    };
    for (int i = 0; i < 36; ++i) {
        v.push_back(num("pose.covariance[" + std::to_string(i) + "]", 0.1));
        v.push_back(num("twist.covariance[" + std::to_string(i) + "]", 0.2));
    }
    return v;
}

FieldValues vals_pointcloud2() {
    FieldValues v = {
        num("header.stamp.sec", 100), num("header.stamp.nanosec", 200),
        str("header.frame_id", "lidar"),
        num("height", 1), num("width", 2),
        str("fields[0].name", "x"), num("fields[0].offset", 0),
        num("fields[0].datatype", 7), num("fields[0].count", 1),
        str("fields[1].name", "y"), num("fields[1].offset", 4),
        num("fields[1].datatype", 7), num("fields[1].count", 1),
        str("fields[2].name", "i"), num("fields[2].offset", 8),
        num("fields[2].datatype", 2), num("fields[2].count", 1),
        num("is_bigendian", 0), num("point_step", 12), num("row_step", 24),
        str("data", blob_0_23()),
        num("is_dense", 1),
    };
    return v;
}

FieldValues vals_laserscan() {
    return {
        num("header.stamp.sec", 100), num("header.stamp.nanosec", 200),
        str("header.frame_id", "scan"),
        num("angle_min", -3.14), num("angle_max", 3.14),
        num("angle_increment", 0.01), num("time_increment", 0.001),
        num("scan_time", 0.02), num("range_min", 0.1), num("range_max", 100.0),
        num("ranges[0]", 1.5), num("ranges[1]", 2.25), num("ranges[2]", 3.125),
        num("intensities[0]", 0.5), num("intensities[1]", 0.75),
    };
}

FieldValues vals_path() {
    FieldValues v = {
        num("header.stamp.sec", 7), num("header.stamp.nanosec", 8),
        str("header.frame_id", "map"),
    };
    for (int i = 0; i < 2; ++i) {
        const std::string p = "poses[" + std::to_string(i) + "]";
        v.push_back(num(p + ".header.stamp.sec", i));
        v.push_back(str(p + ".header.frame_id", "map"));
        v.push_back(num(p + ".pose.position.x", static_cast<double>(i)));
        v.push_back(num(p + ".pose.orientation.w", 1.0));
    }
    return v;
}

FieldValues vals_tfmessage() {
    return {
        num("transforms[0].header.stamp.sec", 5),
        num("transforms[0].header.stamp.nanosec", 6),
        str("transforms[0].header.frame_id", "map"),
        str("transforms[0].child_frame_id", "base"),
        num("transforms[0].transform.translation.x", 1.5),
        num("transforms[0].transform.translation.y", 2.5),
        num("transforms[0].transform.translation.z", 3.5),
        num("transforms[0].transform.rotation.w", 1.0),
    };
}

FieldValues vals_jointstate() {
    return {
        num("header.stamp.sec", 100), num("header.stamp.nanosec", 200),
        str("header.frame_id", "robot"),
        str("name[0]", "joint_a"), str("name[1]", "joint_bb"),
        num("position[0]", 1.0), num("position[1]", 2.0),
        num("velocity[0]", 0.1),
        // effort 故意留空：变长序列 count=0 也要落到线上
    };
}

// ═══════════════════════════════════════════════════════════
// 用例表
// ═══════════════════════════════════════════════════════════

struct Case {
    const char* name;
    const char* pfn;         // proto full name
    const char* canonical;   // ROS2 规范类型名
    const char* def;         // 内嵌 .msg 定义（缺本地语料时兜底）
    const std::vector<uint8_t>* ref;
    std::function<FieldValues()> vals;
    std::function<void(const FieldValues&)> spot;  // decode 后抽查（可空）
};

const std::vector<Case>& cases() {
    static const std::vector<Case> cs = {
        {"Header", "std_msgs.msg.pb.Header", "std_msgs/msg/Header", kdef_header, &ref_header,
         vals_header,
         [](const FieldValues& fv) {
             const auto* f = find_field(fv, "frame_id");
             check(f != nullptr && f->is_string && f->str == "abc",
                   "decode Header frame_id==\"abc\"");
         }},

        // ★ 判别用例：frame_id 只有 2 字符 → NavSatStatus.int8 落在 body 偏移 15
        // （奇数位）。按"结构级对齐"实现会在这里多垫 1 字节，status 会读成 3、
        // service 读成 0 —— 真值（rosbags/Fast-CDR）是 status@15 / service@16。
        {"NavSatFix", "sensor_msgs.msg.pb.NavSatFix", "sensor_msgs/msg/NavSatFix",
         kdef_navsatfix, &ref_navsatfix, vals_navsatfix,
         [](const FieldValues& fv) {
             const auto* st = find_field(fv, "status.status");
             const auto* sv = find_field(fv, "status.service");
             check(st != nullptr && st->number == 1.0,
                   "decode NavSatFix status.status==1（奇数偏移，别垫字节）");
             check(sv != nullptr && sv->number == 3.0,
                   "decode NavSatFix status.service==3");
             const auto* lat = find_field(fv, "latitude");
             check(lat != nullptr, "decode NavSatFix latitude 存在");
             if (lat) check_num(lat->number, 39.9042, "decode NavSatFix latitude", 1e-9);
             const auto* c8 = find_field(fv, "position_covariance[8]");
             check(c8 != nullptr && c8->number == 1.0,
                   "decode NavSatFix position_covariance[8]==1");
         }},

        {"Imu", "sensor_msgs.msg.pb.Imu", "sensor_msgs/msg/Imu", kdef_imu, &ref_imu,
         vals_imu,
         [](const FieldValues& fv) {
             const auto* w = find_field(fv, "orientation.w");
             check(w != nullptr && w->number == 1.0, "decode Imu orientation.w==1");
             const auto* ax = find_field(fv, "angular_velocity.x");
             if (ax) check_num(ax->number, 0.01, "decode Imu angular_velocity.x");
             const auto* la = find_field(fv, "linear_acceleration.x");
             if (la) check_num(la->number, 9.81, "decode Imu linear_acceleration.x");
         }},

        {"Odometry", "nav_msgs.msg.pb.Odometry", "nav_msgs/msg/Odometry",
         kdef_odometry, &ref_odometry, vals_odometry,
         [](const FieldValues& fv) {
             const auto* x = find_field(fv, "pose.pose.position.x");
             if (x) check_num(x->number, 10.5, "decode Odometry pose.pose.position.x");
             const auto* az = find_field(fv, "twist.twist.angular.z");
             if (az) check_num(az->number, 0.1, "decode Odometry twist.twist.angular.z");
             const auto* c = find_field(fv, "twist.covariance[35]");
             if (c) check_num(c->number, 0.2, "decode Odometry twist.covariance[35]");
         }},

        {"PointCloud2", "sensor_msgs.msg.pb.PointCloud2",
         "sensor_msgs/msg/PointCloud2", kdef_pointcloud2, &ref_pointcloud2, vals_pointcloud2,
         [](const FieldValues& fv) {
             const auto* blob = find_field(fv, "data");
             check(blob != nullptr && blob->is_string && blob->str == blob_0_23(),
                   "decode PointCloud2 data==24B blob");
             const auto* n = find_field(fv, "fields[2].name");
             check(n != nullptr && n->str == "i", "decode PointCloud2 fields[2].name==\"i\"");
         }},

        {"LaserScan", "sensor_msgs.msg.pb.LaserScan", "sensor_msgs/msg/LaserScan",
         kdef_laserscan, &ref_laserscan, vals_laserscan,
         [](const FieldValues& fv) {
             // float32 容差 1e-6（float32 舍入）
             const auto* r = find_field(fv, "ranges[1]");
             if (r) check_num(r->number, 2.25, "decode LaserScan ranges[1]", 1e-6);
             const auto* a = find_field(fv, "angle_min");
             if (a) check_num(a->number, -3.14, "decode LaserScan angle_min", 1e-6);
         }},

        {"Path", "nav_msgs.msg.pb.Path", "nav_msgs/msg/Path", kdef_path, &ref_path,
         vals_path,
         [](const FieldValues& fv) {
             const auto* x = find_field(fv, "poses[1].pose.position.x");
             if (x) check_num(x->number, 1.0, "decode Path poses[1].pose.position.x");
             const auto* f = find_field(fv, "poses[0].header.frame_id");
             check(f != nullptr && f->str == "map", "decode Path poses[0] frame_id==\"map\"");
         }},

        {"TFMessage", "tf2_msgs.msg.pb.TFMessage", "tf2_msgs/msg/TFMessage",
         kdef_tfmessage, &ref_tfmessage, vals_tfmessage,
         [](const FieldValues& fv) {
             const auto* c = find_field(fv, "transforms[0].child_frame_id");
             check(c != nullptr && c->str == "base",
                   "decode TFMessage transforms[0].child_frame_id==\"base\"");
             const auto* z = find_field(fv, "transforms[0].transform.translation.z");
             if (z) check_num(z->number, 3.5, "decode TFMessage translation.z");
         }},

        {"JointState", "sensor_msgs.msg.pb.JointState", "sensor_msgs/msg/JointState",
         kdef_jointstate, &ref_jointstate, vals_jointstate,
         [](const FieldValues& fv) {
             const auto* n = find_field(fv, "name[1]");
             check(n != nullptr && n->str == "joint_bb",
                   "decode JointState name[1]==\"joint_bb\"（string[] 逐元素 4 对齐）");
             const auto* p = find_field(fv, "position[1]");
             if (p) check_num(p->number, 2.0, "decode JointState position[1]");
             check(find_field(fv, "effort[0]") == nullptr,
                   "decode JointState effort 为空序列（count=0 不吐元素）");
         }},
    };
    return cs;
}

// ═══════════════════════════════════════════════════════════
// 1. encode：proto → CDR，与 rosbags 真值逐字节比对
// ═══════════════════════════════════════════════════════════

// 类型树解析：本地 .msg 索引优先（装了语料的机器走真实路径），缺语料时用内嵌
// rosbags 定义兜底 —— 用例在任何机器上都真跑，不靠"跳过"混过。
bool resolve_case(const Case& c, datatools::transform::rosmsg::TypeTree& tree) {
    using datatools::transform::rosmsg::TypeTree;
    if (datatools::transform::rosmsg::resolve_type(c.canonical, "", tree)) return true;
    tree = TypeTree{};
    return datatools::transform::rosmsg::resolve_type(c.canonical, c.def, tree);
}

int run_encode_tests() {
    using namespace datatools::transform;
    for (const auto& c : cases()) {
        rosmsg::TypeTree tree;
        const bool ok = resolve_case(c, tree);
        check(ok, std::string(c.name) + ": resolve_type");
        if (!ok) continue;

        auto msg = new_message_by_name(c.pfn);
        check(msg != nullptr, std::string(c.name) + ": new_message_by_name");
        if (!msg) continue;
        check(fill_message(msg.get(), c.vals()),
              std::string(c.name) + ": fill_message 造 proto");

        std::vector<uint8_t> out;
        std::string err;
        const bool enc = proto_to_cdr(*msg, out, "", &err);
        check(enc, std::string(c.name) + ": proto_to_cdr（" + err + "）");
        if (!enc) continue;
        check_bytes(out, *c.ref,
                    std::string(c.name) + ": 字节与 rosbags/Fast-CDR 真值一致");
    }
    if (g_failed == 0) {
        std::printf("[encode] PASS (%d checks)\n", g_total);
        return 0;
    }
    std::fprintf(stderr, "[encode] FAIL (%d/%d)\n", g_failed, g_total);
    return 1;
}

// ═══════════════════════════════════════════════════════════
// 2. decode：真值字节 → 字段值（结构级对齐 bug 的回归网）
// ═══════════════════════════════════════════════════════════

int run_decode_tests() {
    using namespace datatools::transform;
    for (const auto& c : cases()) {
        rosmsg::TypeTree tree;
        const bool ok = resolve_case(c, tree);
        check(ok, std::string(c.name) + ": resolve_type");
        if (!ok) continue;

        FieldValues fv;
        check(decode_to_fields(c.ref->data(), c.ref->size(), tree, "cdr", fv),
              std::string(c.name) + ": decode 真值字节成功");
        check(!fv.empty(), std::string(c.name) + ": 解出非空字段集");
        if (c.spot) c.spot(fv);
    }
    if (g_failed == 0) {
        std::printf("[decode] PASS (%d checks)\n", g_total);
        return 0;
    }
    std::fprintf(stderr, "[decode] FAIL (%d/%d)\n", g_failed, g_total);
    return 1;
}

// ═══════════════════════════════════════════════════════════
// 3. roundtrip：真值 CDR → proto → CDR，闭环逐字节一致
// ═══════════════════════════════════════════════════════════

int run_roundtrip_tests() {
    using namespace datatools::transform;
    for (const auto& c : cases()) {
        rosmsg::TypeTree tree;
        const bool ok = resolve_case(c, tree);
        if (!ok) {
            check(false, std::string(c.name) + ": resolve_type");
            continue;
        }
        FieldValues fv;
        if (!decode_to_fields(c.ref->data(), c.ref->size(), tree, "cdr", fv)) {
            check(false, std::string(c.name) + ": decode 真值");
            continue;
        }
        auto msg = new_message_by_name(c.pfn);
        if (!msg) {
            check(false, std::string(c.name) + ": new_message_by_name");
            continue;
        }
        check(fill_message(msg.get(), fv), std::string(c.name) + ": fill proto");

        std::vector<uint8_t> out;
        std::string err;
        const bool enc = proto_to_cdr(*msg, out, "", &err);
        check(enc, std::string(c.name) + ": re-encode（" + err + "）");
        if (enc) {
            check_bytes(out, *c.ref,
                        std::string(c.name) + ": CDR→proto→CDR 闭环逐字节一致");
        }
    }
    if (g_failed == 0) {
        std::printf("[roundtrip] PASS (%d checks)\n", g_total);
        return 0;
    }
    std::fprintf(stderr, "[roundtrip] FAIL (%d/%d)\n", g_failed, g_total);
    return 1;
}

// ═══════════════════════════════════════════════════════════
// 4. 失败语义：不允许半截字节
// ═══════════════════════════════════════════════════════════

int run_failure_tests() {
    using namespace datatools::transform;

    // 类型名逆运算
    check_eq(rosmsg::canonical_type("sensor_msgs.msg.pb.Imu"),
             "sensor_msgs/msg/Imu", "canonical_type: Imu");
    check_eq(rosmsg::canonical_type("fast_lio.msg.pb.Pose6D"),
             "fast_lio/msg/Pose6D", "canonical_type: Pose6D");
    check_eq(rosmsg::canonical_type("sensor_msgs.msg.Imu"), "",
             "canonical_type: 无 .pb. 段 → 空");
    check_eq(rosmsg::canonical_type("sensor_msgs.srv.pb.AddTwoInts"), "",
             "canonical_type: 非 msg → 空");

    // 1) 类型漂移：proto 缺 .msg 里的字段 → false 且 out 不被写
    rosmsg::TypeTree imu_tree;
    check(rosmsg::resolve_type("sensor_msgs/msg/Imu", "", imu_tree),
          "fail: resolve Imu");
    auto header_msg = new_message_by_name("std_msgs.msg.pb.Header");
    check(header_msg != nullptr, "fail: new Header");
    std::vector<uint8_t> out = {0xAA};
    std::string err;
    check(!encode_to_cdr(*header_msg, imu_tree, out, &err),
          "fail: Header proto 对 Imu 类型树 → 缺字段返回 false");
    check(out == std::vector<uint8_t>{0xAA}, "fail: 失败时 out 保持不变（无半截数据）");
    check(!err.empty(), "fail: 失败带原因");

    // 2) 定长数组长度不符 → false（内联定义给一个 uint8[4]，proto data 是 24B）
    const char* fixed_def = "uint8[4] data\n";
    rosmsg::TypeTree fixed_tree;
    check(rosmsg::resolve_type("sensor_msgs/msg/PointCloud2", fixed_def, fixed_tree),
          "fail: resolve 内联 uint8[4] 定义");
    auto pc2 = new_message_by_name("sensor_msgs.msg.pb.PointCloud2");
    check(pc2 != nullptr, "fail: new PointCloud2");
    if (pc2) {
        check(fill_message(pc2.get(), {str("data", blob_0_23())}),
              "fail: 填 24B data");
        std::vector<uint8_t> out2;
        std::string err2;
        check(!encode_to_cdr(*pc2, fixed_tree, out2, &err2),
              "fail: 定长 uint8[4] 收到 24B → false");
        check(out2.empty(), "fail: 长度不符时 out 为空");
        std::printf("  原因: %s\n", err2.c_str());
    }

    // 3) 类型树缺根 → false
    rosmsg::TypeTree empty_tree;
    empty_tree.root = "nope/msg/Nope";
    std::vector<uint8_t> out3;
    check(!encode_to_cdr(*header_msg, empty_tree, out3, nullptr),
          "fail: 类型树缺根 → false");

    if (g_failed == 0) {
        std::printf("[failure] PASS (%d checks)\n", g_total);
        return 0;
    }
    std::fprintf(stderr, "[failure] FAIL (%d/%d)\n", g_failed, g_total);
    return 1;
}

}  // namespace

int main(int argc, char** argv) {
    setup_msg_root(argc, argv);
    const std::string mode = (argc > 1) ? argv[1] : "";

    int rc = 0;
    if (mode.empty() || mode == "encode") rc |= run_encode_tests();
    if (mode.empty() || mode == "decode") rc |= run_decode_tests();
    if (mode.empty() || mode == "roundtrip") rc |= run_roundtrip_tests();
    if (mode.empty() || mode == "failure") rc |= run_failure_tests();
    if (mode.empty() && rc == 0) {
        std::printf("ALL PASS ✅\n");
    }
    return rc;
}
