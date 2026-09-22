// datatools_cpp — ROS1（ros1msg）消息解码实现。
//
// 布局逐字段对齐 Python 参考实现：
//   livox_custommsg.py::_parse_ros1 与 cdr_parser.py::parse_ros1_imu

#include "datatools_cpp/transform/ros1_decode.hpp"

#include <algorithm>

#include "datatools_cpp/detail/bytes.hpp"

namespace datatools {
namespace transform {

namespace {

using detail::Cursor;

/// 读 ROS1 Header：seq / secs / nsecs / frame_id（紧凑，无对齐）。
bool read_header(Cursor& cur, Ros1Header& out) {
    uint32_t frame_len = 0;
    if (!cur.read_u32(out.seq) || !cur.read_u32(out.stamp_sec) ||
        !cur.read_u32(out.stamp_nsec) || !cur.read_u32(frame_len)) {
        return false;
    }
    if (!cur.need(frame_len)) {
        return false;
    }
    out.frame_id.assign(reinterpret_cast<const char*>(cur.data + cur.off), frame_len);
    cur.off += frame_len;
    return true;
}

}  // namespace

bool decode_custom_msg(const uint8_t* data, size_t size, Ros1CustomMsg& out) {
    if (data == nullptr || size < 4) {
        return false;
    }
    Cursor cur(data, size);
    uint32_t count = 0;

    if (!read_header(cur, out.header)) {
        return false;
    }
    if (!cur.read_u64(out.timebase) || !cur.read_u32(out.point_num) ||
        !cur.read_u8(out.lidar_id) || !cur.skip(3)) {  // rsvd[3]
        return false;
    }
    if (!cur.read_u32(count)) {
        return false;
    }

    // Python: n = min(point_num, count) if point_num else count
    size_t n = out.point_num != 0 ? std::min<size_t>(out.point_num, count) : count;
    constexpr size_t kStride = 19;  // u32 offset_time + 3×f32 + 3×u8
    if (cur.off + n * kStride > cur.size) {
        n = (cur.size - cur.off) / kStride;
    }

    out.points.clear();
    out.points.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        Cursor pc(cur.data + cur.off + i * kStride, kStride);
        Ros1CustomPoint p;
        if (!pc.read_u32(p.offset_time_ns) || !pc.read_f32(p.x) || !pc.read_f32(p.y) ||
            !pc.read_f32(p.z) || !pc.read_u8(p.reflectivity) || !pc.read_u8(p.tag) ||
            !pc.read_u8(p.line)) {
            break;
        }
        out.points.push_back(p);
    }
    return !out.points.empty();
}

bool decode_imu(const uint8_t* data, size_t size, Ros1Imu& out) {
    if (data == nullptr || size < 16) {
        return false;
    }
    Cursor cur(data, size);

    if (!read_header(cur, out.header)) {
        return false;
    }
    // orientation: 4 × float64；orientation_covariance: 9 × float64
    if (!cur.skip(4 * 8 + 9 * 8)) {
        return false;
    }
    if (!cur.read_f64(out.wx) || !cur.read_f64(out.wy) || !cur.read_f64(out.wz)) {
        return false;
    }
    if (!cur.skip(9 * 8)) {  // angular_velocity_covariance
        return false;
    }
    if (!cur.read_f64(out.ax) || !cur.read_f64(out.ay) || !cur.read_f64(out.az)) {
        return false;
    }
    return true;
}

}  // namespace transform
}  // namespace datatools
