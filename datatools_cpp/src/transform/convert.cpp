// datatools_cpp — 源消息 → 标准 ROS2 proto 转换实现。
//
// 与 Python 端 converters/livox_custommsg.py、converters/imu.py 输出对齐：
// 字段顺序、点步长、过滤规则、header.stamp 取值都逐项一致。

#include "datatools_cpp/transform/convert.hpp"

#include <cstring>

namespace datatools {
namespace transform {

namespace {

/// PointCloud2 点位步长（x,y,z,intensity,time 各 4 字节）。
constexpr uint32_t kPointStep = 20;
/// PointField.datatype: FLOAT32 = 7（sensor_msgs/PointField 常量）
constexpr uint32_t kDatatypeFloat32 = 7;

/// 追加一个 little-endian float32。
void append_f32(std::string& out, float value) {
    uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    out.push_back(static_cast<char>(bits & 0xFF));
    out.push_back(static_cast<char>((bits >> 8) & 0xFF));
    out.push_back(static_cast<char>((bits >> 16) & 0xFF));
    out.push_back(static_cast<char>((bits >> 24) & 0xFF));
}

/// 与 Python `_accept_point` 一致：滤掉 NaN 与 (0,0,0)。
bool accept_point(float x, float y, float z) {
    if (!(x == x && y == y && z == z)) {
        return false;
    }
    return !(x == 0.0f && y == 0.0f && z == 0.0f);
}

void set_stamp(int64_t stamp_ns, std_msgs::msg::pb::Header* header) {
    const int64_t sec = stamp_ns / 1000000000LL;
    int64_t nanosec = stamp_ns % 1000000000LL;
    if (nanosec < 0) {
        nanosec += 1000000000LL;
    }
    header->mutable_stamp()->set_sec(static_cast<int32_t>(sec));
    header->mutable_stamp()->set_nanosec(static_cast<uint32_t>(nanosec));
}

void add_field(sensor_msgs::msg::pb::PointCloud2& out, const char* name, uint32_t offset) {
    sensor_msgs::msg::pb::PointField* field = out.add_fields();
    field->set_name(name);
    field->set_offset(offset);
    field->set_datatype(kDatatypeFloat32);
    field->set_count(1);
}

}  // namespace

bool custom_msg_to_pointcloud2(const Ros1CustomMsg& msg,
                               sensor_msgs::msg::pb::PointCloud2& out) {
    std::string blob;
    blob.reserve(msg.points.size() * kPointStep);

    uint32_t kept = 0;
    for (const Ros1CustomPoint& p : msg.points) {
        if (!accept_point(p.x, p.y, p.z)) {
            continue;
        }
        append_f32(blob, p.x);
        append_f32(blob, p.y);
        append_f32(blob, p.z);
        append_f32(blob, static_cast<float>(p.reflectivity));
        // 与 Python 一致：offset_time 纳秒 → 秒（float32）
        append_f32(blob, static_cast<float>(static_cast<double>(p.offset_time_ns) * 1e-9));
        ++kept;
    }
    if (kept == 0) {
        return false;  // Python 端无有效点时不产出消息
    }

    out.Clear();
    set_stamp(msg.header.stamp_ns(), out.mutable_header());
    out.set_height(1);
    out.set_width(kept);
    out.set_is_bigendian(false);
    out.set_point_step(kPointStep);
    out.set_row_step(kPointStep * kept);
    out.set_data(blob);
    out.set_is_dense(true);
    add_field(out, "x", 0);
    add_field(out, "y", 4);
    add_field(out, "z", 8);
    add_field(out, "intensity", 12);
    add_field(out, "time", 16);
    return true;
}

void imu_to_proto(const Ros1Imu& msg, sensor_msgs::msg::pb::Imu& out) {
    out.Clear();
    set_stamp(msg.header.stamp_ns(), out.mutable_header());

    geometry_msgs::msg::pb::Vector3* ang = out.mutable_angular_velocity();
    ang->set_x(msg.wx);
    ang->set_y(msg.wy);
    ang->set_z(msg.wz);

    geometry_msgs::msg::pb::Vector3* acc = out.mutable_linear_acceleration();
    acc->set_x(msg.ax);
    acc->set_y(msg.ay);
    acc->set_z(msg.az);
}

}  // namespace transform
}  // namespace datatools
