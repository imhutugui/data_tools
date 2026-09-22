// datatools_cpp — ROS1（ros1msg）消息解码。
//
// 与 Python 端 datatools/transform/cdr_parser.py 的 parse_ros1_imu /
// livox_custommsg.py 的 _parse_ros1 对应，遵循 ROS1 序列化规则：
//
//   * 小端、**紧凑无对齐**（无 4/8 字节 padding）
//   * string = uint32 长度 + UTF-8 字节
//   * 变长数组 = uint32 计数 + 元素；嵌套消息内联展开
//   * Header = uint32 seq + uint32 secs + uint32 nsecs + string frame_id
//
// 目前覆盖本项目用到的两种类型（Livox CustomMsg / sensor_msgs.Imu）。
// 任意类型的通用「定义驱动」解析（对应 Python 的 ros1_parser.py）未实现，
// 见 CPP_DESIGN.md 的分期计划。

#ifndef DATATOOLS_CPP_TRANSFORM_ROS1_DECODE_HPP
#define DATATOOLS_CPP_TRANSFORM_ROS1_DECODE_HPP

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "datatools_cpp/export.hpp"

namespace datatools {
namespace transform {

/// ROS1 std_msgs/Header。
struct Ros1Header {
    uint32_t seq = 0;
    uint32_t stamp_sec = 0;
    uint32_t stamp_nsec = 0;
    std::string frame_id;

    int64_t stamp_ns() const {
        return static_cast<int64_t>(stamp_sec) * 1000000000LL +
               static_cast<int64_t>(stamp_nsec);
    }
};

/// livox_ros_driver2/CustomPoint（线格式固定 19 字节/点）。
struct Ros1CustomPoint {
    uint32_t offset_time_ns = 0;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    uint8_t reflectivity = 0;
    uint8_t tag = 0;
    uint8_t line = 0;
};

/// livox_ros_driver2/CustomMsg。
struct Ros1CustomMsg {
    Ros1Header header;
    uint64_t timebase = 0;
    uint32_t point_num = 0;
    uint8_t lidar_id = 0;
    uint8_t rsvd[3] = {0, 0, 0};
    std::vector<Ros1CustomPoint> points;
};

/// sensor_msgs/Imu（只保留本项目消费的角速度/线加速度）。
struct Ros1Imu {
    Ros1Header header;
    double wx = 0.0, wy = 0.0, wz = 0.0;  // angular_velocity
    double ax = 0.0, ay = 0.0, az = 0.0;  // linear_acceleration
};

/// 解码 livox_ros_driver2/CustomMsg（紧凑 ROS1 布局）。数据不足返回 false。
///
/// 说明：本函数**忠实解码全部点**（不丢点）；NaN / 全零点过滤在转换层
/// `transform/convert.hpp` 中进行（与 Python 端产出的宽点云一致）。
DATATOOLS_CPP_API bool decode_custom_msg(const uint8_t* data, size_t size,
                                         Ros1CustomMsg& out);

/// 解码 sensor_msgs/Imu（紧凑 ROS1 布局）。数据不足返回 false。
DATATOOLS_CPP_API bool decode_imu(const uint8_t* data, size_t size, Ros1Imu& out);

}  // namespace transform
}  // namespace datatools

#endif  // DATATOOLS_CPP_TRANSFORM_ROS1_DECODE_HPP
