// datatools_cpp — 源消息 → 标准 ROS2 proto 转换。
//
// 对应 Python 端 datatools/transform/converters/ 的两个转换器，输出必须与
// Python 端**逐字段一致**（两条链路产出的 protobuf 会被同一套 C++ 消费端读取）：
//
//   livox_custommsg.py  → sensor_msgs::msg::pb::PointCloud2
//       * 过滤 NaN 点与 (0,0,0) 点（Mid-360 空扫描点）
//       * 每点 20 字节 blob: x, y, z, intensity(=reflectivity), time(=offset_time 秒)
//       * fields = x/y/z/intensity/time，datatype=7(FLOAT32)，count=1
//       * height=1, point_step=20, row_step=20*width, is_dense=true
//       * header.stamp = 载荷内 Header 的传感器时间戳（frame_id 不填，与 Python 一致）
//
//   imu.py              → sensor_msgs::msg::pb::Imu
//       * header.stamp = 载荷内 Header 的传感器时间戳
//       * 只填 angular_velocity 与 linear_acceleration（协方差/姿态留空）

#ifndef DATATOOLS_CPP_TRANSFORM_CONVERT_HPP
#define DATATOOLS_CPP_TRANSFORM_CONVERT_HPP

#include "datatools_cpp/export.hpp"
#include "datatools_cpp/transform/ros1_decode.hpp"

#include "sensor_msgs/msg/Imu.pb.h"
#include "sensor_msgs/msg/PointCloud2.pb.h"

namespace datatools {
namespace transform {

/// 有效点数（过滤 NaN 与全零点之后）→ PointCloud2。无有效点返回 false。
DATATOOLS_CPP_API bool custom_msg_to_pointcloud2(const Ros1CustomMsg& msg,
                                                 sensor_msgs::msg::pb::PointCloud2& out);

/// 通用 CDR 解码产出的 livox_ros_driver2.msg.pb.CustomMsg → PointCloud2。
///
/// db3 / ros2 mcap 的 CustomMsg 走通用兜底（convert_generic）会产出**原类型**
/// proto，而下游传感器绑定声明的是 PointCloud2 —— 不转换就整条 topic 静默丢弃
/// （表现为"等首个主帧超时"）。语义与 Python `LivoxCustomMsgConverter` 一致：
/// 过滤 NaN / (0,0,0)，每点 20B 的 x/y/z/intensity/time。
/// 返回 false = 该消息没有有效点（或不是 CustomMsg），out 不变。
/// 用反射读字段，不 include 生成类，避免跨 DLL 的 typeinfo/vtable 坑。
DATATOOLS_CPP_API bool custom_msg_proto_to_pointcloud2(
    const google::protobuf::Message& msg,
    sensor_msgs::msg::pb::PointCloud2& out);

/// Imu → 标准 Imu proto。
DATATOOLS_CPP_API void imu_to_proto(const Ros1Imu& msg, sensor_msgs::msg::pb::Imu& out);

}  // namespace transform
}  // namespace datatools

#endif  // DATATOOLS_CPP_TRANSFORM_CONVERT_HPP
