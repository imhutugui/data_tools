// datatools_cpp — 通用 proto → ROS2 CDR 编码器（cdr_reader 的反向）。
//
// 与 Python 端"bag → proto"链路对称：那条路是 CDR → FieldValues → proto
// （decode_to_fields + fill_message），本模块补反向 proto → CDR，让订阅到的
// proto 消息能还原成**原始 ROS2 格式**字节（写 rosbag2 / 直接喂 ROS2 消费端）。
//
// 线格式：4 字节 OMG CDR 封装头（CDR_LE: 00 01 00 00）+ 小端消息体。字节布局
// 与 cdr_reader 逐规则对齐，且经 rosbags（Fast-CDR 兼容）参考夹具逐字节验证：
//
//   * 标量/字符串按**自身对齐**，padding 相对**流起点**计算；
//   * 嵌套消息是**透明**的 —— 入口不做"结构级对齐"（Fast-CDR / mcap_ros2 /
//     rosbags 三处实测一致，见 tests/test_proto_to_cdr.cpp 的 NavSatFix 夹具）；
//   * string = u32 长度（**含**结尾 \0）+ 内容 + \0；
//   * 变长序列 = u32 count + 元素（元素逐个按自身对齐）；定长数组无 count；
//   * uint8[]/byte[]/char[] = 裸字节块（变长带 u32 count，定长不带）。
//
// 失败语义对齐 fill_message 的"不允许半填充"：任一字段对不上（proto 缺同名字段、
// 类型树缺依赖、定长数组长度不符）→ 返回 false 且不写 out，绝不产出半截字节。

#ifndef DATATOOLS_CPP_TRANSFORM_GENERIC_PROTO_TO_CDR_HPP
#define DATATOOLS_CPP_TRANSFORM_GENERIC_PROTO_TO_CDR_HPP

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "datatools_cpp/export.hpp"
#include "datatools_cpp/transform/generic/rosmsg_defs.hpp"

namespace google {
namespace protobuf {
class Message;
}  // namespace protobuf
}  // namespace google

namespace datatools {
namespace transform {

/// 把 proto 消息按类型树序列化为 ROS2 CDR 线格式（含 4 字节封装头）。
///
/// @param msg  已填充的 proto 消息（字段名与 .msg 一一对应，同源 IDL）。
/// @param tree 由 rosmsg::resolve_type 拉好的类型树，root 为该消息的 ROS2
///             规范类型名（如 "sensor_msgs/msg/Imu"）。
/// @param out    输出线字节；失败时**保持不变**。
/// @param error  可选：失败原因（首个失败字段/依赖），供日志与测试断言。
/// @return true 成功。
DATATOOLS_CPP_API bool encode_to_cdr(const google::protobuf::Message& msg,
                                     const rosmsg::TypeTree& tree,
                                     std::vector<uint8_t>& out,
                                     std::string* error = nullptr);

/// 一条龙便捷入口：由 proto full name 反推 ROS2 规范类型名 → resolve_type →
/// encode_to_cdr。gencode 必须已链接进程序（与 convert_generic 同约束）。
///
/// @param inline_definition 容器内嵌定义文本（MCAP schema / ROS1 拼接格式）；
///                          没有（db3 等）传空，走本地 .msg 索引。
DATATOOLS_CPP_API bool proto_to_cdr(const google::protobuf::Message& msg,
                                    std::vector<uint8_t>& out,
                                    std::string_view inline_definition = {},
                                    std::string* error = nullptr);

}  // namespace transform
}  // namespace datatools

#endif  // DATATOOLS_CPP_TRANSFORM_GENERIC_PROTO_TO_CDR_HPP
