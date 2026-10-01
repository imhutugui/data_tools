// datatools_cpp — 通用转换第 5 步：Reflection fill（中间表示 → 动态 Message）。
//
// 对应 docs/CPP_DESIGN.md §3.3。把 decode_to_fields 产出的 FieldValues（dotted_path 中间表示）
// 通过 protobuf Reflection 写进由类型名动态构造的 Message。中途任一段结构不兼容 → 返回 false，
// **不允许半填充**（静默半截数据比丢一条更难查，对齐 Python _message_slot 整体失败）。
//
// ⚠️ 消费约定（链接期）：本模块通过 DescriptorPool::generated_pool()->
// FindMessageTypeByName() 在**运行时按字符串名**查找任意 proto 类型，不做任何链接期符号引用。
// 因此 gencode 必须被**全量链入最终镜像**，否则未被符号引用的 .pb.obj 会被链接器丢弃、
// 其静态描述符注册不执行，FindMessageTypeByName 返回 null（表现为 new_message_by_name
// 返回 nullptr）。实现上 gencode 在独立的 datatools_protos 静态库里，消费通用转换器的二进制
// 必须 whole_archive 该库（MSVC: /WHOLEARCHIVE:datatools_protos.lib；GCC/Clang:
// --whole-archive -ldatatools_protos --no-whole-archive）。xmake 侧见 datatools_add_target
// 的 whole_archive_protos 开关；手写转换器（显式 #include 并引用符号的类型）不受此限。

#ifndef DATATOOLS_CPP_TRANSFORM_GENERIC_PROTO_FILL_HPP
#define DATATOOLS_CPP_TRANSFORM_GENERIC_PROTO_FILL_HPP

#include <memory>
#include <string>
#include <string_view>

#include "datatools_cpp/export.hpp"
#include "datatools_cpp/transform/generic/cdr_reader.hpp"  // FieldValues

namespace google {
namespace protobuf {
class Message;
}  // namespace protobuf
}  // namespace google

namespace datatools {
namespace transform {

/// [2] 按 proto full name 动态构造 Message（gencode 必须已链接进程序）。
/// 返回 nullptr = 该类型没有对应 gencode（"不支持该类型"，对齐 Python proto_class_for 找不到）。
DATATOOLS_CPP_API std::unique_ptr<google::protobuf::Message>
new_message_by_name(std::string_view proto_full_name);

/// [5] 把解码出的中间表示写进 msg。任一段结构不兼容 → false（不允许半填充）。
/// 路径形如 "header.stamp.sec" / "orientation.x" / "data[0]"；标量统一走 number，
/// 字符串走 str（FieldValue.is_string）。
DATATOOLS_CPP_API bool fill_message(google::protobuf::Message* msg,
                                   const FieldValues& values);

/// 一条龙：[2] new_message_by_name → [4] decode_to_fields → [5] fill_message。
/// 入参 proto_full_name 已是映射好的（"sensor_msgs.msg.pb.Imu"），tree 由 resolve_type 拉好。
DATATOOLS_CPP_API bool convert_generic(std::string_view proto_full_name,
                                       const rosmsg::TypeTree& tree,
                                       const uint8_t* data, size_t size,
                                       std::string_view message_encoding,
                                       std::unique_ptr<google::protobuf::Message>& out);

}  // namespace transform
}  // namespace datatools

#endif  // DATATOOLS_CPP_TRANSFORM_GENERIC_PROTO_FILL_HPP
