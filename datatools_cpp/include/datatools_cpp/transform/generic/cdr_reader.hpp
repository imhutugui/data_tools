// datatools_cpp — 通用 CDR / ROS1 解码器（对齐设计文档 docs/CPP_DESIGN.md §3.2）。
//
// 把 ros2msg(cdr) / ros1msg(ros1) 原始字节解码成中间表示 FieldValues。
// 与 Python datatools/transform/cdr_parser.py 现有的"逐类型手写"不同：本模块是
// **字段树驱动**的通用解码——只要 rosmsg::resolve_type 能给出完整的类型树闭包，
// 就能解码任意 .msg 类型（不依赖逐类型特判）。
//
// 字节序：CDR 与 ROS1 序列化为小端；所有目标平台（x86_64 / ARM64 的
// Windows / Linux / macOS）均为小端，故直接 memcpy 取值，无需字节翻转。
//
// ROS2 CDR 线格式：最前 4 字节是 OMG CDR 封装头（2 字节 encapsulation_id +
// 2 字节 options），真实消息体从第 4 字节开始。这与 mcap_ros2.CdrReader 行为一致
// （实测构造后 offset==4），故 decode_to_fields 在 encoding=="cdr" 时自动跳过这
// 4 字节——调用方传入**完整** CDR 线字节（与 ROS2 / MCAP 交付格式一致）。

#ifndef DATATOOLS_CPP_TRANSFORM_GENERIC_CDR_READER_HPP
#define DATATOOLS_CPP_TRANSFORM_GENERIC_CDR_READER_HPP

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "datatools_cpp/export.hpp"
#include "datatools_cpp/transform/generic/rosmsg_defs.hpp"

namespace datatools {
namespace transform {

/// 中间表示：字段路径 → 标量值。
/// 标量统一用 double 承载（float 窄化在 §3.3 fill 阶段做）；字符串单独存。
/// 数组元素用 `name[i]` 形式（fill 阶段据此索引 repeated 字段）。
struct FieldValue {
    std::string dotted_path;   // "header.stamp.sec" / "orientation.x" / "ranges[3]"
    double     number = 0;
    std::string str;
    bool       is_string = false;
};

using FieldValues = std::vector<FieldValue>;

/// 解码 ros2msg(cdr) 或 ros1msg(ros1) 原始字节 → 中间表示。
///
/// @param data / size   原始字节。CDR 为**完整**线格式（含 4 字节封装头）；
///                      ROS1 为紧凑格式（无头、无对齐、string 无结尾 \0）。
/// @param tree          由 rosmsg::resolve_type 解析出的类型树（含依赖闭包），
///                      root 为待解码类型。
/// @param message_encoding  "cdr" / "ros1"。
/// @param out           输出字段列表（**追加**，不清空；可多次调用累积到同一 out）。
/// @return true 成功；字节不足 / 结构不符 / 依赖类型缺失 → false（绝不产出半截数据）。
///
/// ⚠️ 与设计文档 §3.2 签名差异：入参是 TypeTree 而非单 MessageType——通用解码需要
///    依赖闭包来递归嵌套消息，单 MessageType 不足以驱动。
DATATOOLS_CPP_API bool decode_to_fields(const uint8_t* data, size_t size,
                                        const rosmsg::TypeTree& tree,
                                        std::string_view message_encoding,
                                        FieldValues& out);

}  // namespace transform
}  // namespace datatools

#endif  // DATATOOLS_CPP_TRANSFORM_GENERIC_CDR_READER_HPP
