// datatools_cpp — protobuf schema（FileDescriptorSet）工具。
//
// Foxglove / MCAP 里 protobuf channel 的 schema 约定：
//   schemaName      = 消息的 full name（如 "sensor_msgs.msg.pb.Imu"）
//   schemaEncoding  = "protobuf"
//   schema          = **序列化后的 google.protobuf.FileDescriptorSet**
//                     （Foxglove WebSocket 协议里为 base64 文本）
//
// Foxglove Studio 靠这个 schema 把 payload 解析成结构化数据；缺了它只能当
// 原始字节显示。这里提供生成 schema 的工具，WsPublisher::advertise_proto<T>()
// 内部就用它。
//
// 关键点：必须把消息的**全部（递归）依赖**一并放进 FileDescriptorSet，
// 否则解码端无法解析被 import 的类型（如 Imu → std_msgs.Header →
// builtin_interfaces.Time、geometry_msgs.Vector3/Quaternion）。
// 依赖按「被依赖的文件在前」的拓扑序排列，与 foxglove-sdk 生成代码一致，
// 也满足 google::protobuf::DescriptorPool::BuildFile 的加载顺序要求。
//
// 用法:
//
//     #include <datatools_cpp/proto_schema.hpp>
//     #include "sensor_msgs/msg/Imu.pb.h"
//
//     datatools::schema_name<sensor_msgs::msg::pb::Imu>();     // "sensor_msgs.msg.pb.Imu"
//     datatools::schema_bytes<sensor_msgs::msg::pb::Imu>();    // 序列化 FileDescriptorSet
//     datatools::schema_base64<sensor_msgs::msg::pb::Imu>();   // base64（WS advertise 用）

#ifndef DATATOOLS_CPP_PROTO_SCHEMA_HPP
#define DATATOOLS_CPP_PROTO_SCHEMA_HPP

#include <cstddef>
#include <cstdint>
#include <set>
#include <string>

#include <google/protobuf/descriptor.h>
#include <google/protobuf/descriptor.pb.h>

namespace datatools {

// ------------------------------------------------------------------
// base64
// ------------------------------------------------------------------

/// 标准 base64 编码（字母表 A-Za-z0-9+/，含 '=' 补齐）。
inline std::string base64_encode(const void* data, std::size_t size) {
    static const char kAlphabet[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    const auto* bytes = static_cast<const uint8_t*>(data);
    std::string out;
    out.reserve(((size + 2) / 3) * 4);
    std::size_t i = 0;
    for (; i + 3 <= size; i += 3) {
        const uint32_t v = (static_cast<uint32_t>(bytes[i]) << 16) |
                           (static_cast<uint32_t>(bytes[i + 1]) << 8) |
                           static_cast<uint32_t>(bytes[i + 2]);
        out.push_back(kAlphabet[(v >> 18) & 0x3F]);
        out.push_back(kAlphabet[(v >> 12) & 0x3F]);
        out.push_back(kAlphabet[(v >> 6) & 0x3F]);
        out.push_back(kAlphabet[v & 0x3F]);
    }
    const std::size_t rest = size - i;
    if (rest == 1) {
        const uint32_t v = static_cast<uint32_t>(bytes[i]) << 16;
        out.push_back(kAlphabet[(v >> 18) & 0x3F]);
        out.push_back(kAlphabet[(v >> 12) & 0x3F]);
        out.push_back('=');
        out.push_back('=');
    } else if (rest == 2) {
        const uint32_t v = (static_cast<uint32_t>(bytes[i]) << 16) |
                           (static_cast<uint32_t>(bytes[i + 1]) << 8);
        out.push_back(kAlphabet[(v >> 18) & 0x3F]);
        out.push_back(kAlphabet[(v >> 12) & 0x3F]);
        out.push_back(kAlphabet[(v >> 6) & 0x3F]);
        out.push_back('=');
    }
    return out;
}

inline std::string base64_encode(const std::string& data) {
    return base64_encode(data.data(), data.size());
}

// ------------------------------------------------------------------
// FileDescriptorSet
// ------------------------------------------------------------------

namespace proto_schema_detail {

/// 递归收集 file 及其依赖；先依赖后自身（拓扑序）。
inline void collect(const google::protobuf::FileDescriptor* file,
                    std::set<std::string>& seen,
                    google::protobuf::FileDescriptorSet& out) {
    // file->name() 的返回类型随 protobuf 版本变化：
    //   protobuf <= 3.x / 4.x : const std::string&
    //   protobuf >= 5.x       : absl::string_view
    // 后者传给 std::set<std::string>::insert 需要显式转换（std::string 的
    // string_view 构造函数是 explicit），MSVC 会直接报无法转换。
    // 显式构造 std::string 在两种版本下都成立。
    if (file == nullptr || !seen.insert(std::string(file->name())).second) {
        return;
    }
    for (int i = 0; i < file->dependency_count(); ++i) {
        collect(file->dependency(i), seen, out);
    }
    file->CopyTo(out.add_file());
}

}  // namespace proto_schema_detail

/// 消息描述符 → 序列化 FileDescriptorSet（含全部递归依赖，依赖在前）。
inline std::string schema_bytes(const google::protobuf::Descriptor* descriptor) {
    if (descriptor == nullptr) {
        return {};
    }
    google::protobuf::FileDescriptorSet set;
    std::set<std::string> seen;
    proto_schema_detail::collect(descriptor->file(), seen, set);
    return set.SerializeAsString();
}

/// 消息描述符 → base64(FileDescriptorSet)（Foxglove WS advertise 的 schema 字段）。
inline std::string schema_base64(const google::protobuf::Descriptor* descriptor) {
    return base64_encode(schema_bytes(descriptor));
}

/// 生成消息的 full name（Foxglove 的 schemaName）。
template <typename T>
std::string schema_name() {
    const google::protobuf::Descriptor* d = T::descriptor();
    // 同 collect()：protobuf >= 5.x 的 Descriptor::full_name() 返回 string_view
    // （旧版返回 const std::string&），直接 return 会被 MSVC 拒绝（构造函数 explicit）。
    return d == nullptr ? std::string() : std::string(d->full_name());
}

/// 序列化 FileDescriptorSet（含全部递归依赖）。
template <typename T>
std::string schema_bytes() {
    return schema_bytes(T::descriptor());
}

/// base64(FileDescriptorSet)。
template <typename T>
std::string schema_base64() {
    return base64_encode(schema_bytes<T>());
}

}  // namespace datatools

#endif  // DATATOOLS_CPP_PROTO_SCHEMA_HPP
