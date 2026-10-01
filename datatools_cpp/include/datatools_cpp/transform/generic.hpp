// datatools_cpp — 通用转换生产链路入口（对应 docs/CPP_DESIGN.md §3.4 / §9）。
//
// 数据源层（mcap_reader / rosbag2_reader / rosbag1_reader 产出 RawMessage 之后）
// 调用 ConverterRegistry::convert() 得到动态 Message，随后 SerializeToString +
// publish_proto（复用现有发布端，零改动）。
//
// 语义对齐 Python datatools/transform/registry.py：
//   * 注册顺序 = 优先级；手写 fast path 在前，通用转换器兜底在最后。
//   * **命中不等于成功**：fast path 的 can() 为 true 只说明"认这个类型"，
//     实际转换失败（返回 false）时 registry 继续找下一个，最后落兜底。
//     （历史教训：命中即 return 会让兜底永远没机会，整条 topic 静默丢弃。）
//   * 所有转换器都失败 → 返回 false，并按 schema|topic 去重打一次 WARN
//     （10Hz topic 跑 10 分钟是 6000 条同样的告警，逐条打会把真日志埋掉）。
//
// ⚠️ 链接期契约（同 proto_fill.hpp）：registry 兜底按字符串名查任意 proto 类型，
// 消费方二进制必须 whole_archive 链入 datatools_protos
// （xmake: datatools_add_target 的 whole_archive_protos 开关）。

#ifndef DATATOOLS_CPP_TRANSFORM_GENERIC_HPP
#define DATATOOLS_CPP_TRANSFORM_GENERIC_HPP

#include "datatools_cpp/export.hpp"
#include "datatools_cpp/source/raw_message.hpp"
#include "datatools_cpp/transform/generic/proto_fill.hpp"  // new_message_by_name 等

#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace google {
namespace protobuf {
class Message;
}  // namespace protobuf
}  // namespace google

namespace datatools {
namespace transform {

// fast path 认领判据：true = "认这个类型"（不保证转换成功）。
using FastPathCan = bool (*)(std::string_view schema_name,
                             std::string_view message_encoding);
// fast path 转换：false = 失败（registry 继续尝试下一个 → 通用兜底）。
using FastPathFn = bool (*)(const source::RawMessage& in,
                            std::unique_ptr<google::protobuf::Message>& out);

/// 转换器路由注册表（对齐 Python ConverterRegistry）。
class DATATOOLS_CPP_API ConverterRegistry {
public:
    /// 注册顺序 = 优先级。
    void register_fast_path(FastPathCan can, FastPathFn fn);

    /// 注册内置手写 fast path（现有 2 个手写转换器降级为优先路径，实现不改）：
    ///   * livox_ros_driver2/CustomMsg（ros1）→ PointCloud2 proto
    ///   * sensor_msgs/Imu（ros1）→ Imu proto
    /// 其余（含 cdr 的同名类型）全部落通用兜底。
    void register_builtin_fast_paths();

    /// fast paths 依次尝试 → 通用兜底。返回 true 表示成功产出 out。
    /// 全部失败返回 false（out 保持空，不半填充）+ 按 schema|topic 去重 WARN。
    bool convert(const source::RawMessage& in,
                 std::unique_ptr<google::protobuf::Message>& out);

    /// 清掉告警去重记录（换数据源 / 重开 bag 时调用，对齐 Python clear_warned）。
    void clear_warned();

private:
    struct Entry {
        FastPathCan can = nullptr;
        FastPathFn fn = nullptr;
    };
    std::vector<Entry> fast_paths_;
    std::vector<std::string> warned_;  // 已告警的 schema|topic
};

/// 一句话入口：通用定义驱动转换（registry 的兜底本体，也可单独用）。
///
/// 内部依次：normalize schema_name → resolve_type
///（inline schema_definition 优先，本地 .msg 索引兜底）→ proto_full_name →
/// new_message_by_name → decode_to_fields → fill_message。
///
/// @return true 成功产出 out；false = 类型不支持（无 gencode）/ 无 msg 定义 /
///              解码失败 / 结构不兼容。**out 保持空，不半填充**。
DATATOOLS_CPP_API bool convert_generic(const source::RawMessage& in,
                                       std::unique_ptr<google::protobuf::Message>& out);

}  // namespace transform
}  // namespace datatools

#endif  // DATATOOLS_CPP_TRANSFORM_GENERIC_HPP
