// datatools_cpp — 通用转换生产链路入口实现（generic.hpp / §3.4 / §9）。
//
// convert_generic = 类型名映射 → resolve_type → new_message_by_name →
// decode_to_fields → fill_message 一条龙；ConverterRegistry = fast path
// 优先 + 通用兜底 + "命中不等于成功" + 告警按 schema|topic 去重（lpp）。

#include "datatools_cpp/transform/generic.hpp"

#include <datatools_logging.hpp>

#include "datatools_cpp/transform/convert.hpp"
#include "datatools_cpp/transform/ros1_decode.hpp"

#include <utility>

namespace datatools {
namespace transform {

// ═══════════════════════════════════════════════════════════
// convert_generic（通用兜底本体）
// ═══════════════════════════════════════════════════════════

bool convert_generic(const source::RawMessage& in,
                     std::unique_ptr<google::protobuf::Message>& out) {
    // 1. schema 名规范化（ROS1 "pkg/Type" 与 ROS2 "pkg/msg/Type" → canonical）
    const std::string schema =
        rosmsg::normalize_schema_name(in.schema_name);
    if (schema.empty()) return false;

    // 2. 解析类型树：inline schema_definition 优先（mcap 有内联定义），
    //    否则本地 .msg 索引兜底（db3 不存定义——R8 已知约束）。
    rosmsg::TypeTree tree;
    if (!rosmsg::resolve_type(schema, in.schema_definition, tree)) return false;

    // 3. 类型名映射 + 动态构造（无 gencode = "不支持该类型"）。
    const std::string pfn = rosmsg::proto_full_name(schema);
    auto msg = new_message_by_name(pfn);
    if (!msg) return false;

    // 4. 通用解码（cdr / ros1）→ 5. Reflection fill。
    FieldValues fv;
    if (!decode_to_fields(in.data, in.size, tree, in.message_encoding, fv)) {
        return false;
    }
    if (!fill_message(msg.get(), fv)) return false;  // 不半填充
    out = std::move(msg);
    return true;
}

// ═══════════════════════════════════════════════════════════
// 内置 fast path：现有 2 个手写转换器（ROS1 Livox CustomMsg / ROS1 Imu）
// ═══════════════════════════════════════════════════════════

namespace {

bool can_livox_custommsg(std::string_view schema_name,
                         std::string_view message_encoding) {
    return message_encoding == source::kEncodingRos1 &&
           schema_name.find("CustomMsg") != std::string_view::npos;
}

bool fast_livox_custommsg(const source::RawMessage& in,
                          std::unique_ptr<google::protobuf::Message>& out) {
    Ros1CustomMsg msg;
    if (!decode_custom_msg(in.data, in.size, msg)) return false;
    auto pcl = std::make_unique<sensor_msgs::msg::pb::PointCloud2>();
    if (!custom_msg_to_pointcloud2(msg, *pcl)) return false;
    out = std::move(pcl);
    return true;
}

bool can_imu(std::string_view schema_name, std::string_view message_encoding) {
    return message_encoding == source::kEncodingRos1 &&
           schema_name.find("Imu") != std::string_view::npos;
}

bool fast_imu(const source::RawMessage& in,
              std::unique_ptr<google::protobuf::Message>& out) {
    Ros1Imu msg;
    if (!decode_imu(in.data, in.size, msg)) return false;
    auto imu = std::make_unique<sensor_msgs::msg::pb::Imu>();
    imu_to_proto(msg, *imu);
    out = std::move(imu);
    return true;
}

}  // namespace

// ═══════════════════════════════════════════════════════════
// ConverterRegistry
// ═══════════════════════════════════════════════════════════

void ConverterRegistry::register_fast_path(FastPathCan can, FastPathFn fn) {
    fast_paths_.push_back(Entry{can, fn});
}

void ConverterRegistry::register_builtin_fast_paths() {
    // 注册顺序 = 优先级（现只有 2 个手写转换器；后续新增往这里加）。
    register_fast_path(&can_livox_custommsg, &fast_livox_custommsg);
    register_fast_path(&can_imu, &fast_imu);
}

bool ConverterRegistry::convert(const source::RawMessage& in,
                                std::unique_ptr<google::protobuf::Message>& out) {
    // fast paths：命中不等于成功——失败继续找下一个（对齐 Python registry）。
    bool matched = false;
    for (const auto& e : fast_paths_) {
        if (!e.can(in.schema_name, in.message_encoding)) continue;
        matched = true;
        if (e.fn(in, out)) return true;
        LOGF(D, "[registry] fast path 认领 '%.*s' 但转换失败，继续尝试下一个",
             static_cast<int>(in.schema_name.size()), in.schema_name.data());
    }

    // 通用兜底。
    if (convert_generic(in, out)) {
        // ROS2/CDR 的 livox CustomMsg 落通用兜底时产出的是**原类型** proto
        // （db3 没有 inline schema，只能靠本地 .msg 索引解析），而下游绑定
        // 声明的是 PointCloud2。不做这一步，整条 topic 都过不了 decodeFromProto，
        // 表现是"打开成功但等首个主帧超时"——与 Python registry 里
        // LivoxCustomMsgConverter 排在 GenericRosConverter 之前的语义对齐。
        // 先按描述符筛，别给每条 Imu 都白造一个 PointCloud2（10 kHz 下是浪费）。
        if (out != nullptr && out->GetDescriptor() != nullptr &&
            out->GetDescriptor()->full_name() ==
                "livox_ros_driver2.msg.pb.CustomMsg") {
            auto pcl = std::make_unique<sensor_msgs::msg::pb::PointCloud2>();
            if (custom_msg_proto_to_pointcloud2(*out, *pcl)) {
                out = std::move(pcl);
            } else {
                // 是 CustomMsg 但没有有效点（全零/NaN）：与 Python 一样不产出消息。
                out.reset();
            }
        }
        if (out) return true;
    }

    // 全部失败：按 schema|topic 去重 WARN（同一 topic 成千上万条只报一次）。
    std::string key(in.schema_name);
    key += '|';
    key += in.topic;
    for (const auto& w : warned_) {
        if (w == key) return false;
    }
    warned_.push_back(std::move(key));
    LOGF(W, "[registry] schema '%.*s' (topic '%.*s') 所有转换器都失败，该 topic 全部丢弃",
         static_cast<int>(in.schema_name.size()), in.schema_name.data(),
         static_cast<int>(in.topic.size()), in.topic.data());
    return false;
}

void ConverterRegistry::clear_warned() {
    warned_.clear();
}

}  // namespace transform
}  // namespace datatools
