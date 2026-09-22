// datatools_cpp — 数据源层公共类型。
//
// 与 Python 端 datatools/source/base.py 的 RawMessage / TopicInfo 一一对应，
// 使两条实现产出的语义完全一致：
//
//   * message_encoding   容器内消息编码: "ros1"（ROS1 紧凑序列化）/ "cdr"（ROS2 CDR）
//   * schema_definition  消息定义文本（ros1msg / ros2msg），供解析参考
//
// 内存约定：`RawMessage` 里的 string_view 与 data 指针都指向**读取器内部**的
// 存储，仅在回调执行期间有效；需要保留请自行拷贝。

#ifndef DATATOOLS_CPP_SOURCE_RAW_MESSAGE_HPP
#define DATATOOLS_CPP_SOURCE_RAW_MESSAGE_HPP

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

namespace datatools {
namespace source {

/// 容器内消息编码（对齐 Python 端 RawMessage.message_encoding）
inline constexpr const char* kEncodingCdr = "cdr";
inline constexpr const char* kEncodingRos1 = "ros1";

/// schema 编码（对齐 Python 端 TopicInfo.schema_encoding）
inline constexpr const char* kSchemaEncodingRos1Msg = "ros1msg";
inline constexpr const char* kSchemaEncodingRos2Msg = "ros2msg";

/// 从数据源读到的一条原始消息（未解析，payload 为容器内的原始字节）。
struct RawMessage {
    std::string_view topic;             // "/livox/lidar"
    std::string_view schema_name;       // "livox_ros_driver2/CustomMsg"
    std::string_view message_encoding;  // "ros1" / "cdr"
    std::string_view schema_definition; // 消息定义文本（ros1msg/ros2msg）
    int64_t timestamp_ns = 0;           // 消息时间戳（纳秒）
    int64_t log_time_ns = 0;            // 记录时间戳（纳秒）
    const uint8_t* data = nullptr;      // 原始序列化字节
    size_t size = 0;

    std::string_view payload() const {
        return std::string_view(reinterpret_cast<const char*>(data), size);
    }
};

/// topic 元信息。
struct TopicInfo {
    std::string name;
    std::string schema_name;
    std::string schema_encoding;    // "ros1msg" / "ros2msg"
    std::string schema_definition;  // 消息定义文本
    int64_t message_count = -1;     // -1 = 未知（容器无索引时）
};

/// 迭代过滤条件（语义与 Python 端 iter_messages 一致：时间窗为闭区间）。
struct MessageFilter {
    std::vector<std::string> topics;  // 空 = 全部
    int64_t start_time_ns = std::numeric_limits<int64_t>::min();
    int64_t end_time_ns = std::numeric_limits<int64_t>::max();
    int64_t max_messages = -1;        // <= 0 = 不限

    bool has_topic(std::string_view topic) const {
        if (topics.empty()) {
            return true;
        }
        for (const auto& t : topics) {
            if (t == topic) {
                return true;
            }
        }
        return false;
    }

    bool accepts(std::string_view topic, int64_t ts_ns) const {
        if (!has_topic(topic)) {
            return false;
        }
        return ts_ns >= start_time_ns && ts_ns <= end_time_ns;
    }
};

}  // namespace source
}  // namespace datatools

#endif  // DATATOOLS_CPP_SOURCE_RAW_MESSAGE_HPP
