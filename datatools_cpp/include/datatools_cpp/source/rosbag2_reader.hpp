// datatools_cpp — rosbag2 旧版 SQLite (.db3) 容器读取器。
//
// 与 Python 端 datatools/source/rosbag2_source.py 同构（后者是规格来源），
// 不依赖 ROS2 环境，直接用 sqlite3 只读打开（`file:...?mode=ro`，不锁文件）。
//
// 表结构（两种年代都要兼容，列存在性运行时探测）::
//
//     topics   (id, name, type, serialization_format [, offered_qos_profiles])
//     messages (id, topic_id, timestamp, data [, encoding])   -- encoding 新版才有
//
// ⚠️ 与 MCAP/ROS1 bag 的关键差异：db3 里**没有消息定义文本**（只有 type 名，
// 如 "sensor_msgs/msg/Imu"），TopicInfo.schema_definition 恒为空串；
// schema_encoding 记为 "ros2msg" 只表示"按类型名解析"。
//
// 迭代语义：ORDER BY timestamp, id（时间序，同时间戳按 id 稳定）—— 与 Python
// 端一致。注意这与 ROS1 bag 的"文件顺序"不同。
//
// 用法::
//
//     datatools::source::Ros2BagReader reader("data.db3");
//     reader.open();
//     for (const auto& t : reader.discover()) { ... }
//     reader.for_each_message({}, [](const datatools::source::RawMessage& raw) {
//         // raw.message_encoding == "cdr"
//         return true;   // 返回 false 提前停止
//     });
//     reader.close();

#ifndef DATATOOLS_CPP_SOURCE_ROSBAG2_READER_HPP
#define DATATOOLS_CPP_SOURCE_ROSBAG2_READER_HPP

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "datatools_cpp/export.hpp"
#include "datatools_cpp/source/raw_message.hpp"

// 前置声明 sqlite3，避免在头文件里 include sqlite3.h（下游无需可见）。
struct sqlite3;

namespace datatools {
namespace source {

/// rosbag2 SQLite 容器错误。
class DATATOOLS_CPP_API Ros2BagError : public std::runtime_error {
public:
    explicit Ros2BagError(const std::string& what) : std::runtime_error(what) {}
};

/// 文件头是否为 SQLite 容器（rosbag2 旧版 .db3；仅读文件头，不打开容器）。
DATATOOLS_CPP_API bool is_rosbag2_sqlite(const std::string& path);

/**
 * rosbag2 SQLite (.db3) 读取器。
 *
 * message_encoding 优先级与 Python 端一致：messages.encoding 列（新版 schema）
 * > topics.serialization_format > "cdr"。
 */
class DATATOOLS_CPP_API Ros2BagReader {
public:
    /// 消息回调：返回 false 表示提前停止迭代。
    using Handler = std::function<bool(const RawMessage&)>;

    explicit Ros2BagReader(std::string path);
    ~Ros2BagReader();

    Ros2BagReader(const Ros2BagReader&) = delete;
    Ros2BagReader& operator=(const Ros2BagReader&) = delete;

    /// 打开容器并加载 topics / 计数（SQL 级，瞬时完成）。
    void open();
    /**
     * 快路径（D-1 inspect 用）：db3 没有独立于数据的索引段——open() 本来就
     * 是 SQL 聚合（topics/GROUP BY、MIN/MAX(timestamp)），不回读任何 data
     * BLOB，等价于 index-only。恒返回 true；open() 失败时按原样抛
     * Ros2BagError（调用方 catch 即可）。
     */
    bool open_index_only() {
        if (!is_open()) {
            open();
        }
        return true;
    }
    void close();
    bool is_open() const { return db_ != nullptr; }

    /// 所有 topic 及其消息数（来自 GROUP BY 计数）。
    std::vector<TopicInfo> discover();

    /// 按时间序迭代消息，返回实际回调的消息条数。
    size_t for_each_message(const MessageFilter& filter, const Handler& handler);

    /// 单条 topic 的消息计数（未打开/未知 topic 返回 -1）。
    int64_t message_count(const std::string& topic) const;

    /// D-1: 首末消息时间 (ns)——SQL 聚合 MIN/MAX(timestamp)，不回读 data BLOB
    /// （大载荷在 overflow 页，聚合只取行首前缀）。空表/末<=首/读失败返回
    /// nullopt（不臆造，与 Python 端 rosbag2_source.time_range_ns 语义一致）。
    std::optional<std::pair<int64_t, int64_t>> time_range_ns();

private:
    void load_topics();
    void load_counts();

    std::string path_;
    sqlite3* db_ = nullptr;
    // topic_id → (name, type, serialization_format)
    std::map<int64_t, std::tuple<std::string, std::string, std::string>> topics_;
    std::map<int64_t, int64_t> counts_;      // topic_id → count
    std::map<std::string, int64_t> counts_by_name_;
    bool has_encoding_col_ = false;
};

}  // namespace source
}  // namespace datatools

#endif  // DATATOOLS_CPP_SOURCE_ROSBAG2_READER_HPP
