// datatools_cpp — 容器话题探查（D-1 `list --json` 契约的 C++ 等价实现）。
//
// 参考实现：Python 端 datatools/cli.py::_cmd_list_json + source/rosbag_source.py
// （slam_common `docs/WEB_DATASET_WORKFLOW_DESIGN.md` §5.3 D-1，字段名不得改动）。
//
// 契约三条硬约束（与 Python 端逐字对齐）：
//   1. 输出是**单个** JSON 对象：{"file", "duration_ns", "topics":[...]}，
//      除它之外 stdout 不得有任何其它内容（CLI 侧负责）。
//   2. duration/hz 拿不到就给 null / 省略键，不臆造数值。
//   3. 只读容器索引/统计（ROS1 的 CHUNK_INFO、MCAP 的 summary Statistics、
//      db3 的 SQL 聚合），不解码任何消息载荷。
//
// 话题顺序说明：Python 端三种容器的 discover() 顺序本就不一致（db3 按 name
// 排序、ros1 按 connection 顺序、mcap 按文件首现顺序），顺序**不是** D-1 契约
// 的一部分，消费端必须按 name 索引。本实现按底层 reader 的自然顺序透出。
//
// 用法（库）::
//
//     const auto r = datatools::source::inspect_file("data.db3");
//     std::cout_json = datatools::source::inspect_to_d1_json(r);
//
// 用法（CLI）::
//
//     datatools_inspect <file.bag|.db3|.mcap> [--filter STR]

#ifndef DATATOOLS_CPP_SOURCE_INSPECT_HPP
#define DATATOOLS_CPP_SOURCE_INSPECT_HPP

#include <cstdint>
#include <string>
#include <vector>

#include "datatools_cpp/export.hpp"

namespace datatools {
namespace source {

/// 容器种类（对齐 Python _detect_container_format 的返回）。
enum class BagKind {
    Ros1Bag,        ///< "#ROSBAG V2.0" 头（.bag）
    Rosbag2Sqlite,  ///< "SQLite format 3\0" 头（rosbag2 旧版 .db3）
    Mcap,           ///< "\x89MCAP0" 头或 16 字节内含 "MCAP0"
    Unknown,        ///< 识别不出；inspect_file 会按 Python 一样回退按 MCAP 处理
};

/// 嗅探文件头（只读前 16 字节），语义与 Python
/// datatools/source/rosbag_source.py::_detect_container_format 一致。
DATATOOLS_CPP_API BagKind detect_bag_kind(const std::string& path);

/// JSON 里的一条 topic（D-1 字段：name / schema / count / hz?）。
struct InspectTopic {
    std::string name;
    std::string schema;
    int64_t count = 0;     // 容器无统计时保留 -1（JSON 原样输出，消费端自行判断）
    bool has_hz = false;   // duration 未知或 count<0 时 false（JSON 省略 hz 键）
    double hz = 0.0;       // count * 1e9 / duration_ns，round 到 3 位小数
};

struct InspectResult {
    std::string file;    ///< 原样传入的路径
    BagKind kind = BagKind::Unknown;
    bool has_duration = false;  ///< false → JSON duration_ns: null
    int64_t duration_ns = 0;    ///< 末消息时间 - 首消息时间（>0 才有效）
    std::vector<InspectTopic> topics;
};

/**
 * 探查容器话题（只读索引/统计，不解码任何消息载荷）。
 *
 * @param path   bag/db3/mcap 文件路径
 * @param filter 非空时保留 name 或 schema 含该子串的 topic（与 Python
 *               `list --json --filter` 一致）
 * @throws Ros1BagError / Ros2BagError / McapError / std::runtime_error
 */
DATATOOLS_CPP_API InspectResult inspect_file(const std::string& path,
                                             const std::string& filter = std::string());

/// 序列化为 D-1 JSON（紧凑、UTF-8）：
///   {"file": "...", "duration_ns": int|null,
///    "topics": [{"name": "...", "schema": "...", "count": N, "hz": X.XXX?}]}
/// 字段顺序与 Python json.dumps 的插入顺序一致；字符串按 JSON 规则转义
/// （Windows 反斜杠路径 → \\，UTF-8 非控制字节原样透传）。
DATATOOLS_CPP_API std::string inspect_to_d1_json(const InspectResult& r);

}  // namespace source
}  // namespace datatools

#endif  // DATATOOLS_CPP_SOURCE_INSPECT_HPP
