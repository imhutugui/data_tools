// datatools_cpp — ROS1 bag (rosbag v2.0) 容器读取器。
//
// 与 Python 端 datatools/source/rosbag1_source.py 同构（后者已用同数据与 MCAP
// 逐字节对照验证过），要点：
//
//   * 文件头为 `#ROSBAG V2.0\n`，随后是记录流：
//       uint32 header_len | header(若干 "name=value" 字段) | uint32 data_len | data
//   * 记录类型（header 里的 op）：0x02 MSG_DATA / 0x03 BAG_HEADER / 0x04 INDEX_DATA
//     / 0x05 CHUNK / 0x06 CHUNK_INFO / 0x07 CONNECTION
//   * **时间字段**（time / start_time / end_time）不是 uint64 纳秒，而是
//     `uint32 secs + uint32 nsecs` 两个字段；chunk_pos / index_pos 才是真 uint64
//   * **CHUNK_INFO 的 count 是"连接数量"**，其 data 为 count 组
//     `(uint32 conn_id, uint32 msg_count)`，据此统计每 topic 消息数
//
// 读取策略（两遍，与 Python 版一致）：
//   1. open() 顺序扫一遍记录 header（跳过 data、不解压）收集 connection、
//      分块位置与 CHUNK_INFO 统计 —— GB 级文件也是秒级；
//   2. for_each_message() 按文件顺序流式解压分块并逐条回调。
//
// 压缩支持：none（直接）/ lz4（LZ4 Frame）；bz2 需 bzip2，本实现未启用，
// 遇到会抛出明确错误（Python 端支持 bz2，可用它先转存）。

#ifndef DATATOOLS_CPP_SOURCE_ROSBAG1_READER_HPP
#define DATATOOLS_CPP_SOURCE_ROSBAG1_READER_HPP

#include <cstdint>
#include <fstream>
#include <functional>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "datatools_cpp/export.hpp"
#include "datatools_cpp/source/raw_message.hpp"

namespace datatools {
namespace source {

/// ROS1 bag 容器格式错误。
class DATATOOLS_CPP_API Ros1BagError : public std::runtime_error {
public:
    explicit Ros1BagError(const std::string& what) : std::runtime_error(what) {}
};

/// 一条 topic 的连接信息（来自 CONNECTION 记录）。
struct Ros1Connection {
    uint32_t id = 0;
    std::string topic;
    std::string msgtype;
    std::string md5sum;
    std::string message_definition;  // ros1msg 定义文本
    std::string callerid;
    int latching = 0;
};

/// 文件头是否为 ROS1 bag v2.0（仅读文件头，不打开容器）。
DATATOOLS_CPP_API bool is_ros1_bag(const std::string& path);

/**
 * ROS1 bag (rosbag v2.0) 读取器。
 *
 * 用法::
 *
 *     datatools::source::Ros1BagReader reader("data.bag");
 *     reader.open();
 *     for (const auto& t : reader.discover()) { ... }
 *     reader.for_each_message({}, [](const datatools::source::RawMessage& raw) {
 *         // raw.message_encoding == "ros1"
 *         return true;   // 返回 false 提前停止
 *     });
 *     reader.close();
 */
class DATATOOLS_CPP_API Ros1BagReader {
public:
    /// 消息回调：返回 false 表示提前停止迭代。
    using Handler = std::function<bool(const RawMessage&)>;

    explicit Ros1BagReader(std::string path);
    ~Ros1BagReader();

    Ros1BagReader(const Ros1BagReader&) = delete;
    Ros1BagReader& operator=(const Ros1BagReader&) = delete;

    /// 打开文件并完成第一遍扫描（收集连接/分块/计数）。
    void open();
    /**
     * 只读**头部连接 + 尾部索引**的快路径（D-1 inspect 用）：走 BAG_HEADER 的
     * index_pos 直接跳文件尾索引段（CONNECTION + CHUNK_INFO），头部仅再扫到
     * 第一条 CHUNK 为止抄一份 CONNECTION 登记表——**任何分块载荷都不读**，
     * 数据段损坏（chunk data_len 谎报）也能出 topic 表与时间范围。
     * @return true  index_pos!=0 且索引段可读（discover()/time_range_ns() 已
     *              可用）；false 未分块/未收尾（index_pos==0）或 IO 读不动。
     *              返回 false 时本对象已复原为未打开状态，调用方退回 open()。
     * 注意：true 后 for_each_message() 没有 data 段游标（segments_ 为空，
     * 返回 0 条）——index-only 只服务探查，不服务迭代。
     */
    bool open_index_only();
    void close();
    bool is_open() const { return file_.is_open(); }

    /// 所有 topic 及其消息数（计数来自 CHUNK_INFO）。
    std::vector<TopicInfo> discover();

    /// 按文件顺序流式迭代消息，返回实际回调的消息条数。
    size_t for_each_message(const MessageFilter& filter, const Handler& handler);

    /// 连接表（conn id → 连接信息）。
    const std::map<uint32_t, Ros1Connection>& connections() const { return connections_; }

    /// D-1: 首末消息时间 (ns)——CHUNK_INFO 记录自带 start_time/end_time（容器
    /// 索引，open() 第一遍扫描已读入 chunk_times_），未分块的 bag 用顶层
    /// MSG_DATA 的时间；取 min(starts)/max(ends)。不解压任何 chunk、不读载荷。
    /// 全部无效或末<=首返回 nullopt（与 Python 端 rosbag1_source.time_range_ns
    /// 语义一致）。
    std::optional<std::pair<int64_t, int64_t>> time_range_ns();

private:
    /// 文件顺序片段：分块（需解压）或顶层消息（直接读）。
    struct Segment {
        enum class Kind { Chunk, Message };
        Kind kind = Kind::Chunk;
        std::streamoff offset = 0;      // data 在文件中的偏移
        uint32_t length = 0;            // data 字节数
        std::string compression;        // chunk: none / lz4 / bz2
        uint64_t uncompressed_size = 0; // chunk: 解压后大小
        uint32_t conn_id = 0;           // message
        int64_t time_ns = 0;            // message
    };

    void scan();
    void compute_counts();
    /// 从文件读 CONNECTION 记录的 data 后登记。
    void read_connection(const std::map<std::string, std::string>& header,
                         std::streamoff data_off, uint32_t data_len);
    /// CHUNK_INFO 记录：消息计数落入 chunk_infos_，start/end 时间（secs+nsecs
    /// 组合）落入 chunk_times_，供 time_range_ns() 用 —— 与 Python 端
    /// _chunk_times 同源。scan() 与 open_index_only() 共用。
    void read_chunk_info(const std::map<std::string, std::string>& header,
                         std::streamoff data_off, uint32_t data_len);
    /// 由已解析的 header/data 字段登记连接（chunk 内记录走这条路径）。
    void register_connection(const std::map<std::string, std::string>& header,
                             const std::map<std::string, std::string>& fields);
    bool emit(std::string_view topic, std::string_view schema_name,
              std::string_view definition, int64_t time_ns,
              const uint8_t* data, size_t size, const Handler& handler) const;

    std::string path_;
    std::ifstream file_;
    std::map<uint32_t, Ros1Connection> connections_;
    std::vector<Segment> segments_;
    std::vector<std::pair<uint64_t, std::vector<std::pair<uint32_t, uint32_t>>>> chunk_infos_;
    std::vector<std::pair<int64_t, int64_t>> chunk_times_;  // CHUNK_INFO 的 (start, end) ns
    std::map<std::string, int64_t> counts_;
    std::vector<uint8_t> chunk_buffer_;  // 当前分块的解压结果（回调期间有效）
    bool opened_ = false;
};

}  // namespace source
}  // namespace datatools

#endif  // DATATOOLS_CPP_SOURCE_ROSBAG1_READER_HPP
