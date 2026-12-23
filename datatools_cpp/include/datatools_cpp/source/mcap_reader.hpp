// datatools_cpp — MCAP 容器读取器（最小实现）。
//
// 只做「读容器」这一件事：把 MCAP 里的 Schema / Channel / Message 还原为
// RawMessage 序列，**不含**任何消息反序列化（那是 transform 层的事）。
//
// 记录的通用布局::
//
//     magic (8B) = "\x89MCAP0\r\n"
//     record*    = opcode (1B) | length (8B LE) | content
//
// 本实现处理的记录：
//   0x03 Schema      容器内的消息定义（ros1msg / ros2msg / protobuf 文本）
//   0x04 Channel     topic + message_encoding + schema 引用
//   0x05 Message     数据段里的裸消息（未分块时出现）
//   0x06 Chunk       分块消息：content 内再含 Schema/Channel/Message 记录
//   0x0B Statistics  summary 段的统计（提供每 channel 消息数）
//
// 压缩：``none`` / ``lz4``（LZ4 Frame，与 Python mcap 一致）；``zstd`` 未链接
// zstd 库，遇到会抛出明确错误（可用 datatools_cpp/tests/mcap_recompress.py 转存为 lz4/none）。

#ifndef DATATOOLS_CPP_SOURCE_MCAP_READER_HPP
#define DATATOOLS_CPP_SOURCE_MCAP_READER_HPP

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

/// MCAP 容器错误。
class DATATOOLS_CPP_API McapError : public std::runtime_error {
public:
    explicit McapError(const std::string& what) : std::runtime_error(what) {}
};

/// 文件头是否为 MCAP（只看 magic）。
DATATOOLS_CPP_API bool is_mcap(const std::string& path);

/**
 * 最小 MCAP 读取器。
 *
 * 用法::
 *
 *     datatools::source::McapReader reader("data.mcap");
 *     reader.open();
 *     for (const auto& t : reader.discover()) { ... }
 *     reader.for_each_message({}, [](const datatools::source::RawMessage& raw) {
 *         // raw.message_encoding / raw.schema_definition 已按容器内容填好
 *         return true;   // 返回 false 提前停止
 *     });
 */
class DATATOOLS_CPP_API McapReader {
public:
    using Handler = std::function<bool(const RawMessage&)>;

    explicit McapReader(std::string path);
    ~McapReader();

    McapReader(const McapReader&) = delete;
    McapReader& operator=(const McapReader&) = delete;

    /// 打开容器并扫一遍记录（不解压分块内容，只记位置）。
    void open();
    /**
     * 只读 summary 段的快路径（D-1 inspect 用）：直接跳文件尾 Footer 的
     * summary_start → summary 段（Schema/Channel/Statistics），**data 段一字节
     * 都不碰**——data 段损坏/截断的收尾容器也能出 topic 表。
     * @return true  Footer 存在且 summary_start!=0（discover()/time_range_ns()
     *              已可用）；false 无 summary（未收尾/缺尾部 magic/summary_start
     *              ==0）或 IO 读不动。返回 false 时本对象已复原为未打开状态，
     *              调用方退回 open() 即可。
     * 注意：true 后 for_each_message() 没有 data 段游标（segments_ 为空，返回
     * 0 条）——index-only 只服务探查，不服务迭代。
     */
    bool open_index_only();
    void close();
    bool is_open() const { return file_.is_open(); }

    /// 所有 topic（消息数来自 summary 的 Statistics；无 summary 时为 -1）。
    std::vector<TopicInfo> discover();

    /// D-1: 首末消息时间 (ns)——summary 的 Statistics（message_start/end_time）。
    /// 无 summary / 总消息数为 0 / start<=0 / 末<=首返回 nullopt
    /// （与 Python 端 mcap_source.time_range_ns 语义一致）。
    std::optional<std::pair<int64_t, int64_t>> time_range_ns() const;

    /// 按文件顺序流式迭代消息，返回实际回调的消息条数。
    size_t for_each_message(const MessageFilter& filter, const Handler& handler);

private:
    struct SchemaInfo {
        std::string name;
        std::string encoding;
        std::string data;
    };

    struct ChannelInfo {
        uint16_t id = 0;
        uint16_t schema_id = 0;
        std::string topic;
        std::string message_encoding;
    };

    /// 文件顺序片段：分块（需解压）或数据段裸消息。
    struct Segment {
        enum class Kind { Chunk, Message };
        Kind kind = Kind::Chunk;
        std::streamoff offset = 0;        // content 内 data 起始偏移
        uint64_t length = 0;              // data 字节数
        std::string compression;          // chunk
        uint64_t uncompressed_size = 0;   // chunk
        uint16_t channel_id = 0;          // message
        int64_t log_time_ns = 0;          // message
        int64_t publish_time_ns = 0;      // message
    };

    void scan();
    bool handle_record(std::istream& in, uint8_t op, uint64_t length,
                       std::streamoff content_off);
    void parse_statistics(const std::vector<uint8_t>& content);
    size_t iterate_chunk(const MessageFilter& filter, const Handler& handler,
                         size_t emitted);
    bool emit(uint16_t channel_id, int64_t log_time_ns, int64_t publish_time_ns,
              const uint8_t* data, size_t size, const Handler& handler);
    const SchemaInfo* schema_of(uint16_t schema_id) const;
    const ChannelInfo* channel_of(uint16_t channel_id) const;

    std::string path_;
    std::ifstream file_;
    std::map<uint16_t, SchemaInfo> schemas_;
    std::map<uint16_t, ChannelInfo> channels_;
    std::map<uint16_t, int64_t> channel_counts_;
    // summary Statistics 的关键字段（parse_statistics 落下，time_range_ns 用）。
    bool has_stats_ = false;
    uint64_t stats_message_count_ = 0;
    int64_t stats_start_ns_ = 0;
    int64_t stats_end_ns_ = 0;
    std::vector<Segment> segments_;
    std::vector<uint8_t> chunk_buffer_;
    std::vector<uint8_t> message_buffer_;
    bool opened_ = false;
};

}  // namespace source
}  // namespace datatools

#endif  // DATATOOLS_CPP_SOURCE_MCAP_READER_HPP
