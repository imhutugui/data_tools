// datatools_cpp — 最小 MCAP 读取器实现。
//
// 记录布局（均小端）:
//   magic           "\x89MCAP0\r\n"（文件首尾各一份）
//   通用记录头      opcode(1B) + length(8B)
//   Header      0x01 profile(str) library(str)
//   Footer      0x02 summary_start(u64) summary_offset_start(u64) summary_crc(u32)
//   Schema      0x03 id(u16) name(str) encoding(str) data(len(u32)+bytes)
//   Channel     0x04 id(u16) schema_id(u16) topic(str) encoding(str)
//                    metadata(len(u32) + 若干 str/str 对)
//   Message     0x05 channel_id(u16) sequence(u32) log_time(u64) publish_time(u64) data
//   Chunk       0x06 start_time(u64) end_time(u64) uncompressed_size(u64)
//                    uncompressed_crc(u32) compression(str) records(len(u64)+bytes)
//   Statistics  0x0B message_count(u64) schema_count(u16) channel_count(u32)
//                    attachment_count(u32) metadata_count(u32) chunk_count(u32)
//                    start_time(u64) end_time(u64)
//                    counts(len(u32) = 条数*10) 若干 [channel_id(u16) count(u64)]
//
// 其中 str = uint32 长度 + UTF-8；bytes = uint32 长度 + 原始字节
// （与 Python mcap 库实现逐字段核对过）。

#include "datatools_cpp/source/mcap_reader.hpp"

#include <algorithm>
#include <cstring>
#include <utility>

#include "datatools_cpp/detail/bytes.hpp"
#include "lz4_util.hpp"
#include "zstd_util.hpp"

namespace datatools {
namespace source {

namespace {

using detail::Cursor;
using detail::le_u16;
using detail::le_u32;
using detail::le_u64;

constexpr char kMcapMagic[8] = {'\x89', 'M', 'C', 'A', 'P', '0', '\r', '\n'};

constexpr uint8_t kOpHeader = 0x01;
constexpr uint8_t kOpFooter = 0x02;
constexpr uint8_t kOpSchema = 0x03;
constexpr uint8_t kOpChannel = 0x04;
constexpr uint8_t kOpMessage = 0x05;
constexpr uint8_t kOpChunk = 0x06;
constexpr uint8_t kOpStatistics = 0x0B;
constexpr uint8_t kOpDataEnd = 0x0F;

bool read_bytes(std::istream& in, size_t n, std::vector<uint8_t>& out) {
    out.resize(n);
    if (n == 0) {
        return true;
    }
    if (!in.read(reinterpret_cast<char*>(out.data()), static_cast<std::streamsize>(n))) {
        return false;
    }
    return true;
}

}  // namespace

bool is_mcap(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        return false;
    }
    char buf[8] = {0};
    in.read(buf, sizeof(buf));
    return in.gcount() == static_cast<std::streamsize>(sizeof(buf)) &&
           std::memcmp(buf, kMcapMagic, sizeof(buf)) == 0;
}

McapReader::McapReader(std::string path) : path_(std::move(path)) {}

McapReader::~McapReader() { close(); }

void McapReader::open() {
    if (opened_) {
        return;
    }
    file_.open(path_, std::ios::binary);
    if (!file_) {
        throw McapError("无法打开文件: " + path_);
    }
    char magic[8] = {0};
    if (!file_.read(magic, sizeof(magic)) ||
        std::memcmp(magic, kMcapMagic, sizeof(magic)) != 0) {
        file_.close();
        throw McapError("不是 MCAP 文件（magic 不匹配）: " + path_);
    }
    scan();
    opened_ = true;
}

bool McapReader::open_index_only() {
    if (opened_) {
        return true;
    }
    file_.open(path_, std::ios::binary);
    if (!file_) {
        return false;
    }
    char magic[8] = {0};
    if (!file_.read(magic, sizeof(magic)) ||
        std::memcmp(magic, kMcapMagic, sizeof(magic)) != 0) {
        close();
        return false;
    }
    // 文件尾布局：...  summary 段 | Footer 记录 (头 1+8 + 内容 20) | 尾部
    // magic 8B。Footer 内容 = summary_start(u64) + summary_offset_start(u64) +
    // summary_crc(u32)。
    file_.seekg(0, std::ios::end);
    const std::streamoff fsize = static_cast<std::streamoff>(file_.tellg());
    constexpr std::streamoff kTailLen = 9 + 20 + 8;
    if (fsize < kTailLen) {
        close();
        return false;
    }
    char tail[8] = {0};
    file_.seekg(fsize - static_cast<std::streamoff>(sizeof(tail)));
    if (!file_.read(tail, sizeof(tail)) ||
        std::memcmp(tail, kMcapMagic, sizeof(tail)) != 0) {
        close();  // 未收尾（缺尾部 magic）：视为无索引
        return false;
    }
    uint8_t fb[9 + 20];
    file_.seekg(fsize - kTailLen);
    if (!file_.read(reinterpret_cast<char*>(fb), sizeof(fb))) {
        close();
        return false;
    }
    if (fb[0] != kOpFooter) {
        close();
        return false;
    }
    const uint64_t summary_start = le_u64(fb + 1 + 8);
    if (summary_start == 0) {
        close();  // 缺 summary 段
        return false;
    }
    // 跳到 summary 段，只解析 Schema/Channel/Statistics；SummaryOffset 等
    // 其它记录一律跳过，遇 Footer 停。
    file_.clear();
    file_.seekg(static_cast<std::streamoff>(summary_start));
    while (true) {
        uint8_t op = 0;
        uint8_t len_buf[8];
        if (!file_.read(reinterpret_cast<char*>(&op), 1)) {
            break;
        }
        if (!file_.read(reinterpret_cast<char*>(len_buf), 8)) {
            break;
        }
        if (op == kOpFooter) {
            break;
        }
        const uint64_t length = le_u64(len_buf);
        const std::streamoff content_off = static_cast<std::streamoff>(file_.tellg());
        if (op == kOpSchema || op == kOpChannel || op == kOpStatistics) {
            if (!handle_record(file_, op, length, content_off)) {
                break;
            }
        }
        file_.seekg(content_off + static_cast<std::streamoff>(length));
        file_.clear();
    }
    file_.clear();
    opened_ = true;
    return true;
}

void McapReader::close() {
    if (file_.is_open()) {
        file_.close();
    }
    schemas_.clear();
    channels_.clear();
    channel_counts_.clear();
    segments_.clear();
    chunk_buffer_.clear();
    message_buffer_.clear();
    has_stats_ = false;
    stats_message_count_ = 0;
    stats_start_ns_ = 0;
    stats_end_ns_ = 0;
    opened_ = false;
}

std::optional<std::pair<int64_t, int64_t>> McapReader::time_range_ns() const {
    if (!has_stats_ || stats_message_count_ == 0) {
        return std::nullopt;
    }
    if (stats_start_ns_ <= 0 || stats_end_ns_ <= stats_start_ns_) {
        return std::nullopt;
    }
    return std::make_pair(stats_start_ns_, stats_end_ns_);
}

void McapReader::scan() {
    // 单遍扫描整个文件：data 段（Schema/Channel/Chunk/Message）+ summary 段
    // （Statistics）。分块内容不读，只记位置，因此 GB 级文件也是秒级。
    while (true) {
        uint8_t op = 0;
        uint8_t len_buf[8];
        if (!file_.read(reinterpret_cast<char*>(&op), 1)) {
            break;
        }
        if (!file_.read(reinterpret_cast<char*>(len_buf), 8)) {
            break;
        }
        const uint64_t length = le_u64(len_buf);
        const std::streamoff content_off = static_cast<std::streamoff>(file_.tellg());
        if (!handle_record(file_, op, length, content_off)) {
            break;
        }
        file_.seekg(content_off + static_cast<std::streamoff>(length));
        file_.clear();
    }
    file_.clear();
}

bool McapReader::handle_record(std::istream& in, uint8_t op, uint64_t length,
                               std::streamoff content_off) {
    switch (op) {
        case kOpSchema: {
            std::vector<uint8_t> content;
            if (!read_bytes(in, static_cast<size_t>(length), content)) {
                return false;
            }
            Cursor cur(content.data(), content.size());
            uint16_t id = 0;
            std::string name, encoding;
            uint32_t data_len = 0;
            if (cur.read_u16(id) && cur.read_prefixed(name) && cur.read_prefixed(encoding) &&
                cur.read_u32(data_len) && cur.need(data_len)) {
                SchemaInfo info;
                info.name = name;
                info.encoding = encoding;
                info.data.assign(reinterpret_cast<const char*>(content.data() + cur.off),
                                 data_len);
                schemas_[id] = std::move(info);
            }
            break;
        }

        case kOpChannel: {
            std::vector<uint8_t> content;
            if (!read_bytes(in, static_cast<size_t>(length), content)) {
                return false;
            }
            Cursor cur(content.data(), content.size());
            ChannelInfo info;
            uint32_t meta_len = 0;
            if (cur.read_u16(info.id) && cur.read_u16(info.schema_id) &&
                cur.read_prefixed(info.topic) && cur.read_prefixed(info.message_encoding) &&
                cur.read_u32(meta_len)) {
                cur.skip(std::min<size_t>(meta_len, cur.remaining()));  // metadata 不关心
                channels_[info.id] = std::move(info);
            }
            break;
        }

        case kOpChunk: {
            std::vector<uint8_t> fixed;
            if (!read_bytes(in, 28, fixed)) {  // start/end/uncompressed_size/crc
                return false;
            }
            Cursor cur(fixed.data(), fixed.size());
            uint64_t start = 0, end = 0, uncompressed_size = 0;
            uint32_t crc = 0;
            cur.read_u64(start);
            cur.read_u64(end);
            cur.read_u64(uncompressed_size);
            cur.read_u32(crc);

            uint32_t comp_len = 0;
            uint8_t buf4[4];
            if (!in.read(reinterpret_cast<char*>(buf4), 4)) {
                return false;
            }
            comp_len = le_u32(buf4);
            std::vector<uint8_t> comp_buf(comp_len);
            if (comp_len > 0 && !in.read(reinterpret_cast<char*>(comp_buf.data()), comp_len)) {
                return false;
            }
            uint8_t len8[8];
            if (!in.read(reinterpret_cast<char*>(len8), 8)) {
                return false;
            }

            Segment seg;
            seg.kind = Segment::Kind::Chunk;
            seg.offset = static_cast<std::streamoff>(in.tellg());
            seg.length = le_u64(len8);
            seg.compression = std::string(reinterpret_cast<const char*>(comp_buf.data()), comp_len);
            seg.uncompressed_size = uncompressed_size;
            segments_.push_back(std::move(seg));
            break;
        }

        case kOpMessage: {
            std::vector<uint8_t> head;
            if (!read_bytes(in, 22, head)) {  // channel_id(2) + sequence(4) + times(16)
                return false;
            }
            Cursor cur(head.data(), head.size());
            Segment seg;
            seg.kind = Segment::Kind::Message;
            uint32_t sequence = 0;
            uint64_t log_time = 0, publish_time = 0;
            cur.read_u16(seg.channel_id);
            cur.read_u32(sequence);
            cur.read_u64(log_time);
            cur.read_u64(publish_time);
            seg.log_time_ns = static_cast<int64_t>(log_time);
            seg.publish_time_ns = static_cast<int64_t>(publish_time);
            seg.offset = content_off + 22;
            seg.length = length > 22 ? length - 22 : 0;
            segments_.push_back(std::move(seg));
            break;
        }

        case kOpStatistics: {
            std::vector<uint8_t> content;
            if (!read_bytes(in, static_cast<size_t>(length), content)) {
                return false;
            }
            parse_statistics(content);
            break;
        }

        case kOpDataEnd:
        case kOpHeader:
        case kOpFooter:
        default:
            break;  // 跳过（footer 的 summary 信息本实现不需要：已单遍扫到 Statistics）
    }
    return true;
}

void McapReader::parse_statistics(const std::vector<uint8_t>& content) {
    Cursor cur(content.data(), content.size());
    uint64_t message_count = 0;
    uint16_t schema_count = 0;
    uint32_t channel_count = 0, attachment_count = 0, metadata_count = 0, chunk_count = 0;
    uint64_t start_time = 0, end_time = 0;
    uint32_t counts_len = 0;
    if (!cur.read_u64(message_count) || !cur.read_u16(schema_count) ||
        !cur.read_u32(channel_count) || !cur.read_u32(attachment_count) ||
        !cur.read_u32(metadata_count) || !cur.read_u32(chunk_count) ||
        !cur.read_u64(start_time) || !cur.read_u64(end_time)) {
        return;
    }
    (void)schema_count;
    (void)channel_count;
    (void)attachment_count;
    (void)metadata_count;
    (void)chunk_count;
    // D-1: message_count / start / end 落下来供 time_range_ns() 用（语义对齐
    // Python mcap_source.time_range_ns：message_count==0 视为无有效统计）。
    has_stats_ = true;
    stats_message_count_ = message_count;
    stats_start_ns_ = static_cast<int64_t>(start_time);
    stats_end_ns_ = static_cast<int64_t>(end_time);
    if (!cur.read_u32(counts_len)) {
        return;
    }
    const size_t entries = counts_len / 10;
    for (size_t i = 0; i < entries; ++i) {
        uint16_t channel_id = 0;
        uint64_t count = 0;
        if (!cur.read_u16(channel_id) || !cur.read_u64(count)) {
            break;
        }
        channel_counts_[channel_id] = static_cast<int64_t>(count);
    }
}

const McapReader::SchemaInfo* McapReader::schema_of(uint16_t schema_id) const {
    const auto it = schemas_.find(schema_id);
    return it == schemas_.end() ? nullptr : &it->second;
}

const McapReader::ChannelInfo* McapReader::channel_of(uint16_t channel_id) const {
    const auto it = channels_.find(channel_id);
    return it == channels_.end() ? nullptr : &it->second;
}

std::vector<TopicInfo> McapReader::discover() {
    if (!opened_) {
        open();
    }
    std::vector<TopicInfo> topics;
    std::map<std::string, size_t> index_of;  // topic → topics 下标（多 channel 合并）
    for (const auto& kv : channels_) {
        const ChannelInfo& ch = kv.second;
        const SchemaInfo* sc = schema_of(ch.schema_id);
        const int64_t count = channel_counts_.count(ch.id) ? channel_counts_[ch.id] : -1;

        const auto found = index_of.find(ch.topic);
        if (found != index_of.end()) {
            TopicInfo& existing = topics[found->second];
            if (existing.message_count >= 0 && count >= 0) {
                existing.message_count += count;
            } else {
                existing.message_count = -1;
            }
            continue;
        }
        TopicInfo info;
        info.name = ch.topic;
        info.schema_name = sc ? sc->name : std::string();
        info.schema_encoding = sc ? sc->encoding : std::string();
        info.schema_definition = sc ? sc->data : std::string();
        info.message_count = count;
        index_of[ch.topic] = topics.size();
        topics.push_back(std::move(info));
    }
    return topics;
}

bool McapReader::emit(uint16_t channel_id, int64_t log_time_ns, int64_t publish_time_ns,
                      const uint8_t* data, size_t size, const Handler& handler) {
    const ChannelInfo* ch = channel_of(channel_id);
    if (ch == nullptr) {
        return true;  // 未知 channel：跳过（不中断）
    }
    const SchemaInfo* sc = schema_of(ch->schema_id);
    RawMessage msg;
    msg.topic = ch->topic;
    // ⚠️ 不能写成 `sc ? sc->name : std::string()`：条件运算符的统一类型是
    // std::string（纯右值），会把结果拷成临时对象再赋给 string_view，语句结束后
    // 立即悬空（实测表现为 schema_name 变成随机二进制、转换器全部失败）。
    // 两个分支都给 string_view，引用直接指向 schemas_ 里的稳定存储。
    msg.schema_name = sc ? std::string_view(sc->name) : std::string_view();
    msg.message_encoding = ch->message_encoding;
    msg.schema_definition = sc ? std::string_view(sc->data) : std::string_view();
    msg.timestamp_ns = publish_time_ns != 0 ? publish_time_ns : log_time_ns;
    msg.log_time_ns = log_time_ns;
    msg.data = data;
    msg.size = size;
    return handler(msg);
}

size_t McapReader::iterate_chunk(const MessageFilter& filter, const Handler& handler,
                                 size_t emitted) {
    // chunk 内容里再是一串记录：Schema / Channel / Message（沿用同一记录头布局）。
    Cursor cur(chunk_buffer_.data(), chunk_buffer_.size());
    while (cur.remaining() > 9) {
        const size_t rec_start = cur.off;
        uint8_t op = 0;
        uint64_t length = 0;
        cur.read_u8(op);
        cur.read_u64(length);
        const size_t content_off = cur.off;
        if (content_off + length > cur.size) {
            break;  // 截断
        }

        if (op == kOpSchema && length >= 4) {
            Cursor rc(cur.data + content_off, static_cast<size_t>(length));
            uint16_t id = 0;
            std::string name, encoding;
            uint32_t data_len = 0;
            if (rc.read_u16(id) && rc.read_prefixed(name) && rc.read_prefixed(encoding) &&
                rc.read_u32(data_len) && rc.need(data_len)) {
                SchemaInfo info;
                info.name = name;
                info.encoding = encoding;
                info.data.assign(reinterpret_cast<const char*>(cur.data + content_off + rc.off),
                                 data_len);
                schemas_[id] = std::move(info);
            }
        } else if (op == kOpChannel) {
            Cursor rc(cur.data + content_off, static_cast<size_t>(length));
            ChannelInfo info;
            uint32_t meta_len = 0;
            if (rc.read_u16(info.id) && rc.read_u16(info.schema_id) &&
                rc.read_prefixed(info.topic) && rc.read_prefixed(info.message_encoding) &&
                rc.read_u32(meta_len)) {
                channels_[info.id] = std::move(info);
            }
        } else if (op == kOpMessage) {
            Cursor rc(cur.data + content_off, static_cast<size_t>(length));
            uint16_t channel_id = 0;
            uint32_t sequence = 0;
            uint64_t log_time = 0, publish_time = 0;
            if (rc.read_u16(channel_id) && rc.read_u32(sequence) && rc.read_u64(log_time) &&
                rc.read_u64(publish_time)) {
                const ChannelInfo* ch = channel_of(channel_id);
                const int64_t ts = static_cast<int64_t>(publish_time != 0 ? publish_time
                                                                         : log_time);
                if (ch != nullptr && filter.accepts(ch->topic, ts)) {
                    if (filter.max_messages > 0 &&
                        static_cast<int64_t>(emitted) >= filter.max_messages) {
                        return emitted;
                    }
                    if (!emit(channel_id, static_cast<int64_t>(log_time),
                              static_cast<int64_t>(publish_time),
                              cur.data + content_off + rc.off, rc.remaining(), handler)) {
                        return emitted;
                    }
                    ++emitted;
                }
            }
        }
        cur.off = rec_start + 9 + static_cast<size_t>(length);
    }
    return emitted;
}

size_t McapReader::for_each_message(const MessageFilter& filter, const Handler& handler) {
    if (!opened_) {
        open();
    }
    size_t emitted = 0;
    for (const auto& seg : segments_) {
        if (filter.max_messages > 0 && static_cast<int64_t>(emitted) >= filter.max_messages) {
            break;
        }
        if (seg.kind == Segment::Kind::Message) {
            const ChannelInfo* ch = channel_of(seg.channel_id);
            if (ch == nullptr || !filter.accepts(ch->topic, seg.log_time_ns)) {
                continue;
            }
            file_.seekg(seg.offset);
            if (!read_bytes(file_, static_cast<size_t>(seg.length), message_buffer_)) {
                continue;
            }
            if (!emit(seg.channel_id, seg.log_time_ns, seg.publish_time_ns,
                      message_buffer_.data(), message_buffer_.size(), handler)) {
                return emitted;
            }
            ++emitted;
            continue;
        }

        // ── 分块：解压后走内部记录 ──
        std::vector<uint8_t> raw(static_cast<size_t>(seg.length));
        file_.seekg(seg.offset);
        if (seg.length > 0 &&
            !file_.read(reinterpret_cast<char*>(raw.data()),
                        static_cast<std::streamsize>(seg.length))) {
            throw McapError("读取 chunk 数据失败（文件截断？）");
        }
        const std::string& comp = seg.compression;
        if (comp.empty() || comp == "none") {
            chunk_buffer_ = std::move(raw);
        } else if (comp == "lz4") {
            chunk_buffer_ = detail_lz4::decompress_frame(raw.data(), raw.size(),
                                                         static_cast<size_t>(seg.uncompressed_size));
        } else if (comp == "zstd") {
#ifdef DATATOOLS_CPP_HAS_ZSTD
            chunk_buffer_ = detail_zstd::decompress(
                raw.data(), raw.size(), static_cast<size_t>(seg.uncompressed_size));
#else
            throw McapError(
                "MCAP chunk 使用 zstd 压缩：本构建未链接 zstd。"
                "两种办法：(1) 用 datatools_cpp/tests/mcap_recompress.py 把文件转存为 lz4/none；"
                "(2) 用 xmake f --zstd=y 重新配置（需要能装 zstd 包的网络）。"
                "Python 端 datatools 直接支持 zstd，无需转存。");
#endif
        } else {
            throw McapError("不支持的 chunk 压缩方式: " + comp);
        }

        emitted = iterate_chunk(filter, handler, emitted);
    }
    return emitted;
}

}  // namespace source
}  // namespace datatools
