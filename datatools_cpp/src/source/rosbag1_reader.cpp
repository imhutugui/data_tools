// datatools_cpp — ROS1 bag (rosbag v2.0) 读取器实现。
//
// 与 Python 端 datatools/source/rosbag1_source.py 同构；两处**关键格式细节**
// 都在下面注释标明（时间字段布局、CHUNK_INFO 计数语义）。

#include "datatools_cpp/source/rosbag1_reader.hpp"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <map>
#include <utility>

#include "datatools_cpp/detail/bytes.hpp"
#include "lz4_util.hpp"

namespace datatools {
namespace source {

namespace {

using detail::le_u32;
using detail::le_u64;

constexpr const char* kBagMagic = "#ROSBAG V2.0";

constexpr uint8_t kOpMsgData = 0x02;
constexpr uint8_t kOpBagHeader = 0x03;
constexpr uint8_t kOpIndexData = 0x04;
constexpr uint8_t kOpChunk = 0x05;
constexpr uint8_t kOpChunkInfo = 0x06;
constexpr uint8_t kOpConnection = 0x07;

/// 记录 header（或 CONNECTION 的 data）解析结果：`name=value` 字段串。
using FieldMap = std::map<std::string, std::string>;

/// 解析 `uint32 field_len | "name=value"` 串联的字段串。
bool parse_fields(const uint8_t* buf, size_t len, FieldMap& out) {
    out.clear();
    size_t off = 0;
    while (off + 4 <= len) {
        const uint32_t flen = le_u32(buf + off);
        off += 4;
        if (off + flen > len) {
            return false;
        }
        std::string field(reinterpret_cast<const char*>(buf + off), flen);
        off += flen;
        const size_t eq = field.find('=');
        if (eq == std::string::npos) {
            continue;  // 无 '=' 的字段忽略
        }
        out.emplace(field.substr(0, eq), field.substr(eq + 1));
    }
    return true;
}

std::string field_str(const FieldMap& fields, const char* name,
                      const std::string& fallback = std::string()) {
    const auto it = fields.find(name);
    return it == fields.end() ? fallback : it->second;
}

uint32_t field_u32(const FieldMap& fields, const char* name, uint32_t fallback = 0) {
    const auto it = fields.find(name);
    if (it == fields.end() || it->second.size() < 4) {
        return fallback;
    }
    return le_u32(reinterpret_cast<const uint8_t*>(it->second.data()));
}

/// 文件中的一条记录（读取后流位于 data 起始处）。
struct BagRecord {
    uint8_t op = 0xFF;
    FieldMap header;
    std::streamoff data_offset = 0;
    uint32_t data_len = 0;
};

bool next_record(std::istream& in, BagRecord& rec) {
    uint8_t buf[4];
    if (!in.read(reinterpret_cast<char*>(buf), 4)) {
        return false;
    }
    const uint32_t hlen = le_u32(buf);
    std::vector<uint8_t> hbuf(hlen);
    if (hlen > 0 && !in.read(reinterpret_cast<char*>(hbuf.data()), hlen)) {
        return false;
    }
    if (!in.read(reinterpret_cast<char*>(buf), 4)) {
        return false;
    }
    rec.data_len = le_u32(buf);
    if (!parse_fields(hbuf.data(), hbuf.size(), rec.header)) {
        return false;
    }
    const auto op = rec.header.find("op");
    rec.op = (op != rec.header.end() && !op->second.empty())
                 ? static_cast<uint8_t>(op->second[0])
                 : static_cast<uint8_t>(0xFF);
    rec.data_offset = static_cast<std::streamoff>(in.tellg());
    return true;
}

/// 内存中的记录游标（用于 chunk 内部记录流）。
struct MemRecord {
    uint8_t op = 0xFF;
    FieldMap header;
    const uint8_t* data = nullptr;
    uint32_t data_len = 0;
};

class MemWalker {
public:
    MemWalker(const uint8_t* data, size_t size) : data_(data), size_(size) {}

    bool next(MemRecord& rec) {
        if (off_ + 4 > size_) {
            return false;
        }
        const uint32_t hlen = le_u32(data_ + off_);
        off_ += 4;
        if (off_ + hlen + 4 > size_) {
            return false;
        }
        if (!parse_fields(data_ + off_, hlen, rec.header)) {
            return false;
        }
        off_ += hlen;
        rec.data_len = le_u32(data_ + off_);
        off_ += 4;
        if (off_ + rec.data_len > size_) {
            return false;
        }
        rec.data = data_ + off_;
        const auto op = rec.header.find("op");
        rec.op = (op != rec.header.end() && !op->second.empty())
                     ? static_cast<uint8_t>(op->second[0])
                     : static_cast<uint8_t>(0xFF);
        off_ += rec.data_len;
        return true;
    }

private:
    const uint8_t* data_ = nullptr;
    size_t size_ = 0;
    size_t off_ = 0;
};

/// 按 chunk 声明的压缩方式解压。
std::vector<uint8_t> decompress_chunk(const std::string& compression,
                                      const std::vector<uint8_t>& raw,
                                      uint64_t uncompressed_size) {
    if (compression.empty() || compression == "none") {
        return raw;
    }
    if (compression == "lz4") {
        return detail_lz4::decompress_frame(raw.data(), raw.size(),
                                            static_cast<size_t>(uncompressed_size));
    }
    if (compression == "bz2") {
        throw Ros1BagError(
            "bag 的 chunk 使用 bz2 压缩：本 C++ 读取器未链接 bzip2。"
            "可用 Python 端（datatools.source.rosbag1_source）读取，或先用无压缩/bz2 "
            "工具转存为 none/lz4。");
    }
    throw Ros1BagError("不支持的 chunk 压缩方式: " + compression);
}

}  // namespace

bool is_ros1_bag(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        return false;
    }
    char buf[12] = {0};
    in.read(buf, sizeof(buf));
    return in.gcount() == static_cast<std::streamsize>(sizeof(buf)) &&
           std::memcmp(buf, kBagMagic, sizeof(buf)) == 0;
}

Ros1BagReader::Ros1BagReader(std::string path) : path_(std::move(path)) {}

Ros1BagReader::~Ros1BagReader() { close(); }

void Ros1BagReader::open() {
    if (opened_) {
        return;
    }
    file_.open(path_, std::ios::binary);
    if (!file_) {
        throw Ros1BagError("无法打开文件: " + path_);
    }
    std::string magic;
    std::getline(file_, magic);
    if (magic.compare(0, std::strlen(kBagMagic), kBagMagic) != 0) {
        file_.close();
        throw Ros1BagError("不是 ROS1 bag v2.0 文件（文件头 "
                           "\"" + magic.substr(0, 12) + "\"）: " + path_);
    }
    scan();
    compute_counts();
    opened_ = true;
}

void Ros1BagReader::close() {
    if (file_.is_open()) {
        file_.close();
    }
    connections_.clear();
    segments_.clear();
    chunk_infos_.clear();
    chunk_times_.clear();
    counts_.clear();
    chunk_buffer_.clear();
    opened_ = false;
}

std::optional<std::pair<int64_t, int64_t>> Ros1BagReader::time_range_ns() {
    if (!opened_) {
        open();
    }
    bool any = false;
    int64_t first = 0, last = 0;
    const auto take_start = [&](int64_t t) {
        if (t > 0) {
            first = any ? std::min(first, t) : t;
            any = true;
        }
    };
    const auto take_end = [&](int64_t t) {
        if (t > 0) {
            last = any ? std::max(last, t) : t;
            any = true;
        }
    };
    for (const auto& [start_ns, end_ns] : chunk_times_) {
        take_start(start_ns);
        take_end(end_ns);
    }
    for (const auto& seg : segments_) {
        if (seg.kind == Segment::Kind::Message) {
            take_start(seg.time_ns);
            take_end(seg.time_ns);
        }
    }
    if (!any || last <= first) {
        return std::nullopt;
    }
    return std::make_pair(first, last);
}

void Ros1BagReader::read_chunk_info(const std::map<std::string, std::string>& header,
                                    std::streamoff data_off, uint32_t data_len) {
    // CHUNK_INFO: header 有 chunk_pos/start_time/end_time/count，data 为 count
    // 组 (conn_id u32, msg_count u32) —— count 是“连接数量”，不是 data 里的
    // 条目长度。
    std::vector<uint8_t> data(data_len);
    file_.clear();
    file_.seekg(data_off);
    if (data_len > 0) {
        file_.read(reinterpret_cast<char*>(data.data()), data_len);
    }
    const uint32_t count =
        field_u32(header, "count", static_cast<uint32_t>(data.size() / 8));
    std::vector<std::pair<uint32_t, uint32_t>> entries;
    for (uint32_t i = 0; i < count && (i + 1) * 8 <= data.size(); ++i) {
        entries.emplace_back(le_u32(data.data() + i * 8), le_u32(data.data() + i * 8 + 4));
    }
    chunk_infos_.emplace_back(0, std::move(entries));
    // D-1: start/end time 落下来（secs+nsecs 组合，不是 uint64 ns）。
    int64_t start_ns = 0, end_ns = 0;
    const auto st = header.find("start_time");
    if (st != header.end() && st->second.size() >= 8) {
        start_ns = detail::bag_time_ns(reinterpret_cast<const uint8_t*>(st->second.data()));
    }
    const auto et = header.find("end_time");
    if (et != header.end() && et->second.size() >= 8) {
        end_ns = detail::bag_time_ns(reinterpret_cast<const uint8_t*>(et->second.data()));
    }
    chunk_times_.emplace_back(start_ns, end_ns);
}

bool Ros1BagReader::open_index_only() {
    if (opened_) {
        return true;
    }
    file_.open(path_, std::ios::binary);
    if (!file_) {
        return false;
    }
    std::string magic;
    std::getline(file_, magic);
    if (magic.compare(0, std::strlen(kBagMagic), kBagMagic) != 0) {
        close();
        return false;
    }
    // BAG_HEADER 必是第二条记录；index_pos 指向文件尾索引段。
    BagRecord rec;
    if (!next_record(file_, rec) || rec.op != kOpBagHeader) {
        close();
        return false;
    }
    const auto ip = rec.header.find("index_pos");
    const uint64_t index_pos =
        (ip != rec.header.end() && ip->second.size() >= 8)
            ? le_u64(reinterpret_cast<const uint8_t*>(ip->second.data()))
            : 0;
    if (index_pos == 0) {
        close();  // 未分块/未收尾：无索引（调用方退回 open()）
        return false;
    }
    // 头部只扫到第一条 CHUNK/MSG_DATA 为止，抄一份 CONNECTION 登记表（真实
    // 写法把 CONNECTION 放 bag 头部；测试夹具放在尾部索引段，两处都覆盖）。
    // 然后**直接 seek 到 index_pos**：头部连接段之后与尾部索引段之间的所有
    // data（CHUNK 载荷）一字节都不读。
    file_.clear();
    BagRecord hrec;
    while (next_record(file_, hrec)) {
        if (hrec.op == kOpChunk || hrec.op == kOpMsgData) {
            break;
        }
        if (hrec.op == kOpConnection) {
            read_connection(hrec.header, hrec.data_offset, hrec.data_len);
        }
        file_.seekg(hrec.data_offset + static_cast<std::streamoff>(hrec.data_len));
        file_.clear();
    }
    file_.clear();
    file_.seekg(static_cast<std::streamoff>(index_pos));
    BagRecord irec;
    while (next_record(file_, irec)) {
        switch (irec.op) {
            case kOpConnection:
                read_connection(irec.header, irec.data_offset, irec.data_len);
                break;
            case kOpChunkInfo:
                read_chunk_info(irec.header, irec.data_offset, irec.data_len);
                break;
            default:
                break;  // INDEX_DATA 等：跳过
        }
        file_.seekg(irec.data_offset + static_cast<std::streamoff>(irec.data_len));
        file_.clear();
    }
    file_.clear();
    compute_counts();
    opened_ = true;
    return true;
}

void Ros1BagReader::scan() {
    file_.clear();
    file_.seekg(0);
    std::string magic;
    std::getline(file_, magic);  // 跳过 "#ROSBAG V2.0" 行

    BagRecord rec;
    while (next_record(file_, rec)) {
        switch (rec.op) {
            case kOpConnection:
                read_connection(rec.header, rec.data_offset, rec.data_len);
                break;

            case kOpChunk: {
                Segment seg;
                seg.kind = Segment::Kind::Chunk;
                seg.offset = rec.data_offset;
                seg.length = rec.data_len;
                seg.compression = field_str(rec.header, "compression", "none");
                seg.uncompressed_size = field_u32(rec.header, "size");
                segments_.push_back(seg);
                break;
            }

            case kOpChunkInfo:
                read_chunk_info(rec.header, rec.data_offset, rec.data_len);
                break;

            case kOpMsgData: {
                // 未分块的 bag：消息直接位于顶层
                Segment seg;
                seg.kind = Segment::Kind::Message;
                seg.offset = rec.data_offset;
                seg.length = rec.data_len;
                seg.conn_id = field_u32(rec.header, "conn");
                const auto t = rec.header.find("time");
                seg.time_ns = (t != rec.header.end() && t->second.size() >= 8)
                                  ? detail::bag_time_ns(
                                        reinterpret_cast<const uint8_t*>(t->second.data()))
                                  : 0;
                segments_.push_back(seg);
                break;
            }

            default:
                break;  // BAG_HEADER / INDEX_DATA 等：跳过
        }
        file_.seekg(rec.data_offset + static_cast<std::streamoff>(rec.data_len));
    }
    file_.clear();
}

void Ros1BagReader::read_connection(const FieldMap& header, std::streamoff data_off,
                                    uint32_t data_len) {
    std::vector<uint8_t> data(data_len);
    const std::streampos pos = file_.tellg();
    file_.seekg(data_off);
    if (data_len > 0) {
        file_.read(reinterpret_cast<char*>(data.data()), data_len);
    }
    file_.seekg(pos);

    FieldMap fields;
    parse_fields(data.data(), data.size(), fields);
    register_connection(header, fields);
}

void Ros1BagReader::register_connection(const FieldMap& header, const FieldMap& fields) {
    Ros1Connection conn;
    conn.id = field_u32(header, "conn");
    conn.topic = field_str(header, "topic", field_str(fields, "topic"));
    conn.msgtype = field_str(fields, "type");
    conn.md5sum = field_str(fields, "md5sum");
    conn.message_definition = field_str(fields, "message_definition");
    conn.callerid = field_str(fields, "callerid");
    conn.latching = std::atoi(field_str(fields, "latching", "0").c_str());
    connections_[conn.id] = conn;
}

void Ros1BagReader::compute_counts() {
    counts_.clear();
    for (const auto& info : chunk_infos_) {
        for (const auto& entry : info.second) {
            const auto it = connections_.find(entry.first);
            if (it != connections_.end()) {
                counts_[it->second.topic] += static_cast<int64_t>(entry.second);
            }
        }
    }
    for (const auto& seg : segments_) {
        if (seg.kind != Segment::Kind::Message) {
            continue;
        }
        const auto it = connections_.find(seg.conn_id);
        if (it != connections_.end()) {
            counts_[it->second.topic] += 1;
        }
    }
}

std::vector<TopicInfo> Ros1BagReader::discover() {
    if (!opened_) {
        open();
    }
    std::vector<TopicInfo> topics;
    topics.reserve(connections_.size());
    for (const auto& kv : connections_) {
        const Ros1Connection& conn = kv.second;
        TopicInfo info;
        info.name = conn.topic;
        info.schema_name = conn.msgtype;
        info.schema_encoding = kSchemaEncodingRos1Msg;
        info.schema_definition = conn.message_definition;
        const auto it = counts_.find(conn.topic);
        info.message_count = it == counts_.end() ? 0 : it->second;
        topics.push_back(std::move(info));
    }
    return topics;
}

bool Ros1BagReader::emit(std::string_view topic, std::string_view schema_name,
                         std::string_view definition, int64_t time_ns,
                         const uint8_t* data, size_t size,
                         const Handler& handler) const {
    RawMessage msg;
    msg.topic = topic;
    msg.schema_name = schema_name;
    msg.message_encoding = kEncodingRos1;
    msg.schema_definition = definition;
    msg.timestamp_ns = time_ns;
    msg.log_time_ns = time_ns;
    msg.data = data;
    msg.size = size;
    return handler(msg);
}

size_t Ros1BagReader::for_each_message(const MessageFilter& filter,
                                       const Handler& handler) {
    if (!opened_) {
        open();
    }
    size_t emitted = 0;
    const auto limit_reached = [&]() {
        return filter.max_messages > 0 &&
               static_cast<int64_t>(emitted) >= filter.max_messages;
    };

    for (const auto& seg : segments_) {
        if (limit_reached()) {
            break;
        }

        if (seg.kind == Segment::Kind::Message) {
            const auto it = connections_.find(seg.conn_id);
            if (it == connections_.end() || !filter.accepts(it->second.topic, seg.time_ns)) {
                continue;
            }
            std::vector<uint8_t> data(seg.length);
            file_.seekg(seg.offset);
            if (seg.length > 0) {
                file_.read(reinterpret_cast<char*>(data.data()), seg.length);
            }
            const Ros1Connection& conn = it->second;
            if (!emit(conn.topic, conn.msgtype, conn.message_definition, seg.time_ns,
                      data.data(), data.size(), handler)) {
                return emitted;
            }
            ++emitted;
            continue;
        }

        // ── 分块：解压后按顺序走内部记录 ──
        std::vector<uint8_t> raw(seg.length);
        file_.seekg(seg.offset);
        if (seg.length > 0) {
            file_.read(reinterpret_cast<char*>(raw.data()), seg.length);
        }
        chunk_buffer_ = decompress_chunk(seg.compression, raw, seg.uncompressed_size);

        MemWalker walker(chunk_buffer_.data(), chunk_buffer_.size());
        MemRecord mrec;
        while (walker.next(mrec)) {
            if (mrec.op == kOpConnection) {
                FieldMap fields;
                parse_fields(mrec.data, mrec.data_len, fields);
                register_connection(mrec.header, fields);
                continue;
            }
            if (mrec.op != kOpMsgData) {
                continue;
            }
            if (limit_reached()) {
                return emitted;
            }
            const uint32_t conn_id = field_u32(mrec.header, "conn");
            const auto t = mrec.header.find("time");
            const int64_t time_ns =
                (t != mrec.header.end() && t->second.size() >= 8)
                    ? detail::bag_time_ns(reinterpret_cast<const uint8_t*>(t->second.data()))
                    : 0;
            const auto it = connections_.find(conn_id);
            if (it == connections_.end() || !filter.accepts(it->second.topic, time_ns)) {
                continue;
            }
            const Ros1Connection& conn = it->second;
            if (!emit(conn.topic, conn.msgtype, conn.message_definition, time_ns,
                      mrec.data, mrec.data_len, handler)) {
                return emitted;
            }
            ++emitted;
        }
    }
    return emitted;
}

}  // namespace source
}  // namespace datatools
