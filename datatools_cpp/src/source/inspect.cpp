// datatools_cpp — 容器话题探查实现（见 inspect.hpp 顶部的契约说明）。

#include "datatools_cpp/source/inspect.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <utility>

#include "datatools_cpp/source/mcap_reader.hpp"
#include "datatools_cpp/source/rosbag1_reader.hpp"
#include "datatools_cpp/source/rosbag2_reader.hpp"

namespace datatools {
namespace source {

namespace {

// Python datatools/source/rosbag_source.py 的嗅探常量（逐字对齐）。
constexpr const char* kRos1Magic = "#ROSBAG V2.0";       // 12 字节，无换行
constexpr const char* kSqliteMagic = "SQLite format 3\x00";  // 16 字节
constexpr std::string_view kMcapMagic = "\x89MCAP0";     // 6 字节
constexpr std::streamsize kHeaderProbe = 16;             // 足以区分上述三种容器

/// JSON 字符串转义（含前后引号）。UTF-8 非控制字节原样透传——file/name/schema
/// 都按 UTF-8 进出（与 Python ensure_ascii=False 一致）。
void json_escape_into(const std::string& s, std::string* out) {
    out->push_back('"');
    for (const unsigned char c : s) {
        switch (c) {
            case '"': *out += "\\\""; break;
            case '\\': *out += "\\\\"; break;
            case '\b': *out += "\\b"; break;
            case '\f': *out += "\\f"; break;
            case '\n': *out += "\\n"; break;
            case '\r': *out += "\\r"; break;
            case '\t': *out += "\\t"; break;
            default:
                if (c < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", c);
                    *out += buf;
                } else {
                    out->push_back(static_cast<char>(c));
                }
        }
    }
    out->push_back('"');
}

/// hz 格式化：%.3f 后去掉尾 0（至少保留 1 位小数），使输出形态与
/// Python round(x, 3) 经 json.dumps 的结果一致（10.0 → "10.0"，10.333 → "10.333"）。
std::string fmt_hz(double v) {
    char buf[40];
    std::snprintf(buf, sizeof(buf), "%.3f", v);
    std::string s(buf);
    const auto dot = s.find('.');
    if (dot != std::string::npos) {
        while (!s.empty() && s.back() == '0') {
            s.pop_back();
        }
        if (!s.empty() && s.back() == '.') {
            s.push_back('0');
        }
    }
    return s;
}

/// count * 1e9 / duration，round 到 3 位小数（Python _cmd_list_json 同式）。
/// 注：Python round 是 half-even、std::round 是 half-away，仅当商恰好落在
/// x.xxx5（二进制浮点下几乎不可达）时才有差异，可忽略。
double round3(double v) { return std::round(v * 1000.0) / 1000.0; }

template <typename Reader>
void collect_topics(Reader& reader, InspectResult* result, const std::string& filter) {
    for (const TopicInfo& t : reader.discover()) {
        if (!filter.empty() && t.name.find(filter) == std::string::npos &&
            t.schema_name.find(filter) == std::string::npos) {
            continue;  // 与 Python `list --json` 的过滤语义一致
        }
        InspectTopic it;
        it.name = t.name;
        it.schema = t.schema_name;
        it.count = t.message_count;
        if (result->has_duration && t.message_count >= 0) {
            it.has_hz = true;
            it.hz = round3(static_cast<double>(t.message_count) * 1e9 /
                           static_cast<double>(result->duration_ns));
        }
        result->topics.push_back(std::move(it));
    }
}

template <typename Reader>
void fill_result(Reader& reader, InspectResult* result, const std::string& filter) {
    reader.open();
    if (const auto range = reader.time_range_ns()) {
        const int64_t delta = range->second - range->first;
        if (delta > 0) {
            result->has_duration = true;
            result->duration_ns = delta;
        }
    }
    collect_topics(reader, result, filter);
}

}  // namespace

BagKind detect_bag_kind(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        return BagKind::Unknown;
    }
    char buf[16] = {0};
    in.read(buf, kHeaderProbe);
    const std::string_view head(buf, static_cast<size_t>(in.gcount()));
    if (head.rfind(kRos1Magic, 0) == 0) {
        return BagKind::Ros1Bag;
    }
    if (head.rfind(kMcapMagic, 0) == 0 || head.find("MCAP0") != std::string_view::npos) {
        return BagKind::Mcap;
    }
    if (head.rfind(kSqliteMagic, 0) == 0) {
        return BagKind::Rosbag2Sqlite;
    }
    return BagKind::Unknown;
}

InspectResult inspect_file(const std::string& path, const std::string& filter) {
    InspectResult result;
    result.file = path;
    BagKind kind = detect_bag_kind(path);
    if (kind == BagKind::Unknown) {
        // 与 Python RosbagSource 一致：回退按 MCAP 处理（rosbag2 默认容器），
        // 格式不符时 open() 抛错——不静默吞。
        kind = BagKind::Mcap;
    }
    result.kind = kind;

    switch (kind) {
        case BagKind::Ros1Bag: {
            Ros1BagReader reader(path);
            fill_result(reader, &result, filter);
            break;
        }
        case BagKind::Rosbag2Sqlite: {
            Ros2BagReader reader(path);
            fill_result(reader, &result, filter);
            break;
        }
        case BagKind::Mcap:
        case BagKind::Unknown:
        default: {
            McapReader reader(path);
            fill_result(reader, &result, filter);
            break;
        }
    }
    return result;
}

std::string inspect_to_d1_json(const InspectResult& r) {
    std::string out;
    out.reserve(128 + r.topics.size() * 64);
    out += "{\"file\":";
    json_escape_into(r.file, &out);
    out += ",\"duration_ns\":";
    if (r.has_duration) {
        out += std::to_string(r.duration_ns);
    } else {
        out += "null";
    }
    out += ",\"topics\":[";
    bool first = true;
    for (const InspectTopic& t : r.topics) {
        if (!first) {
            out.push_back(',');
        }
        first = false;
        out += "{\"name\":";
        json_escape_into(t.name, &out);
        out += ",\"schema\":";
        json_escape_into(t.schema, &out);
        out += ",\"count\":";
        out += std::to_string(t.count);
        if (t.has_hz) {
            out += ",\"hz\":";
            out += fmt_hz(t.hz);
        }
        out.push_back('}');
    }
    out += "]}";
    return out;
}

}  // namespace source
}  // namespace datatools
