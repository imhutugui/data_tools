// datatools_cpp — rosbag2 旧版 SQLite (.db3) 读取器实现。
//
// 与 Python 端 datatools/source/rosbag2_source.py 同构。要点：
//   * 只读打开：sqlite3_open_v2(SQLITE_OPEN_READONLY)，永不写录制数据；
//   * 两种年代 schema 兼容：PRAGMA table_info 探测 messages.encoding 列；
//   * 迭代 SQL 与 Python 端逐条对应（JOIN/时间窗/排序/LIMIT）；
//   * 每行 data 是独立 BLOB，拷入行缓冲保证回调期间的生存期。

#include "datatools_cpp/source/rosbag2_reader.hpp"

#include <sqlite3.h>

#include <algorithm>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <utility>

namespace datatools {
namespace source {

namespace {

constexpr const char* kDb3Magic = "SQLite format 3\x00";

/// 绑定 sqlite3 错误消息到异常文本（exec/prepare 失败路径共用）。
std::string with_err(sqlite3* db, const char* what) {
    const char* msg = db ? sqlite3_errmsg(db) : "db not open";
    return std::string(what) + ": " + (msg ? msg : "unknown");
}

// prepare/step 薄封装：旧行（row==DONE）返回 false。
struct Stmt {
    sqlite3_stmt* stmt = nullptr;

    bool prepare(sqlite3* db, const char* sql) {
        return sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr) == SQLITE_OK;
    }
    // 返回 true = 有一行可用（row()）；false = 迭代结束或出错。
    bool step() {
        if (!stmt) {
            return false;
        }
        const int rc = sqlite3_step(stmt);
        return rc == SQLITE_ROW;
    }
    void finalize() {
        if (stmt) {
            sqlite3_finalize(stmt);
            stmt = nullptr;
        }
    }
};

}  // namespace

bool is_rosbag2_sqlite(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        return false;
    }
    char buf[16] = {0};
    in.read(buf, static_cast<std::streamsize>(sizeof(buf)) - 1);
    return in.gcount() == 15 && std::memcmp(buf, kDb3Magic, 15) == 0;
}

Ros2BagReader::Ros2BagReader(std::string path) : path_(std::move(path)) {}

Ros2BagReader::~Ros2BagReader() { close(); }

void Ros2BagReader::open() {
    if (db_ != nullptr) {
        return;
    }
    if (!std::filesystem::is_regular_file(path_)) {
        throw Ros2BagError("不是文件（rosbag2 目录形式暂不支持）: " + path_);
    }
    if (!is_rosbag2_sqlite(path_)) {
        throw Ros2BagError("不是 SQLite 容器（文件头非 SQLite format 3）: " + path_);
    }
    if (sqlite3_open_v2(path_.c_str(), &db_, SQLITE_OPEN_READONLY, nullptr) != SQLITE_OK) {
        const std::string err = with_err(db_, "sqlite3_open_v2");
        if (db_) {
            sqlite3_close(db_);
            db_ = nullptr;
        }
        throw Ros2BagError(err);
    }
    try {
        load_topics();
        load_counts();
    } catch (...) {
        close();
        throw;
    }
}

void Ros2BagReader::close() {
    if (db_ != nullptr) {
        sqlite3_close(db_);
        db_ = nullptr;
    }
    topics_.clear();
    counts_.clear();
    counts_by_name_.clear();
    has_encoding_col_ = false;
}

void Ros2BagReader::load_topics() {
    // 语句失败 ⇒ 大概率不是 rosbag2 容器（缺 topics/messages 表）。
    Stmt topics_stmt;
    if (!topics_stmt.prepare(
            db_, "SELECT id, name, type, serialization_format FROM topics ORDER BY id")) {
        throw Ros2BagError(
            "不是 rosbag2 SQLite 容器（缺 topics/messages 表）: " + path_ + " [" +
            with_err(db_, "prepare") + "]");
    }
    while (topics_stmt.step()) {
        const auto tid = sqlite3_column_int64(topics_stmt.stmt, 0);
        const auto* name = reinterpret_cast<const char*>(sqlite3_column_text(topics_stmt.stmt, 1));
        const auto* type = reinterpret_cast<const char*>(sqlite3_column_text(topics_stmt.stmt, 2));
        const auto* ser =
            reinterpret_cast<const char*>(sqlite3_column_text(topics_stmt.stmt, 3));
        topics_[tid] = {name ? name : "", type ? type : "", (ser && *ser) ? ser : "cdr"};
    }
    topics_stmt.finalize();

    // 新版 schema 才有 messages.encoding 列；没有就按 topics.serialization_format 走。
    Stmt cols_stmt;
    if (!cols_stmt.prepare(db_, "PRAGMA table_info(messages)")) {
        throw Ros2BagError("不是 rosbag2 SQLite 容器（缺 messages 表）: " + path_);
    }
    has_encoding_col_ = false;
    while (cols_stmt.step()) {
        const auto* col_name =
            reinterpret_cast<const char*>(sqlite3_column_text(cols_stmt.stmt, 1));
        if (col_name && std::strcmp(col_name, "encoding") == 0) {
            has_encoding_col_ = true;
        }
    }
    cols_stmt.finalize();

    if (topics_.empty()) {
        // 空 topics 表：更像目录而不是容器（正常容器至少有 1 topic）。
        throw Ros2BagError("rosbag2 容器 topics 表为空: " + path_);
    }
}

void Ros2BagReader::load_counts() {
    Stmt count_stmt;
    if (!count_stmt.prepare(db_, "SELECT topic_id, COUNT(*) FROM messages GROUP BY topic_id")) {
        throw Ros2BagError("不是 rosbag2 SQLite 容器（缺 messages 表）: " + path_);
    }
    while (count_stmt.step()) {
        const auto tid = sqlite3_column_int64(count_stmt.stmt, 0);
        const auto count = sqlite3_column_int64(count_stmt.stmt, 1);
        counts_[tid] = count;
    }
    count_stmt.finalize();

    counts_by_name_.clear();
    for (const auto& kv : topics_) {
        const auto it = counts_.find(kv.first);
        counts_by_name_[std::get<0>(kv.second)] = (it == counts_.end()) ? 0 : it->second;
    }
}

int64_t Ros2BagReader::message_count(const std::string& topic) const {
    const auto it = counts_by_name_.find(topic);
    return it == counts_by_name_.end() ? -1 : it->second;
}

std::optional<std::pair<int64_t, int64_t>> Ros2BagReader::time_range_ns() {
    if (db_ == nullptr) {
        open();
    }
    Stmt stmt;
    if (!stmt.prepare(db_, "SELECT MIN(timestamp), MAX(timestamp) FROM messages")) {
        return std::nullopt;  // 读不到就不臆造（与 Python 端一致：返回 None）
    }
    if (!stmt.step() || sqlite3_column_type(stmt.stmt, 0) == SQLITE_NULL ||
        sqlite3_column_type(stmt.stmt, 1) == SQLITE_NULL) {
        return std::nullopt;  // 空容器
    }
    const int64_t first = sqlite3_column_int64(stmt.stmt, 0);
    const int64_t last = sqlite3_column_int64(stmt.stmt, 1);
    if (last <= first) {
        return std::nullopt;
    }
    return std::make_pair(first, last);
}

std::vector<TopicInfo> Ros2BagReader::discover() {
    if (db_ == nullptr) {
        open();
    }
    std::vector<TopicInfo> out;
    out.reserve(topics_.size());
    for (const auto& kv : topics_) {
        TopicInfo info;
        info.name = std::get<0>(kv.second);
        info.schema_name = std::get<1>(kv.second);
        info.schema_encoding = kSchemaEncodingRos2Msg;
        info.schema_definition = "";  // db3 不含消息定义文本（与 Python 端一致）
        const auto it = counts_.find(kv.first);
        info.message_count = (it == counts_.end()) ? 0 : it->second;
        out.push_back(std::move(info));
    }
    std::sort(out.begin(), out.end(),
              [](const TopicInfo& a, const TopicInfo& b) { return a.name < b.name; });
    return out;
}

size_t Ros2BagReader::for_each_message(const MessageFilter& filter, const Handler& handler) {
    if (db_ == nullptr) {
        open();
    }

    // SQL 与 Python 端 iter_messages 对应：JOIN + 可选 topic IN/时间窗 +
    // ORDER BY timestamp,id（稳定序）+ LIMIT。
    std::string sql =
        "SELECT t.name, t.type, t.serialization_format, m.timestamp, m.data";
    if (has_encoding_col_) {
        sql += ", m.encoding";
    }
    sql += " FROM messages m JOIN topics t ON t.id = m.topic_id";

    std::vector<std::string> where;
    if (!filter.topics.empty()) {
        std::string placeholders;
        for (size_t i = 0; i < filter.topics.size(); ++i) {
            placeholders += (i ? ",?" : "?");
        }
        where.push_back("t.name IN (" + placeholders + ")");
    }
    if (filter.start_time_ns != std::numeric_limits<int64_t>::min()) {
        where.push_back("m.timestamp >= ?");
    }
    if (filter.end_time_ns != std::numeric_limits<int64_t>::max()) {
        where.push_back("m.timestamp <= ?");
    }
    for (size_t i = 0; i < where.size(); ++i) {
        sql += (i ? " AND " : " WHERE ") + where[i];
    }
    sql += " ORDER BY m.timestamp, m.id";
    if (filter.max_messages > 0) {
        sql += " LIMIT ?";
    }

    Stmt stmt;
    if (!stmt.prepare(db_, sql.c_str())) {
        throw Ros2BagError("迭代消息 SQL 失败: " + with_err(db_, "prepare"));
    }

    // 绑定参数：topics 为 TEXT，其余（时间窗/LIMIT）用 int64。
    int bind_idx = 1;
    for (const auto& t : filter.topics) {
        sqlite3_bind_text(stmt.stmt, bind_idx, t.c_str(),
                          static_cast<int>(t.size()), SQLITE_TRANSIENT);
        ++bind_idx;
    }
    int64_t start_ns = filter.start_time_ns;
    int64_t end_ns = filter.end_time_ns;
    int64_t max_n = filter.max_messages;
    const bool has_start = filter.start_time_ns != std::numeric_limits<int64_t>::min();
    const bool has_end = filter.end_time_ns != std::numeric_limits<int64_t>::max();
    if (has_start) {
        sqlite3_bind_int64(stmt.stmt, bind_idx++, start_ns);
    }
    if (has_end) {
        sqlite3_bind_int64(stmt.stmt, bind_idx++, end_ns);
    }
    if (filter.max_messages > 0) {
        sqlite3_bind_int64(stmt.stmt, bind_idx++, max_n);
    }

    size_t emitted = 0;
    // 行缓冲：sqlite3_column_blob 指针在下一次 step 后失效，必须先拷贝再回调。
    std::vector<uint8_t> data_buf;
    while (stmt.step()) {
        const auto* name = reinterpret_cast<const char*>(sqlite3_column_text(stmt.stmt, 0));
        const auto* type = reinterpret_cast<const char*>(sqlite3_column_text(stmt.stmt, 1));
        const auto* ser = reinterpret_cast<const char*>(sqlite3_column_text(stmt.stmt, 2));
        const auto ts_ns = sqlite3_column_int64(stmt.stmt, 3);
        const auto* blob = reinterpret_cast<const uint8_t*>(sqlite3_column_blob(stmt.stmt, 4));
        const auto blob_n = static_cast<size_t>(sqlite3_column_bytes(stmt.stmt, 4));

        // 新版表有 encoding 列时用列值，否则用 topic 的 serialization_format。
        const char* enc_col = has_encoding_col_
                                  ? reinterpret_cast<const char*>(sqlite3_column_text(stmt.stmt, 5))
                                  : nullptr;
        const char* enc = (enc_col && *enc_col) ? enc_col : (ser && *ser) ? ser : "cdr";

        RawMessage msg;
        msg.topic = name ? name : "";
        msg.schema_name = type ? type : "";
        msg.message_encoding = enc;
        msg.schema_definition = "";
        msg.timestamp_ns = ts_ns;
        msg.log_time_ns = ts_ns;  // db3 没有独立的 log time（与 Python 端一致）
        data_buf.assign(blob, blob + blob_n);
        msg.data = data_buf.data();
        msg.size = data_buf.size();
        if (!handler(msg)) {
            break;
        }
        ++emitted;
    }
    stmt.finalize();
    return emitted;
}

}  // namespace source
}  // namespace datatools
