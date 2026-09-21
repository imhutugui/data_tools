// datatools_cpp — 极简 JSON 工具（无第三方依赖）。
//
// WebSocket (Foxglove) 后端只需要处理少量固定形状的 JSON 消息
// （serverInfo / advertise / subscribe / unsubscribe），因此这里实现一个
// 覆盖 RFC 8259 核心子集的解析器 + 序列化器，避免为 datatools_cpp
// 引入 nlohmann/json 或 jsoncpp 依赖。
//
// 支持：null / bool / int64 / double / string / array / object。
// 不支持：注释、尾随逗号、NaN/Infinity（序列化时按 null 处理）。
//
// 用法:
//
//     using datatools::json_lite::Json;
//     auto obj = Json::make_object();
//     obj.set("op", "subscribe");
//     obj.set("id", 7);
//     std::string text = obj.dump();
//
//     Json parsed = Json::parse(text);      // 解析失败抛 std::runtime_error
//     if (parsed.at("op").as_string() == "subscribe") { ... }

#ifndef DATATOOLS_CPP_JSON_LITE_HPP
#define DATATOOLS_CPP_JSON_LITE_HPP

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace datatools {
namespace json_lite {

class Json {
public:
    using Array = std::vector<Json>;
    using Object = std::map<std::string, Json>;

    Json() : value_(nullptr) {}
    Json(std::nullptr_t) : value_(nullptr) {}
    Json(bool v) : value_(v) {}
    Json(int v) : value_(static_cast<int64_t>(v)) {}
    Json(long v) : value_(static_cast<int64_t>(v)) {}
    Json(long long v) : value_(static_cast<int64_t>(v)) {}
    Json(unsigned v) : value_(static_cast<int64_t>(v)) {}
    Json(unsigned long v) : value_(static_cast<int64_t>(v)) {}
    Json(unsigned long long v) : value_(static_cast<int64_t>(v)) {}
    Json(double v) : value_(v) {}
    Json(const char* v) : value_(std::string(v == nullptr ? "" : v)) {}
    Json(std::string v) : value_(std::move(v)) {}

    static Json make_object() {
        Json j;
        j.value_ = std::make_shared<Object>();
        return j;
    }
    static Json make_array() {
        Json j;
        j.value_ = std::make_shared<Array>();
        return j;
    }

    // --- 类型查询 ---
    bool is_null() const { return std::holds_alternative<std::nullptr_t>(value_); }
    bool is_bool() const { return std::holds_alternative<bool>(value_); }
    bool is_int() const { return std::holds_alternative<int64_t>(value_); }
    bool is_double() const { return std::holds_alternative<double>(value_); }
    bool is_number() const { return is_int() || is_double(); }
    bool is_string() const { return std::holds_alternative<std::string>(value_); }
    bool is_array() const {
        return std::holds_alternative<std::shared_ptr<Array>>(value_);
    }
    bool is_object() const {
        return std::holds_alternative<std::shared_ptr<Object>>(value_);
    }

    // --- 取值（类型不符返回默认值）---
    bool as_bool(bool def = false) const {
        return is_bool() ? std::get<bool>(value_) : def;
    }
    int64_t as_int64(int64_t def = 0) const {
        if (is_int()) return std::get<int64_t>(value_);
        if (is_double()) return static_cast<int64_t>(std::get<double>(value_));
        return def;
    }
    double as_double(double def = 0.0) const {
        if (is_double()) return std::get<double>(value_);
        if (is_int()) return static_cast<double>(std::get<int64_t>(value_));
        return def;
    }
    std::string as_string(const std::string& def = std::string()) const {
        return is_string() ? std::get<std::string>(value_) : def;
    }

    // --- object 访问 ---
    Json& set(std::string key, Json v) {
        if (!is_object()) {
            *this = make_object();
        }
        (*std::get<std::shared_ptr<Object>>(value_))[std::move(key)] = std::move(v);
        return *this;
    }
    const Json& at(const std::string& key) const {
        static const Json k_null;
        if (!is_object()) return k_null;
        const auto& obj = *std::get<std::shared_ptr<Object>>(value_);
        const auto it = obj.find(key);
        return it == obj.end() ? k_null : it->second;
    }
    bool has(const std::string& key) const {
        return is_object() &&
               std::get<std::shared_ptr<Object>>(value_)->count(key) > 0;
    }

    // --- array 访问 ---
    Json& push(Json v) {
        if (!is_array()) {
            *this = make_array();
        }
        std::get<std::shared_ptr<Array>>(value_)->push_back(std::move(v));
        return *this;
    }
    size_t size() const {
        if (is_array()) return std::get<std::shared_ptr<Array>>(value_)->size();
        if (is_object()) return std::get<std::shared_ptr<Object>>(value_)->size();
        return 0;
    }
    const Json& operator[](size_t index) const {
        static const Json k_null;
        if (!is_array()) return k_null;
        const auto& arr = *std::get<std::shared_ptr<Array>>(value_);
        return index < arr.size() ? arr[index] : k_null;
    }

    /// 序列化为紧凑 JSON 文本（UTF-8）。
    std::string dump() const {
        std::string out;
        out.reserve(128);
        dump_into(*this, out);
        return out;
    }

    /// 解析 JSON 文本；失败抛 std::runtime_error。
    static Json parse(std::string_view text);

private:
    std::variant<std::nullptr_t, bool, int64_t, double, std::string,
                 std::shared_ptr<Array>, std::shared_ptr<Object>>
        value_;

    static void dump_into(const Json& j, std::string& out) {
        switch (j.value_.index()) {
            case 0:  // null
                out += "null";
                break;
            case 1:  // bool
                out += std::get<bool>(j.value_) ? "true" : "false";
                break;
            case 2: {  // int64
                out += std::to_string(std::get<int64_t>(j.value_));
                break;
            }
            case 3: {  // double
                const double d = std::get<double>(j.value_);
                if (!std::isfinite(d)) {
                    out += "null";  // JSON 无 NaN/Infinity
                    break;
                }
                char buf[40];
                std::snprintf(buf, sizeof(buf), "%.17g", d);
                out += buf;
                // 保持 JSON number 语义（形如 1 也输出 1.0？——不必，1 合法）
                break;
            }
            case 4:  // string
                dump_string(std::get<std::string>(j.value_), out);
                break;
            case 5: {  // array
                out += '[';
                const auto& arr = *std::get<std::shared_ptr<Array>>(j.value_);
                for (size_t i = 0; i < arr.size(); ++i) {
                    if (i != 0) out += ',';
                    dump_into(arr[i], out);
                }
                out += ']';
                break;
            }
            default: {  // object
                out += '{';
                const auto& obj = *std::get<std::shared_ptr<Object>>(j.value_);
                bool first = true;
                for (const auto& kv : obj) {
                    if (!first) out += ',';
                    first = false;
                    dump_string(kv.first, out);
                    out += ':';
                    dump_into(kv.second, out);
                }
                out += '}';
                break;
            }
        }
    }

    static void dump_string(const std::string& s, std::string& out) {
        out += '"';
        for (char c : s) {
            const unsigned char uc = static_cast<unsigned char>(c);
            switch (c) {
                case '"': out += "\\\""; break;
                case '\\': out += "\\\\"; break;
                case '\n': out += "\\n"; break;
                case '\r': out += "\\r"; break;
                case '\t': out += "\\t"; break;
                case '\b': out += "\\b"; break;
                case '\f': out += "\\f"; break;
                default:
                    if (uc < 0x20) {
                        char buf[8];
                        std::snprintf(buf, sizeof(buf), "\\u%04x", uc);
                        out += buf;
                    } else {
                        out += c;  // UTF-8 原样输出
                    }
            }
        }
        out += '"';
    }
};

// ------------------------------------------------------------------
// 解析器
// ------------------------------------------------------------------
namespace detail {

class Parser {
public:
    explicit Parser(std::string_view text) : s_(text) {}

    Json parse() {
        skip_ws();
        Json v = parse_value();
        skip_ws();
        if (i_ != s_.size()) {
            fail("trailing characters after JSON value");
        }
        return v;
    }

private:
    std::string_view s_;
    size_t i_ = 0;

    [[noreturn]] void fail(const std::string& what) const {
        throw std::runtime_error("json parse error at offset " +
                                 std::to_string(i_) + ": " + what);
    }

    char peek() const { return i_ < s_.size() ? s_[i_] : '\0'; }

    void skip_ws() {
        while (i_ < s_.size()) {
            const char c = s_[i_];
            if (c == ' ' || c == '\t' || c == '\n' || c == '\r') {
                ++i_;
            } else {
                break;
            }
        }
    }

    Json parse_value() {
        if (i_ >= s_.size()) fail("unexpected end of input");
        switch (s_[i_]) {
            case '{': return parse_object();
            case '[': return parse_array();
            case '"': return Json(parse_string());
            case 't':
                expect_literal("true");
                return Json(true);
            case 'f':
                expect_literal("false");
                return Json(false);
            case 'n':
                expect_literal("null");
                return Json(nullptr);
            default: return parse_number();
        }
    }

    void expect_literal(std::string_view lit) {
        if (s_.substr(i_, lit.size()) != lit) fail("invalid literal");
        i_ += lit.size();
    }

    Json parse_object() {
        ++i_;  // '{'
        Json obj = Json::make_object();
        skip_ws();
        if (peek() == '}') {
            ++i_;
            return obj;
        }
        while (true) {
            skip_ws();
            if (peek() != '"') fail("expected object key string");
            std::string key = parse_string();
            skip_ws();
            if (peek() != ':') fail("expected ':' after key");
            ++i_;
            skip_ws();
            obj.set(std::move(key), parse_value());
            skip_ws();
            const char c = peek();
            if (c == ',') {
                ++i_;
                continue;
            }
            if (c == '}') {
                ++i_;
                return obj;
            }
            fail("expected ',' or '}' in object");
        }
    }

    Json parse_array() {
        ++i_;  // '['
        Json arr = Json::make_array();
        skip_ws();
        if (peek() == ']') {
            ++i_;
            return arr;
        }
        while (true) {
            skip_ws();
            arr.push(parse_value());
            skip_ws();
            const char c = peek();
            if (c == ',') {
                ++i_;
                continue;
            }
            if (c == ']') {
                ++i_;
                return arr;
            }
            fail("expected ',' or ']' in array");
        }
    }

    std::string parse_string() {
        ++i_;  // opening quote
        std::string out;
        while (i_ < s_.size()) {
            const char c = s_[i_++];
            if (c == '"') return out;
            if (c != '\\') {
                out += c;
                continue;
            }
            if (i_ >= s_.size()) fail("unterminated escape");
            const char e = s_[i_++];
            switch (e) {
                case '"': out += '"'; break;
                case '\\': out += '\\'; break;
                case '/': out += '/'; break;
                case 'b': out += '\b'; break;
                case 'f': out += '\f'; break;
                case 'n': out += '\n'; break;
                case 'r': out += '\r'; break;
                case 't': out += '\t'; break;
                case 'u': {
                    if (i_ + 4 > s_.size()) fail("bad \\u escape");
                    unsigned code = 0;
                    for (int k = 0; k < 4; ++k) {
                        const char h = s_[i_ + static_cast<size_t>(k)];
                        code <<= 4;
                        if (h >= '0' && h <= '9') code |= static_cast<unsigned>(h - '0');
                        else if (h >= 'a' && h <= 'f') code |= static_cast<unsigned>(h - 'a' + 10);
                        else if (h >= 'A' && h <= 'F') code |= static_cast<unsigned>(h - 'A' + 10);
                        else fail("bad hex digit in \\u escape");
                    }
                    i_ += 4;
                    // 仅支持 BMP（不含代理对）；WS 消息用不到非 BMP 字符
                    append_utf8(code, out);
                    break;
                }
                default: fail("unknown escape sequence");
            }
        }
        fail("unterminated string");
    }

    static void append_utf8(unsigned code, std::string& out) {
        if (code < 0x80) {
            out += static_cast<char>(code);
        } else if (code < 0x800) {
            out += static_cast<char>(0xC0 | (code >> 6));
            out += static_cast<char>(0x80 | (code & 0x3F));
        } else {
            out += static_cast<char>(0xE0 | (code >> 12));
            out += static_cast<char>(0x80 | ((code >> 6) & 0x3F));
            out += static_cast<char>(0x80 | (code & 0x3F));
        }
    }

    Json parse_number() {
        const size_t start = i_;
        bool is_double = false;
        if (peek() == '-') ++i_;
        while (i_ < s_.size()) {
            const char c = s_[i_];
            if (c >= '0' && c <= '9') {
                ++i_;
            } else if (c == '.' || c == 'e' || c == 'E' || c == '+' || c == '-') {
                is_double = true;
                ++i_;
            } else {
                break;
            }
        }
        if (i_ == start) fail("invalid number");
        const std::string tok(s_.substr(start, i_ - start));
        try {
            if (is_double) {
                return Json(std::stod(tok));
            }
            return Json(static_cast<int64_t>(std::stoll(tok)));
        } catch (const std::exception&) {
            fail("number out of range: " + tok);
        }
    }
};

}  // namespace detail

inline Json Json::parse(std::string_view text) {
    detail::Parser parser(text);
    return parser.parse();
}

}  // namespace json_lite
}  // namespace datatools

#endif  // DATATOOLS_CPP_JSON_LITE_HPP
