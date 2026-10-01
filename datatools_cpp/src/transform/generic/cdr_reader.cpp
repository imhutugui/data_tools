// datatools_cpp — 通用 CDR / ROS1 解码器实现。

#include "datatools_cpp/transform/generic/cdr_reader.hpp"

#include <cstring>

namespace datatools {
namespace transform {

namespace {

// 标量基类型 → (对齐, 尺寸)，按 ROS2 / ROS1 布局。
// ROS2 IDL: byte == octet == uint8；char == uint8（与 Python _PRIMITIVE_SIZES 同口径）。
struct ScalarLayout { int align; int size; };
ScalarLayout scalar_layout(std::string_view t) {
    if (t == "bool" || t == "byte" || t == "char" ||
        t == "int8" || t == "uint8")  return {1, 1};
    if (t == "int16" || t == "uint16") return {2, 2};
    if (t == "int32" || t == "uint32" || t == "float32") return {4, 4};
    if (t == "int64" || t == "uint64" || t == "float64") return {8, 8};
    return {1, 1};  // 未知 → 保守 1 字节
}

bool is_time_type(std::string_view t) {
    return t == "time" || t == "duration";
}

// ---- 解码游标 ----
class Decoder {
public:
    Decoder(const uint8_t* data, size_t size, const rosmsg::TypeTree& tree,
            bool cdr, FieldValues& out)
        : data_(data), size_(size), tree_(tree), cdr_(cdr), out_(out) {}

    bool run() {
        const auto it = tree_.defs.find(tree_.root);
        if (it == tree_.defs.end()) { ok_ = false; return false; }
        decode_message(it->second, "");
        return ok_;
    }

private:
    const uint8_t* data_;
    size_t size_;
    const rosmsg::TypeTree& tree_;
    bool cdr_;
    bool ok_ = true;
    size_t off_ = 0;
    FieldValues& out_;

    void align_to(int a) {
        if (cdr_ && a > 1) {
            off_ = (off_ + static_cast<size_t>(a) - 1) &
                   ~static_cast<size_t>(a - 1);
        }
    }

    bool need(size_t n) {
        if (off_ + n > size_) { ok_ = false; return false; }
        return true;
    }

    // 所有 read_* 假定调用前已按需对齐（标量 / 字符串长度前缀）。
    uint8_t  rd_u8()  { uint8_t v = data_[off_];  off_ += 1; return v; }
    int8_t   rd_i8()  { return static_cast<int8_t>(rd_u8()); }
    uint16_t rd_u16() { uint16_t v; std::memcpy(&v, data_ + off_, 2); off_ += 2; return v; }
    int16_t  rd_i16() { int16_t v;  std::memcpy(&v, data_ + off_, 2); off_ += 2; return v; }
    uint32_t rd_u32() { uint32_t v; std::memcpy(&v, data_ + off_, 4); off_ += 4; return v; }
    int32_t  rd_i32() { int32_t v;  std::memcpy(&v, data_ + off_, 4); off_ += 4; return v; }
    uint64_t rd_u64() { uint64_t v; std::memcpy(&v, data_ + off_, 8); off_ += 8; return v; }
    int64_t  rd_i64() { int64_t v;  std::memcpy(&v, data_ + off_, 8); off_ += 8; return v; }
    float    rd_f32() { float v;    std::memcpy(&v, data_ + off_, 4); off_ += 4; return v; }
    double   rd_f64() { double v;   std::memcpy(&v, data_ + off_, 8); off_ += 8; return v; }

    // 读一个标量基类型到 number（调用前需已对齐）。
    void read_scalar(std::string_view base, double& out) {
        auto L = scalar_layout(base);
        if (!need(static_cast<size_t>(L.size))) return;
        switch (L.size) {
            case 1: out = (base == "int8") ? static_cast<double>(rd_i8())
                                           : static_cast<double>(rd_u8()); break;
            case 2: out = (base == "int16") ? static_cast<double>(rd_i16())
                                            : static_cast<double>(rd_u16()); break;
            case 4:
                if (base == "float32")      out = static_cast<double>(rd_f32());
                else if (base == "int32")   out = static_cast<double>(rd_i32());
                else                        out = static_cast<double>(rd_u32());
                break;
            case 8:
                if (base == "float64")      out = rd_f64();
                else if (base == "int64")   out = static_cast<double>(rd_i64());
                else                        out = static_cast<double>(rd_u64());
                break;
        }
    }

    // 结构对齐：取成员最大对齐（time/duration 视作 4；标量取其对齐；string 取 4）。
    int struct_align(const rosmsg::MessageType& mt, const std::string& pkg) {
        int a = 1;
        for (const auto& f : mt.fields) {
            if (f.is_constant) continue;
            if (is_time_type(f.base)) { if (a < 4) a = 4; continue; }
            if (f.base == "string") { if (a < 4) a = 4; continue; }
            if (rosmsg::is_scalar_type(f.base)) {
                int sa = scalar_layout(f.base).align;
                if (a < sa) a = sa;
            } else {
                const rosmsg::MessageType* sub = lookup(f.base, pkg);
                if (sub) { int sa = struct_align(*sub, pkg); if (a < sa) a = sa; }
            }
        }
        return a;
    }

    const rosmsg::MessageType* lookup(std::string_view base,
                                      const std::string& pkg) {
        std::string canonical = rosmsg::normalize_ref(base, pkg);
        auto it = tree_.defs.find(canonical);
        return it != tree_.defs.end() ? &it->second : nullptr;
    }

    // builtin time / duration：ROS2 = int32 sec + uint32 nanosec；
    // ROS1 的 time 原语 = uint32 secs + uint32 nsecs（字段名同为 sec/nanosec）。
    void decode_time(const std::string& path) {
        align_to(4);
        if (!need(8)) return;
        int64_t sec = cdr_ ? static_cast<int64_t>(rd_i32())
                           : static_cast<int64_t>(rd_u32());
        uint32_t ns = rd_u32();
        push(path + ".sec", static_cast<double>(sec));
        push(path + ".nanosec", static_cast<double>(ns));
    }

    void decode_element(const rosmsg::Field& f, const std::string& path,
                        const std::string& cur_pkg) {
        if (is_time_type(f.base)) { decode_time(path); return; }
        // 注意顺序：is_scalar_type 把 string 也算标量（对齐 Python _SCALARS），
        // 但 string 在线上是「4 字节长度前缀 + 内容」，必须优先特判，否则会退化成 1 字节 uint8。
        if (f.base == "string") {
            align_to(4);
            if (!need(4)) return;
            uint32_t len = rd_u32();
            if (cdr_) {
                // CDR：len **含**结尾 \0（对齐 mcap CdrReader.string：内容读 len-1，
                // 再跳 1 字节 \0；len<=1 一律空串——不同序列化器对空串给 0 或 1 都合法）。
                // ⚠️ 之前把 \0 读进内容还多跳 1 字节：proto string 恒多 1 字节（逐字节
                // 比对暴露），多跳的字节被后续 4/8 对齐碰巧吸收，数值字段看着全对。
                if (len <= 1) {
                    if (!need(len)) return;
                    off_ += len;
                    push_str(path, "");
                    return;
                }
                if (!need(len)) return;
                push_str(path, std::string(
                                   reinterpret_cast<const char*>(data_ + off_), len - 1));
                off_ += len;
                return;
            }
            // ROS1：len 即内容字节数，无结尾 \0
            if (!need(len)) return;
            push_str(path, std::string(
                               reinterpret_cast<const char*>(data_ + off_), len));
            off_ += len;
            return;
        }
        if (rosmsg::is_scalar_type(f.base)) {
            int al = scalar_layout(f.base).align;
            align_to(al);
            double v = 0;
            read_scalar(f.base, v);
            push(path, v);
            return;
        }
        // 嵌套消息（含 builtin_interfaces/Time 等）
        const rosmsg::MessageType* sub = lookup(f.base, cur_pkg);
        if (!sub) { ok_ = false; return; }
        align_to(struct_align(*sub, cur_pkg));
        decode_message(*sub, path);
    }

    void decode_message(const rosmsg::MessageType& mt, const std::string& prefix) {
        const std::string pkg = mt.pkg;
        for (const auto& f : mt.fields) {
            if (f.is_constant) continue;  // 常量不占字节
            const std::string path =
                prefix.empty() ? f.name : (prefix + "." + f.name);
            if (f.is_array) {
                // uint8 族数组（uint8[]/byte[]/char[]）→ 整体读成一个 bytes 值。
                // 对齐 Python：rosidl 把 uint8[] 有损映射成 proto `bytes`（singular），
                // Python _assign 直接 setattr(bytes(value))——逐元素 number 回填不了
                // bytes 字段。定长读 array_len 字节；变长/有界变长读 u32 count + count
                // 字节（octet 对齐 1，无逐元素对齐）。⚠️ int8[] 不在此列（rosidl 映射
                // 成 repeated 而非 bytes）。
                if (f.base == "uint8" || f.base == "byte" || f.base == "char") {
                    if (f.array_len >= 0) {  // 定长：无前缀
                        size_t n = static_cast<size_t>(f.array_len);
                        if (!need(n)) return;
                        push_str(path, std::string(
                                           reinterpret_cast<const char*>(data_ + off_), n));
                        off_ += n;
                    } else {  // 变长 / 有界变长：u32 count + 字节
                        align_to(4);
                        if (!need(4)) return;
                        uint32_t count = rd_u32();
                        if (!need(count)) return;
                        push_str(path, std::string(
                                           reinterpret_cast<const char*>(data_ + off_), count));
                        off_ += count;
                    }
                    continue;
                }
                if (f.array_len >= 0) {  // 定长 / 有界定长数组（有界按变长读法处理，见下）
                    for (int i = 0; i < f.array_len; ++i) {
                        decode_element(f, path + "[" + std::to_string(i) + "]", pkg);
                        if (!ok_) return;
                    }
                } else {  // 变长 / 有界变长：uint32 count 前缀 + 元素
                    align_to(4);
                    if (!need(4)) return;
                    uint32_t count = rd_u32();
                    for (uint32_t i = 0; i < count; ++i) {
                        decode_element(f, path + "[" + std::to_string(i) + "]", pkg);
                        if (!ok_) return;
                    }
                }
            } else {
                decode_element(f, path, pkg);
                if (!ok_) return;
            }
        }
    }

    void push(const std::string& path, double v) {
        FieldValue fv;
        fv.dotted_path = path;
        fv.number = v;
        out_.push_back(std::move(fv));
    }
    void push_str(const std::string& path, const std::string& s) {
        FieldValue fv;
        fv.dotted_path = path;
        fv.str = s;
        fv.is_string = true;
        out_.push_back(std::move(fv));
    }
};

}  // namespace

bool decode_to_fields(const uint8_t* data, size_t size,
                      const rosmsg::TypeTree& tree,
                      std::string_view message_encoding,
                      FieldValues& out) {
    if (data == nullptr || size == 0) return false;
    const bool cdr = (message_encoding == "cdr");
    const size_t start = cdr ? 4 : 0;  // CDR 线格式前 4 字节封装头
    if (start > size) return false;
    Decoder dec(data + start, size - start, tree, cdr, out);
    return dec.run();
}

}  // namespace transform
}  // namespace datatools
