// datatools_cpp — 通用 proto → ROS2 CDR 编码器实现（cdr_reader 的反向）。
//
// 布局规则与 cdr_reader.cpp 逐条对称；真值夹具见 tests/test_proto_to_cdr.cpp
// （rosbags / Fast-CDR 兼容字节，逐字节比对）。

#include "datatools_cpp/transform/generic/proto_to_cdr.hpp"

#include <google/protobuf/descriptor.h>
#include <google/protobuf/message.h>

namespace datatools {
namespace transform {

namespace {

using google::protobuf::FieldDescriptor;
using google::protobuf::Message;
using google::protobuf::Reflection;

// proto 取数：按 proto 字段 cpp_type 取值并保留形态（int/uint/float/bool），
// 落盘宽度由 .msg 基类型决定 —— 不用 double 中转，避免 int64/uint64 丢精度。
struct Num {
    enum Kind { kInt, kUint, kFloat, kBool } kind = kInt;
    int64_t i = 0;
    uint64_t u = 0;
    double f = 0;
    bool b = false;
};

class Encoder {
public:
    explicit Encoder(const rosmsg::TypeTree& tree) : tree_(tree) {}

    bool run(const Message& msg, std::vector<uint8_t>& out) {
        const auto it = tree_.defs.find(tree_.root);
        if (it == tree_.defs.end()) {
            fail_("类型树缺根: " + tree_.root);
            return false;
        }
        if (!message(msg, it->second)) return false;
        // out 只在成功后写：对齐 fill_message "不允许半填充" 的失败语义
        out.clear();
        out.push_back(0x00);
        out.push_back(0x01);  // CDR_LE
        out.push_back(0x00);
        out.push_back(0x00);
        out.insert(out.end(), body_.begin(), body_.end());
        return true;
    }

    const std::string& why() const { return why_; }

private:
    const rosmsg::TypeTree& tree_;
    std::vector<uint8_t> body_;
    std::string why_;

    void fail_(std::string why) {
        if (why_.empty()) why_ = std::move(why);
    }

    // 对齐相对**消息体起点**（封装头 4 字节不计入）—— 与 cdr_reader 一致。
    void align(int a) {
        if (a <= 1) return;
        while (body_.size() % static_cast<size_t>(a)) body_.push_back(0);
    }

    void put_bytes(const void* p, size_t n) {
        const auto* b = static_cast<const uint8_t*>(p);
        body_.insert(body_.end(), b, b + n);
    }
    void put_u8(uint8_t v) { body_.push_back(v); }
    void put_u32(uint32_t v) { align(4); put_bytes(&v, sizeof(v)); }

    const rosmsg::MessageType* lookup(std::string_view base,
                                      const std::string& pkg) {
        const auto it = tree_.defs.find(rosmsg::normalize_ref(base, pkg));
        return it == tree_.defs.end() ? nullptr : &it->second;
    }

    // ---- 取值 ----

    bool get_num(const Message& msg, const Reflection* refl,
                 const FieldDescriptor* fd, int index, Num& n) {
        auto set_i = [&n](int64_t v) {
            n.kind = Num::kInt;
            n.i = v;
            n.u = static_cast<uint64_t>(v);
            n.f = static_cast<double>(v);
            n.b = (v != 0);
            return true;
        };
        auto set_u = [&n](uint64_t v) {
            n.kind = Num::kUint;
            n.u = v;
            n.i = static_cast<int64_t>(v);
            n.f = static_cast<double>(v);
            n.b = (v != 0);
            return true;
        };
        auto set_f = [&n](double v) {
            n.kind = Num::kFloat;
            n.f = v;
            n.i = static_cast<int64_t>(v);
            n.u = static_cast<uint64_t>(v);
            n.b = (v != 0.0);
            return true;
        };
        switch (fd->cpp_type()) {
            case FieldDescriptor::CPPTYPE_INT32:
                return set_i(index < 0 ? refl->GetInt32(msg, fd)
                                       : refl->GetRepeatedInt32(msg, fd, index));
            case FieldDescriptor::CPPTYPE_INT64:
                return set_i(index < 0 ? refl->GetInt64(msg, fd)
                                       : refl->GetRepeatedInt64(msg, fd, index));
            case FieldDescriptor::CPPTYPE_UINT32:
                return set_u(index < 0 ? refl->GetUInt32(msg, fd)
                                       : refl->GetRepeatedUInt32(msg, fd, index));
            case FieldDescriptor::CPPTYPE_UINT64:
                return set_u(index < 0 ? refl->GetUInt64(msg, fd)
                                       : refl->GetRepeatedUInt64(msg, fd, index));
            case FieldDescriptor::CPPTYPE_FLOAT:
                return set_f(index < 0 ? refl->GetFloat(msg, fd)
                                       : refl->GetRepeatedFloat(msg, fd, index));
            case FieldDescriptor::CPPTYPE_DOUBLE:
                return set_f(index < 0 ? refl->GetDouble(msg, fd)
                                       : refl->GetRepeatedDouble(msg, fd, index));
            case FieldDescriptor::CPPTYPE_BOOL:
                return set_i((index < 0 ? refl->GetBool(msg, fd)
                                        : refl->GetRepeatedBool(msg, fd, index)) ? 1 : 0);
            case FieldDescriptor::CPPTYPE_ENUM:
                return set_i(index < 0 ? refl->GetEnumValue(msg, fd)
                                       : refl->GetRepeatedEnumValue(msg, fd, index));
            default:
                return false;
        }
    }

    // ---- 落盘 ----

    // 写一个标量（调用前不需要对齐，内部按基类型对齐）。
    bool write_scalar(std::string_view base, const Num& n) {
        const auto L = rosmsg::scalar_layout(base);
        align(L.first);
        const int sz = L.second;
        if (base == "bool") {
            put_u8(n.b ? 1 : 0);
            return true;
        }
        if (base == "int8") {
            put_u8(static_cast<uint8_t>(static_cast<int8_t>(n.i)));
            return true;
        }
        if (base == "uint8" || base == "byte" || base == "char") {
            put_u8(static_cast<uint8_t>(n.u));
            return true;
        }
        switch (sz) {
            case 2: {
                const uint16_t v =
                    (base == "int16") ? static_cast<uint16_t>(static_cast<int16_t>(n.i))
                                      : static_cast<uint16_t>(n.u);
                put_bytes(&v, sizeof(v));
                return true;
            }
            case 4:
                if (base == "float32") {
                    const float v = static_cast<float>(n.f);
                    put_bytes(&v, sizeof(v));
                    return true;
                }
                if (base == "int32") {
                    const int32_t v = static_cast<int32_t>(n.i);
                    put_bytes(&v, sizeof(v));
                    return true;
                }
                {
                    const uint32_t v = static_cast<uint32_t>(n.u);
                    put_bytes(&v, sizeof(v));
                    return true;
                }
            case 8:
                if (base == "float64") {
                    put_bytes(&n.f, sizeof(n.f));
                    return true;
                }
                if (base == "int64") {
                    put_bytes(&n.i, sizeof(n.i));
                    return true;
                }
                {
                    put_bytes(&n.u, sizeof(n.u));
                    return true;
                }
            default:
                return false;
        }
    }

    // 写一个 string（u32 长度含结尾 \0 + 内容 + \0）。
    void write_string(const std::string& s) {
        align(4);
        const uint32_t len = static_cast<uint32_t>(s.size() + 1);
        put_bytes(&len, sizeof(len));
        put_bytes(s.data(), s.size());
        put_u8(0);
    }

    // ---- 结构 ----

    // 单个（非数组）字段。
    bool element(const Message& msg, const Reflection* refl,
                 const FieldDescriptor* fd, const rosmsg::Field& f,
                 const std::string& pkg) {
        if (fd->is_repeated()) {
            fail_("字段形态不符（.msg 单值 / proto repeated）: " + f.name);
            return false;
        }
        if (f.base == "string") {
            if (fd->cpp_type() != FieldDescriptor::CPPTYPE_STRING) {
                fail_("string 字段类型不符: " + f.name);
                return false;
            }
            write_string(refl->GetString(msg, fd));
            return true;
        }
        if (rosmsg::is_time_type(f.base)) {
            // ROS1 的 time/duration 原语没有 CDR 形态；ROS2 侧一律是
            // builtin_interfaces/msg/Time 消息，走下面的嵌套分支。
            fail_("CDR 不支持 time/duration 原语（用 builtin_interfaces/Time）: " + f.name);
            return false;
        }
        if (rosmsg::is_scalar_type(f.base)) {
            Num n;
            if (!get_num(msg, refl, fd, -1, n)) {
                fail_("标量字段类型不可映射: " + f.name);
                return false;
            }
            return write_scalar(f.base, n);
        }
        // 嵌套消息：透明递归，入口**不做**结构级对齐（Fast-CDR 规则）
        const rosmsg::MessageType* sub = lookup(f.base, pkg);
        if (sub == nullptr) {
            fail_("类型树缺依赖: " + rosmsg::normalize_ref(f.base, pkg));
            return false;
        }
        return message(refl->GetMessage(msg, fd), *sub);
    }

    // 数组字段（含 repeated）。
    bool array(const Message& msg, const Reflection* refl,
               const FieldDescriptor* fd, const rosmsg::Field& f,
               const std::string& pkg) {
        const bool fixed = f.array_len >= 0;
        // uint8 族在 proto 侧常被映射成 bytes（rosidl → proto 惯例）：
        // 定长 uint8[N] 和变长 uint8[] 都可能是非 repeated 的 bytes。
        // 变长时下面按 blob.size() 补 u32 count，与 repeated uint8[] 等价。
        const bool uint8_blob =
            (f.base == "uint8" || f.base == "byte" || f.base == "char") &&
            fd->type() == FieldDescriptor::TYPE_BYTES;
        if (!fd->is_repeated() && !uint8_blob) {
            fail_("数组字段形态不符: " + f.name);
            return false;
        }
        const int count =
            fd->is_repeated() ? refl->FieldSize(msg, fd) : -1;

        // uint8 族 → 裸字节块（变长带 u32 count，定长不带）
        if (f.base == "uint8" || f.base == "byte" || f.base == "char") {
            std::string blob;
            if (!fd->is_repeated()) {
                blob = refl->GetString(msg, fd);
            } else {
                blob.resize(static_cast<size_t>(count));
                for (int i = 0; i < count; ++i) {
                    Num n;
                    if (!get_num(msg, refl, fd, i, n)) {
                        fail_("uint8 族元素类型不可映射: " + f.name);
                        return false;
                    }
                    blob[static_cast<size_t>(i)] =
                        static_cast<char>(static_cast<uint8_t>(n.u));
                }
            }
            if (fixed && static_cast<int>(blob.size()) != f.array_len) {
                fail_("定长数组长度不符: " + f.name + " 期望 " +
                      std::to_string(f.array_len) + " 实际 " +
                      std::to_string(blob.size()));
                return false;
            }
            if (!fixed) put_u32(static_cast<uint32_t>(blob.size()));
            put_bytes(blob.data(), blob.size());
            return true;
        }

        if (count < 0) {
            fail_("数组字段形态不符: " + f.name);
            return false;
        }
        if (fixed && count != f.array_len) {
            fail_("定长数组长度不符: " + f.name + " 期望 " +
                  std::to_string(f.array_len) + " 实际 " + std::to_string(count));
            return false;
        }
        if (!fixed) put_u32(static_cast<uint32_t>(count));

        if (f.base == "string") {
            for (int i = 0; i < count; ++i) {
                write_string(refl->GetRepeatedString(msg, fd, i));
            }
            return true;
        }
        if (rosmsg::is_scalar_type(f.base)) {
            for (int i = 0; i < count; ++i) {
                Num n;
                if (!get_num(msg, refl, fd, i, n)) {
                    fail_("数组元素类型不可映射: " + f.name);
                    return false;
                }
                if (!write_scalar(f.base, n)) return false;
            }
            return true;
        }
        // repeated 子消息：元素逐个透明递归（每个元素的首成员自己对齐）
        const rosmsg::MessageType* sub = lookup(f.base, pkg);
        if (sub == nullptr) {
            fail_("类型树缺依赖: " + rosmsg::normalize_ref(f.base, pkg));
            return false;
        }
        for (int i = 0; i < count; ++i) {
            if (!message(refl->GetRepeatedMessage(msg, fd, i), *sub)) {
                return false;
            }
        }
        return true;
    }

    bool message(const Message& msg, const rosmsg::MessageType& mt) {
        const Reflection* refl = msg.GetReflection();
        for (const auto& f : mt.fields) {
            if (f.is_constant) continue;  // 常量不占字节
            const FieldDescriptor* fd =
                msg.GetDescriptor()->FindFieldByName(f.name);
            if (fd == nullptr) {
                fail_("proto 缺字段: " + mt.full_name + "." + f.name +
                      "（类型漂移？不允许半截数据）");
                return false;
            }
            if (f.is_array) {
                if (!array(msg, refl, fd, f, mt.pkg)) return false;
            } else {
                if (!element(msg, refl, fd, f, mt.pkg)) return false;
            }
        }
        return true;
    }
};

}  // namespace

bool encode_to_cdr(const google::protobuf::Message& msg,
                   const rosmsg::TypeTree& tree,
                   std::vector<uint8_t>& out,
                   std::string* error) {
    Encoder enc(tree);
    if (!enc.run(msg, out)) {
        if (error != nullptr) *error = enc.why();
        return false;
    }
    return true;
}

bool proto_to_cdr(const google::protobuf::Message& msg,
                  std::vector<uint8_t>& out,
                  std::string_view inline_definition,
                  std::string* error) {
    const std::string canonical =
        rosmsg::canonical_type(msg.GetDescriptor()->full_name());
    if (canonical.empty()) {
        if (error != nullptr) {
            *error = "无法从 proto full name 推出 ROS2 类型名: " +
                     std::string(msg.GetDescriptor()->full_name());
        }
        return false;
    }
    rosmsg::TypeTree tree;
    if (!rosmsg::resolve_type(canonical, inline_definition, tree)) {
        if (error != nullptr) *error = "类型解析失败: " + canonical;
        return false;
    }
    return encode_to_cdr(msg, tree, out, error);
}

}  // namespace transform
}  // namespace datatools
