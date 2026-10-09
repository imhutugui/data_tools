// datatools_cpp — 通用转换第 5 步：Reflection fill 实现。

#include "datatools_cpp/transform/generic/proto_fill.hpp"

#include <cstdlib>
#include <string>
#include <vector>

#include <google/protobuf/descriptor.h>
#include <google/protobuf/message.h>

namespace datatools {
namespace transform {

namespace {

// 路径段："field" 或 "field[3]" → (name, index)。index<0 表示非数组。
struct Seg {
    std::string name;
    int index = -1;
};

bool parse_seg(const std::string& s, Seg& out) {
    auto pos = s.find('[');
    if (pos == std::string::npos) {
        out.name = s;
        out.index = -1;
        return !s.empty();
    }
    if (s.back() != ']') return false;
    out.name = s.substr(0, pos);
    out.index = std::atoi(s.substr(pos + 1, s.size() - pos - 2).c_str());
    return !out.name.empty();
}

using FieldDescriptor = google::protobuf::FieldDescriptor;

// 确保 repeated 字段至少有 index+1 个元素（标量/字符串先零填充，message 用 AddMessage）。
void ensure_repeated_size(google::protobuf::Message* msg, const FieldDescriptor* fd,
                         int index) {
    auto* r = msg->GetReflection();
    while (r->FieldSize(*msg, fd) <= index) {
        switch (fd->cpp_type()) {
            case FieldDescriptor::CPPTYPE_DOUBLE:
                r->AddDouble(msg, fd, 0);
                break;
            case FieldDescriptor::CPPTYPE_FLOAT:
                r->AddFloat(msg, fd, 0);
                break;
            case FieldDescriptor::CPPTYPE_INT32:
                r->AddInt32(msg, fd, 0);
                break;
            case FieldDescriptor::CPPTYPE_INT64:
                r->AddInt64(msg, fd, 0);
                break;
            case FieldDescriptor::CPPTYPE_UINT32:
                r->AddUInt32(msg, fd, 0);
                break;
            case FieldDescriptor::CPPTYPE_UINT64:
                r->AddUInt64(msg, fd, 0);
                break;
            case FieldDescriptor::CPPTYPE_BOOL:
                r->AddBool(msg, fd, false);
                break;
            case FieldDescriptor::CPPTYPE_ENUM:
                r->AddEnum(msg, fd, fd->enum_type()->FindValueByNumber(0));
                break;
            case FieldDescriptor::CPPTYPE_STRING:
                r->AddString(msg, fd, "");
                break;
            case FieldDescriptor::CPPTYPE_MESSAGE:
                r->AddMessage(msg, fd);
                break;
            default:
                break;
        }
    }
}

bool set_leaf(google::protobuf::Message* msg, const Seg& seg, const FieldValue& fv) {
    auto* d = msg->GetDescriptor();
    auto* r = msg->GetReflection();
    const FieldDescriptor* fd = d->FindFieldByName(seg.name);
    // proto 里没有这个字段 = 源消息独有、目标 proto 无对应 (典型: ROS1 Header.seq,
    // ROS2 std_msgs/msg/Header 已无 seq)。语义与 Python 端 generic.py 的
    // `if fd is None: continue  # ROS1 Header.seq 等` 一致 —— **跳过**该字段，
    // 而不是让整条消息转换失败 (实测: 失败会让 LaserScan/Odometry 整条 topic
    // 一帧都出不来，症状与"数据集没有这个 topic"完全同形)。
    if (!fd) return true;

    // message 类型必须靠导航下钻，不能作为叶子直接赋值。
    if (fd->cpp_type() == FieldDescriptor::CPPTYPE_MESSAGE) return false;

    if (fd->is_repeated()) {
        if (seg.index < 0) return false;
        ensure_repeated_size(msg, fd, seg.index);
        switch (fd->cpp_type()) {
            case FieldDescriptor::CPPTYPE_DOUBLE:
                r->SetRepeatedDouble(msg, fd, seg.index, fv.number);
                break;
            case FieldDescriptor::CPPTYPE_FLOAT:
                r->SetRepeatedFloat(msg, fd, seg.index, static_cast<float>(fv.number));
                break;
            case FieldDescriptor::CPPTYPE_INT32:
                r->SetRepeatedInt32(msg, fd, seg.index,
                                   static_cast<int32_t>(fv.number));
                break;
            case FieldDescriptor::CPPTYPE_INT64:
                r->SetRepeatedInt64(msg, fd, seg.index,
                                   static_cast<int64_t>(fv.number));
                break;
            case FieldDescriptor::CPPTYPE_UINT32:
                r->SetRepeatedUInt32(msg, fd, seg.index,
                                    static_cast<uint32_t>(fv.number));
                break;
            case FieldDescriptor::CPPTYPE_UINT64:
                r->SetRepeatedUInt64(msg, fd, seg.index,
                                    static_cast<uint64_t>(fv.number));
                break;
            case FieldDescriptor::CPPTYPE_BOOL:
                r->SetRepeatedBool(msg, fd, seg.index, fv.number != 0);
                break;
            case FieldDescriptor::CPPTYPE_ENUM: {
                const auto* ev = fd->enum_type()->FindValueByNumber(
                    static_cast<int>(fv.number));
                if (!ev) return false;
                r->SetRepeatedEnum(msg, fd, seg.index, ev);
                break;
            }
            case FieldDescriptor::CPPTYPE_STRING:
                if (!fv.is_string) return false;
                r->SetRepeatedString(msg, fd, seg.index, fv.str);
                break;
            default:
                return false;
        }
        return true;
    }

    switch (fd->cpp_type()) {
        case FieldDescriptor::CPPTYPE_DOUBLE:
            r->SetDouble(msg, fd, fv.number);
            break;
        case FieldDescriptor::CPPTYPE_FLOAT:
            r->SetFloat(msg, fd, static_cast<float>(fv.number));
            break;
        case FieldDescriptor::CPPTYPE_INT32:
            r->SetInt32(msg, fd, static_cast<int32_t>(fv.number));
            break;
        case FieldDescriptor::CPPTYPE_INT64:
            r->SetInt64(msg, fd, static_cast<int64_t>(fv.number));
            break;
        case FieldDescriptor::CPPTYPE_UINT32:
            r->SetUInt32(msg, fd, static_cast<uint32_t>(fv.number));
            break;
        case FieldDescriptor::CPPTYPE_UINT64:
            r->SetUInt64(msg, fd, static_cast<uint64_t>(fv.number));
            break;
        case FieldDescriptor::CPPTYPE_BOOL:
            r->SetBool(msg, fd, fv.number != 0);
            break;
        case FieldDescriptor::CPPTYPE_ENUM: {
            const auto* ev =
                fd->enum_type()->FindValueByNumber(static_cast<int>(fv.number));
            if (!ev) return false;
            r->SetEnum(msg, fd, ev);
            break;
        }
        case FieldDescriptor::CPPTYPE_STRING:
            if (!fv.is_string) return false;
            r->SetString(msg, fd, fv.str);
            break;
        default:
            return false;
    }
    return true;
}

// 按 dotted_path 下钻到叶子并赋值；中间段必须是 message 才能继续往下钻。
bool fill_one(google::protobuf::Message* root, const std::string& path,
              const FieldValue& fv) {
    std::vector<std::string> parts;
    std::string cur;
    for (char ch : path) {
        if (ch == '.') {
            if (!cur.empty()) {
                parts.push_back(cur);
                cur.clear();
            }
        } else {
            cur += ch;
        }
    }
    if (!cur.empty()) parts.push_back(cur);
    if (parts.empty()) return false;

    google::protobuf::Message* msg = root;
    for (size_t i = 0; i + 1 < parts.size(); ++i) {
        Seg seg;
        if (!parse_seg(parts[i], seg)) return false;
        auto* d = msg->GetDescriptor();
        auto* r = msg->GetReflection();
        const FieldDescriptor* fd = d->FindFieldByName(seg.name);
        // 中间段字段在 proto 里不存在 → 整棵子树都无处安放，跳过 (见 set_leaf)。
        if (!fd) return true;
        if (fd->cpp_type() != FieldDescriptor::CPPTYPE_MESSAGE) return false;
        if (fd->is_repeated()) {
            if (seg.index < 0) return false;
            while (r->FieldSize(*msg, fd) <= seg.index) r->AddMessage(msg, fd);
            msg = r->MutableRepeatedMessage(msg, fd, seg.index);
        } else {
            msg = r->MutableMessage(msg, fd);
        }
    }
    Seg leaf;
    if (!parse_seg(parts.back(), leaf)) return false;
    return set_leaf(msg, leaf, fv);
}

}  // namespace

std::unique_ptr<google::protobuf::Message> new_message_by_name(
    std::string_view proto_full_name) {
    const auto* d = google::protobuf::DescriptorPool::generated_pool()
                        ->FindMessageTypeByName(std::string(proto_full_name));
    if (!d) return nullptr;
    return std::unique_ptr<google::protobuf::Message>(
        google::protobuf::MessageFactory::generated_factory()
            ->GetPrototype(d)
            ->New());
}

bool fill_message(google::protobuf::Message* msg, const FieldValues& values) {
    if (!msg) return false;
    for (const auto& fv : values) {
        if (!fill_one(msg, fv.dotted_path, fv)) return false;
    }
    return true;
}

bool convert_generic(std::string_view proto_full_name,
                     const rosmsg::TypeTree& tree, const uint8_t* data,
                     size_t size, std::string_view message_encoding,
                     std::unique_ptr<google::protobuf::Message>& out) {
    auto msg = new_message_by_name(proto_full_name);
    if (!msg) return false;  // 类型未链接 gencode → "不支持"
    FieldValues fv;
    if (!decode_to_fields(data, size, tree, message_encoding, fv)) return false;
    if (!fill_message(msg.get(), fv)) return false;
    out = std::move(msg);
    return true;
}

}  // namespace transform
}  // namespace datatools
