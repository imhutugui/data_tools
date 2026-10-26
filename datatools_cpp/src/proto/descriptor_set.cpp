// descriptor_set.cpp —— 实现见头文件顶部的"为什么住在 protos 模块里"。
//
// 编译进 target("datatools_protos")：那个 target 的每个 .pb.cc 都注册进**同一个**
// DescriptorPool::generated_pool()（就是本 TU 调用的这一个）。拿到别处去编，
// eCAL 构建下就是空池 —— 见头文件注释。

#include "datatools_cpp/proto/descriptor_set.hpp"

#include <google/protobuf/descriptor.h>
#include <google/protobuf/descriptor.pb.h>

namespace datatools {
namespace proto {

namespace {

/// 递归收依赖，再收自己。`out` 里已存在的（交叉依赖会重复走到）直接跳过。
void collect(const google::protobuf::FileDescriptor* f,
             google::protobuf::FileDescriptorSet* out) {
    for (int i = 0; i < f->dependency_count(); ++i) {
        collect(f->dependency(i), out);
    }
    for (int i = 0; i < out->file_size(); ++i) {
        if (out->file(i).name() == f->name()) return;
    }
    f->CopyTo(out->add_file());
}

}  // namespace

bool descriptorSetForMessage(const std::string& full_name, std::string* bytes,
                             std::string* err) {
    if (bytes != nullptr) bytes->clear();
    if (err != nullptr) err->clear();

    if (full_name.empty()) {
        if (err != nullptr) *err = "protobuf 全名为空 —— 没有可声明的类型";
        return false;
    }

    const google::protobuf::Descriptor* d =
        google::protobuf::DescriptorPool::generated_pool()->FindMessageTypeByName(
            full_name);
    if (d == nullptr) {
        if (err != nullptr) {
            *err = "生成码里查不到 " + full_name + " —— 名字写错，或该 .pb.cc 没被链进来";
        }
        return false;
    }

    google::protobuf::FileDescriptorSet fds;
    collect(d->file(), &fds);
    if (fds.file_size() == 0) {
        if (err != nullptr) *err = full_name + " 的 FileDescriptorSet 为空（反射没拿到任何文件）";
        return false;
    }

    std::string out;
    if (!fds.SerializeToString(&out) || out.empty()) {
        if (err != nullptr) *err = full_name + " 的 FileDescriptorSet 序列化失败";
        return false;
    }
    if (bytes != nullptr) *bytes = std::move(out);
    return true;
}

}  // namespace proto
}  // namespace datatools
