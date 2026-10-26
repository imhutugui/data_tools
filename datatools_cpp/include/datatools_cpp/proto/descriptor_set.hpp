// ============================================================================
// descriptor_set.hpp —— 按 protobuf 全名取 FileDescriptorSet（反射声明的原料）
//
// 为什么这个函数住在 **datatools_protos**（生成码那个模块）里，而不是调用方：
//
//   eCAL 自带的 protobuf 是**静态库**（<eCAL>/lib 里只有 libprotobuf.lib，
//   没有 .dll）。静态链接意味着**每个模块各持一份运行时**，而
//   `DescriptorPool::generated_pool()` 是那份运行时里的全局对象 —— 于是
//   gencode 在 protos.dll 里注册，消费方（exe / 其它 dll）自己的池是**空的**，
//   `FindMessageTypeByName()` 一律返回 null。
//
//   实测（2026-10-26，Windows + eCAL 6.1）：eCAL 构建下 webots_bridge 的
//   13 条类型声明全部 `生成码里查不到 …`；同一份代码在非 eCAL 构建
//   （protobuf 是 .dll，全进程一个池）里 13/13 正常。连更早的模板入口
//   `T::descriptor()` 在 eCAL 构建下也一样取不到 —— 不是调用方写错。
//
//   所以查表 + 序列化必须发生在**生成码所在的模块**里，跨越模块边界的只有
//   一个 std::string（字节），不传任何 protobuf 对象。
//
// 非 eCAL 构建里这个函数同样可用：那时池本来就是全进程共享的，本地查表就命中，
// 调用方通常走不到这里（见 src/comm/frame_proto.cpp 的 descriptorSetForName）。
// ============================================================================
#pragma once

#include <string>

// 导出宏。动态库形态：本 target（datatools_protos）定义成 __declspec(dllexport)，
// 消费方经 datatools_cpp 的 public define 拿到 __declspec(dllimport)。
// 静态形态（--shared=n）两边都不定义，宏为空 —— 所有代码本来就在同一个模块里。
// 与生成码用的是同一个宏名（protoc 的 dllexport_decl=DATATOOLS_PROTOS_API），
// 免得出现"两套导出约定"。
#ifndef DATATOOLS_PROTOS_API
#define DATATOOLS_PROTOS_API
#endif

namespace datatools {
namespace proto {

/// `full_name`（如 `sensor_msgs.msg.pb.Imu`）的 FileDescriptorSet 序列化字节。
///
/// 依赖先收、自己后收（protobuf 的 FileDescriptorSet 约定依赖在前），且递归到底 ——
/// 少一层，对端解字段时就会撞到"找不到消息类型"。
///
/// 失败**即失败**：`bytes` 清空、`err` 写明原因（查不到 / 序列化失败），绝不返回
/// "只有名字、没有 descriptor"的半份声明 —— 那正是外部工具"话题在、数据在、
/// 点开一片空白"的旧状态。
///
/// `bytes` / `err` 允许传 nullptr（不关心那一项）。
DATATOOLS_PROTOS_API bool descriptorSetForMessage(const std::string& full_name,
                                                  std::string* bytes,
                                                  std::string* err);

}  // namespace proto
}  // namespace datatools
