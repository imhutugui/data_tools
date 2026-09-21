// datatools_cpp — eCAL 运行时生命周期管理。
//
// eCAL 的 Initialize/Finalize 是**进程级**的，必须成对调用且只能初始化一次。
// 一个进程里可能同时存在 EcalPublisher 和 EcalConsumer（甚至多个实例），
// 因此这里用引用计数统一管理：
//
//   - 第一次 acquire → eCAL::Initialize(process_name)
//   - 每次 release    → 引用计数减一，最后一个 release 才 eCAL::Finalize()
//   - 若 eCAL 已由外部（宿主程序）初始化，则不接管其生命周期（不 Finalize）
//
// 用法（由 EcalPublisher / EcalConsumer 内部调用，一般无需直接使用）：
//
//     datatools::ecal_acquire("datatools_pub");
//     ... 使用 eCAL ...
//     datatools::ecal_release();

#ifndef DATATOOLS_CPP_ECAL_RUNTIME_HPP
#define DATATOOLS_CPP_ECAL_RUNTIME_HPP

#include <datatools_cpp/export.hpp>

#include <string>

#ifndef DATATOOLS_CPP_HAS_ECAL
#error "eCAL backend not enabled. Reconfigure with: xmake f --ecal=y"
#endif

namespace datatools {

/// eCAL topic 类型名（与 Python datatools EcalBackend/EcalSubBackend 约定一致）。
DATATOOLS_CPP_API extern const char* const ECAL_TOPIC_TYPE;

/// 原始 topic → eCAL topic 名，与 Python 端一致："/imu" → "proto:imu"。
DATATOOLS_CPP_API std::string to_ecal_topic(const std::string& topic);

/// 占用进程级 eCAL 运行时（引用计数）。
/// @param process_name  进程名（仅在首次初始化时生效），空则用 "datatools"
/// @return 本次调用是否成功初始化/进入 eCAL 运行时
DATATOOLS_CPP_API bool ecal_acquire(const std::string& process_name = "");

/// 释放进程级 eCAL 运行时（引用计数，最后一次释放时 Finalize）。
DATATOOLS_CPP_API void ecal_release();

/// 当前是否处于 eCAL 运行时（已 acquire 或已由外部初始化）。
DATATOOLS_CPP_API bool ecal_is_running();

}  // namespace datatools

#endif  // DATATOOLS_CPP_ECAL_RUNTIME_HPP
