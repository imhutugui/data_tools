// datatools_cpp — slam_common 服务的 C++ 服务端（R7）。
//
// 对齐 Python datatools.service.slam_service_server（测试桩）与
// docs/R7_RPC_PLAN.md §1 服务清单、§3.2 分发器模式。
//
// 设计要点：
//   - datatools_cpp 不 include slam_common 业务头：提供方（slam_runner）通过
//     Register*Handler 注册 std::function，把 ILocalizer/INavigationManager
//     适配进来，本层只做 eCAL 回调 ↔ proto 序列化 ↔ 分发。
//   - **失败也回包**（R7 硬要求）：请求 Parse 失败 / handler 未注册 /
//     handler 抛异常，一律返回带 Status{error_name} 的 Response，
//     绝不让异常穿透到 eCAL 层。
//   - 未注册 handler 的 method 仍通过 SetMethodCallback 注册（返回
//     NOT_INITIALIZED），保证 client 拿到明确错误码而不是超时。
//
// 服务/方法命名（与 Python 端一致）：
//   service_name = "slam"（可改），method 名 = 服务清单 #1~#12。
//
// 用法（提供方视角）：
//
//     datatools::SlamServiceServer server("slam_runner");
//     server.RegisterGetPoseHandler([](const slam::v0::GetPoseRequest& req) {
//         slam::v0::GetPoseResponse resp;
//         resp.mutable_status()->set_code(0);
//         resp.mutable_pose()->set_x(1.0);
//         return resp;
//     });
//     // ... 进程存活期间 server 保持作用域即可

#ifndef DATATOOLS_CPP_SERVICE_SERVER_HPP
#define DATATOOLS_CPP_SERVICE_SERVER_HPP

#ifndef DATATOOLS_CPP_HAS_ECAL
#error "eCAL backend not enabled. Reconfigure with: xmake f --ecal=y"
#endif

#include <datatools_cpp/export.hpp>

#include <functional>
#include <memory>
#include <string>

// slam_common proto 生成码（C++，由 xmake protobuf rule 从 proto/slam_common 生成；
// include 路径 = 生成根目录，与 Python 端 datatools/proto_gen 平行）
#include "slam_common/slam/v0/LocalizationService.pb.h"
#include "slam_common/slam/v0/NavigationService.pb.h"
#include "slam_common/slam/v0/AdminService.pb.h"

namespace datatools {

class DATATOOLS_CPP_API SlamServiceServer {
public:
    using GetPoseHandler  = std::function<slam_common::v0::GetPoseResponse(
        const slam_common::v0::GetPoseRequest&)>;
    using SetInitialPoseHandler = std::function<slam_common::v0::SetInitialPoseResponse(
        const slam_common::v0::SetInitialPoseRequest&)>;
    using RelocalizeHandler = std::function<slam_common::v0::RelocalizeResponse(
        const slam_common::v0::RelocalizeRequest&)>;
    using SetNavGoalHandler = std::function<slam_common::v0::SetNavGoalResponse(
        const slam_common::v0::SetNavGoalRequest&)>;
    using SetWaypointsHandler = std::function<slam_common::v0::SetWaypointsResponse(
        const slam_common::v0::SetWaypointsRequest&)>;
    using CancelNavHandler = std::function<slam_common::v0::CancelNavResponse(
        const slam_common::v0::CancelNavRequest&)>;
    using GetCostmapHandler = std::function<slam_common::v0::GetCostmapResponse(
        const slam_common::v0::GetCostmapRequest&)>;
    using SetParamHandler = std::function<slam_common::v0::SetParamResponse(
        const slam_common::v0::SetParamRequest&)>;
    using GetParamHandler = std::function<slam_common::v0::GetParamResponse(
        const slam_common::v0::GetParamRequest&)>;
    using SaveMapHandler = std::function<slam_common::v0::SaveMapResponse(
        const slam_common::v0::SaveMapRequest&)>;
    using OptimizeHandler = std::function<slam_common::v0::OptimizeResponse(
        const slam_common::v0::OptimizeRequest&)>;
    using GetStatusHandler = std::function<slam_common::v0::GetStatusResponse(
        const slam_common::v0::GetStatusRequest&)>;

    /// @param service_name  eCAL 服务名（默认 "slam"）
    /// @param process_name  eCAL 进程名（进程级，仅首次初始化生效）
    explicit SlamServiceServer(const std::string& service_name = "slam",
                               const std::string& process_name = "datatools_service");
    ~SlamServiceServer();

    SlamServiceServer(const SlamServiceServer&) = delete;
    SlamServiceServer& operator=(const SlamServiceServer&) = delete;

    // handler 注册（未注册的 method 回 NOT_INITIALIZED，不超时）
    void RegisterSetInitialPoseHandler(SetInitialPoseHandler h);
    void RegisterRelocalizeHandler(RelocalizeHandler h);
    void RegisterGetPoseHandler(GetPoseHandler h);
    void RegisterSetNavGoalHandler(SetNavGoalHandler h);
    void RegisterSetWaypointsHandler(SetWaypointsHandler h);
    void RegisterCancelNavHandler(CancelNavHandler h);
    void RegisterGetCostmapHandler(GetCostmapHandler h);
    void RegisterSetParamHandler(SetParamHandler h);
    void RegisterGetParamHandler(GetParamHandler h);
    void RegisterSaveMapHandler(SaveMapHandler h);
    void RegisterOptimizeHandler(OptimizeHandler h);
    void RegisterGetStatusHandler(GetStatusHandler h);

    /// 某个 method 是否已注册 handler（测试用）。
    bool has_handler(const std::string& method) const;

    /// 服务名。
    const std::string& service_name() const;

private:
    struct Impl;
    std::unique_ptr<Impl> _impl;
};

}  // namespace datatools

#endif  // DATATOOLS_CPP_SERVICE_SERVER_HPP
