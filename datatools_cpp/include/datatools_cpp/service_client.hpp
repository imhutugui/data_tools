// datatools_cpp — slam_common 服务的 C++ 客户端（R7）。
//
// 对齐 Python datatools.service.slam_service_client.SlamServiceClient：
//   - 超时必填（默认 500ms；GetCostmap/SaveMap/Optimize 用 5000ms）；
//   - **失败也回包**：服务不在线 / 超时 / call_state != executed / Parse 失败，
//     一律返回 CallResult{transport_ok=false, resp=预填 Status 的桩}，
//     绝不抛异常穿透；
//   - GetCostmap 内部分片循环 + 严格序号校验（docs/R7_RPC_PLAN.md §4）。
//
// 用法：
//
//     datatools::SlamServiceClient client;  // service "slam"
//     auto r = client.get_pose();
//     if (r.transport_ok && r.resp.status().code() == 0) {
//         use(r.resp.pose());
//     }
//
// 线程模型：eCAL CServiceClient 的 CallWithResponse 线程安全；实例可跨线程复用。

#ifndef DATATOOLS_CPP_SERVICE_CLIENT_HPP
#define DATATOOLS_CPP_SERVICE_CLIENT_HPP

#ifndef DATATOOLS_CPP_HAS_ECAL
#error "eCAL backend not enabled. Reconfigure with: xmake f --ecal=y"
#endif

#include <datatools_cpp/export.hpp>

#include <cstdint>
#include <memory>
#include <string>

#include "slam_common/slam/v0/LocalizationService.pb.h"
#include "slam_common/slam/v0/NavigationService.pb.h"
#include "slam_common/slam/v0/AdminService.pb.h"

namespace datatools {

/// 默认超时（毫秒）。
DATATOOLS_CPP_API extern const int SERVICE_DEFAULT_TIMEOUT_MS;
/// 分片/重操作默认超时（毫秒）。
DATATOOLS_CPP_API extern const int SERVICE_COSTMAP_TIMEOUT_MS;
/// GetCostmap 单片默认大小（字节）。
DATATOOLS_CPP_API extern const uint32_t SERVICE_COSTMAP_CHUNK_BYTES;

/// Response + 传输层标志。属性经 .resp 访问。
struct SlamCallResultBase {
    bool transport_ok = false;  ///< true = 服务真实执行且响应成功解析
};

template <typename RespT>
struct SlamCallResult : SlamCallResultBase {
    RespT resp;

    const RespT* operator->() const { return &resp; }
    RespT* operator->() { return &resp; }
    const RespT& operator*() const { return resp; }
};

class DATATOOLS_CPP_API SlamServiceClient {
public:
    /// @param service_name  eCAL 服务名（默认 "slam"，与 server 端一致）
    /// @param process_name  eCAL 进程名（进程级，仅首次初始化生效）
    explicit SlamServiceClient(const std::string& service_name = "slam",
                               const std::string& process_name = "datatools_service_client");
    ~SlamServiceClient();

    SlamServiceClient(const SlamServiceClient&) = delete;
    SlamServiceClient& operator=(const SlamServiceClient&) = delete;

    // ---- #1~#3 定位 ----
    SlamCallResult<slam_common::v0::SetInitialPoseResponse> set_initial_pose(
        const slam_common::v0::SetInitialPoseRequest& req,
        int timeout_ms = SERVICE_DEFAULT_TIMEOUT_MS);
    SlamCallResult<slam_common::v0::RelocalizeResponse> relocalize(
        const slam_common::v0::RelocalizeRequest& req,
        int timeout_ms = SERVICE_DEFAULT_TIMEOUT_MS);
    SlamCallResult<slam_common::v0::GetPoseResponse> get_pose(
        int timeout_ms = SERVICE_DEFAULT_TIMEOUT_MS);

    // ---- #4~#7 导航 ----
    SlamCallResult<slam_common::v0::SetNavGoalResponse> set_nav_goal(
        const slam_common::v0::SetNavGoalRequest& req,
        int timeout_ms = SERVICE_DEFAULT_TIMEOUT_MS);
    SlamCallResult<slam_common::v0::SetWaypointsResponse> set_waypoints(
        const slam_common::v0::SetWaypointsRequest& req,
        int timeout_ms = SERVICE_DEFAULT_TIMEOUT_MS);
    SlamCallResult<slam_common::v0::CancelNavResponse> cancel_nav(
        int timeout_ms = SERVICE_DEFAULT_TIMEOUT_MS);

    /// GetCostmap 分片拉全（严格序号校验）。成功时 data 为完整栅格、
    /// result->status().code()==0；失败时 data 为空且 status.error_name 指明原因。
    SlamCallResult<slam_common::v0::GetCostmapResponse> get_costmap(
        std::string* data_out,
        uint32_t max_chunk_bytes = SERVICE_COSTMAP_CHUNK_BYTES,
        int timeout_ms = SERVICE_COSTMAP_TIMEOUT_MS);

    // ---- #8~#12 管理 ----
    SlamCallResult<slam_common::v0::SetParamResponse> set_param(
        const slam_common::v0::SetParamRequest& req,
        int timeout_ms = SERVICE_DEFAULT_TIMEOUT_MS);
    SlamCallResult<slam_common::v0::GetParamResponse> get_param(
        const slam_common::v0::GetParamRequest& req,
        int timeout_ms = SERVICE_DEFAULT_TIMEOUT_MS);
    SlamCallResult<slam_common::v0::SaveMapResponse> save_map(
        const slam_common::v0::SaveMapRequest& req,
        int timeout_ms = SERVICE_COSTMAP_TIMEOUT_MS);
    SlamCallResult<slam_common::v0::OptimizeResponse> optimize(
        int timeout_ms = SERVICE_COSTMAP_TIMEOUT_MS);
    SlamCallResult<slam_common::v0::GetStatusResponse> get_status(
        int timeout_ms = SERVICE_DEFAULT_TIMEOUT_MS);

private:
    struct Impl;
    std::unique_ptr<Impl> _impl;

    /// 单次 method 调用（失败也回包的统一入口）。
    /// @param stub_error  服务不在线/超时时回填的 error_name
    template <typename RespT>
    SlamCallResult<RespT> call(const std::string& method,
                               const std::string& request_bytes,
                               int timeout_ms, int stub_error);
};

}  // namespace datatools

#endif  // DATATOOLS_CPP_SERVICE_CLIENT_HPP
