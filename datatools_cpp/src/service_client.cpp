// datatools_cpp — SlamServiceClient 实现（R7）。
//
// eCAL 6 C++ client API（/usr/include/ecal/service/client.h:125）：
//   bool CServiceClient::CallWithResponse(
//       const std::string& method_name_, const std::string& request_,
//       ServiceResponseVecT& service_response_vec_,
//       int timeout_ms_ = DEFAULT_TIME_ARGUMENT) const;
// DEFAULT_TIME_ARGUMENT = -1（无限等）→ 本层强制显式超时，绝不传 -1。
//
// 失败也回包矩阵（SlamCallResult.transport_ok=false 时 resp 为预填桩）：
//   CallWithResponse 返回 false / 空响应向量 / 超时   → SERVICE_UNAVAILABLE 或 TIMEOUT
//   call_state != executed                            → SERVICE_UNAVAILABLE（带 ret_state）
//   response Parse 失败                               → INTERNAL_ERROR

#include <datatools_cpp/service_client.hpp>
#include <datatools_cpp/ecal_runtime.hpp>

#include <ecal/ecal.h>

#include <chrono>
#include <thread>
#include <utility>

namespace datatools {

const int SERVICE_DEFAULT_TIMEOUT_MS = 500;
const int SERVICE_COSTMAP_TIMEOUT_MS = 5000;
const uint32_t SERVICE_COSTMAP_CHUNK_BYTES = 1u << 20;  // 1 MiB

namespace {

using slam_common::v0::Status;

template <typename RespT>
SlamCallResult<RespT> make_stub(int code, slam_common::v0::ErrorCode name,
                                const std::string& msg) {
    SlamCallResult<RespT> r;
    r.transport_ok = false;
    Status* st = r.resp.mutable_status();
    st->set_code(code);
    st->set_error_name(name);
    st->set_message(msg);
    return r;
}

slam_common::v0::ErrorCode transport_error_name(bool timed_out) {
    return timed_out ? slam_common::v0::ERROR_CODE_TIMEOUT
                     : slam_common::v0::ERROR_CODE_SERVICE_UNAVAILABLE;
}

}  // namespace

struct SlamServiceClient::Impl {
    std::string service_name;
    eCAL::CServiceClient client;

    explicit Impl(const std::string& name) : service_name(name), client(name) {}
};

SlamServiceClient::SlamServiceClient(const std::string& service_name,
                                     const std::string& process_name)
    : _impl(nullptr) {
    // ⚠️ 顺序硬约束：必须先 eCAL Initialize，再构造 CServiceClient。
    // 在 Initialize 之前构造的 client 永远不会完成注册——跨进程不可发现、
    // IsConnected 恒 false；同进程测试因进程内捷径而掩盖此顺序错误。
    if (!ecal_acquire(process_name)) {
        throw std::runtime_error("SlamServiceClient: eCAL initialize failed");
    }
    try {
        _impl.reset(new Impl(service_name.empty() ? "slam" : service_name));
    } catch (...) {
        ecal_release();
        throw;
    }
    // ⚠️ eCAL 6.1 client 注册暖机（跨进程实测，双平台一致）：构造后其自身
    // 注册需要约一个 registration_refresh 周期（~1-2s）才能传播到 server，
    // 期间发起的调用必然超时（响应无法路由回 client）。这里同步等
    // IsConnected()==True（最多 2s），把暖机从首次调用挪到构造期。
    const auto warmup_deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
    while (!_impl->client.IsConnected() &&
           std::chrono::steady_clock::now() < warmup_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

SlamServiceClient::~SlamServiceClient() {
    if (_impl == nullptr) {
        return;
    }
    ecal_release();
    _impl.reset();
}

// ---------------------------------------------------------------------------
// 统一调用入口（模板成员，实例化于本 TU）
// ---------------------------------------------------------------------------
template <typename RespT>
SlamCallResult<RespT> SlamServiceClient::call(const std::string& method,
                                              const std::string& request_bytes,
                                              int timeout_ms, int stub_error) {
    eCAL::ServiceResponseVecT responses;
    bool ok = false;
    try {
        ok = _impl->client.CallWithResponse(method, request_bytes,
                                            responses, timeout_ms);
    } catch (const std::exception& e) {
        return make_stub<RespT>(-1, slam_common::v0::ERROR_CODE_SERVICE_UNAVAILABLE,
                                std::string("transport exception: ") + e.what());
    }
    if (!ok || responses.empty()) {
        // CallWithResponse 的 false 不区分"无 server"与"超时"；
        // 按 eCAL 语义：等待满 timeout 且无响应 → 记 TIMEOUT 更贴近实际。
        return make_stub<RespT>(-2, transport_error_name(true),
                                "no response within " +
                                    std::to_string(timeout_ms) + " ms");
    }
    const eCAL::SServiceResponse& r = responses.front();
    if (r.call_state != eCAL::eCallState::executed) {
        return make_stub<RespT>(
            -1, transport_error_name(false),
            "call_state=" + std::to_string(static_cast<int>(r.call_state)) +
                ", ret=" + std::to_string(r.ret_state) +
                (r.error_msg.empty() ? "" : ", err=" + r.error_msg));
    }
    SlamCallResult<RespT> result;
    if (!result.resp.ParseFromString(r.response)) {
        return make_stub<RespT>(-1, slam_common::v0::ERROR_CODE_INTERNAL_ERROR,
                                "response parse failed");
    }
    result.transport_ok = true;
    return result;
}

// 显式实例化（12 个 method 的 Response 类型）
template SlamCallResult<slam_common::v0::SetInitialPoseResponse>
    SlamServiceClient::call(const std::string&, const std::string&, int, int);
template SlamCallResult<slam_common::v0::RelocalizeResponse>
    SlamServiceClient::call(const std::string&, const std::string&, int, int);
template SlamCallResult<slam_common::v0::GetPoseResponse>
    SlamServiceClient::call(const std::string&, const std::string&, int, int);
template SlamCallResult<slam_common::v0::SetNavGoalResponse>
    SlamServiceClient::call(const std::string&, const std::string&, int, int);
template SlamCallResult<slam_common::v0::SetWaypointsResponse>
    SlamServiceClient::call(const std::string&, const std::string&, int, int);
template SlamCallResult<slam_common::v0::CancelNavResponse>
    SlamServiceClient::call(const std::string&, const std::string&, int, int);
template SlamCallResult<slam_common::v0::GetCostmapResponse>
    SlamServiceClient::call(const std::string&, const std::string&, int, int);
template SlamCallResult<slam_common::v0::SetParamResponse>
    SlamServiceClient::call(const std::string&, const std::string&, int, int);
template SlamCallResult<slam_common::v0::GetParamResponse>
    SlamServiceClient::call(const std::string&, const std::string&, int, int);
template SlamCallResult<slam_common::v0::SaveMapResponse>
    SlamServiceClient::call(const std::string&, const std::string&, int, int);
template SlamCallResult<slam_common::v0::OptimizeResponse>
    SlamServiceClient::call(const std::string&, const std::string&, int, int);
template SlamCallResult<slam_common::v0::GetStatusResponse>
    SlamServiceClient::call(const std::string&, const std::string&, int, int);

// ---------------------------------------------------------------------------
// #1~#3 定位
// ---------------------------------------------------------------------------
SlamCallResult<slam_common::v0::SetInitialPoseResponse>
SlamServiceClient::set_initial_pose(
    const slam_common::v0::SetInitialPoseRequest& req, int timeout_ms) {
    return call<slam_common::v0::SetInitialPoseResponse>(
        "SetInitialPose", req.SerializeAsString(), timeout_ms,
        slam_common::v0::ERROR_CODE_NOT_INITIALIZED);
}

SlamCallResult<slam_common::v0::RelocalizeResponse>
SlamServiceClient::relocalize(
    const slam_common::v0::RelocalizeRequest& req, int timeout_ms) {
    return call<slam_common::v0::RelocalizeResponse>(
        "Relocalize", req.SerializeAsString(), timeout_ms,
        slam_common::v0::ERROR_CODE_RELOC_FAILED);
}

SlamCallResult<slam_common::v0::GetPoseResponse>
SlamServiceClient::get_pose(int timeout_ms) {
    slam_common::v0::GetPoseRequest req;
    return call<slam_common::v0::GetPoseResponse>(
        "GetPose", req.SerializeAsString(), timeout_ms,
        slam_common::v0::ERROR_CODE_NOT_INITIALIZED);
}

// ---------------------------------------------------------------------------
// #4~#6 导航
// ---------------------------------------------------------------------------
SlamCallResult<slam_common::v0::SetNavGoalResponse>
SlamServiceClient::set_nav_goal(
    const slam_common::v0::SetNavGoalRequest& req, int timeout_ms) {
    return call<slam_common::v0::SetNavGoalResponse>(
        "SetNavGoal", req.SerializeAsString(), timeout_ms,
        slam_common::v0::ERROR_CODE_NAV_NOT_STARTED);
}

SlamCallResult<slam_common::v0::SetWaypointsResponse>
SlamServiceClient::set_waypoints(
    const slam_common::v0::SetWaypointsRequest& req, int timeout_ms) {
    return call<slam_common::v0::SetWaypointsResponse>(
        "SetWaypoints", req.SerializeAsString(), timeout_ms,
        slam_common::v0::ERROR_CODE_NAV_NOT_STARTED);
}

SlamCallResult<slam_common::v0::CancelNavResponse>
SlamServiceClient::cancel_nav(int timeout_ms) {
    slam_common::v0::CancelNavRequest req;
    return call<slam_common::v0::CancelNavResponse>(
        "CancelNav", req.SerializeAsString(), timeout_ms,
        slam_common::v0::ERROR_CODE_NAV_NOT_STARTED);
}

// ---------------------------------------------------------------------------
// #7 GetCostmap（分片拉全 + 严格序号校验）
// ---------------------------------------------------------------------------
SlamCallResult<slam_common::v0::GetCostmapResponse>
SlamServiceClient::get_costmap(std::string* data_out, uint32_t max_chunk_bytes,
                               int timeout_ms) {
    using RespT = slam_common::v0::GetCostmapResponse;
    if (data_out != nullptr) {
        data_out->clear();
    }
    if (max_chunk_bytes == 0) {
        max_chunk_bytes = SERVICE_COSTMAP_CHUNK_BYTES;
    }
    if (max_chunk_bytes > 4u << 20) {
        max_chunk_bytes = 4u << 20;  // 硬上限（docs/R7_RPC_PLAN.md §4）
    }

    std::string data;
    uint64_t offset = 0;
    uint32_t next_seq = 0;      // 下一片应有序号 = 已收片数
    uint64_t grid_stamp = 0;    // 栅格版本戳（首片记下，后续必须一致）
    uint32_t chunk_count = 0;
    bool have_first = false;
    RespT last_resp;

    while (true) {
        slam_common::v0::GetCostmapRequest req;
        req.set_offset(static_cast<uint32_t>(offset));
        req.set_max_chunk_bytes(max_chunk_bytes);
        auto r = call<RespT>("GetCostmap", req.SerializeAsString(), timeout_ms,
                             slam_common::v0::ERROR_CODE_CHUNK_OUT_OF_RANGE);
        if (!r.transport_ok) {
            return r;
        }
        if (r.resp.status().code() != 0) {
            return r;  // 服务端业务错误原样透传
        }
        last_resp = r.resp;
        if (!have_first) {
            if (r.resp.chunk_seq() != 0) {
                auto bad = make_stub<RespT>(
                    -1, slam_common::v0::ERROR_CODE_CHUNK_OUT_OF_RANGE,
                    "first chunk_seq=" +
                        std::to_string(r.resp.chunk_seq()) + ", expect 0");
                return bad;
            }
            have_first = true;
            chunk_count = r.resp.chunk_count();
            grid_stamp = r.resp.grid_stamp_ns();
        } else {
            // 序号连续（服务端权威，客户端不自行反推粒度）+ 版本一致
            if (r.resp.chunk_seq() != next_seq) {
                auto bad = make_stub<RespT>(
                    -1, slam_common::v0::ERROR_CODE_CHUNK_OUT_OF_RANGE,
                    "chunk_seq=" + std::to_string(r.resp.chunk_seq()) +
                        " out of order (expect " +
                        std::to_string(next_seq) + ")");
                return bad;
            }
            if (r.resp.grid_stamp_ns() != grid_stamp) {
                auto bad = make_stub<RespT>(
                    -1, slam_common::v0::ERROR_CODE_CHUNK_OUT_OF_RANGE,
                    "grid changed mid-transfer");
                return bad;
            }
        }
        data.append(r.resp.data());
        offset += r.resp.data().size();
        next_seq += 1;
        // 终止：收满声明片数或字节到位
        if (chunk_count > 0 && next_seq >= chunk_count) {
            break;
        }
        if (r.resp.total_bytes() > 0 && offset >= r.resp.total_bytes()) {
            break;
        }
        if (r.resp.data().empty()) {
            auto bad = make_stub<RespT>(
                -1, slam_common::v0::ERROR_CODE_CHUNK_OUT_OF_RANGE,
                "empty chunk before total reached");
            return bad;
        }
    }
    if (last_resp.total_bytes() > 0 &&
        static_cast<uint64_t>(data.size()) != last_resp.total_bytes()) {
        auto bad = make_stub<RespT>(
            -1, slam_common::v0::ERROR_CODE_CHUNK_OUT_OF_RANGE,
            "assembled " + std::to_string(data.size()) + " != total " +
                std::to_string(last_resp.total_bytes()));
        return bad;
    }
    if (data_out != nullptr) {
        *data_out = std::move(data);
    }
    SlamCallResult<RespT> ok_result;
    ok_result.transport_ok = true;
    ok_result.resp = last_resp;
    return ok_result;
}

// ---------------------------------------------------------------------------
// #8~#12 管理
// ---------------------------------------------------------------------------
SlamCallResult<slam_common::v0::SetParamResponse>
SlamServiceClient::set_param(
    const slam_common::v0::SetParamRequest& req, int timeout_ms) {
    return call<slam_common::v0::SetParamResponse>(
        "SetParam", req.SerializeAsString(), timeout_ms,
        slam_common::v0::ERROR_CODE_INTERNAL_ERROR);
}

SlamCallResult<slam_common::v0::GetParamResponse>
SlamServiceClient::get_param(
    const slam_common::v0::GetParamRequest& req, int timeout_ms) {
    return call<slam_common::v0::GetParamResponse>(
        "GetParam", req.SerializeAsString(), timeout_ms,
        slam_common::v0::ERROR_CODE_PARAM_NOT_FOUND);
}

SlamCallResult<slam_common::v0::SaveMapResponse>
SlamServiceClient::save_map(
    const slam_common::v0::SaveMapRequest& req, int timeout_ms) {
    return call<slam_common::v0::SaveMapResponse>(
        "SaveMap", req.SerializeAsString(), timeout_ms,
        slam_common::v0::ERROR_CODE_SAVE_FAILED);
}

SlamCallResult<slam_common::v0::OptimizeResponse>
SlamServiceClient::optimize(int timeout_ms) {
    slam_common::v0::OptimizeRequest req;
    return call<slam_common::v0::OptimizeResponse>(
        "Optimize", req.SerializeAsString(), timeout_ms,
        slam_common::v0::ERROR_CODE_INTERNAL_ERROR);
}

SlamCallResult<slam_common::v0::GetStatusResponse>
SlamServiceClient::get_status(int timeout_ms) {
    slam_common::v0::GetStatusRequest req;
    return call<slam_common::v0::GetStatusResponse>(
        "GetStatus", req.SerializeAsString(), timeout_ms,
        slam_common::v0::ERROR_CODE_NOT_INITIALIZED);
}

}  // namespace datatools
