// datatools_cpp — SlamServiceServer 实现（R7）。
//
// eCAL 6 C++ service 回调签名（/usr/include/ecal/service/types.h:176）：
//   ServiceMethodCallbackT =
//     int(const SServiceMethodInformation&, const std::string& request,
//         std::string& response)
// 返回值进 SServiceResponse.ret_state（0 = 成功约定）。
//
// 与 Python 桩（datatools/service/slam_service_server.py）语义对齐：
//   - 构造期即通过 SetMethodCallback 注册**全部 12 个 method**，并配
//     NOT_INITIALIZED 兜底分发器（对齐 Python 桩 start()）；
//   - handler 未注册的 method 仍回包 Status{NOT_INITIALIZED}（R7：失败也回包），
//     client 拿到明确错误码而不是超时；
//   - Register*Handler 只是替换对应 method 的分发器（带真 handler 的版本），
//     eCAL 回调不变，可随时替换。
//
// 失败也回包矩阵：
//   Parse 失败            → Response{Status{INTERNAL_ERROR}}
//   handler 未注册         → Response{Status{NOT_INITIALIZED}}
//   handler 抛异常         → Response{Status{INTERNAL_ERROR, exception 消息}}
//   handler 正常返回       → handler 的 Response（其 status 由 handler 定）

#include <datatools_cpp/service_server.hpp>
#include <datatools_cpp/ecal_runtime.hpp>

#include <ecal/ecal.h>

#include <exception>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace datatools {
namespace {

using slam_common::v0::Status;

constexpr const char* kServiceNameDefault = "slam";

Status make_status(int code, slam_common::v0::ErrorCode name,
                   const std::string& msg) {
    Status st;
    st.set_code(code);
    st.set_error_name(name);
    st.set_message(msg);
    return st;
}

}  // namespace

struct SlamServiceServer::Impl {
    // 单个 method 的登记项：字节级分发器 + 是否已挂真 handler。
    // 分发器闭包自带 handler 副本，回调线程持副本执行，
    // Register*Handler 整项替换（锁内），互不竞争。
    struct MethodEntry {
        std::function<int(const std::string&, std::string&)> dispatch;
        bool has_handler = false;
    };

    explicit Impl(const std::string& name) : service_name(name) {
        Impl* raw = this;
        // 统一 eCAL 回调入口：查 method 表 → 取分发器（锁内拷出）→ 锁外执行。
        // 捕获裸指针安全：回调随 server 析构注销，server 与 Impl 同生命周期
        // （~SlamServiceServer 里 server 先 reset，再释放 Impl）。
        ecal_entry = [raw](const eCAL::SServiceMethodInformation& info,
                           const std::string& request,
                           std::string& response) -> int {
            std::function<int(const std::string&, std::string&)> d;
            {
                std::lock_guard<std::mutex> lock(raw->mutex);
                auto it = raw->methods.find(info.method_name);
                if (it == raw->methods.end()) {
                    response.clear();
                    return -1;  // 未登记的 method 名（理论上不可达）
                }
                d = it->second.dispatch;
            }
            return d(request, response);
        };
    }

    std::string service_name;

    // CServiceServer 无默认构造（构造即绑定服务名），用 optional 延迟构造：
    // 先建 Impl，等 eCAL 初始化成功后再 emplace 服务本体。
    std::optional<eCAL::CServiceServer> server;

    mutable std::mutex mutex;  // 保护 methods
    std::map<std::string, MethodEntry> methods;

    // 统一 eCAL 回调（见构造函数）。
    std::function<int(const eCAL::SServiceMethodInformation&,
                      const std::string&, std::string&)>
        ecal_entry;

    // ------------------------------------------------------------------
    // 登记一个 method 的分发器（handler 可空 = NOT_INITIALIZED 兜底）。
    // RespT::status().code() 作为 eCAL ret_state 回传（0 = 成功约定）。
    // ------------------------------------------------------------------
    template <typename ReqT, typename RespT>
    void register_method(const std::string& method,
                         std::function<RespT(const ReqT&)> handler) {
        auto dispatch =
            [method, handler](const std::string& req_bytes,
                              std::string& resp_bytes) -> int {
            RespT resp;
            ReqT req;
            if (!req.ParseFromString(req_bytes)) {
                *resp.mutable_status() = make_status(
                    -1, slam_common::v0::ERROR_CODE_INTERNAL_ERROR,
                    "request parse failed");
                resp_bytes = resp.SerializeAsString();
                return resp.status().code();
            }
            if (handler) {
                try {
                    resp = handler(req);
                } catch (const std::exception& e) {
                    *resp.mutable_status() = make_status(
                        -1, slam_common::v0::ERROR_CODE_INTERNAL_ERROR,
                        std::string("handler exception: ") + e.what());
                } catch (...) {
                    *resp.mutable_status() = make_status(
                        -1, slam_common::v0::ERROR_CODE_INTERNAL_ERROR,
                        "handler exception: unknown");
                }
            } else {
                *resp.mutable_status() = make_status(
                    -1, slam_common::v0::ERROR_CODE_NOT_INITIALIZED,
                    "handler for " + method + " not registered");
            }
            resp_bytes = resp.SerializeAsString();
            return resp.status().code();
        };

        std::lock_guard<std::mutex> lock(mutex);
        MethodEntry& entry = methods[method];
        entry.dispatch = std::move(dispatch);
        entry.has_handler = static_cast<bool>(handler);
    }

    // ------------------------------------------------------------------
    // 预注册（构造期）：NOT_INITIALIZED 兜底分发器 + eCAL 回调，一次到位。
    // 之后 Register*Handler<ReqT, RespT> 只替换分发器。
    // ------------------------------------------------------------------
    template <typename ReqT, typename RespT>
    void prefill_method(const char* method) {
        register_method<ReqT, RespT>(method, nullptr);

        eCAL::SServiceMethodInformation info;
        info.method_name = method;
        // ⚠️ protobuf >= 22 的 Descriptor::full_name() 返回 string_view
        // （3.11.4 返回 const std::string&），"proto:" + string_view 编不过。
        info.request_type.name =
            std::string("proto:") + std::string(ReqT::descriptor()->full_name());
        info.response_type.name =
            std::string("proto:") + std::string(RespT::descriptor()->full_name());
        info.request_type.encoding = "protobuf";
        info.response_type.encoding = "protobuf";
        server->SetMethodCallback(info, ecal_entry);
    }
};

SlamServiceServer::SlamServiceServer(const std::string& service_name,
                                     const std::string& process_name)
    : _impl(new Impl(service_name.empty() ? kServiceNameDefault : service_name)) {
    if (!ecal_acquire(process_name)) {
        _impl.reset();
        throw std::runtime_error("SlamServiceServer: eCAL initialize failed");
    }
    try {
        _impl->server.emplace(_impl->service_name);

        // 12 个 method 全量预注册（顺序 = 服务清单 #1~#12，
        // docs/R7_RPC_PLAN.md §1），与 Python 桩 _METHOD_TYPES 一致。
        _impl->prefill_method<slam_common::v0::SetInitialPoseRequest,
                              slam_common::v0::SetInitialPoseResponse>(
            "SetInitialPose");
        _impl->prefill_method<slam_common::v0::RelocalizeRequest,
                              slam_common::v0::RelocalizeResponse>(
            "Relocalize");
        _impl->prefill_method<slam_common::v0::GetPoseRequest,
                              slam_common::v0::GetPoseResponse>("GetPose");
        _impl->prefill_method<slam_common::v0::SetNavGoalRequest,
                              slam_common::v0::SetNavGoalResponse>(
            "SetNavGoal");
        _impl->prefill_method<slam_common::v0::SetWaypointsRequest,
                              slam_common::v0::SetWaypointsResponse>(
            "SetWaypoints");
        _impl->prefill_method<slam_common::v0::CancelNavRequest,
                              slam_common::v0::CancelNavResponse>("CancelNav");
        _impl->prefill_method<slam_common::v0::GetCostmapRequest,
                              slam_common::v0::GetCostmapResponse>(
            "GetCostmap");
        _impl->prefill_method<slam_common::v0::SetParamRequest,
                              slam_common::v0::SetParamResponse>("SetParam");
        _impl->prefill_method<slam_common::v0::GetParamRequest,
                              slam_common::v0::GetParamResponse>("GetParam");
        _impl->prefill_method<slam_common::v0::SaveMapRequest,
                              slam_common::v0::SaveMapResponse>("SaveMap");
        _impl->prefill_method<slam_common::v0::OptimizeRequest,
                              slam_common::v0::OptimizeResponse>("Optimize");
        _impl->prefill_method<slam_common::v0::GetStatusRequest,
                              slam_common::v0::GetStatusResponse>("GetStatus");
    } catch (...) {
        _impl.reset();  // 先毁 server（注销回调），再还 eCAL 引用
        ecal_release();
        throw;
    }
}

SlamServiceServer::~SlamServiceServer() {
    if (_impl == nullptr) {
        return;
    }
    _impl->server.reset();  // 析构 server（注销全部 method 回调）
    ecal_release();
    _impl.reset();
}

// ---------------------------------------------------------------------------
// handler 注册：替换对应 method 的分发器（带真 handler 的版本）
// ---------------------------------------------------------------------------
void SlamServiceServer::RegisterSetInitialPoseHandler(SetInitialPoseHandler h) {
    _impl->register_method<slam_common::v0::SetInitialPoseRequest,
                           slam_common::v0::SetInitialPoseResponse>(
        "SetInitialPose", std::move(h));
}
void SlamServiceServer::RegisterRelocalizeHandler(RelocalizeHandler h) {
    _impl->register_method<slam_common::v0::RelocalizeRequest,
                           slam_common::v0::RelocalizeResponse>(
        "Relocalize", std::move(h));
}
void SlamServiceServer::RegisterGetPoseHandler(GetPoseHandler h) {
    _impl->register_method<slam_common::v0::GetPoseRequest,
                           slam_common::v0::GetPoseResponse>(
        "GetPose", std::move(h));
}
void SlamServiceServer::RegisterSetNavGoalHandler(SetNavGoalHandler h) {
    _impl->register_method<slam_common::v0::SetNavGoalRequest,
                           slam_common::v0::SetNavGoalResponse>(
        "SetNavGoal", std::move(h));
}
void SlamServiceServer::RegisterSetWaypointsHandler(SetWaypointsHandler h) {
    _impl->register_method<slam_common::v0::SetWaypointsRequest,
                           slam_common::v0::SetWaypointsResponse>(
        "SetWaypoints", std::move(h));
}
void SlamServiceServer::RegisterCancelNavHandler(CancelNavHandler h) {
    _impl->register_method<slam_common::v0::CancelNavRequest,
                           slam_common::v0::CancelNavResponse>(
        "CancelNav", std::move(h));
}
void SlamServiceServer::RegisterGetCostmapHandler(GetCostmapHandler h) {
    _impl->register_method<slam_common::v0::GetCostmapRequest,
                           slam_common::v0::GetCostmapResponse>(
        "GetCostmap", std::move(h));
}
void SlamServiceServer::RegisterSetParamHandler(SetParamHandler h) {
    _impl->register_method<slam_common::v0::SetParamRequest,
                           slam_common::v0::SetParamResponse>(
        "SetParam", std::move(h));
}
void SlamServiceServer::RegisterGetParamHandler(GetParamHandler h) {
    _impl->register_method<slam_common::v0::GetParamRequest,
                           slam_common::v0::GetParamResponse>(
        "GetParam", std::move(h));
}
void SlamServiceServer::RegisterSaveMapHandler(SaveMapHandler h) {
    _impl->register_method<slam_common::v0::SaveMapRequest,
                           slam_common::v0::SaveMapResponse>(
        "SaveMap", std::move(h));
}
void SlamServiceServer::RegisterOptimizeHandler(OptimizeHandler h) {
    _impl->register_method<slam_common::v0::OptimizeRequest,
                           slam_common::v0::OptimizeResponse>(
        "Optimize", std::move(h));
}
void SlamServiceServer::RegisterGetStatusHandler(GetStatusHandler h) {
    _impl->register_method<slam_common::v0::GetStatusRequest,
                           slam_common::v0::GetStatusResponse>(
        "GetStatus", std::move(h));
}

bool SlamServiceServer::has_handler(const std::string& method) const {
    std::lock_guard<std::mutex> lock(_impl->mutex);
    auto it = _impl->methods.find(method);
    return it != _impl->methods.end() && it->second.has_handler;
}

const std::string& SlamServiceServer::service_name() const {
    return _impl->service_name;
}

}  // namespace datatools
