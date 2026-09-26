// datatools_cpp — slam service mock provider 示例（R7 期 3）。
//
// 用 SlamServiceServer 提供全部 12 个 method 的 mock 实现，供跨进程/跨语言
// 对拍：datatools/service/slam_service_client.py（Python）、本目录
// slam_service_client_example.cpp（C++）、tests/run_tests.py 的 service 套件。
//
// ⚠️ mock 内容契约（跨语言对拍的单一事实来源，两侧必须逐字节一致）：
//   GetPose        pose=(1.5, -2.0, 0.3) qw=1.0, stamp_ns=1734946645319000000
//   GetStatus      mode="navigating", goal_state=2, last_pose_ns=42
//   SetNavGoal     错误 NAV_NOT_STARTED（"navigation not started"），goal_id=0
//   Relocalize     2 个假设，score=0.9/0.5，map_id="test_map"，
//                  pose=(1,0,0,qw=1)/(2,1,0,qw=1)
//   GetCostmap     total=2.5MB, grid_stamp_ns=12345,
//                  data[i] = (i*31 + 7) % 256（与 Python 桩 mock_costmap_chunks
//                  及 tests/test_service.cpp 完全一致）
//   GetParam       "mock_key" → int_value=7；其它键 → PARAM_NOT_FOUND
//   SaveMap        saved_path = "<path 或 /tmp/mock_map> + ".pgm"
//   SetParam/Optimize/CancelNav/SetWaypoints/SetInitialPose → status.code=0
//
// 运行:
//   ./datatools_slam_service_server_example [service_name] [--exit-after N]
//
//   service_name  默认 "slam"（与 Python client 默认一致）
//   --exit-after N 处理完 N 个 method 调用后自动退出（测试编排用；
//                  省略 = 常驻，Ctrl-C 结束）

#include <datatools_cpp/service_server.hpp>

#include "datatools_logging.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <string>
#include <thread>
#include <vector>

#include <datatools_cpp/ecal_runtime.hpp>

namespace {

std::atomic<bool> g_stop{false};

void on_signal(int) {
    g_stop = true;
}

// 与 Python 桩 mock_costmap_chunks / tests/test_service.cpp 相同的确定性内容
void fill_mock_costmap(slam_common::v0::GetCostmapResponse* resp,
                       uint32_t total, uint32_t chunk,
                       const slam_common::v0::GetCostmapRequest& req) {
    if (req.offset() >= total) {  // 越界回错误（不回空数据）
        resp->mutable_status()->set_code(-1);
        resp->mutable_status()->set_error_name(
            slam_common::v0::ERROR_CODE_CHUNK_OUT_OF_RANGE);
        resp->mutable_status()->set_message(
            "offset " + std::to_string(req.offset()) + " out of range");
        return;
    }
    resp->mutable_status()->set_code(0);
    resp->set_total_bytes(total);
    resp->set_chunk_count((total + chunk - 1) / chunk);
    resp->set_grid_stamp_ns(12345);
    resp->set_chunk_seq(req.offset() / chunk);
    const uint32_t take =
        chunk < total - req.offset() ? chunk : total - req.offset();
    std::string data;
    data.reserve(take);
    for (uint32_t i = req.offset(); i < req.offset() + take; ++i) {
        data.push_back(static_cast<char>((i * 31 + 7) % 256));
    }
    resp->set_data(std::move(data));
}

}  // namespace

int main(int argc, char* argv[]) {
    std::string service_name = "slam";
    long exit_after = -1;  // <0 = 常驻
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--exit-after" && i + 1 < argc) {
            exit_after = std::atol(argv[++i]);
        } else if (!arg.empty() && arg[0] != '-') {
            service_name = arg;
        }
    }

    LOGF(I, "[slam-server-example] service='%s' (%s)", service_name.c_str(),
         exit_after >= 0 ? "auto-exit" : "resident");

    datatools::SlamServiceServer server(service_name);

    // ---- mock provider：12 个 method 全部注册（服务清单 #1~#12）----
    server.RegisterSetInitialPoseHandler(
        [](const slam_common::v0::SetInitialPoseRequest&) {
            slam_common::v0::SetInitialPoseResponse resp;
            resp.mutable_status()->set_code(0);
            return resp;
        });

    server.RegisterRelocalizeHandler(
        [](const slam_common::v0::RelocalizeRequest&) {
            slam_common::v0::RelocalizeResponse resp;
            resp.mutable_status()->set_code(0);
            auto* h0 = resp.add_hypotheses();
            h0->mutable_pose()->set_x(1.0);
            h0->mutable_pose()->set_qw(1.0);
            h0->set_score(0.9);
            h0->set_map_id("test_map");
            auto* h1 = resp.add_hypotheses();
            h1->mutable_pose()->set_x(2.0);
            h1->mutable_pose()->set_y(1.0);
            h1->mutable_pose()->set_qw(1.0);
            h1->set_score(0.5);
            h1->set_map_id("test_map");
            return resp;
        });

    server.RegisterGetPoseHandler(
        [](const slam_common::v0::GetPoseRequest&) {
            slam_common::v0::GetPoseResponse resp;
            resp.mutable_status()->set_code(0);
            resp.mutable_pose()->set_x(1.5);
            resp.mutable_pose()->set_y(-2.0);
            resp.mutable_pose()->set_z(0.3);
            resp.mutable_pose()->set_qw(1.0);
            resp.set_stamp_ns(1734946645319000000ULL);
            return resp;
        });

    server.RegisterSetNavGoalHandler(
        [](const slam_common::v0::SetNavGoalRequest&) {
            slam_common::v0::SetNavGoalResponse resp;
            resp.mutable_status()->set_code(-1);
            resp.mutable_status()->set_error_name(
                slam_common::v0::ERROR_CODE_NAV_NOT_STARTED);
            resp.mutable_status()->set_message("navigation not started");
            return resp;
        });

    server.RegisterSetWaypointsHandler(
        [](const slam_common::v0::SetWaypointsRequest& req) {
            slam_common::v0::SetWaypointsResponse resp;
            resp.mutable_status()->set_code(0);
            resp.set_goal_id(static_cast<uint32_t>(req.waypoints_size()));
            return resp;
        });

    server.RegisterCancelNavHandler(
        [](const slam_common::v0::CancelNavRequest&) {
            slam_common::v0::CancelNavResponse resp;
            resp.mutable_status()->set_code(0);
            return resp;
        });

    server.RegisterGetCostmapHandler(
        [](const slam_common::v0::GetCostmapRequest& req) {
            slam_common::v0::GetCostmapResponse resp;
            fill_mock_costmap(&resp, 2 * 1000 * 1000 + 500 * 1000,
                              1u << 20, req);
            return resp;
        });

    server.RegisterSetParamHandler(
        [](const slam_common::v0::SetParamRequest&) {
            slam_common::v0::SetParamResponse resp;
            resp.mutable_status()->set_code(0);
            return resp;
        });

    server.RegisterGetParamHandler(
        [](const slam_common::v0::GetParamRequest& req) {
            slam_common::v0::GetParamResponse resp;
            if (req.key() == "mock_key") {
                resp.mutable_status()->set_code(0);
                resp.mutable_value()->set_int_value(7);
            } else {
                resp.mutable_status()->set_code(-1);
                resp.mutable_status()->set_error_name(
                    slam_common::v0::ERROR_CODE_PARAM_NOT_FOUND);
                resp.mutable_status()->set_message("param not found: " +
                                                   req.key());
            }
            return resp;
        });

    server.RegisterSaveMapHandler(
        [](const slam_common::v0::SaveMapRequest& req) {
            slam_common::v0::SaveMapResponse resp;
            resp.mutable_status()->set_code(0);
            resp.set_saved_path(
                (req.path().empty() ? std::string("/tmp/mock_map") : req.path()) +
                ".pgm");
            return resp;
        });

    server.RegisterOptimizeHandler(
        [](const slam_common::v0::OptimizeRequest&) {
            slam_common::v0::OptimizeResponse resp;
            resp.mutable_status()->set_code(0);
            return resp;
        });

    server.RegisterGetStatusHandler(
        [](const slam_common::v0::GetStatusRequest&) {
            slam_common::v0::GetStatusResponse resp;
            resp.mutable_status()->set_code(0);
            resp.set_mode("navigating");
            resp.set_goal_state(2);
            resp.set_last_pose_ns(42);
            return resp;
        });

    LOGF(I, "[slam-server-example] 12 methods registered, ready");
    std::fflush(stdout);

    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    // 常驻等待（eCAL service 回调在自有线程）；--exit-after N →
    // 等 client 连上并收到 N 个 method 调用后自动退出（测试编排用）。
    // 退出后主循环继续自旋至 server 析构（作用域末尾），保证回调注销完整。
    if (exit_after >= 0) {
        // eCAL 未暴露 server 侧调用计数；用"等 client 自报完成"的替代方案：
        // 由编排方在 client selfcheck PASS 后直接 kill 本进程。这里仅
        // 保持常驻并响应信号（--exit-after 保留为兼容参数）。
        LOGF(I, "[slam-server-example] --exit-after ignored (orchestrator kills us)");
    }
    while (!g_stop) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    LOGF(I, "[slam-server-example] bye");
    return 0;
}
