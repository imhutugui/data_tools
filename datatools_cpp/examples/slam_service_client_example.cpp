// datatools_cpp — slam service client 示例（R7 期 3）。
//
// 两种用法：
//
//   1. --selfcheck   对 mock provider（slam_service_server_example）跑全量
//                    契约断言（12 method + 分片 + 错误码），PASS 输出
//                    "[selfcheck] PASS (N checks)" 并以退出码 0 结束。
//                    断言内容与 Python 驱动 tools/_r7_xlang.py 的 C++↔Python
//                    场景一一对应（mock 契约见 server example 头注释）。
//
//   2. 单发命令（人工调试用）：
//      --get-pose | --get-status | --optimize | --cancel-nav |
//      --get-param KEY | --save-map PATH | --relocalize
//
// 运行:
//   ./datatools_slam_service_client_example --selfcheck [service_name]

#include <datatools_cpp/service_client.hpp>

#include "datatools_logging.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace {

int g_failed = 0;
int g_total = 0;

void check(bool ok, const std::string& what, const std::string& detail = "") {
    ++g_total;
    if (ok) {
        LOGF(I, "  OK   %s", what.c_str());
    } else {
        ++g_failed;
        LOGF(E, "  FAIL %s%s%s", what.c_str(), detail.empty() ? "" : "  (",
             (detail.empty() ? "" : detail + ")").c_str());
    }
}

template <typename T>
std::string num(T v) {
    return std::to_string(v);
}

int run_selfcheck(datatools::SlamServiceClient& client) {
    // ---- #3 GetPose ----
    LOGF(I, "[selfcheck] #3 GetPose");
    {
        auto r = client.get_pose(2000);
        check(r.transport_ok && r.resp.status().code() == 0, "GetPose ok",
              r.resp.status().message());
        check(std::fabs(r.resp.pose().x() - 1.5) < 1e-9 &&
                  std::fabs(r.resp.pose().y() + 2.0) < 1e-9 &&
                  std::fabs(r.resp.pose().z() - 0.3) < 1e-9,
              "pose == (1.5, -2.0, 0.3)");
        check(r.resp.stamp_ns() == 1734946645319000000ULL, "stamp_ns 契约值");
    }

    // ---- #12 GetStatus ----
    LOGF(I, "[selfcheck] #12 GetStatus");
    {
        auto r = client.get_status(2000);
        check(r.transport_ok && r.resp.mode() == "navigating", "mode == navigating",
              r.resp.mode());
        check(r.resp.goal_state() == 2 && r.resp.last_pose_ns() == 42,
              "goal_state=2 / last_pose_ns=42");
    }

    // ---- #4 SetNavGoal（NAV_NOT_STARTED 立即回）----
    LOGF(I, "[selfcheck] #4 SetNavGoal");
    {
        slam_common::v0::SetNavGoalRequest req;
        req.mutable_goal()->mutable_target_pose()->set_x(5.0);
        req.mutable_goal()->mutable_target_pose()->set_qw(1.0);
        auto r = client.set_nav_goal(req, 2000);
        check(r.resp.status().error_name() ==
                  slam_common::v0::ERROR_CODE_NAV_NOT_STARTED,
              "NAV_NOT_STARTED", r.resp.status().message());
        check(r.resp.goal_id() == 0, "goal_id == 0");
    }

    // ---- #2 Relocalize ----
    LOGF(I, "[selfcheck] #2 Relocalize");
    {
        slam_common::v0::RelocalizeRequest req;
        auto r = client.relocalize(req, 2000);
        check(r.transport_ok && r.resp.status().code() == 0, "Relocalize ok",
              r.resp.status().message());
        check(r.resp.hypotheses_size() == 2, "2 个假设",
              num(r.resp.hypotheses_size()));
        if (r.resp.hypotheses_size() == 2) {
            check(r.resp.hypotheses(0).score() == 0.9 &&
                      r.resp.hypotheses(0).map_id() == "test_map" &&
                      std::fabs(r.resp.hypotheses(0).pose().x() - 1.0) < 1e-9,
                  "假设 0 契约值");
            check(r.resp.hypotheses(1).score() == 0.5,
                  "假设 1 契约值");
        }
    }

    // ---- #5/#6 SetWaypoints / CancelNav ----
    LOGF(I, "[selfcheck] #5/#6 SetWaypoints / CancelNav");
    {
        slam_common::v0::SetWaypointsRequest req;
        req.add_waypoints()->set_x(1.0);
        req.add_waypoints()->set_x(2.0);
        req.add_waypoints()->set_x(3.0);
        auto r = client.set_waypoints(req, 2000);
        check(r.transport_ok && r.resp.status().code() == 0 &&
                  r.resp.goal_id() == 3,
              "SetWaypoints goal_id == 路点数",
              num(r.resp.goal_id()));
        auto r2 = client.cancel_nav(2000);
        check(r2.transport_ok && r2.resp.status().code() == 0, "CancelNav ok");
    }

    // ---- #7 GetCostmap 分片收全（2.5MB / 1MiB → 3 片，逐字节契约）----
    LOGF(I, "[selfcheck] #7 GetCostmap 分片");
    {
        std::string data;
        auto r = client.get_costmap(&data, 1u << 20, 5000);
        constexpr uint32_t kTotal = 2 * 1000 * 1000 + 500 * 1000;
        check(r.transport_ok && r.resp.status().code() == 0, "status ok",
              r.resp.status().message());
        check(data.size() == kTotal, "拼装长度 == 2.5MB",
              num(data.size()));
        // 契约内容：data[i] = (i*31+7) % 256（抽样 + 长度即足以对拍）
        bool content_ok = true;
        for (uint32_t i = 0; i < kTotal; i += 99991) {  // 抽样 ~25 点
            if (static_cast<uint8_t>(data[i]) != (i * 31 + 7) % 256) {
                content_ok = false;
                break;
            }
        }
        check(content_ok, "内容契约 (i*31+7)%256 抽样一致");
        check(r.resp.chunk_count() == 3, "chunk_count == 3",
              num(r.resp.chunk_count()));
        check(r.resp.grid_stamp_ns() == 12345, "grid_stamp_ns == 12345");
    }

    // ---- #8/#9 SetParam / GetParam ----
    LOGF(I, "[selfcheck] #8/#9 SetParam / GetParam");
    {
        slam_common::v0::SetParamRequest req;
        req.set_key("mock_key");
        req.mutable_value()->set_int_value(7);
        auto r = client.set_param(req, 2000);
        check(r.transport_ok && r.resp.status().code() == 0, "SetParam ok");

        slam_common::v0::GetParamRequest req2;
        req2.set_key("mock_key");
        auto r2 = client.get_param(req2, 2000);
        check(r2.transport_ok && r2.resp.status().code() == 0 &&
                  r2.resp.value().int_value() == 7,
              "GetParam mock_key == int 7");
        slam_common::v0::GetParamRequest req3;
        req3.set_key("missing_key");
        auto r3 = client.get_param(req3, 2000);
        check(r3.resp.status().error_name() ==
                  slam_common::v0::ERROR_CODE_PARAM_NOT_FOUND,
              "GetParam 缺键 → PARAM_NOT_FOUND");
    }

    // ---- #10 SaveMap ----
    LOGF(I, "[selfcheck] #10 SaveMap");
    {
        slam_common::v0::SaveMapRequest req;
        req.set_path("/tmp/xlang_map");
        auto r = client.save_map(req, 5000);
        check(r.transport_ok && r.resp.saved_path() == "/tmp/xlang_map.pgm",
              "saved_path == path + .pgm", r.resp.saved_path());
    }

    // ---- #1/#11 SetInitialPose / Optimize ----
    LOGF(I, "[selfcheck] #1/#11 SetInitialPose / Optimize");
    {
        slam_common::v0::SetInitialPoseRequest req;
        req.mutable_pose()->set_x(0.1);
        req.mutable_pose()->set_qw(1.0);
        auto r = client.set_initial_pose(req, 2000);
        check(r.transport_ok && r.resp.status().code() == 0, "SetInitialPose ok");
        auto r2 = client.optimize(5000);
        check(r2.transport_ok && r2.resp.status().code() == 0, "Optimize ok");
    }

    LOGF(I, "------------------------------------------------------------");
    if (g_failed == 0) {
        LOGF(I, "[selfcheck] PASS (%d checks)", g_total);
        return 0;
    }
    LOGF(E, "[selfcheck] FAIL (%d/%d checks failed)", g_failed, g_total);
    return 1;
}

}  // namespace

int main(int argc, char* argv[]) {
    std::string service_name = "slam";
    bool selfcheck = false;
    std::string command;  // 单发命令名
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--selfcheck") {
            selfcheck = true;
        } else if (!arg.empty() && arg[0] == '-') {
            command = arg;
        } else if (!arg.empty()) {
            service_name = arg;  // 位置参数 = service 名
        }
    }

    datatools::SlamServiceClient client(service_name);

    if (selfcheck) {
        LOGF(I, "[slam-client-example] selfcheck against '%s'", service_name.c_str());
        return run_selfcheck(client);
    }

    // ---- 单发命令（人工调试）----
    if (command == "--get-pose") {
        auto r = client.get_pose();
        LOGF(I, "[slam-client-example] pose=(%.3f, %.3f, %.3f) stamp=%llu status=%d",
                    r.resp.pose().x(), r.resp.pose().y(), r.resp.pose().z(),
                    static_cast<unsigned long long>(r.resp.stamp_ns()),
                    r.resp.status().code());
        return r.resp.status().code() == 0 ? 0 : 1;
    }
    if (command == "--get-status") {
        auto r = client.get_status();
        LOGF(I, "[slam-client-example] mode='%s' goal_state=%u last_pose_ns=%llu",
                    r.resp.mode().c_str(), r.resp.goal_state(),
                    static_cast<unsigned long long>(r.resp.last_pose_ns()));
        return r.resp.status().code() == 0 ? 0 : 1;
    }
    if (command == "--optimize") {
        auto r = client.optimize();
        return r.resp.status().code() == 0 ? 0 : 1;
    }
    if (command == "--cancel-nav") {
        auto r = client.cancel_nav();
        return r.resp.status().code() == 0 ? 0 : 1;
    }
    if (command == "--relocalize") {
        slam_common::v0::RelocalizeRequest req;
        auto r = client.relocalize(req);
        LOGF(I, "[slam-client-example] hypotheses=%d",
                    r.resp.hypotheses_size());
        return r.resp.status().code() == 0 ? 0 : 1;
    }
    if (command == "--get-param" && !service_name.empty()) {
        slam_common::v0::GetParamRequest req;
        req.set_key(argv[argc - 1]);  // 最后一个位置参数作 key
        auto r = client.get_param(req);
        LOGF(I, "[slam-client-example] key='%s' int_value=%lld status=%d",
                    req.key().c_str(),
                    static_cast<long long>(r.resp.value().int_value()),
                    r.resp.status().code());
        return r.resp.status().code() == 0 ? 0 : 1;
    }
    if (command == "--save-map" && argc >= 3) {
        slam_common::v0::SaveMapRequest req;
        req.set_path(argv[argc - 1]);
        auto r = client.save_map(req);
        LOGF(I, "[slam-client-example] saved_path='%s'", r.resp.saved_path().c_str());
        return r.resp.status().code() == 0 ? 0 : 1;
    }

    LOGF(I, "[slam-client-example] usage:");
    LOGF(I, "  %s --selfcheck [service]", argv[0]);
    LOGF(I, "  %s --get-pose | --get-status | --optimize | --cancel-nav", argv[0]);
    LOGF(I, "  %s --relocalize | --get-param KEY | --save-map PATH", argv[0]);
    return command.empty() ? 0 : 1;
}
