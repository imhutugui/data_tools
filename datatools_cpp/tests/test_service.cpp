// datatools_cpp — R7 期 2：SlamServiceServer/SlamServiceClient 单测。
//
// 同进程 server + client roundtrip，场景对齐 tools/_r7_verify.py
// （期 1 Python 验收，8 组 20 断言）：
//   1. GetPose roundtrip                  5. GetCostmap 分片收全（2.5MB/1MiB → 3 片）
//   2. GetStatus mode 透传                6. 故障注入：乱序分片 → CHUNK_OUT_OF_RANGE
//   3. SetNavGoal 错误码立即返回           7. 故障注入：栅格中途换 stamp
//   4. 未注册 handler → NOT_INITIALIZED   8. server 不在线 → 超时回包（不抛异常）
// C++ 附加：handler 抛异常 → INTERNAL_ERROR（"失败也回包"的 C++ 路径）。
//
// 运行前提：--ecal=y 构建。退出码 0 = 全部通过；1 = 有失败。
// 耗时约 2s（主要是 server/client 服务发现等待）。

#include <datatools_cpp/service_client.hpp>
#include <datatools_cpp/service_server.hpp>

#include <datatools_logging.hpp>

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <thread>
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

// ---------------------------------------------------------------------------
// GetCostmap 分片 mock（与 Python 桩 mock_costmap_chunks 相同的确定性内容：
// data[i] = (i*31 + 7) % 256，可逐字节校验拼装顺序）。
// disorder: 首片回 seq=7（乱序注入）；flip_stamp: 第二片换 grid_stamp_ns。
// ---------------------------------------------------------------------------
slam_common::v0::GetCostmapResponse costmap_mock(uint32_t total, uint32_t chunk,
                                                 uint64_t stamp, bool disorder,
                                                 bool flip_stamp,
                                                 const slam_common::v0::GetCostmapRequest& req) {
    slam_common::v0::GetCostmapResponse resp;
    if (req.offset() >= total) {  // 越界：回错误而非空数据
        resp.mutable_status()->set_code(-1);
        resp.mutable_status()->set_error_name(
            slam_common::v0::ERROR_CODE_CHUNK_OUT_OF_RANGE);
        resp.mutable_status()->set_message("offset " + num(req.offset()) +
                                           " out of range");
        return resp;
    }
    resp.mutable_status()->set_code(0);
    resp.set_total_bytes(total);
    resp.set_chunk_count((total + chunk - 1) / chunk);
    resp.set_grid_stamp_ns(flip_stamp && req.offset() >= chunk ? stamp + 899 : stamp);
    resp.set_chunk_seq(disorder && req.offset() == 0 ? 7 : req.offset() / chunk);
    const uint32_t take = chunk < total - req.offset() ? chunk : total - req.offset();
    std::string data;
    data.reserve(take);
    for (uint32_t i = req.offset(); i < req.offset() + take; ++i) {
        data.push_back(static_cast<char>((i * 31 + 7) % 256));
    }
    resp.set_data(std::move(data));
    return resp;
}

}  // namespace

int main() {
    LOGF(I, "[service-test] R7 C++ service server/client roundtrip");

    // =====================================================================
    // 组 1~7：server 在线
    // =====================================================================
    {
        datatools::SlamServiceServer server("slam");
        std::this_thread::sleep_for(std::chrono::milliseconds(500));  // server 注册

        // --- 0. has_handler / service_name ---
        check(server.service_name() == "slam", "service_name() == slam");
        check(!server.has_handler("GetPose"), "GetPose 未注册 handler（预注册=兜底）");
        check(!server.has_handler("GetParam"), "GetParam 未注册 handler");
        check(!server.has_handler("NoSuchMethod"), "未知 method 无 handler");

        datatools::SlamServiceClient client("slam");
        std::this_thread::sleep_for(std::chrono::milliseconds(500));  // client 发现

        // ── 1. GetPose roundtrip ──
        LOGF(I, "[1] GetPose roundtrip");
        server.RegisterGetPoseHandler([](const slam_common::v0::GetPoseRequest&) {
            slam_common::v0::GetPoseResponse resp;
            resp.mutable_status()->set_code(0);
            resp.mutable_pose()->set_x(1.5);
            resp.mutable_pose()->set_y(-2.0);
            resp.mutable_pose()->set_z(0.3);
            resp.mutable_pose()->set_qw(1.0);
            resp.set_stamp_ns(1734946645319000000ULL);
            return resp;
        });
        check(server.has_handler("GetPose"), "Register 后 has_handler(GetPose)");
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        auto r1 = client.get_pose(/*timeout_ms=*/2000);
        check(r1.transport_ok, "transport_ok");
        check(r1.resp.status().code() == 0, "status.code == 0",
              r1.resp.status().message());
        check(std::fabs(r1.resp.pose().x() - 1.5) < 1e-9 &&
                  std::fabs(r1.resp.pose().y() + 2.0) < 1e-9 &&
                  std::fabs(r1.resp.pose().z() - 0.3) < 1e-9,
              "pose 值一致");
        check(r1.resp.stamp_ns() == 1734946645319000000ULL, "stamp_ns 一致");

        // ── 2. GetStatus mode 透传 ──
        LOGF(I, "[2] GetStatus mode 透传");
        server.RegisterGetStatusHandler(
            [](const slam_common::v0::GetStatusRequest&) {
                slam_common::v0::GetStatusResponse resp;
                resp.mutable_status()->set_code(0);
                resp.set_mode("navigating");
                resp.set_goal_state(2);
                resp.set_last_pose_ns(42);
                return resp;
            });
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        auto r2 = client.get_status(2000);
        check(r2.transport_ok && r2.resp.mode() == "navigating", "mode == navigating",
              r2.resp.mode());
        check(r2.resp.goal_state() == 2 && r2.resp.last_pose_ns() == 42,
              "goal_state / last_pose_ns 透传");

        // ── 3. SetNavGoal 明确错误码（R7 验收 2：不挂起）──
        LOGF(I, "[3] SetNavGoal NAV_NOT_STARTED（不挂起）");
        server.RegisterSetNavGoalHandler(
            [](const slam_common::v0::SetNavGoalRequest&) {
                slam_common::v0::SetNavGoalResponse resp;
                resp.mutable_status()->set_code(-1);
                resp.mutable_status()->set_error_name(
                    slam_common::v0::ERROR_CODE_NAV_NOT_STARTED);
                resp.mutable_status()->set_message("navigation not started");
                return resp;
            });
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        slam_common::v0::SetNavGoalRequest req3;
        req3.mutable_goal()->mutable_target_pose()->set_x(5.0);
        req3.mutable_goal()->mutable_target_pose()->set_qw(1.0);
        const auto t0 = std::chrono::steady_clock::now();
        auto r3 = client.set_nav_goal(req3, 1000);
        const double dt = std::chrono::duration<double>(
                              std::chrono::steady_clock::now() - t0)
                              .count();
        check(dt < 0.9, "立即返回（<0.9s）", num(dt) + "s");
        check(r3.resp.status().error_name() ==
                  slam_common::v0::ERROR_CODE_NAV_NOT_STARTED,
              "error_name == NAV_NOT_STARTED");
        check(r3.resp.goal_id() == 0, "goal_id == 0");

        // ── 4. 未注册 handler → NOT_INITIALIZED（失败也回包）──
        LOGF(I, "[4] 未注册 method → NOT_INITIALIZED（失败也回包）");
        slam_common::v0::GetParamRequest preq;
        preq.set_key("some_key");
        auto r4 = client.get_param(preq, 1000);
        check(r4.transport_ok, "transport_ok（server 回了包）");
        check(r4.resp.status().error_name() ==
                  slam_common::v0::ERROR_CODE_NOT_INITIALIZED,
              "error_name == NOT_INITIALIZED",
              r4.resp.status().message());

        // ── 5. GetCostmap 分片收全（R7 验收 3）──
        LOGF(I, "[5] GetCostmap 分片收全");
        constexpr uint32_t kTotal = 2 * 1000 * 1000 + 500 * 1000;  // 2.5 MB
        constexpr uint32_t kChunk = 1u << 20;                      // 1 MiB
        server.RegisterGetCostmapHandler(
            [kTotal, kChunk](const slam_common::v0::GetCostmapRequest& req) {
                return costmap_mock(kTotal, kChunk, 12345, false, false, req);
            });
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        std::string data5;
        auto r5 = client.get_costmap(&data5, kChunk, 3000);
        check(r5.transport_ok && r5.resp.status().code() == 0, "status.code == 0",
              r5.resp.status().message());
        check(data5.size() == kTotal,
              "拼装长度 == total", num(data5.size()) + " vs " + num(kTotal));
        std::string expected;
        expected.reserve(kTotal);
        for (uint32_t i = 0; i < kTotal; ++i) {
            expected.push_back(static_cast<char>((i * 31 + 7) % 256));
        }
        check(data5 == expected, "内容逐字节一致");
        check(r5.resp.chunk_count() == 3, "chunk_count == 3",
              num(r5.resp.chunk_count()));
        check(r5.resp.grid_stamp_ns() == 12345, "grid_stamp_ns 一致");

        // ── 6. 故障注入：乱序分片 → CHUNK_OUT_OF_RANGE ──
        LOGF(I, "[6] 故障注入: 乱序分片 → CHUNK_OUT_OF_RANGE");
        server.RegisterGetCostmapHandler(
            [](const slam_common::v0::GetCostmapRequest& req) {
                return costmap_mock(100, 1u << 20, 1, /*disorder=*/true, false, req);
            });
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        std::string data6;
        auto r6 = client.get_costmap(&data6, 1u << 20, 1000);
        check(data6.empty(), "data 为空");
        check(!r6.transport_ok &&
                  r6.resp.status().error_name() ==
                      slam_common::v0::ERROR_CODE_CHUNK_OUT_OF_RANGE,
              "error_name == CHUNK_OUT_OF_RANGE", r6.resp.status().message());

        // ── 7. 故障注入：栅格中途换 stamp ──
        LOGF(I, "[7] 故障注入: grid stamp 中途变化 → 失败");
        server.RegisterGetCostmapHandler(
            [](const slam_common::v0::GetCostmapRequest& req) {
                return costmap_mock(2 * 1000 * 1000, 1000 * 1000, 100,
                                    false, /*flip_stamp=*/true, req);
            });
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        std::string data7;
        auto r7 = client.get_costmap(&data7, 1000 * 1000, 1000);
        check(data7.empty(), "data 为空");
        check(!r7.transport_ok &&
                  r7.resp.status().error_name() ==
                      slam_common::v0::ERROR_CODE_CHUNK_OUT_OF_RANGE,
              "报 CHUNK_OUT_OF_RANGE", r7.resp.status().message());

        // ── 8.（C++ 附加）handler 抛异常 → INTERNAL_ERROR，异常不穿透 ──
        LOGF(I, "[8] handler 抛异常 → INTERNAL_ERROR（失败也回包）");
        server.RegisterGetPoseHandler(
            [](const slam_common::v0::GetPoseRequest&) -> slam_common::v0::GetPoseResponse {
                throw std::runtime_error("boom");
            });
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        auto r8 = client.get_pose(1000);
        check(r8.transport_ok, "server 仍回包（异常未穿透 eCAL）");
        check(r8.resp.status().code() == -1 &&
                  r8.resp.status().error_name() ==
                      slam_common::v0::ERROR_CODE_INTERNAL_ERROR,
              "error_name == INTERNAL_ERROR", r8.resp.status().message());
        check(r8.resp.status().message().find("boom") != std::string::npos,
              "exception 消息可见", r8.resp.status().message());
    }  // server/client 析构

    // =====================================================================
    // 组 9：server 不在线 → 超时回包（R7：失败也回包，不抛异常）
    // =====================================================================
    LOGF(I, "[9] server 不在线 → 超时回包");
    {
        datatools::SlamServiceClient client2("slam_nonexistent");
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        const auto t0 = std::chrono::steady_clock::now();
        auto r9 = client2.get_pose(300);
        const double dt = std::chrono::duration<double>(
                              std::chrono::steady_clock::now() - t0)
                              .count();
        check(dt < 1.5, "300ms 超时内返回", num(dt) + "s");
        check(!r9.transport_ok, "transport_ok == False");
        check(r9.resp.status().code() < 0, "status.code < 0",
              num(r9.resp.status().code()));
    }

    LOGF(I, "------------------------------------------------------------");
    if (g_failed == 0) {
        LOGF(I, "[service-test] PASS (%d checks)", g_total);
        return 0;
    }
    LOGF(E, "[service-test] FAIL (%d/%d checks failed)", g_failed, g_total);
    return 1;
}
