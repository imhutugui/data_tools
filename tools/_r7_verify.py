#!/usr/bin/env python3
"""R7 期 1 验证：Python 桩 server ↔ Python client 的 roundtrip/分片/超时/错误码。

同时充当 eCAL nanobind service API 的双平台冒烟（Windows pip ecal /
Linux deb ecal 的绑定差异在期 1 起步即暴露）。
"""
from __future__ import annotations

import os
import sys
import time

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

passed = 0
failed = 0


def check(name: str, cond: bool, detail: str = "") -> None:
    global passed, failed
    print(f"  {'OK  ' if cond else 'FAIL'} {name}" + (f"  ({detail})" if detail else ""))
    if cond:
        passed += 1
    else:
        failed += 1


def main() -> int:
    import datatools.proto_gen  # noqa: F401
    from datatools.proto_gen.slam_common.common.v0 import (
        Geometry_pb2, Status_pb2)
    from datatools.proto_gen.slam_common.slam.v0 import (
        AdminService_pb2, LocalizationService_pb2, NavigationGoal_pb2,
        NavigationService_pb2)
    from datatools.service.slam_service_client import SlamServiceClient
    from datatools.service.slam_service_server import SlamServiceStubServer

    print("=" * 64)
    print("  R7 期 1 验证: service roundtrip / chunk / timeout / errors")
    print("=" * 64)

    # ── eCAL 初始化 ──
    import ecal.nanobind_core as nb
    print(f"  eCAL nanobind service classes present")

    with SlamServiceStubServer() as stub:
        time.sleep(0.5)  # server 注册 + client 发现
        client = SlamServiceClient()
        time.sleep(0.5)  # client 连接建立

        # ── 1. GetPose roundtrip ──
        print("\n[1] GetPose roundtrip")
        stub.mock_get_pose(x=1.5, y=-2.0, z=0.3, stamp_ns=1734946645319000000)
        time.sleep(0.2)
        resp = client.get_pose(timeout_ms=2000)
        check("transport_ok", resp.transport_ok)
        check("status.code == 0", resp.status.code == 0, resp.status.message)
        check("pose 值一致", abs(resp.pose.x - 1.5) < 1e-9
              and abs(resp.pose.y + 2.0) < 1e-9 and abs(resp.pose.z - 0.3) < 1e-9)
        check("stamp_ns 一致", resp.stamp_ns == 1734946645319000000)

        # ── 2. GetStatus 六态透传 ──
        print("\n[2] GetStatus mode 透传")
        stub.mock_get_status("navigating")
        time.sleep(0.2)
        resp = client.get_status(timeout_ms=2000)
        check("mode == navigating", resp.mode == "navigating", resp.mode)

        # ── 3. SetNavGoal 明确错误码（R7 验收 2）──
        print("\n[3] SetNavGoal NAV_NOT_STARTED（不挂起）")
        stub.mock_nav_not_started()
        time.sleep(0.2)
        goal = NavigationGoal_pb2.NavigationGoal()
        goal.target_pose.x = 5.0
        goal.target_pose.qw = 1.0
        t0 = time.perf_counter()
        resp = client.set_nav_goal(goal, timeout_ms=1000)
        dt = time.perf_counter() - t0
        check("立即返回（<0.9s）", dt < 0.9, f"{dt:.3f}s")
        check("error_name == NAV_NOT_STARTED",
              resp.status.error_name == Status_pb2.ERROR_CODE_NAV_NOT_STARTED)
        check("goal_id == 0", resp.goal_id == 0)

        # ── 4. 未注册 handler → NOT_INITIALIZED ──
        print("\n[4] 未注册 method → NOT_INITIALIZED（失败也回包）")
        stub.clear("GetParam")
        time.sleep(0.2)
        resp = client.get_param("some_key", timeout_ms=1000)
        check("transport_ok", resp.transport_ok)
        check("error_name == NOT_INITIALIZED",
              resp.status.error_name == Status_pb2.ERROR_CODE_NOT_INITIALIZED)

        # ── 5. GetCostmap 分片拼装（2.5MB / 1MiB → 3 片）──
        print("\n[5] GetCostmap 分片收全（R7 验收 3）")
        TOTAL = 2_500_000
        CHUNK = 1_048_576  # 1 MiB
        stub.mock_costmap_chunks(TOTAL, CHUNK)
        time.sleep(0.2)
        data, resp = client.get_costmap(max_chunk_bytes=CHUNK,
                                        timeout_ms=3000)
        check("拼装长度 == total", len(data) == TOTAL,
              f"{len(data)} vs {resp.total_bytes}")
        expected = bytes((i * 31 + 7) % 256 for i in range(TOTAL))
        check("内容逐字节一致", data == expected)
        check("chunk_count == 3", resp.chunk_count == 3, str(resp.chunk_count))

        # ── 6. 故障注入：乱序分片 ──
        print("\n[6] 故障注入: 乱序分片 → CHUNK_OUT_OF_RANGE")
        def _disorder(request_bytes: bytes) -> bytes:
            req = NavigationService_pb2.GetCostmapRequest()
            req.ParseFromString(request_bytes)
            resp2 = NavigationService_pb2.GetCostmapResponse()
            resp2.status.code = 0
            resp2.total_bytes = 100
            resp2.chunk_count = 1
            resp2.grid_stamp_ns = 1
            resp2.chunk_seq = 7 if req.offset == 0 else 0  # 首片就乱序
            resp2.data = b"x" * 100
            return resp2.SerializeToString()
        stub.set_handler("GetCostmap", _disorder)
        time.sleep(0.2)
        data, resp = client.get_costmap(timeout_ms=1000)
        check("data 为空", data == b"")
        check("error_name == CHUNK_OUT_OF_RANGE",
              resp.status.error_name == Status_pb2.ERROR_CODE_CHUNK_OUT_OF_RANGE,
              resp.status.message)

        # ── 7. 故障注入：栅格中途更新 ──
        print("\n[7] 故障注入: grid stamp 中途变化 → 失败")
        calls = {"n": 0}
        def _stamp_flip(request_bytes: bytes) -> bytes:
            req = NavigationService_pb2.GetCostmapRequest()
            req.ParseFromString(request_bytes)
            resp2 = NavigationService_pb2.GetCostmapResponse()
            resp2.status.code = 0
            resp2.total_bytes = 2_000_000  # 2 片
            resp2.chunk_count = 2
            calls["n"] += 1
            resp2.grid_stamp_ns = 100 if calls["n"] == 1 else 999  # 第二片换 stamp
            resp2.chunk_seq = req.offset // 1_000_000
            resp2.data = b"y" * min(1_000_000, 2_000_000 - req.offset)
            return resp2.SerializeToString()
        stub.set_handler("GetCostmap", _stamp_flip)
        time.sleep(0.2)
        data, resp = client.get_costmap(timeout_ms=1000)
        check("data 为空", data == b"")
        check("报 CHUNK_OUT_OF_RANGE",
              resp.status.error_name == Status_pb2.ERROR_CODE_CHUNK_OUT_OF_RANGE,
              resp.status.message)

    # ── 8. server 不在线 → 超时回包（不抛异常）──
    print("\n[8] server 不在线 → 超时回包（R7：失败也回包）")
    client2 = SlamServiceClient(service_name="slam_nonexistent")
    t0 = time.perf_counter()
    resp = client2.get_pose(timeout_ms=300)
    dt = time.perf_counter() - t0
    check("300ms 超时内返回", dt < 1.5, f"{dt:.3f}s")
    check("transport_ok == False", not resp.transport_ok)
    check("status.code < 0", resp.status.code < 0)

    print("-" * 64)
    print(f"RESULT: {'PASS' if failed == 0 else 'FAIL'}  ({passed} passed, {failed} failed)")
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
