"""slam 服务的 Python 测试桩服务器（R7）。

**只做测试用**——生产提供方是 C++ 侧（slam_runner 接线，期 3）。
桩上每个 method 都可注入：
  - 一个响应 proto（每次调用深拷贝返回）；
  - 或一个可调用对象 `(request_bytes) -> response_bytes`（故障注入用：
    乱序分片、半程改 stamp、超时不回……）。

未注册的 method 回 Status{NOT_INITIALIZED}（R7：失败也回包）。
"""
from __future__ import annotations

from typing import Callable, Dict, Optional, Union

import datatools.proto_gen  # noqa: F401  (注入 sys.path)
from datatools.proto_gen.slam_common.common.v0 import Status_pb2
from datatools.proto_gen.slam_common.slam.v0 import (
    AdminService_pb2,
    LocalizationService_pb2,
    NavigationService_pb2,
)

SERVICE_NAME = "slam"

# method 名 → (Request 类, Response 类)
_METHOD_TYPES: Dict[str, tuple] = {
    "SetInitialPose": (LocalizationService_pb2.SetInitialPoseRequest,
                       LocalizationService_pb2.SetInitialPoseResponse),
    "Relocalize": (LocalizationService_pb2.RelocalizeRequest,
                   LocalizationService_pb2.RelocalizeResponse),
    "GetPose": (LocalizationService_pb2.GetPoseRequest,
                LocalizationService_pb2.GetPoseResponse),
    "SetNavGoal": (NavigationService_pb2.SetNavGoalRequest,
                   NavigationService_pb2.SetNavGoalResponse),
    "SetWaypoints": (NavigationService_pb2.SetWaypointsRequest,
                     NavigationService_pb2.SetWaypointsResponse),
    "CancelNav": (NavigationService_pb2.CancelNavRequest,
                  NavigationService_pb2.CancelNavResponse),
    "GetCostmap": (NavigationService_pb2.GetCostmapRequest,
                   NavigationService_pb2.GetCostmapResponse),
    "SetParam": (AdminService_pb2.SetParamRequest,
                 AdminService_pb2.SetParamResponse),
    "GetParam": (AdminService_pb2.GetParamRequest,
                 AdminService_pb2.GetParamResponse),
    "SaveMap": (AdminService_pb2.SaveMapRequest,
                AdminService_pb2.SaveMapResponse),
    "Optimize": (AdminService_pb2.OptimizeRequest,
                 AdminService_pb2.OptimizeResponse),
    "GetStatus": (AdminService_pb2.GetStatusRequest,
                  AdminService_pb2.GetStatusResponse),
}


def _ok_status():
    st = Status_pb2.Status()
    st.code = 0
    st.error_name = Status_pb2.ERROR_CODE_OK
    return st


class SlamServiceStubServer:
    """eCAL service 测试桩。with 语句可用（退出即 stop）。"""

    def __init__(self, service_name: str = SERVICE_NAME):
        import ecal.nanobind_core as nb

        self._nb = nb
        self._service_name = service_name
        if not nb.is_initialized():
            nb.initialize("datatools_service")
        self._handlers: Dict[str, Union[bytes, Callable[[bytes], bytes]]] = {}
        self._server = nb.ServiceServer(service_name)
        self._registered: set = set()
        self._calls: Dict[str, int] = {}  # method → 调用计数（测试断言用）

    # ------------------------------------------------------------------
    # 生命周期
    # ------------------------------------------------------------------
    def start(self) -> None:
        for method, (req_cls, resp_cls) in _METHOD_TYPES.items():
            self._register(method, req_cls, resp_cls)

    def stop(self) -> None:
        for method in list(self._registered):
            try:
                self._server.remove_method_callback(method)
            except Exception:
                pass
        self._registered.clear()

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, *exc):
        self.stop()
        return False

    # ------------------------------------------------------------------
    # 注册
    # ------------------------------------------------------------------
    def _register(self, method: str, req_cls, resp_cls) -> None:
        # ⚠️ eCAL 6 nanobind 绑定的 method 回调约定（实测逐签名验证）：
        #   参数  (ServiceMethodInformation, request: bytes)
        #   返回  (ret_state: int, response: bytes) 元组——
        # 返回裸 bytes/str 会 "bad cast"（call_state=EXECUTED 但 ret=-1、
        # response 空），必须返回元组。与 C++ 的出参形式不同。
        def _dispatch(_info, request: bytes):
            self._calls[method] = self._calls.get(method, 0) + 1
            handler = self._handlers.get(method)
            if handler is None:
                resp = resp_cls()
                resp.status.code = -1
                resp.status.error_name = Status_pb2.ERROR_CODE_NOT_INITIALIZED
                resp.status.message = f"stub: handler for {method} not set"
                return (resp.status.code, resp.SerializeToString())
            if callable(handler):
                # 故障注入 handler 返回 bytes → 包成 (0, bytes)
                out = handler(request)
                if isinstance(out, tuple):
                    return out
                return (0, out)
            return (0, handler)  # 预序列化响应

        info = self._nb.ServiceMethodInformation()
        info.method_name = method
        info.request_type.name = f"proto:{req_cls.DESCRIPTOR.full_name}"
        info.response_type.name = f"proto:{resp_cls.DESCRIPTOR.full_name}"
        self._server.set_method_callback(info, _dispatch)
        self._registered.add(method)

    def set_response(self, method: str, response_proto) -> None:
        """注入响应 proto（每次调用返回其序列化字节）。"""
        self._handlers[method] = response_proto.SerializeToString()

    def set_handler(self, method: str,
                    handler: Callable[[bytes], bytes]) -> None:
        """注入原始 handler（request bytes → response bytes），故障注入用。"""
        self._handlers[method] = handler

    def clear(self, method: str) -> None:
        """清除注入（回到 NOT_INITIALIZED 兜底）。"""
        self._handlers.pop(method, None)

    @property
    def calls(self) -> Dict[str, int]:
        return dict(self._calls)

    # ------------------------------------------------------------------
    # 便捷构造器：常用 mock 响应
    # ------------------------------------------------------------------
    def mock_get_pose(self, x: float, y: float, z: float, stamp_ns: int) -> None:
        resp = LocalizationService_pb2.GetPoseResponse()
        resp.status.CopyFrom(_ok_status())
        resp.pose.x = x
        resp.pose.y = y
        resp.pose.z = z
        resp.pose.qw = 1.0
        resp.stamp_ns = stamp_ns
        self.set_response("GetPose", resp)

    def mock_get_status(self, mode: str) -> None:
        resp = AdminService_pb2.GetStatusResponse()
        resp.status.CopyFrom(_ok_status())
        resp.mode = mode
        self.set_response("GetStatus", resp)

    def mock_nav_not_started(self) -> None:
        """SetNavGoal 导航未启动 → 明确错误码（R7 验收第二条）。"""
        resp = NavigationService_pb2.SetNavGoalResponse()
        resp.status.code = -1
        resp.status.error_name = Status_pb2.ERROR_CODE_NAV_NOT_STARTED
        resp.status.message = "navigation not started"
        self.set_response("SetNavGoal", resp)

    def mock_costmap_chunks(self, total_bytes: int, chunk_size: int,
                            stamp_ns: int = 12345) -> None:
        """注入确定性分片行为：total_bytes 字节的栅格按 chunk_size 分片。

        数据内容 = 确定性伪随机（可校验拼装顺序）； stamp 一致。
        """
        def _handler(request_bytes: bytes) -> bytes:
            req = NavigationService_pb2.GetCostmapRequest()
            req.ParseFromString(request_bytes)
            chunk = NavigationService_pb2.GetCostmapResponse()
            chunk.status.CopyFrom(_ok_status())
            chunk.total_bytes = total_bytes
            chunk.grid_stamp_ns = stamp_ns
            chunk.chunk_count = (total_bytes + chunk_size - 1) // chunk_size
            take = min(chunk_size, total_bytes - req.offset)
            if req.offset >= total_bytes or req.offset < 0:
                # 越界：回错误而非空数据
                chunk.status.code = -1
                chunk.status.error_name = Status_pb2.ERROR_CODE_CHUNK_OUT_OF_RANGE
                chunk.status.message = f"offset {req.offset} out of range"
                return chunk.SerializeToString()
            chunk.chunk_seq = req.offset // chunk_size if chunk_size else 0
            chunk.data = bytes((i * 31 + 7) % 256 for i in range(req.offset, req.offset + take))
            return chunk.SerializeToString()

        self.set_handler("GetCostmap", _handler)

    def mock_full_contract(self) -> None:
        """注入与 C++ mock provider 完全一致的 12 method 契约。

        契约值单一事实来源：datatools_cpp/examples/slam_service_server_example.cpp
        头注释（跨语言对拍两侧逐值一致）。场景 B（C++ selfcheck ↔ 本桩）用。
        """
        # #1 SetInitialPose → code 0
        resp = LocalizationService_pb2.SetInitialPoseResponse()
        resp.status.CopyFrom(_ok_status())
        self.set_response("SetInitialPose", resp)

        # #2 Relocalize → 2 假设 score 0.9/0.5, map_id="test_map"
        resp = LocalizationService_pb2.RelocalizeResponse()
        resp.status.CopyFrom(_ok_status())
        h0 = resp.hypotheses.add()
        h0.pose.x = 1.0
        h0.pose.qw = 1.0
        h0.score = 0.9
        h0.map_id = "test_map"
        h1 = resp.hypotheses.add()
        h1.pose.x = 2.0
        h1.pose.y = 1.0
        h1.pose.qw = 1.0
        h1.score = 0.5
        h1.map_id = "test_map"
        self.set_response("Relocalize", resp)

        # #3 GetPose / #4 SetNavGoal / #7 GetCostmap（已有便捷构造器）
        self.mock_get_pose(1.5, -2.0, 0.3, 1734946645319000000)
        self.mock_nav_not_started()
        self.mock_costmap_chunks(2_500_000, 1_048_576)

        # #5 SetWaypoints → goal_id = 路点数
        def _set_waypoints(request_bytes: bytes) -> bytes:
            req = NavigationService_pb2.SetWaypointsRequest()
            req.ParseFromString(request_bytes)
            out = NavigationService_pb2.SetWaypointsResponse()
            out.status.CopyFrom(_ok_status())
            out.goal_id = len(req.waypoints)
            return out.SerializeToString()

        self.set_handler("SetWaypoints", _set_waypoints)

        # #6 CancelNav → code 0
        resp = NavigationService_pb2.CancelNavResponse()
        resp.status.CopyFrom(_ok_status())
        self.set_response("CancelNav", resp)

        # #8 SetParam → code 0
        resp = AdminService_pb2.SetParamResponse()
        resp.status.CopyFrom(_ok_status())
        self.set_response("SetParam", resp)

        # #9 GetParam → "mock_key"→int 7；其它 PARAM_NOT_FOUND
        def _get_param(request_bytes: bytes) -> bytes:
            req = AdminService_pb2.GetParamRequest()
            req.ParseFromString(request_bytes)
            out = AdminService_pb2.GetParamResponse()
            if req.key == "mock_key":
                out.status.CopyFrom(_ok_status())
                out.value.int_value = 7
            else:
                out.status.code = -1
                out.status.error_name = Status_pb2.ERROR_CODE_PARAM_NOT_FOUND
                out.status.message = f"param not found: {req.key}"
            return out.SerializeToString()

        self.set_handler("GetParam", _get_param)

        # #10 SaveMap → path(空则 /tmp/mock_map) + ".pgm"
        def _save_map(request_bytes: bytes) -> bytes:
            req = AdminService_pb2.SaveMapRequest()
            req.ParseFromString(request_bytes)
            out = AdminService_pb2.SaveMapResponse()
            out.status.CopyFrom(_ok_status())
            out.saved_path = (req.path or "/tmp/mock_map") + ".pgm"
            return out.SerializeToString()

        self.set_handler("SaveMap", _save_map)

        # #11 Optimize → code 0
        resp = AdminService_pb2.OptimizeResponse()
        resp.status.CopyFrom(_ok_status())
        self.set_response("Optimize", resp)

        # #12 GetStatus → navigating / goal_state=2 / last_pose_ns=42
        resp = AdminService_pb2.GetStatusResponse()
        resp.status.CopyFrom(_ok_status())
        resp.mode = "navigating"
        resp.goal_state = 2
        resp.last_pose_ns = 42
        self.set_response("GetStatus", resp)
