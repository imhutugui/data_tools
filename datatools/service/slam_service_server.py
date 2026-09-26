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
