"""slam 服务的 Python 测试桩服务器（R7）。

2026-12-15 起与 C++ 侧同步改为 smw 强类型 Service 协议（pub/sub 主题
`__svc/<proto 服务全名>/<Method>/{req,rep}` + 20B 小端头）；用 eCAL
nanobind pub/sub 实现。

**只做测试用**——生产提供方是 C++ 侧（slam_runner 接线，期 3）。
桩上每个 method 都可注入：
  - 一个响应 proto（每次调用深拷贝返回）；
  - 或一个可调用对象 `(request_bytes) -> response_bytes`（故障注入用：
    乱序分片、半程改 stamp、超时不回……）。

未注册的 method 回 Status{NOT_INITIALIZED}（R7：失败也回包）。
"""
from __future__ import annotations

import threading
from typing import Callable, Dict, Optional, Union

import datatools.proto_gen  # noqa: F401  (注入 sys.path)
from datatools.service import _smw_wire as smw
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
        self._nb = smw.ensure_ecal("datatools_service")
        self._service_name = service_name
        self._lock = threading.RLock()
        self._send_lock = threading.Lock()
        self._handlers: Dict[str, Union[bytes, Callable[[bytes], bytes]]] = {}
        self._registered: set = set()
        self._calls: Dict[str, int] = {}  # method → 调用计数（测试断言用）
        self._pubs: Dict[str, object] = {}
        self._subs: Dict[str, object] = {}
        self._cbs: Dict[str, object] = {}

    # ------------------------------------------------------------------
    # 生命周期
    # ------------------------------------------------------------------
    def start(self) -> None:
        for method, (req_cls, resp_cls) in _METHOD_TYPES.items():
            self._register(method, req_cls, resp_cls)

    def stop(self) -> None:
        # 先在锁外摘掉回调：remove_receive_callback 会等在途回调，
        # 若持锁调用，回调里再拿同一把锁就会死锁。
        with self._lock:
            subs = list(self._subs.values())
            self._registered.clear()
            self._subs.clear()
            self._cbs.clear()
            self._pubs.clear()
        for sub in subs:
            try:
                sub.remove_receive_callback()
            except Exception:
                pass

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
        rep_t = smw.rep_topic(self._service_name, method)
        req_t = smw.req_topic(self._service_name, method)
        # C++ smw default wire=smw (non-raw): type name "smw/svc", encoding/descriptor empty.
        dt_rep = self._nb.DataTypeInformation("smw/svc", "", b"")
        dt_req = self._nb.DataTypeInformation("smw/svc", "", b"")
        pub = self._nb.Publisher(rep_t, dt_rep)
        sub = self._nb.Subscriber(req_t, dt_req)

        def _on_receive(*args, _method=method, _resp_cls=resp_cls):
            try:
                data = bytes(args[2].buffer) if len(args) >= 3 else bytes(args[-1])
            except Exception:
                return
            frame = smw.unpack_smw1(data)
            if frame is None:
                return
            _type_name, payload, _sender = frame
            msg = smw.unpack(payload)
            if msg is None:
                return
            kind, _code, call_id, client_id, body = msg
            if kind == smw.KIND_PING:
                self._publish(_method, smw.pack_smw1(smw.pack(
                    smw.KIND_PONG, smw.CODE_OK, call_id, client_id), sender_id=0))
                return
            if kind != smw.KIND_REQ:
                return
            with self._lock:
                self._calls[_method] = self._calls.get(_method, 0) + 1
                handler = self._handlers.get(_method)
            try:
                out = self._dispatch(_method, handler, body, _resp_cls)
                rep = smw.pack_smw1(smw.pack(smw.KIND_REP, smw.CODE_OK,
                                 call_id, client_id, out), sender_id=0)
            except Exception as exc:  # matches smw: exception -> HANDLER_ERROR
                rep = smw.pack_smw1(smw.pack(smw.KIND_REP, smw.CODE_FAIL,
                                 call_id, client_id, str(exc).encode()), sender_id=0)
            self._publish(_method, rep)

        cb = lambda *args, _m=method: _on_receive(*args)  # noqa: E731
        sub.set_receive_callback(cb)
        with self._lock:
            self._pubs[method] = pub
            self._subs[method] = sub
            self._cbs[method] = cb
            self._registered.add(method)

    def _dispatch(self, method: str, handler,
                  request_bytes: bytes, resp_cls) -> bytes:
        if handler is None:
            resp = resp_cls()
            resp.status.code = -1
            resp.status.error_name = Status_pb2.ERROR_CODE_NOT_INITIALIZED
            resp.status.message = f"stub: handler for {method} not set"
            return resp.SerializeToString()
        if callable(handler):
            out = handler(request_bytes)
            if isinstance(out, tuple):
                out = out[1] if len(out) > 1 else b""
            return bytes(out)
        return bytes(handler)

    def _publish(self, method: str, frame: bytes) -> None:
        with self._lock:
            pub = self._pubs.get(method)
        if pub is None:
            return
        try:
            with self._send_lock:
                pub.send(frame)
        except Exception:
            pass

    def set_response(self, method: str, response_proto) -> None:
        """注入响应 proto（每次调用返回其序列化字节）。"""
        with self._lock:
            self._handlers[method] = response_proto.SerializeToString()

    def set_handler(self, method: str,
                    handler: Callable[[bytes], bytes]) -> None:
        """注入原始 handler（request bytes → response bytes），故障注入用。"""
        with self._lock:
            self._handlers[method] = handler

    def clear(self, method: str) -> None:
        """清除注入（回到 NOT_INITIALIZED 兜底）。"""
        with self._lock:
            self._handlers.pop(method, None)

    @property
    def calls(self) -> Dict[str, int]:
        with self._lock:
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
