"""slam_common 服务的 Python 客户端（R7）。

2026-12-15 起服务面协议改为 smw 强类型 Service（pub/sub 主题
`__svc/<proto 服务全名>/<Method>/{req,rep}` + 20B 小端头），不再使用 eCAL
原生 service。本文件用 eCAL nanobind pub/sub 实现同一套线上协议，对外
12 个方法签名与 `CallResult` 语义保持不变。

每个方法对应 docs/R7_RPC_PLAN.md §1 服务清单里的一行。
所有方法**失败也回包**：返回 Response proto（status 填了失败原因），
不抛异常。`transport_ok=False` 表示连服务都没碰到（超时/不在线），
此时 Response 是默认构造 + Status{code=-1/-2}。

用法::

    from datatools.service import SlamServiceClient

    client = SlamServiceClient(service_name="slam")
    resp = client.get_pose()                    # 默认 500ms 超时
    if resp.status.code == 0:
        print(resp.pose.x, resp.pose.y)
"""
from __future__ import annotations

import threading
import time
from typing import Optional

import datatools.proto_gen  # noqa: F401  (注入 sys.path)
from datatools.service import _smw_wire as smw
from datatools.proto_gen.slam_common.common.v0 import Geometry_pb2, Status_pb2
from datatools.proto_gen.slam_common.slam.v0 import (
    AdminService_pb2,
    LocalizationService_pb2,
    NavigationService_pb2,
)

SERVICE_NAME = "slam"

DEFAULT_TIMEOUT_MS = 500
COSTMAP_TIMEOUT_MS = 5000
COSTMAP_DEFAULT_CHUNK = 1 << 20  # 1 MiB（服务端默认；硬上限 4 MiB）

# ⚠️ eCAL 6.1 实测（Windows/Linux 双端一致）：ServiceClient 构造后其自身注册
# 需要约一个 registration_refresh 周期（~1-2s）才能传播到 server，
# 期间发起的调用必然超时（server 收到请求但响应无法路由回 client）。
# 因此长生命周期 client 在首次调用前应等待 is_connected()==True；
# 短生命周期脚本用 wait_for_service() 阻塞到就绪。


class CallResult:
    """Response proto + 传输层标志的轻包装。

    属性转发到内部 response（resp.pose / resp.status / ... 直接用），
    另有 transport_ok: bool（True = 服务真实执行并成功解析）。
    """

    __slots__ = ("resp", "transport_ok")

    def __init__(self, resp, transport_ok: bool):
        self.resp = resp
        self.transport_ok = transport_ok

    def __getattr__(self, name):
        return getattr(self.resp, name)

    def __repr__(self):
        return (f"CallResult(transport_ok={self.transport_ok}, "
                f"status={self.resp.status.code})")


def _status(code: int, error_name: int, message: str):
    st = Status_pb2.Status()
    st.code = code
    st.error_name = error_name
    st.message = message
    return st


def _make_stub(resp_cls, error_name: int, message: str, code: int = -1):
    """统一构造"失败也回包"的 Response。"""
    resp = resp_cls()
    resp.status.CopyFrom(_status(code, error_name, message))
    return resp


class _SmwServiceResponse:
    """模拟 nanobind ServiceResponse 的最小对象（_call 只读这三个字段）。"""

    __slots__ = ("response", "call_state", "ret_state")

    def __init__(self, response: bytes, call_state: int, ret_state: int):
        self.response = response
        self.call_state = call_state   # 1 = EXECUTED（非 1 由 _call 当传输失败）
        self.ret_state = ret_state


class _SmwServiceTransport:
    """smw service 协议客户端：eCAL pub/sub + PING/PONG 暖机 + call_id 匹配。"""

    def __init__(self, service_name: str = "slam"):
        self._nb = smw.ensure_ecal("datatools_service")
        self._service_name = service_name or "slam"
        self._lock = threading.RLock()
        self._cv = threading.Condition(self._lock)
        self._send_lock = threading.Lock()
        self._client_id = smw.new_client_id()
        self._next_call = 1
        self._connected = False
        self._pong_methods = set()
        self._pubs = {}
        self._subs = {}
        self._cbs = {}
        self._pending = set()
        self._replies = {}

    def _ensure_endpoints(self, method: str) -> None:
        with self._lock:
            if method in self._pubs:
                return
            try:
                req_t = smw.req_topic(self._service_name, method)
                rep_t = smw.rep_topic(self._service_name, method)
            except KeyError as exc:
                raise ValueError(str(exc)) from None
            # C++ smw default wire=smw (non-raw): type name "smw/svc", encoding/descriptor empty.
            # (If C++ uses wire=raw&compat=datatools, encoding must be "proto" and topics need proto: prefix.)
            dt_req = self._nb.DataTypeInformation("smw/svc", "", b"")
            dt_rep = self._nb.DataTypeInformation("smw/svc", "", b"")
            pub = self._nb.Publisher(req_t, dt_req)
            sub = self._nb.Subscriber(rep_t, dt_rep)
            cb = lambda *args, _m=method: self._on_receive(_m, args)  # noqa: E731
            sub.set_receive_callback(cb)
            self._pubs[method] = pub
            self._subs[method] = sub
            self._cbs[method] = cb

    def _on_receive(self, method: str, args) -> None:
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
        kind, code, call_id, client_id, body = msg
        if client_id != self._client_id:
            return
        with self._cv:
            if kind == smw.KIND_PONG:
                self._connected = True
                self._pong_methods.add(method)
                self._cv.notify_all()
            elif kind == smw.KIND_REP:
                key = (method, call_id)
                if key in self._pending:
                    self._replies[key] = (code, body)
                    self._cv.notify_all()

    def _send(self, method: str, frame: bytes) -> bool:
        with self._lock:
            pub = self._pubs.get(method)
        if pub is None:
            return False
        try:
            with self._send_lock:
                return bool(pub.send(frame))
        except Exception:
            return False

    def is_connected(self) -> bool:
        with self._cv:
            return self._connected

    def _ensure_method_ready(self, method: str, deadline: float) -> bool:
        """PING/PONG 握手该方法的 req/rep 端点，保证 eCAL 发现已完成。"""
        try:
            self._ensure_endpoints(method)
        except Exception:
            return False
        while True:
            with self._cv:
                if method in self._pong_methods:
                    return True
                now = time.monotonic()
                if now >= deadline:
                    return False
                probe = self._next_call
                self._next_call += 1
            frame = smw.pack_smw1(smw.pack(smw.KIND_PING, smw.CODE_OK, probe, self._client_id), sender_id=self._client_id)
            self._send(method, frame)
            with self._cv:
                if method in self._pong_methods:
                    return True
                rem = deadline - time.monotonic()
                if rem <= 0:
                    return method in self._pong_methods
                self._cv.wait(min(0.2, rem))

    def wait_for_service(self, timeout_ms: int = 5000) -> bool:
        deadline = time.monotonic() + max(0, timeout_ms) / 1000.0
        if not self._service_name or self._service_name == "slam":
            methods = list(smw.METHOD_SERVICE)
            for method in methods:
                try:
                    self._ensure_endpoints(method)
                except Exception:
                    return False
        else:
            methods = ["GetStatus"]
            try:
                self._ensure_endpoints("GetStatus")
            except Exception:
                return False
        # 所有方法端点一起注册、一起发 PING：eCAL 发现按进程周期刷新，
        # 逐个串行握手会被拖成 N 个刷新周期。收到任意 PONG 后再给 1s 宽限
        # 等其余方法；对只实现了部分 service 的对端（如探针）也判在线。
        first_pong_at = None
        while True:
            with self._cv:
                missing = [m for m in methods if m not in self._pong_methods]
                if not missing:
                    return True
                now = time.monotonic()
                if now >= deadline:
                    return first_pong_at is not None
                if first_pong_at is None and len(missing) < len(methods):
                    first_pong_at = now
                if first_pong_at is not None and now - first_pong_at >= 1.0:
                    return True
                probes = []
                for m in missing:
                    probe = self._next_call
                    self._next_call += 1
                    probes.append((m, probe))
            for m, probe in probes:
                frame = smw.pack_smw1(smw.pack(smw.KIND_PING, smw.CODE_OK, probe,
                                 self._client_id), sender_id=self._client_id)
                self._send(m, frame)
            with self._cv:
                rem = deadline - time.monotonic()
                if rem <= 0:
                    return first_pong_at is not None
                self._cv.wait(min(0.15, rem))

    def call_with_response(self, method: str, request: bytes,
                           timeout_ms: int):
        deadline = time.monotonic() + max(0, timeout_ms) / 1000.0
        if not self._ensure_method_ready(method, deadline):
            return None
        with self._cv:
            if time.monotonic() >= deadline:
                return None
            cid = self._next_call
            self._next_call += 1
            pkey = (method, cid)
            self._pending.add(pkey)
        frame = smw.pack_smw1(smw.pack(smw.KIND_REQ, smw.CODE_OK, cid, self._client_id,
                         bytes(request)), sender_id=self._client_id)
        try:
            # eCAL SHM: send once then wait (matches smw C++ ServiceClient default retry_ms=0).
            # Do not spam same call_id (large GetCostmap would clog).
            self._send(method, frame)
            while True:
                with self._cv:
                    reply = self._replies.pop((method, cid), None)
                    if reply is not None:
                        code, body = reply
                        if code == smw.CODE_OK:
                            return [_SmwServiceResponse(body, 1, 0)]
                        return [_SmwServiceResponse(body, 2, code)]
                    rem = deadline - time.monotonic()
                    if rem <= 0:
                        return None
                    self._cv.wait(rem)
        finally:
            with self._cv:
                self._pending.discard(pkey)
                self._replies.pop((method, cid), None)

    def close(self) -> None:
        with self._lock:
            subs = list(self._subs.values())
            self._subs.clear()
            self._cbs.clear()
            self._pubs.clear()
        for sub in subs:
            try:
                sub.remove_receive_callback()
            except Exception:
                pass


class SlamServiceClient:
    """slam 服务的同步客户端。线程安全级别：每方法独立调用，实例可复用。"""

    def __init__(self, service_name: str = SERVICE_NAME):
        import ecal.nanobind_core as nb

        self._nb = nb
        self._service_name = service_name
        self._client = _SmwServiceTransport(service_name)
        # CallState 枚举（nanobind），_call 用它判断响应是否真实执行。
        self._call_state_executed = getattr(nb, "CallState", None)

    # ------------------------------------------------------------------
    # 服务就绪等待（eCAL 6.1 client 注册暖机，见模块头注释）
    # ------------------------------------------------------------------
    def wait_for_service(self, timeout_ms: int = 5000) -> bool:
        """阻塞到 client 与至少一个 server 实例建立连接（或超时）。

        eCAL 6.1 的 client 构造后注册需要 ~1-2s 才传播到 server，
        期间调用必然超时；首次调用前等 is_connected() 可消除该暖机失败。

        Returns:
            True = 已连接；False = 超时仍未连接（server 不在线）。
        """
        if hasattr(self._client, "wait_for_service"):
            return bool(self._client.wait_for_service(timeout_ms))
        deadline = time.monotonic() + timeout_ms / 1000.0
        while time.monotonic() < deadline:
            try:
                if self._client.is_connected():
                    return True
            except AttributeError:
                # 旧绑定无 is_connected：退化为固定暖机等待
                time.sleep(0.2)
                return True
            time.sleep(0.05)
        return False

    def is_connected(self) -> bool:
        """client 是否已与至少一个 server 实例建立连接。"""
        try:
            return bool(self._client.is_connected())
        except AttributeError:
            return False

    # ------------------------------------------------------------------
    # 内部：统一调用 + 失败也回包
    # ------------------------------------------------------------------
    def _call(self, method: str, request_bytes: bytes,
              resp_cls, timeout_ms: int, stub_error: int):
        """调用远端 method 并解析响应。

        Returns:
            (response, transport_ok)：transport_ok=False 时 response 是
            预填失败 Status 的桩对象（code -1 服务不可用 / -2 超时）。
        """
        try:
            responses = self._client.call_with_response(
                method, request_bytes, timeout_ms)
        except Exception as exc:  # 绑定层异常也算服务不可用
            return (_make_stub(resp_cls, stub_error,
                               f"transport exception: {exc}"), False)
        if not responses:  # None 或空列表 = 超时/无 server
            return (_make_stub(resp_cls, stub_error,
                               f"no response within {timeout_ms} ms"),
                    False)
        # 取第一个响应（单一 server 场景；多 server 时其余丢弃——
        # SLAM 进程是单实例语义，多实例同时响应属于部署错误）
        r = responses[0]
        # call_state: nanobind 返回枚举或 int；executed 之外都算传输层失败
        state = getattr(r, "call_state", None)
        executed = True
        if self._call_state_executed is not None:
            executed = (state == self._call_state_executed.EXECUTED
                        or state == 1)  # 1 = executed 的底层值
        if not executed:
            resp = _make_stub(resp_cls, stub_error,
                              f"call_state={state}, ret={getattr(r, 'ret_state', '?')}")
            return (resp, False)
        resp = resp_cls()
        try:
            resp.ParseFromString(r.response)
        except Exception as exc:
            return (_make_stub(resp_cls, stub_error,
                               f"response parse failed: {exc}"), False)
        return (resp, True)

    # ------------------------------------------------------------------
    # #1 SetInitialPose
    # ------------------------------------------------------------------
    def set_initial_pose(self, pose, covariance=None,
                         timeout_ms: int = DEFAULT_TIMEOUT_MS):
        req = LocalizationService_pb2.SetInitialPoseRequest()
        req.pose.CopyFrom(pose)
        if covariance:
            req.covariance.extend(covariance)
        resp, ok = self._call(
            "SetInitialPose", req.SerializeToString(),
            LocalizationService_pb2.SetInitialPoseResponse,
            timeout_ms, Status_pb2.ERROR_CODE_NOT_INITIALIZED)
        return CallResult(resp, ok)

    # ------------------------------------------------------------------
    # #2 Relocalize
    # ------------------------------------------------------------------
    def relocalize(self, scan: Optional[bytes] = None,
                   max_hypotheses: int = 0,
                   timeout_ms: int = DEFAULT_TIMEOUT_MS):
        req = LocalizationService_pb2.RelocalizeRequest()
        if scan:
            req.scan = scan
        req.max_hypotheses = max_hypotheses
        resp, ok = self._call(
            "Relocalize", req.SerializeToString(),
            LocalizationService_pb2.RelocalizeResponse,
            timeout_ms, Status_pb2.ERROR_CODE_RELOC_FAILED)
        return CallResult(resp, ok)

    # ------------------------------------------------------------------
    # #3 GetPose
    # ------------------------------------------------------------------
    def get_pose(self, timeout_ms: int = DEFAULT_TIMEOUT_MS):
        req = LocalizationService_pb2.GetPoseRequest()
        resp, ok = self._call(
            "GetPose", req.SerializeToString(),
            LocalizationService_pb2.GetPoseResponse,
            timeout_ms, Status_pb2.ERROR_CODE_NOT_INITIALIZED)
        return CallResult(resp, ok)

    # ------------------------------------------------------------------
    # #4 SetNavGoal
    # ------------------------------------------------------------------
    def set_nav_goal(self, goal, timeout_ms: int = DEFAULT_TIMEOUT_MS):
        req = NavigationService_pb2.SetNavGoalRequest()
        req.goal.CopyFrom(goal)
        resp, ok = self._call(
            "SetNavGoal", req.SerializeToString(),
            NavigationService_pb2.SetNavGoalResponse,
            timeout_ms, Status_pb2.ERROR_CODE_NAV_NOT_STARTED)
        return CallResult(resp, ok)

    # ------------------------------------------------------------------
    # #5 SetWaypoints
    # ------------------------------------------------------------------
    def set_waypoints(self, waypoints, timeout_ms: int = DEFAULT_TIMEOUT_MS):
        req = NavigationService_pb2.SetWaypointsRequest()
        for w in waypoints:
            req.waypoints.append(w)
        resp, ok = self._call(
            "SetWaypoints", req.SerializeToString(),
            NavigationService_pb2.SetWaypointsResponse,
            timeout_ms, Status_pb2.ERROR_CODE_NAV_NOT_STARTED)
        return CallResult(resp, ok)

    # ------------------------------------------------------------------
    # #6 CancelNav
    # ------------------------------------------------------------------
    def cancel_nav(self, timeout_ms: int = DEFAULT_TIMEOUT_MS):
        req = NavigationService_pb2.CancelNavRequest()
        resp, ok = self._call(
            "CancelNav", req.SerializeToString(),
            NavigationService_pb2.CancelNavResponse,
            timeout_ms, Status_pb2.ERROR_CODE_NAV_NOT_STARTED)
        return CallResult(resp, ok)

    # ------------------------------------------------------------------
    # #7 GetCostmap（分片拉全，严格序号校验）
    # ------------------------------------------------------------------
    def get_costmap(self, max_chunk_bytes: int = COSTMAP_DEFAULT_CHUNK,
                    timeout_ms: int = COSTMAP_TIMEOUT_MS):
        """拉取完整栅格（内部分片循环 + 严格序号校验，R7 验收第三条）。

        校验规则（docs/R7_RPC_PLAN.md §4）：
          1. 首块 chunk_seq == 0；
          2. 逐块 chunk_seq == 已收片数（0,1,2,...），乱序即失败；
          3. 全部块 grid_stamp_ns 一致（中途栅格更新 → 失败）；
          4. 收满 chunk_count 片且 len(data) == total_bytes 才成功。

        Returns:
            (data: bytes, resp: GetCostmapResponse)。
            成功时 data 拼好、resp.status.code == 0；
            失败时 data 为 b""、resp.status.error_name = CHUNK_OUT_OF_RANGE
            （或透传服务端业务错误）。
        """
        data = bytearray()
        offset = 0
        next_seq = 0          # 下一片的应有序号 = 已收片数
        grid_stamp = 0
        chunk_count = None
        total_bytes = None
        resp_cls = NavigationService_pb2.GetCostmapResponse
        fail = _make_stub(resp_cls, Status_pb2.ERROR_CODE_CHUNK_OUT_OF_RANGE,
                          "get_costmap failed")
        while True:
            req = NavigationService_pb2.GetCostmapRequest()
            req.offset = offset
            req.max_chunk_bytes = max_chunk_bytes
            resp, ok = self._call("GetCostmap", req.SerializeToString(),
                                  resp_cls, timeout_ms,
                                  Status_pb2.ERROR_CODE_CHUNK_OUT_OF_RANGE)
            if not ok:
                return b"", CallResult(resp, False)
            if resp.status.code != 0:
                return b"", CallResult(resp, True)  # 服务端业务错误原样透传
            if chunk_count is None:
                # 首片：序号必须 0，并记下 total/stamp/count
                if resp.chunk_seq != 0:
                    fail.status.CopyFrom(_status(
                        -1, Status_pb2.ERROR_CODE_CHUNK_OUT_OF_RANGE,
                        f"first chunk_seq={resp.chunk_seq}, expect 0"))
                    return b"", CallResult(fail, True)
                chunk_count = resp.chunk_count
                total_bytes = resp.total_bytes
                grid_stamp = resp.grid_stamp_ns
            else:
                # 后续片：序号必须等于已收片数（服务端权威，客户端不自行反推——
                # 服务端实际分片粒度可能与请求的 max_chunk_bytes 不同）+ 栅格版本一致
                if resp.chunk_seq != next_seq:
                    fail.status.CopyFrom(_status(
                        -1, Status_pb2.ERROR_CODE_CHUNK_OUT_OF_RANGE,
                        f"chunk_seq={resp.chunk_seq} out of order "
                        f"(expect {next_seq}))"))
                    return b"", CallResult(fail, True)
                if resp.grid_stamp_ns != grid_stamp:
                    fail.status.CopyFrom(_status(
                        -1, Status_pb2.ERROR_CODE_CHUNK_OUT_OF_RANGE,
                        "grid changed mid-transfer"))
                    return b"", CallResult(fail, True)
            data.extend(resp.data)
            offset += len(resp.data)
            next_seq += 1
            # 终止：收满声明片数或字节到位；空片且未到位 = 服务端 bug
            if chunk_count is not None and chunk_count > 0 \
                    and resp.chunk_seq + 1 >= chunk_count:
                break
            if total_bytes and offset >= total_bytes:
                break
            if len(resp.data) == 0:
                fail.status.CopyFrom(_status(
                    -1, Status_pb2.ERROR_CODE_CHUNK_OUT_OF_RANGE,
                    "empty chunk before total reached"))
                return b"", CallResult(fail, True)
        if total_bytes and len(data) != total_bytes:
            fail.status.CopyFrom(_status(
                -1, Status_pb2.ERROR_CODE_CHUNK_OUT_OF_RANGE,
                f"assembled {len(data)} != total {total_bytes}"))
            return b"", CallResult(fail, True)
        return bytes(data), CallResult(resp, True)

    # ------------------------------------------------------------------
    # #8 SetParam
    # ------------------------------------------------------------------
    def set_param(self, key: str, value, timeout_ms: int = DEFAULT_TIMEOUT_MS):
        """value: int / float / bool / str（或已构造的 ParamValue）。"""
        req = AdminService_pb2.SetParamRequest()
        req.key = key
        if isinstance(value, Status_pb2.ParamValue):
            req.value.CopyFrom(value)
        elif isinstance(value, bool):
            req.value.bool_value = value
        elif isinstance(value, int):
            req.value.int_value = value
        elif isinstance(value, float):
            req.value.double_value = value
        elif isinstance(value, str):
            req.value.string_value = value
        else:
            raise TypeError(f"unsupported param type: {type(value)}")
        resp, ok = self._call(
            "SetParam", req.SerializeToString(),
            AdminService_pb2.SetParamResponse,
            timeout_ms, Status_pb2.ERROR_CODE_INTERNAL_ERROR)
        return CallResult(resp, ok)

    # ------------------------------------------------------------------
    # #9 GetParam
    # ------------------------------------------------------------------
    def get_param(self, key: str, timeout_ms: int = DEFAULT_TIMEOUT_MS):
        req = AdminService_pb2.GetParamRequest()
        req.key = key
        resp, ok = self._call(
            "GetParam", req.SerializeToString(),
            AdminService_pb2.GetParamResponse,
            timeout_ms, Status_pb2.ERROR_CODE_PARAM_NOT_FOUND)
        return CallResult(resp, ok)

    # ------------------------------------------------------------------
    # #10 SaveMap
    # ------------------------------------------------------------------
    def save_map(self, path: str = "", timeout_ms: int = COSTMAP_TIMEOUT_MS):
        req = AdminService_pb2.SaveMapRequest()
        req.path = path
        resp, ok = self._call(
            "SaveMap", req.SerializeToString(),
            AdminService_pb2.SaveMapResponse,
            timeout_ms, Status_pb2.ERROR_CODE_SAVE_FAILED)
        return CallResult(resp, ok)

    # ------------------------------------------------------------------
    # #11 Optimize
    # ------------------------------------------------------------------
    def optimize(self, timeout_ms: int = COSTMAP_TIMEOUT_MS):
        req = AdminService_pb2.OptimizeRequest()
        resp, ok = self._call(
            "Optimize", req.SerializeToString(),
            AdminService_pb2.OptimizeResponse,
            timeout_ms, Status_pb2.ERROR_CODE_INTERNAL_ERROR)
        return CallResult(resp, ok)

    # ------------------------------------------------------------------
    # #12 GetStatus
    # ------------------------------------------------------------------
    def get_status(self, timeout_ms: int = DEFAULT_TIMEOUT_MS):
        req = AdminService_pb2.GetStatusRequest()
        resp, ok = self._call(
            "GetStatus", req.SerializeToString(),
            AdminService_pb2.GetStatusResponse,
            timeout_ms, Status_pb2.ERROR_CODE_NOT_INITIALIZED)
        return CallResult(resp, ok)



