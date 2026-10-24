"""
datatools.subscriber.ack_client — R5 背压消费端 ack 客户端（协议另一半）。

``backend/backpressure.py::AckBackpressure`` 是**发布端**的闸；本模块是**消费端**
的回执方。协议两侧必须成对出现，否则 R5 履约是不完整的 —— 见
``backend/backpressure.py`` 模块文档里的「协议（消费端必读）」四条。

为什么必须有这个正式组件
------------------------
发布端在在途数达到 ``--max-inflight`` 后会**一直阻塞**，等 ack 才继续。消费端
若不回 ack：

1. 发布端撑到 ``ack_timeout``（默认 10 s）→ 打 ERROR 并 **fail-open 关闭背压**；
2. 回放退化成传输层 HWM 行为（丢帧），而启动参数里明明写着 ``--max-inflight N``。

也就是说"没接 ack"的失败形态是 **看起来配了、其实没生效**，比明显失败更难发现。
这个组件存在的全部意义，就是让上面第 2 步不可能发生。

在把它升格为正式组件之前，全仓唯一的实现是测试辅助类
``datatools/tests/test_backpressure.py`` 里的 ``Acker``。**协议是 data_tools 定的，
所以客户端也归 data_tools** —— slam_common 的 C3 消费端直接复用本类，
不要另抄一份（协议一改就会静默分叉）。

协议
----
1. connect 发布端 ack 通道；
2. 连接建立后**立刻**发一条 hello ack ``pack_ack(0)`` —— 这是消费端晚于发布端
   启动（PUB 慢加入）时能解锁的唯一机制；
3. 此后**每处理完一条数据帧**回一条 ``pack_ack(seq)``（8B 大端）；
4. ack 是计数令牌不是序号确认，``seq`` 发布端根本不校验，本地自增只为观测。

**每一条帧都回 ack**（2026-10-14 起没有 EOF 特例）—— 载荷级格式把 EOF 控制帧
整个拿掉了（它的载体是被去掉的 9 字节帧头）。少回一条会让发布端在途额度永久
少一格，积够 ``max_inflight`` 就死锁；订阅表里查不到的 topic 同样占额度，也要回。

用法::

    ack = AckClient(derive_ack_connect_addr(cfg.zmq_connect_addr))
    ack.start()          # connect + hello
    ...                  # 收到并处理完一条数据帧
    ack.ack()
    ...
    ack.stop()
"""

from __future__ import annotations

import threading
from typing import Optional

from datatools.lpp_log import get_logger
from datatools.backend import frame_format as ff

_logger = get_logger(__name__)

# 与 backend/zmq_backend.py::_ack_addr 的「数据端口 +1」推导保持一致：
# 默认数据端口 5555 → ack 端口 5556。
DEFAULT_ACK_PORT = 5556

# 发布端为接收 ack 设的 RCVHWM 下限（见 backpressure.py）。
# 消费端对应地给一个宽松的 SNDHWM：ack 只有 8 字节，且**绝不能因为本地缓冲满
# 而丢** —— 丢 ack 的后果是发布端在途计数降不回来，卡到超时才降级。
DEFAULT_SNDHWM = 10000

# 非 tcp 地址（如 ipc://）无从推导 ack 端口时的兜底。
FALLBACK_ACK_HOST = "127.0.0.1"


def derive_ack_connect_addr(data_connect_addr: str) -> str:
    """由发布端数据地址推出它的 ack connect 地址。

    发布端的 bind 规则见 ``backend/zmq_backend.py::_ack_addr``：
    **数据端口 +1**（``tcp://*:5555`` → ``tcp://*:5556``）。
    消费端拿的是 connect 形式（``tcp://localhost:5555``），同样 +1 后即可连。

    IPC 数据链路下发布端仍按 ``zmq_bind_addr``（tcp）推导 ack 地址，
    消费端的 ``zmq_connect_addr`` 却可能是 ipc 路径 —— 此时无从得知端口，
    退回 ``tcp://127.0.0.1:5556``（默认端口）。要覆盖就显式配 ``ack_addr``。
    """
    addr = (data_connect_addr or "").strip()
    if addr.startswith("tcp://"):
        try:
            host, port_s = addr.rsplit(":", 1)
            return f"{host}:{int(port_s) + 1}"
        except ValueError:
            pass
    return f"tcp://{FALLBACK_ACK_HOST}:{DEFAULT_ACK_PORT}"


class AckClient:
    """R5 背压消费端 ack 客户端（DEALER connect + hello + 逐条回执）。

    线程安全：``ack()`` 可从任意线程调用（eCAL 回调、ZMQ 接收线程等），
    内部有锁保护 socket 发送。``stop()`` 之后 ``ack()`` 自动降级为 no-op。

    典型缺陷防护（写实现时踩过的）：

    * **连接建立后必须先发 hello** —— 见模块文档第 1 步。
    * **发送必须非阻塞**（``zmq.NOBLOCK``）：ack 走在接收线程上，一旦阻塞，
      消费端就不再读数据帧，等于自己制造死锁。
    * **发送失败不能抛**（对端没开背压、未 bind、SNDHWM 满）：ack 本来就是
      可选通道，消费端不应因为它崩掉。失败计入 ``dropped`` 并降级为 DEBUG 日志。
    """

    def __init__(
        self,
        ack_addr: str = "",
        *,
        ctx=None,
        owner: str = "sub",
        enabled: bool = True,
        sndhwm: int = DEFAULT_SNDHWM,
    ):
        self._ack_addr = ack_addr or derive_ack_connect_addr("")
        self._owner = owner
        self._enabled = bool(enabled)
        self._sndhwm = int(sndhwm)
        # 传入 ctx 则与调用方共享（ZMQ 订阅端这么做，少一个 context）；
        # 否则自建自管（eCAL 订阅端没有现成的 zmq context）。
        self._ctx = ctx
        self._own_ctx = ctx is None
        self._sock = None
        self._started = False
        self._lock = threading.Lock()
        self._seq = 0
        self._sent = 0
        self._hello_sent = 0
        self._dropped = 0
        self._consecutive_fail = 0

    # ------------------------------------------------------------------
    # 生命周期
    # ------------------------------------------------------------------

    @property
    def ack_addr(self) -> str:
        return self._ack_addr

    @property
    def started(self) -> bool:
        return self._started

    @property
    def enabled(self) -> bool:
        return self._enabled

    def start(self) -> bool:
        """connect ack 通道并立刻发 hello ack。失败返回 False（不抛）。"""
        if not self._enabled:
            return False
        if self._started:
            return True

        try:
            import zmq
        except ImportError:
            _logger.error("[%s] ack 客户端启动失败：未安装 pyzmq；背压将不可用", self._owner)
            self._enabled = False
            return False

        try:
            if self._ctx is None:
                self._ctx = zmq.Context()
            sock = self._ctx.socket(zmq.DEALER)
            sock.setsockopt(zmq.SNDHWM, self._sndhwm)
            # 慢启动不关：hello 必须尽快发出去，否则解锁慢加入的时机会被
            # TCP/连接建立节奏拖长。
            sock.setsockopt(zmq.LINGER, 0)
            sock.connect(self._ack_addr)
        except Exception as e:  # noqa: BLE001 - 启动失败必须降级而不是崩
            _logger.error("[%s] ack 客户端 connect %s 失败：%s", self._owner, self._ack_addr, e)
            self._enabled = False
            return False

        with self._lock:
            self._sock = sock
            self._started = True

        ok = self._send(ff.pack_ack(0), is_hello=True)
        if ok:
            _logger.info(
                "[%s] ack 客户端已 connect %s 并发出 hello ack"
                "（此后每处理完一条帧回一条，含订阅表里查不到的 topic）",
                self._owner, self._ack_addr)
        else:
            # 连不上 / 发不出去都不致命：发布端会走 ack_timeout fail-open，
            # 但那正是我们要避免的形态，所以留 ERROR 让人看得见。
            _logger.error(
                "[%s] hello ack 发送失败（%s）；发布端将撑到 ack_timeout "
                "后降级关闭背压 —— 背压不会生效", self._owner, self._ack_addr)
        return ok

    def stop(self) -> None:
        with self._lock:
            sock = self._sock
            self._sock = None
            self._started = False
            ctx, own = self._ctx, self._own_ctx
            if own:
                self._ctx = None
        if sock is not None:
            try:
                sock.close(linger=0)
            except Exception:  # noqa: BLE001 - 关闭路径不抛出
                pass
        if own and ctx is not None:
            try:
                ctx.term()
            except Exception:  # noqa: BLE001
                pass

    # ------------------------------------------------------------------
    # 发送
    # ------------------------------------------------------------------

    def ack(self, seq: int = -1) -> bool:
        """回一条 ack。``seq`` 留 -1 则本地自增。返回是否成功入队。

        必须非阻塞：本方法跑在消费端的接收/回调线程上。
        """
        if not self._started:
            return False
        if seq < 0:
            self._seq += 1
            seq = self._seq
        return self._send(ff.pack_ack(seq))

    def hello(self) -> bool:
        """显式补发一条 hello ack（``start()`` 已自动发过一次）。"""
        return self._send(ff.pack_ack(0), is_hello=True)

    def _send(self, frame: bytes, is_hello: bool = False) -> bool:
        import zmq

        with self._lock:
            sock = self._sock
            if sock is None:
                return False
            try:
                sock.send(frame, zmq.NOBLOCK)
            except zmq.Again:
                # 对端未 bind（发布端没开背压）或 SNDHWM 满 —— 队列里已经积压
                # 足够多同类型 ack，丢一条不会改变发布端行为。
                self._dropped += 1
                self._consecutive_fail += 1
                if self._consecutive_fail in (1, 100, 1000) and not is_hello:
                    _logger.debug(
                        "[%s] ack 发送入队失败 ×%d（对端可能未 bind ack 通道 "
                        "%s）", self._owner, self._consecutive_fail, self._ack_addr)
                return False
            except Exception as e:  # noqa: BLE001 - socket 已关闭等情况
                self._dropped += 1
                _logger.debug("[%s] ack 发送异常：%s", self._owner, e)
                return False
            self._consecutive_fail = 0
            self._sent += 1
            if is_hello:
                self._hello_sent += 1
            return True

    # ------------------------------------------------------------------
    # 观测
    # ------------------------------------------------------------------

    def stats(self) -> dict:
        with self._lock:
            return {
                "enabled": self._enabled,
                "started": self._started,
                "ack_addr": self._ack_addr,
                "sent": self._sent,
                "hello_sent": self._hello_sent,
                "dropped": self._dropped,
                "seq": self._seq,
            }


def make_ack_client(
    config,
    *,
    data_connect_addr: Optional[str] = None,
    owner: str = "sub",
    ctx=None,
) -> Optional[AckClient]:
    """按 ``SubConfig`` 装配 ack 客户端（不 start）。

    ``config.ack_enabled`` 为 False 时返回 None，表示"这个订阅端不参与背压"
    （显式关掉，而不是失败）。

    Args:
        data_connect_addr: 数据通道的 connect 地址，用来推导 ack 端口。
            ``None`` = 用 ``config.zmq_connect_addr``（ZMQ 默认行为）；
            ``""``  = **显式不推导**，退回 ``tcp://127.0.0.1:5556``
            （eCAL 这种没有"数据端口 +1"可言的链路用这条）。
    """
    if not getattr(config, "ack_enabled", True):
        _logger.debug("[%s] 消费端 ack 已显式关闭（ack_enabled=False）", owner)
        return None
    explicit = (getattr(config, "ack_addr", "") or "").strip()
    if explicit:
        addr = explicit
    elif data_connect_addr is None:
        addr = derive_ack_connect_addr(getattr(config, "zmq_connect_addr", ""))
    else:
        addr = derive_ack_connect_addr(data_connect_addr)
    # ctx 传入则与调用方共享（订阅端已有 context，少开一个 IO 线程）；
    # 由调用方负责在自己的 context.term() 之前先 ack_client.stop()。
    return AckClient(addr, ctx=ctx, owner=owner, enabled=True)
