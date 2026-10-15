"""
datatools.backend.backpressure — R5 背压：跨后端统一的 ack 计数闸。

设计动机
--------
R5 的语义契约（与 slam_common 的接口约定 v0）是::

    **阻塞发布端，不是丢弃** —— 丢 IMU 会让去畸变崩

ZMQ / eCAL 两个后端必须给出**同一套语义**，否则 slam_common 侧要写两套消费
逻辑。因此把 ack 通道的收发与在途计数抽成这一个闸，两个后端各自只负责在
publish() 前调一次 acquire()。

为什么用「复用 ZMQ ack 通道」而不是 eCAL 原生 QOS
------------------------------------------------
eCAL 提供两种相关机制，但都不等于背压：

- ``CPublisher::SetQOS(QOS::HistoryKind::keep_last, depth)`` 控制的是
  **共享内存层保留多少条历史**，满载时丢弃最旧 —— 这正是 R5 要避免的行为。
- ``QOS::Reliability::reliable`` 的语义是 **重传保序**（eCAL 5 的 SHM 传输下
  靠 registration layer 做可靠传输），它保证的是"不丢"，不是"发布端慢下来"；
  订阅端跟不上时发布端仍会继续 Send，只是对端可能阻塞在读端或丢最旧。

也就是说：**eCAL 原生 QOS 无法表达"在途超限就阻塞发布端"**。要拿到与 ZMQ
一致的语义，只能外挂一条独立的 ack 回传通道。这里复用 ZMQ DEALER/DEALER
（与 ZMQ 后端完全相同的帧格式 ``[8B BE seq]``），代价是 eCAL 链路额外依赖
zmq，收益是消费端只写一次 ack 逻辑、两个后端语义逐字一致。

协议（消费端必读）
------------------
1. 发布端以 ``--max-inflight N``（eCAL: ``--ecal-max-inflight N``）启动时，额外
   bind 一个 DEALER ack 通道（ZMQ 默认数据端口 +1；eCAL 默认 ``tcp://*:5556``）。
2. 消费端 connect 该地址，**连接建立后立刻回一条 hello ack**（``pack_ack(0)``），
   此后每处理完一条消息再回一条。hello ack 是慢加入（消费端晚于发布端启动）
   场景能自动解锁的关键 —— 见下面"为什么必须先发 hello"。
3. ack 是**计数令牌**，不是序号确认：发布端按条数递减在途计数，不校验 seq 值
   （历史动因：R3 时代数据帧头 ``[8B ts][1B ver]`` 占满前缀没地方塞 seq；2026-10-14
   载荷级格式去掉帧头后，ack 仍走独立通道，计数令牌语义不变）。

为什么必须先发 hello ack
------------------------
发布端在途数达到 N 后会**一直阻塞**，不再发送数据帧。若消费端此时才连上，
它收不到任何数据帧 → 无从回 ack → 发布端永远阻塞 = 死锁。hello ack 让消费端
在连上 ack 通道的瞬间就把"我在"告知发布端，触发首 ack 归零，发布端随即恢复。

超时兜底（防止无人应答时永久挂死）
----------------------------------
若发布端连续阻塞超过 ``ack_timeout`` 秒且一条 ack 都没收到，判定"没有协作型
消费端"，打印 ERROR 并**把背压降级为关闭**（fail-open，继续发布，退化为传输
层 HWM 行为）。这是刻意的取舍：宁可丢帧也不要让回放进程永久挂死，但必须留
下 ERROR 日志让人看得见。

用法::

    bp = AckBackpressure(max_inflight=100, ack_bind_addr="tcp://*:5556",
                         ack_timeout=10.0, owner="zmq")
    bp.start(zmq.Context())
    ...
    bp.acquire()      # 可能阻塞
    publish(...)
    ...
    bp.stop()
"""

from __future__ import annotations

import threading
import time
from typing import Optional

from datatools.lpp_log import get_logger
from datatools.backend import frame_format as ff

_logger = get_logger(__name__)

# 未显式配置 ack 地址时的兜底（eCAL 后端没有"数据端口 +1"可推导，
# 因此给一个固定默认值；两个后端同时启用时必须显式配成不同地址）。
DEFAULT_ACK_ADDR = "tcp://*:5556"

# 阻塞轮询间隔（秒）。太小浪费 CPU，太大拖慢解锁响应。
POLL_INTERVAL = 0.002

# 阻塞多久后开始提示（秒），只打一次，避免刷屏。
WARN_AFTER = 1.0


class AckBackpressure:
    """R5 背压闸：在途未确认计数 + DEALER ack 通道。

    线程安全：``acquire()`` 可被多个发布线程调用；``stop()`` 后 acquire 立即
    降级为 no-op（正在阻塞的调用会退出）。
    """

    def __init__(
        self,
        max_inflight: int = 0,
        ack_bind_addr: str = "",
        ack_timeout: float = 10.0,
        owner: str = "zmq",
    ):
        self._max_inflight = int(max_inflight or 0)
        self._ack_bind_addr = ack_bind_addr or ""
        self._ack_timeout = float(ack_timeout) if ack_timeout else 10.0
        self._owner = owner

        self._sock = None          # zmq DEALER
        self._enabled = False
        self._inflight = 0
        self._publish_seq = 0
        self._ack_seen = False
        self._ack_count = 0
        self._blocked_since: Optional[float] = None
        self._warned = False
        self._lock = threading.Lock()
        # 统计/测试用：是否曾因超时而降级
        self.degraded = False

    # ------------------------------------------------------------------
    # 生命周期
    # ------------------------------------------------------------------

    @property
    def enabled(self) -> bool:
        return self._enabled

    @property
    def inflight(self) -> int:
        with self._lock:
            return self._inflight

    @property
    def max_inflight(self) -> int:
        return self._max_inflight if self._enabled else 0

    @property
    def configured_max_inflight(self) -> int:
        """配置里写死的上限值（start 之前也有值）。"""
        return self._max_inflight

    @property
    def ack_bind_addr(self) -> str:
        return self._ack_bind_addr

    def disable(self, reason: str = "") -> None:
        """显式关闭背压（如无法推导 ack 地址时）。"""
        with self._lock:
            was = self._enabled
            self._enabled = False
            self._inflight = 0
        if was:
            _logger.warning("[%s] 背压已关闭%s", self._owner,
                            f"：{reason}" if reason else "")

    def start(self, ctx) -> bool:
        """bind ack 通道。成功返回 True；未启用/无法启用返回 False。

        Args:
            ctx: zmq.Context（由调用方持有，生命周期不归本对象管）
        """
        if self._max_inflight <= 0:
            return False

        import zmq  # 局部导入：eCAL 后端在未装 zmq 时也能 import 本模块

        addr = self._ack_bind_addr or DEFAULT_ACK_ADDR
        try:
            sock = ctx.socket(zmq.DEALER)
            # RCVHWM 绝不能设成 max_inflight：ack 只有 8 字节，消费端会成突发回，
            # HWM 一满 ZMQ 就**静默丢弃 ack** → 在途计数永远降不回来 → 发布端
            # 卡死到 ack_timeout 才降级（实测就这么挂过）。ack 通道要的是不丢，
            # 不是限流，所以给一个宽松的高水位。
            sock.setsockopt(zmq.RCVHWM, max(self._max_inflight * 8, 1000))
            sock.bind(addr)
        except Exception as e:  # noqa: BLE001 - 绑定失败必须降级而不是崩
            _logger.error("[%s] 背压 ack 通道 bind %s 失败：%s；背压关闭",
                          self._owner, addr, e)
            self._enabled = False
            return False

        self._sock = sock
        self._ack_bind_addr = addr
        self._enabled = True
        _logger.info(
            "[%s] ack 通道已 bind %s（max_inflight=%d, ack_timeout=%.1fs）；"
            "消费端必须 connect 该地址并先发 hello ack，再逐条回 ack",
            self._owner, addr, self._max_inflight, self._ack_timeout)
        return True

    def stop(self) -> None:
        with self._lock:
            self._enabled = False
            self._inflight = 0
            self._blocked_since = None
            sock = self._sock
            self._sock = None
        if sock is not None:
            try:
                sock.close(linger=0)
            except Exception:  # noqa: BLE001 - 关闭路径不抛出
                pass

    # ------------------------------------------------------------------
    # 发布路径
    # ------------------------------------------------------------------

    def acquire(self) -> None:
        """获取一个发布许可；在途数达上限时阻塞（R5 语义：阻塞而非丢弃）。

        三种退出路径：
          1. 在途数 < 上限 → 计数 +1，立即返回
          2. 收到 ack 后在途数下降 → 同上
          3. 连续阻塞超过 ack_timeout 且无任何 ack → 降级关闭背压后返回
        """
        if not self._enabled:
            return

        while True:
            self._drain()
            with self._lock:
                if not self._enabled:
                    return
                if self._inflight < self._max_inflight:
                    self._inflight += 1
                    self._blocked_since = None
                    self._warned = False
                    return
                now = time.monotonic()
                if self._blocked_since is None:
                    self._blocked_since = now
                blocked_for = now - self._blocked_since

            if blocked_for >= self._ack_timeout:
                self._fail_open(blocked_for)
                return
            if not self._warned and blocked_for >= WARN_AFTER:
                self._warned = True
                _logger.warning(
                    "[%s] 背压阻塞中：在途 %d/%d 且已 %.1fs 无 ack；"
                    "超过 %.1fs 将自动降级关闭背压",
                    self._owner, self._inflight, self._max_inflight,
                    blocked_for, self._ack_timeout)
            time.sleep(POLL_INTERVAL)

    def _fail_open(self, blocked_for: float) -> None:
        """超时降级：关闭背压，继续发布（宁可丢帧也不要永久挂死）。"""
        with self._lock:
            if not self._enabled:
                return
            self._enabled = False
            self._inflight = 0
            self._blocked_since = None
            self.degraded = True
            inflight_peak = self._max_inflight
        _logger.error(
            "[%s] 背压超时降级：阻塞 %.1fs 内未收到任何 ack（上限 %d），"
            "判定为无协作型消费端，背压已关闭，退化为传输层 HWM 行为（可能丢帧）。"
            "消费端必须 connect %s 并先发 hello ack（8B BE seq）再逐条回 ack。",
            self._owner, blocked_for, inflight_peak, self._ack_bind_addr)

    def _drain(self) -> None:
        """收取全部 pending ack 并递减在途计数。"""
        sock = self._sock
        if sock is None:
            return
        import zmq

        while True:
            try:
                frame = sock.recv(zmq.NOBLOCK)
            except zmq.Again:
                return
            except Exception as e:  # noqa: BLE001 - socket 已关闭等情况
                _logger.debug("[%s] ack 收取异常：%s", self._owner, e)
                return

            seq = ff.parse_ack(frame)
            if seq is None:
                continue
            with self._lock:
                self._ack_count += 1
                if not self._ack_seen:
                    # 首个 ack（hello 或数据 ack 均可）：把慢加入期发出、对端
                    # 根本没收到因而永远不会被确认的消息一笔勾销，避免永久阻塞。
                    self._ack_seen = True
                    self._inflight = 0
                    _logger.info("[%s] 收到首个 ack（seq=%d），在途计数归零",
                                 self._owner, seq)
                else:
                    self._inflight = max(0, self._inflight - 1)
                # 有 ack 就是进展，重置阻塞计时
                self._blocked_since = None
                self._warned = False

    # ------------------------------------------------------------------
    # 观测
    # ------------------------------------------------------------------

    def stats(self) -> dict:
        with self._lock:
            return {
                "enabled": self._enabled,
                "max_inflight": self._max_inflight,
                "inflight": self._inflight,
                "acks_received": self._ack_count,
                "ack_bind_addr": self._ack_bind_addr,
                "degraded": self.degraded,
            }
