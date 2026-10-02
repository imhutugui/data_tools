"""
datatools.backend.zmq_backend — ZMQ PUB/SUB 发布端。

默认跨平台后端。支持 TCP 和 IPC (共享内存) 传输。

线上格式 (多帧消息，R3 统一后)：
  Frame 0: topic_name (UTF-8, 如 "/sensor_msgs/Imu")
  Frame 1: [8B BE timestamp_ns] + [1B schema_ver] + [protobuf payload]
           （schema_ver=0x01 数据帧 / 0x00 EOF 控制帧，见 backend/frame_format.py）

背压（R5，可选）：config.zmq_max_inflight > 0 时额外 bind DEALER ack 通道
（地址 = 数据端口 + 1，或 config.zmq_ack_bind_addr），协作型消费端 connect 后
**先发一条 hello ack**，此后每处理完一条消息再回发 [8B BE seq]；在途未确认数
超限时阻塞发布。

消费端契约（改动点，2026-09-29）：
  * 必须先发 hello ack。发布端在途数满后会停止发送数据帧，晚连上的消费端若
    不发 hello，就永远没东西可 ack → 死锁。
  * 连续 ack_timeout 秒收不到任何 ack 时，发布端会打印 ERROR 并降级关闭背压
    （fail-open，退化为传输层 HWM 丢帧），不会永久挂死。

实现在 backend/backpressure.py（eCAL 后端复用同一套，语义逐字一致）。
"""

from __future__ import annotations

from datatools.lpp_log import get_logger
from typing import Dict, Optional

import zmq

from datatools.backend.backpressure import AckBackpressure
from datatools.backend.base import Backend, BackendConfig, ChannelId
from datatools.backend import frame_format as ff

_logger = get_logger(__name__)


class ZmqBackend(Backend):
    """
    ZMQ PUB 发布端。

    用法::

        cfg = BackendConfig(name="zmq", zmq_bind_addr="tcp://*:5555")
        backend = ZmqBackend(cfg)
        backend.start()
        ch = backend.advertise("/imu")
        backend.publish(ch, proto_bytes, timestamp_ns)
        backend.stop()
    """

    def __init__(self, config: BackendConfig):
        self._config = config
        self._ctx: Optional[zmq.Context] = None
        self._pub: Optional[zmq.Socket] = None
        self._channels: Dict[ChannelId, str] = {}
        self._counter: int = 0
        self._started = False
        self._bind_addr: str = ""

        # R5 背压（与 eCAL 共用同一套 ack 闸，见 backend/backpressure.py）
        self._bp = AckBackpressure(
            max_inflight=getattr(config, "zmq_max_inflight", 0),
            ack_bind_addr=getattr(config, "zmq_ack_bind_addr", "") or "",
            ack_timeout=getattr(config, "zmq_ack_timeout", 10.0),
            owner="zmq",
        )

    @property
    def name(self) -> str:
        return "zmq"

    @property
    def backpressure(self) -> AckBackpressure:
        """R5 背压闸（测试/监控用）。"""
        return self._bp

    @property
    def bind_address(self) -> str:
        """D-2: start() 实际 bind 的地址（tcp://*:P 或 ipc:// 路径）；未启动为空。"""
        return self._bind_addr if self._started else ""

    def _ack_addr(self) -> str:
        explicit = getattr(self._config, "zmq_ack_bind_addr", "") or ""
        if explicit:
            return explicit
        # 默认：数据端口 + 1（tcp://*:5555 → tcp://*:5556）
        addr = self._config.zmq_bind_addr
        if addr.startswith("tcp://*:"):
            try:
                return f"tcp://*:{int(addr.rsplit(':', 1)[1]) + 1}"
            except ValueError:
                pass
        return ""

    def start(self) -> None:
        if self._started:
            return
        self._ctx = zmq.Context()
        self._pub = self._ctx.socket(zmq.PUB)
        self._pub.set_hwm(self._config.zmq_hwm)

        # 选择传输方式
        if self._config.zmq_ipc:
            bind_addr = "ipc:///tmp/datatools_pub.ipc"
            _logger.info("[zmq] backend bound to %s (IPC)", bind_addr)
        else:
            bind_addr = self._config.zmq_bind_addr
            _logger.info("[zmq] backend bound to %s (TCP)", bind_addr)

        self._pub.bind(bind_addr)
        self._bind_addr = bind_addr   # D-2: 就绪行报的是实际绑定地址
        self._started = True

        # R5: 背压 ack 通道（DEALER bind，消费端 connect 后先发 hello ack）
        if self._bp.configured_max_inflight > 0:
            ack_addr = self._ack_addr()
            if not ack_addr:
                self._bp.disable(
                    f"max_inflight={self._bp.configured_max_inflight} 但无法从 "
                    f"{self._config.zmq_bind_addr} 推导 ack 地址")
            else:
                self._bp._ack_bind_addr = ack_addr
                self._bp.start(self._ctx)

    def stop(self) -> None:
        if self._pub is not None:
            # linger=0：关闭时不等待未发出/未送达的帧。
            # 默认 linger=-1 会在队列非空时**无限阻塞** —— 回放工具停机时不该被
            # 一个已经不读的消费端卡死（这次就踩到过一次长时间挂起）。
            self._pub.close(linger=0)
            self._pub = None
        self._bp.stop()
        if self._ctx is not None:
            self._ctx.term()
            self._ctx = None
        self._started = False
        _logger.info("[zmq] backend stopped")

    def advertise(self, topic: str, schema_desc: str = "") -> ChannelId:
        self._counter += 1
        self._channels[self._counter] = topic
        _logger.debug("[zmq] Advertised topic %s → channel %d", topic, self._counter)
        return ChannelId(self._counter)

    def publish(self, channel_id: ChannelId, payload: bytes, timestamp_ns: int) -> None:
        if not self._started or self._pub is None:
            raise RuntimeError("ZMQ backend not started")

        topic = self._channels.get(channel_id, "")
        if not topic:
            _logger.warning("[zmq] Publish to unknown channel %d", channel_id)
            return

        # R5: 背压——在途未确认数超限时阻塞（阻塞而非丢弃：丢 IMU 会破坏去畸变）
        # 与 eCAL 后端共用 AckBackpressure，语义完全一致。
        self._bp.acquire()

        # 多帧: [topic, 8B_ts + 1B_ver + payload]（R3 统一帧格式）
        frame1 = ff.pack_frame(payload, timestamp_ns)
        self._pub.send_multipart([topic.encode("utf-8"), frame1])
        # EOF 控制帧走 publish_eof()

    def publish_eof(self, timestamp_ns: int) -> None:
        """R4: 数据源读完后发布流结束控制帧到约定 topic（默认 __eof）。

        ⚠️ 消费端必须同时实现超时兜底——发布端可能异常退出而永远不发 EOF。
        """
        if not self._started or self._pub is None:
            return
        frame = ff.pack_eof_frame(timestamp_ns)
        self._pub.send_multipart([ff.EOF_TOPIC.encode("utf-8"), frame])
        _logger.info("[zmq] EOF frame published to %s (ts=%d)", ff.EOF_TOPIC, timestamp_ns)

    def is_healthy(self) -> bool:
        return self._started and self._pub is not None

    # ------------------------------------------------------------------
    # 测试辅助：创建 SUB socket 连接本 backend
    # ------------------------------------------------------------------

    def create_subscriber(self, topics: Optional[list[str]] = None) -> zmq.Socket:
        """
        创建 ZMQ SUB socket 连接本发布端（用于测试/本地消费）。

        Args:
            topics: 订阅的 topic 列表，None = 全部

        Returns:
            zmq.SUB socket
        """
        ctx = zmq.Context()
        sub = ctx.socket(zmq.SUB)

        if self._config.zmq_ipc:
            connect_addr = "ipc:///tmp/datatools_pub.ipc"
        else:
            # 将 bind 地址转为 connect 地址
            connect_addr = self._config.zmq_bind_addr.replace("*", "localhost")

        sub.connect(connect_addr)
        if topics:
            for t in topics:
                sub.setsockopt_string(zmq.SUBSCRIBE, t)
        else:
            sub.setsockopt_string(zmq.SUBSCRIBE, "")  # 订阅所有
        return sub
