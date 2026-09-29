"""
datatools.subscriber.base — 订阅端抽象基类。

与 Backend（发布端）对称，提供统一的订阅接口，
供 Node.create_subscription() 使用。

线上格式约定（与发布端一致）：
  - ZMQ: 多帧 [topic_utf8, 1B_schema + protobuf_payload]
  - eCAL: 单帧 [8B_ts + payload]
  - WS:   binary [8B_ts + payload]
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import NewType, Callable, Optional

# SubscriptionHandle 是订阅句柄，由 SubBackend.subscribe() 分配
SubscriptionHandle = NewType("SubscriptionHandle", int)


@dataclass
class SubConfig:
    """订阅端配置。"""

    name: str = "zmq"                      # "zmq" / "ecal" / "ws"
    # --- ZMQ ---
    zmq_connect_addr: str = "tcp://localhost:5555"
    zmq_ipc: bool = False
    zmq_hwm: int = 10000
    # --- eCAL ---
    ecal_process_name: str = "datatools_sub"
    # --- WebSocket ---
    ws_url: str = "ws://localhost:8765"
    ws_raw_prefix: bool = False  # True = 1B-type 前缀流模式（run_slam_test_v2），False = 标准 Foxglove WS
    # --- R5 背压（消费端 ack，ZMQ/eCAL 有效；WS 走 TCP 自带背压，忽略本项）---
    # 发布端开 --max-inflight / --ecal-max-inflight 后会阻塞等 ack；本端必须
    # connect ack 通道并逐条回执，否则发布端撑到 ack_timeout 会 fail-open 关闭
    # 背压（**看起来配了、其实没生效**）。协议见 backend/backpressure.py 模块文档。
    ack_enabled: bool = True          # False = 明确不参与背压
    ack_addr: str = ""                # 留空 = 自动推导（数据端口 +1 / eCAL 默认 5556）


class SubBackend(ABC):
    """
    中间件订阅端抽象。

    生命周期::

        sub = create_sub_backend(config)
        sub.start()
        handle = sub.subscribe("/imu")
        sub.start_thread()          # 后台接收 + 回调分发
        ...
        sub.stop()
    """

    @abstractmethod
    def start(self) -> None:
        ...

    @abstractmethod
    def stop(self) -> None:
        ...

    @abstractmethod
    def subscribe(self, topic: str, schema_desc: str = "") -> SubscriptionHandle:
        """注册一个 topic 订阅，返回句柄。"""
        ...

    @abstractmethod
    def start_thread(self) -> None:
        """启动后台接收线程（轮询 recv + 回调分发）。"""
        ...

    @abstractmethod
    def is_healthy(self) -> bool:
        ...

    @property
    @abstractmethod
    def name(self) -> str:
        ...
