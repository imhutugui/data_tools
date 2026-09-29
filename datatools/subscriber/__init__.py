"""
datatools.subscriber — 订阅端（与 Backend 发布端对称）。

提供 SubBackend 抽象 + ZMQ 订阅实现，
供 Node.create_subscription() 使用。

另提供 R5 背压的消费端 ack 客户端（AckClient），ZMQ/eCAL 两个订阅后端在
start() 时自动装配；协议见 backend/backpressure.py 模块文档。
"""

from __future__ import annotations

from datatools.subscriber.base import SubBackend, SubConfig, SubscriptionHandle
from datatools.subscriber.ack_client import AckClient, derive_ack_connect_addr
from datatools.platform_compat import require_platform


def create_sub_backend(config: SubConfig) -> SubBackend:
    """根据 config.name 创建对应的订阅端。"""
    if config.name == "zmq":
        from datatools.subscriber.zmq_subscriber import ZmqSubBackend
        return ZmqSubBackend(config)
    elif config.name == "ecal":
        # 与发布端一致：macOS 上提前拒绝，不等到 start() 再炸。
        require_platform(
            "eCAL 订阅端",
            blocked=("macos",),
            hint="请改用 zmq 或 ws 订阅端",
        )
        from datatools.subscriber.ecal_subscriber import EcalSubBackend
        return EcalSubBackend(config)
    elif config.name == "ws":
        from datatools.subscriber.ws_subscriber import WsSubBackend
        return WsSubBackend(config)
    else:
        raise ValueError(f"Unknown subscriber backend: {config.name}")


__all__ = [
    "SubBackend",
    "SubConfig",
    "SubscriptionHandle",
    "create_sub_backend",
    "AckClient",
    "derive_ack_connect_addr",
]
