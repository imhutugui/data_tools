"""
datatools.backend.base — 中间件发布端抽象基类。
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import NewType

# ChannelId 是一个整数句柄，由 Backend.advertise() 分配
ChannelId = NewType("ChannelId", int)


@dataclass
class BackendConfig:
    """后端配置。各后端的参数统一放在这里，按后端类型选用。"""

    name: str = "zmq"                    # "zmq" / "ecal" / "ws"
    # --- ZMQ specific ---
    zmq_bind_addr: str = "tcp://*:5555"
    zmq_hwm: int = 10000
    zmq_ipc: bool = False                 # True 时用 ipc:// 共享内存 (Linux/Windows)
    # R5 背压：>0 时启用 ack 通道（数据端口+1），在途未确认消息超限即阻塞发布
    zmq_max_inflight: int = 0
    zmq_ack_bind_addr: str = ""           # 留空 = 数据端口 + 1
    zmq_ack_timeout: float = 10.0         # 连续阻塞这么久仍无 ack → 降级关闭背压
    # --- eCAL specific ---
    ecal_process_name: str = "data_bridge"
    ecal_ipc: bool = True
    # R5 背压（eCAL）：语义与 ZMQ 完全一致，ack 通道复用同一套 [8B BE seq] 帧
    ecal_max_inflight: int = 0
    ecal_ack_bind_addr: str = ""          # 留空 = tcp://*:5556
    ecal_ack_timeout: float = 10.0
    # --- WebSocket specific ---
    ws_host: str = "0.0.0.0"
    ws_port: int = 8765


class Backend(ABC):
    """
    中间件发布端抽象。

    生命周期::

        backend = create_backend(config)
        backend.start()
        ch = backend.advertise("/imu", schema_desc)
        backend.publish(ch, proto_bytes, timestamp_ns)
        backend.stop()
    """

    @abstractmethod
    def start(self) -> None:
        """启动后端，建立连接/绑定 socket。"""
        ...

    @abstractmethod
    def stop(self) -> None:
        """停止后端，释放资源。"""
        ...

    @abstractmethod
    def advertise(self, topic: str, schema_desc: str = "") -> ChannelId:
        """
        注册一个 topic。

        Args:
            topic:       topic 名称
            schema_desc: 可选的 schema 描述 (如 base64 FileDescriptorSet)

        Returns:
            分配给该 topic 的 ChannelId
        """
        ...

    @abstractmethod
    def publish(self, channel_id: ChannelId, payload: bytes, timestamp_ns: int) -> None:
        """
        发布一条消息。

        Args:
            channel_id:   advertise 返回的句柄
            payload:      protobuf 序列化后的二进制
            timestamp_ns: 原始时间戳 (纳秒)
        """
        ...

    @abstractmethod
    def is_healthy(self) -> bool:
        """后端是否健康 (可以发布消息)。"""
        ...

    @property
    def bind_address(self) -> str:
        """
        实际对外提供数据的通道地址（D-2 就绪行 ``{"event":"ready","bind":...}`` 用）。

        默认空串 = 该后端没有"地址"概念或未绑定成功；各后端在 start() 后覆写。
        """
        return ""

    @property
    @abstractmethod
    def name(self) -> str:
        """后端名称标识。"""
        ...
