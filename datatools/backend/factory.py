"""
datatools.backend.factory — 后端工厂。

根据配置创建对应的 Backend 实例。
"""

from __future__ import annotations

import dataclasses

from datatools.lpp_log import get_logger
from typing import Optional

from datatools.backend.base import Backend, BackendConfig
from datatools.backend.zmq_backend import ZmqBackend
from datatools.platform_compat import require_platform

_logger = get_logger(__name__)


class BackendFactory:
    """根据 BackendConfig 创建对应的 Backend 实例。"""

    @staticmethod
    def create(config: BackendConfig) -> Backend:
        if config.name == "zmq":
            return ZmqBackend(config)
        elif config.name == "ecal":
            return _create_ecal(config)
        elif config.name == "ws":
            return _create_ws(config)
        else:
            raise ValueError(f"Unknown backend: {config.name}")

    @staticmethod
    def create_from_strings(backend_names: str,
                            base_config: Optional[BackendConfig] = None,
                            **kwargs) -> list[Backend]:
        """
        从逗号分隔的后端名称字符串创建多个后端。

        Args:
            backend_names: "zmq", "zmq,ws", "ecal,ws" 等
            base_config:   可选的公共配置模板（CLI/YAML 的 backend_config）；
                           每个后端只替换 name 字段。此前该参数缺失导致
                           CLI 的 --bind/--ws-port 等被静默忽略。
        """
        names = [n.strip() for n in backend_names.split(",")]
        backends = []
        for n in names:
            if base_config is not None:
                config = dataclasses.replace(base_config, name=n)
            else:
                config = BackendConfig(name=n, **kwargs)
            backends.append(BackendFactory.create(config))
        return backends


def _create_ecal(config: BackendConfig) -> Backend:
    """延迟导入 eCAL 后端。

    先在平台层拦截：macOS 上直接拒绝并指向 zmq/ws，避免退化成
    "pip install ecal5" —— eCAL 没有 macOS 构建，那条提示是无解的。
    """
    require_platform(
        "eCAL 后端",
        blocked=("macos",),
        hint="请改用 zmq 或 ws 后端",
    )
    try:
        from datatools.backend.ecal_backend import EcalBackend
        return EcalBackend(config)
    except ImportError as e:
        raise RuntimeError(
            f"eCAL backend not available: {e}. "
            "Install with: pip install ecal5"
        )


def _create_ws(config: BackendConfig) -> Backend:
    """延迟导入 WebSocket 后端。"""
    try:
        from datatools.backend.ws_backend import WsBackend
        return WsBackend(config)
    except ImportError as e:
        raise RuntimeError(
            f"WebSocket backend not available: {e}. "
            "Install with: pip install foxglove-websocket"
        )
