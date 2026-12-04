"""
datatools.backend.ecal_backend — eCAL 5 发布端。

使用 eCAL 共享内存传输 (本机跨进程零拷贝)。
仅限 Linux/Windows，macOS 不推荐。

R5 背压（2026-09-29 补）：
    eCAL 原生 QOS 无法表达"在途超限就阻塞发布端"——history depth 满载丢最旧、
    reliable 只保证重传保序，都不是背压。因此这里复用与 ZMQ 后端**完全相同**
    的 ack 通道（DEALER + [8B BE seq]），由 ``backend/backpressure.py`` 统一实现，
    两个后端语义逐字一致，消费端只写一次 ack 逻辑。

    启用方式：``ecal_max_inflight > 0``（CLI ``--ecal-max-inflight``）。消费端需
    connect ``ecal_ack_bind_addr``（默认 tcp://*:5556）并**先发 hello ack**。
    未启用时行为与改造前一致（裸 send，无额外依赖）。
"""

from __future__ import annotations

from datatools.lpp_log import get_logger
import base64
from typing import Dict, Optional, Tuple

from datatools.backend.backpressure import AckBackpressure
from datatools.backend.base import Backend, BackendConfig, ChannelId
from datatools.backend import frame_format as ff
from datatools.platform_compat import describe_platform, require_platform

_logger = get_logger(__name__)


def _import_ecal_core():
    """导入 eCAL Python 核心 API，兼容新旧两种包结构。

    新版 pip ecal（>=5.12）把 initialize/publisher/subscriber 等放在
    ecal.core.core 子模块；旧版直接放在 ecal.core 命名空间。这里统一
    返回可用的模块对象，调用方无需感知差异。
    """
    import ecal.core as ecal
    if hasattr(ecal, "initialize"):
        return ecal
    from ecal.core import core as core_mod
    return core_mod


def _ecal_major_version(ecal) -> int:
    """取 eCAL 主版本号（拿不到时返回 0）。

    eCAL 6 起 ``initialize()`` 签名从 ``(argv, unit_name)`` 变成了
    ``(unit_name, components)``，按 v5 写法调用会直接 TypeError。
    版本探测失败时按 0 处理，交给下面的"两种都试"兜底。
    """
    getver = getattr(ecal, "getversion_components", None)
    if callable(getver):
        try:
            comp = getver()
            return int(comp[0]) if comp else 0
        except Exception:  # noqa: BLE001
            return 0
    return 0


def _initialize_ecal(ecal, process_name: str) -> None:
    """按实际安装的 eCAL 版本调用 initialize（v5 / v6 签名不同）。"""
    import sys as _sys

    argv = getattr(_sys, "argv", [process_name])
    major = _ecal_major_version(ecal)
    if major >= 6:
        ecal.initialize(process_name)
        return
    try:
        ecal.initialize(argv, process_name)
    except TypeError:
        # 探测不到版本但装的是 v6 —— 退回 v6 签名
        _logger.warning(
            "[ecal] initialize(argv, name) 被拒，按 eCAL 6 签名重试 "
            "initialize(unit_name)")
        ecal.initialize(process_name)


def _type_name_from_schema_desc(schema_desc: str) -> Tuple[str, bytes]:
    """从 base64(FileDescriptorSet) 取 ROS 风格类型名 + 原始 descriptor。

    eCAL 的 ``SDataTypeInformation.name`` 要的是**类型名**，不是编码前缀。
    以前这里固定传 "proto"，autoviz 的类型过滤永远匹配不上。FDS 里的本体
    名形如 ``sensor_msgs.msg.pb.PointCloud2``，转成 ``sensor_msgs/msg/PointCloud2``
    才能和 autoviz 的 ``NormalizeMessageType`` 对上。

    解析失败返回空类型名和空 descriptor，调用方退回旧行为（占位类型），
    不因为一个坏 schema 丢掉整个 topic。
    """
    if not schema_desc:
        return "", b""
    try:
        from google.protobuf import descriptor_pb2

        raw = base64.b64decode(schema_desc, validate=True)
        fds = descriptor_pb2.FileDescriptorSet()
        fds.ParseFromString(raw)
        if not fds.file or not fds.file[-1].message_type:
            return "", b""
        file = fds.file[-1]  # 依赖在前，本体最后
        full_name = ".".join(
            p for p in (file.package, file.message_type[0].name) if p
        )
        parts = full_name.split(".")
        # 形如 sensor_msgs.msg.pb.PointCloud2：msg 后面还有一层 pb，
        # 类型是最后一段，不能把 pb 当类型名。
        type_name = full_name
        for i, part in enumerate(parts[:-1]):
            if part in ("pb", "msg") and parts[i + 1] != "pb":
                type_name = f"{parts[0]}/msg/{parts[i + 1]}"
                break
        return type_name, raw
    except Exception as exc:  # noqa: BLE001
        _logger.warning("[ecal] schema_desc 解析失败，按占位类型通告: %s", exc)
        return "", b""


class EcalBackend(Backend):
    """eCAL 发布端（兼容 v5 / v6，两者 initialize 签名不同）。

    ⚠️ 默认行为会丢帧：eCAL 共享内存层默认只保留最新若干条（本机 v6.1.1 实测
    3000 条只活下来 2 条），且 **send() 永不阻塞**。对 SLAM 来说丢 IMU 会让
    去畸变直接崩、丢点云表现为偶发漂移（不报错、极难定位），
    因此接 eCAL 时必须开背压（``ecal_max_inflight > 0``）。
    """

    def __init__(self, config: BackendConfig):
        self._config = config
        self._ecal = None
        self._publishers: Dict[ChannelId, object] = {}
        self._topics: Dict[ChannelId, str] = {}
        self._counters: Dict[ChannelId, int] = {}
        self._counter: int = 0
        self._started: bool = False

        # R5 背压：默认关闭（=0），此时不 import zmq、不建 ack 通道，
        # 行为与改造前完全一致。
        self._bp = AckBackpressure(
            max_inflight=getattr(config, "ecal_max_inflight", 0),
            ack_bind_addr=getattr(config, "ecal_ack_bind_addr", "") or "",
            ack_timeout=getattr(config, "ecal_ack_timeout", 10.0),
            owner="ecal",
        )
        self._ack_ctx = None

    @property
    def name(self) -> str:
        return "ecal"

    @property
    def backpressure(self) -> AckBackpressure:
        """R5 背压闸（测试/监控用）。"""
        return self._bp

    @property
    def bind_address(self) -> str:
        """
        D-2 就绪行用的地址。eCAL 没有端口概念，发布通道由进程名 + topic 标识，
        这里给 ``ecal://<process_name>``；未启动返回空串。
        """
        if not self._started:
            return ""
        return f"ecal://{self._config.ecal_process_name}"

    def start(self) -> None:
        # macOS 无 eCAL 官方构建（共享内存 IPC 不可用）—— 显式拒绝，
        # 不要退化成 "pip install ecal5" 这种在 macOS 上无解的提示。
        require_platform(
            "eCAL 发布端",
            blocked=("macos",),
            hint="请改用 zmq 或 ws 后端",
        )
        try:
            self._ecal = _import_ecal_core()
        except ImportError:
            raise RuntimeError(
                "eCAL not installed. Install with: pip install ecal5"
            )
        ecal = self._ecal
        _initialize_ecal(ecal, self._config.ecal_process_name)
        # eCAL 6 起 mon_initialize/mon_finalize 已废弃为 no-op
        if hasattr(ecal, "mon_initialize"):
            ecal.mon_initialize()
        self._started = True
        # 版本 + 平台写进日志：Windows/Linux 的 eCAL 版本可能不一致，
        # 且 eCAL 与它自带的 protobuf 运行时强绑定，出符号错时靠这条日志定位。
        _logger.info(
            "[ecal] eCAL backend started (process=%s, eCAL v%d, %s)",
            self._config.ecal_process_name,
            _ecal_major_version(self._ecal),
            describe_platform(),
        )
        self._start_backpressure()

    def _start_backpressure(self) -> None:
        """R5：bind ack 通道（仅 ecal_max_inflight > 0 时）。

        eCAL 没有"数据端口 +1"可推导，地址必须显式给或用默认值；两个后端同时
        启用时务必配成不同地址，否则 bind 冲突 → 背压自动关闭（有 ERROR 日志）。
        """
        if self._bp.configured_max_inflight <= 0:
            return
        try:
            import zmq
        except ImportError:
            self._bp.disable("未安装 pyzmq，无法建立 ack 通道")
            return
        self._ack_ctx = zmq.Context()
        if not self._bp.start(self._ack_ctx):
            # start() 内部已打 ERROR；清理 context，避免泄漏
            try:
                self._ack_ctx.term()
            except Exception:  # noqa: BLE001
                pass
            self._ack_ctx = None

    def stop(self) -> None:
        for pub in self._publishers.values():
            try:
                pub.destroy()
            except Exception:
                pass
        self._publishers.clear()
        self._bp.stop()
        if self._ecal is not None:
            try:
                if hasattr(self._ecal, "mon_finalize"):
                    self._ecal.mon_finalize()
                self._ecal.finalize()
            except Exception:
                pass
        if self._ack_ctx is not None:
            try:
                self._ack_ctx.term()
            except Exception:  # noqa: BLE001
                pass
            self._ack_ctx = None
        self._started = False
        self._ecal = None
        _logger.info("[ecal] eCAL backend stopped")

    def advertise(self, topic: str, schema_desc: str = "") -> ChannelId:
        if self._ecal is None:
            raise RuntimeError("eCAL not started")
        ecal_topic = f"proto:{topic.lstrip('/')}"
        type_name, descriptor = _type_name_from_schema_desc(schema_desc)
        if type_name:
            # eCAL v6 Python: publisher(topic, type, encoding, descriptor)；
            # v5 只有两参，TypeError 时退回（老版本没有类型过滤，仍能收）。
            try:
                pub = self._ecal.publisher(
                    ecal_topic, type_name, "protobuf", descriptor
                )
            except TypeError:
                pub = self._ecal.publisher(ecal_topic, type_name)
        else:
            pub = self._ecal.publisher(ecal_topic, "proto")
        self._counter += 1
        self._publishers[self._counter] = pub
        self._topics[self._counter] = topic
        _logger.debug("[ecal] Advertised eCAL topic %s", ecal_topic)
        return ChannelId(self._counter)

    def publish(self, channel_id: ChannelId, payload: bytes, timestamp_ns: int) -> None:
        pub = self._publishers.get(channel_id)
        if pub is None:
            raise RuntimeError(f"Unknown eCAL channel {channel_id}")
        # R5 背压：与 ZMQ 后端同一套语义（阻塞而非丢弃）
        self._bp.acquire()
        # 载荷级格式（2026-10-14）：**整帧就是 proto 字节，零帧头**。
        # 理由与失去的东西见 backend/frame_format.py 的模块 docstring。
        # `timestamp_ns` 仍然接受但**不上线** —— 时间戳在消息自己的 header.stamp 里，
        # 而那是数据时刻；这里的入参是发布时刻，回放场景下两者无关。
        pub.send(payload)
        self._counters[channel_id] = self._counters.get(channel_id, 0) + 1

    def publish_eof(self, timestamp_ns: int) -> None:
        """⚠️ **不再发送任何东西**（2026-10-14）。

        EOF 控制帧的载体就是那个 9 字节帧头（`schema_ver=0x00`）。载荷级格式下
        帧头没有了，所以 eCAL 出口**没有流结束信号**：消费端靠**空闲超时**判定
        （它本来就必须有超时兜底 —— 发布端可能异常退出而永远不发 EOF）。

        方法保留是为了不破 `context.py` 的 `getattr(backend, "publish_eof", None)`
        调用点；它现在只写一条日志，让"以为发了 EOF"这件事在日志里看得见。
        """
        if not self._started:
            return
        _logger.info(
            "[ecal] publish_eof() 已变为空操作：载荷级格式下没有 EOF 控制帧，"
            "消费端按空闲超时判定流结束 (ts=%d)", timestamp_ns)

    def is_healthy(self) -> bool:
        return self._started and self._ecal is not None

    def stats(self) -> dict:
        """返回每个 channel 的发布计数。"""
        return dict(self._counters)
