"""
datatools.context — 顶层控制器。

管理 DataSource + ConverterRegistry + Backend 的生命周期和主循环。

用法::

    ctx = Context.from_yaml("config.yaml")
    ctx.run()
"""

from __future__ import annotations

import asyncio
from datatools.lpp_log import get_logger
import time
from dataclasses import dataclass, field
from typing import List, Optional, Set

from datatools.backend.base import Backend, BackendConfig, ChannelId
from datatools.backend.factory import BackendFactory
from datatools.control.playback import PlaybackControl
from datatools.source.base import DataSource, RawMessage
from datatools.source.mcap_source import McapSource
from datatools.source.rosbag_source import RosbagSource
from datatools.transform.base import ConvertedMessage
from datatools.transform.registry import ConverterRegistry

_logger = get_logger(__name__)


def _schema_desc_for(schema_name: str) -> str:
    """
    把 ROS 类型名换成 advertise 要用的 schema：base64(FileDescriptorSet)。

    ⚠️ 历史上这里直接把 **schema_name 当 schema_desc 传**（``"sensor_msgs/msg/Imu"``），
    而 advertise 第二参要的是 **base64 编码的 FileDescriptorSet**。后果：
    消费端拿不到 .proto，Foxglove Studio 无法解码任何 topic；更糟的是 schema_name
    是合法 base64 字符的样子，解码一路静默产出垃圾，没人报错。

    python 侧实现在 :mod:`datatools.transform.proto_fds`，C++ 侧同能力在
    ``datatools_cpp/include/datatools_cpp/proto_schema.hpp``——两边语义必须一致，
    否则同一个 topic 在两个后端的 schema 会打架。
    """
    if not schema_name:
        return ""
    try:
        from datatools.transform.proto_fds import fds_b64_for, proto_class_for
    except Exception:  # noqa: BLE001  protobuf 不可用时退回无 schema
        return ""
    cls = proto_class_for(schema_name)
    if cls is None:
        # 该类型没有对应 proto（或压根没 gencode）→ 明确传空，别传名字
        return ""
    try:
        return fds_b64_for(cls)
    except Exception:  # noqa: BLE001
        return ""


@dataclass
class Config:
    """框架配置。"""

    # 数据源
    source_path: str = ""
    source_type: str = "auto"           # "auto" / "mcap" / "rosbag"
    topic_filter: Optional[Set[str]] = None
    start_time_ns: Optional[int] = None
    end_time_ns: Optional[int] = None
    max_frames: int = -1

    # 后端
    backend: str = "zmq"               # "zmq" / "ecal" / "ws" / "zmq,ws"
    backend_config: BackendConfig = field(default_factory=BackendConfig)

    # 回放
    playback_speed: float = 1.0         # 0 = 全速（不 sleep）

    # R5 背压：>0 时启用 ack 通道，在途未确认消息超限即阻塞发布。
    # ZMQ 后端用 max_inflight / eCAL 后端用 ecal_max_inflight（语义完全一致）。
    max_inflight: int = 0
    ecal_max_inflight: int = 0
    ack_timeout: float = 10.0           # 连续阻塞这么久仍无 ack → 降级关闭背压

    # R6.2 逐点时刻：hw=只用硬件时刻 / yaw=强制 yaw 外推 / auto=有则用、无则外推
    time_mode: str = "auto"
    n_scans: int = 6                    # 雷达线数（yaw 外推，MID360=6）
    scan_rate: float = 10.0             # 扫描频率 Hz（yaw 外推）


@dataclass
class RunStats:
    """运行统计。"""

    messages_read: int = 0
    messages_converted: int = 0
    messages_published: int = 0
    messages_skipped: int = 0
    start_time: float = 0.0
    end_time: float = 0.0

    @property
    def duration_s(self) -> float:
        return self.end_time - self.start_time if self.end_time > 0 else 0.0

    @property
    def throughput(self) -> float:
        return self.messages_published / self.duration_s if self.duration_s > 0 else 0.0

    def summary(self) -> str:
        return (
            f"read={self.messages_read} converted={self.messages_converted} "
            f"published={self.messages_published} skipped={self.messages_skipped} "
            f"duration={self.duration_s:.1f}s throughput={self.throughput:.0f} msg/s"
        )


class Context:
    """
    顶层控制器：数据源 → 转换 → 后端发布。

    生命周期::

        ctx = Context(config)
        ctx.start()       # 启动后端
        ctx.run()         # 主循环 (阻塞)
        ctx.stop()        # 停止

    或一行::

        ctx = Context.from_config(Config(...))
        ctx.run()
    """

    def __init__(self, config: Config):
        self._config = config
        self._source: Optional[DataSource] = None
        # source 是否已 open。不能靠 `if not self._source` 判断：from_config()
        # 已经把 _source 建好了（非 None），但没 open，那样判断会漏掉 open()，
        # 拿到一个未打开的数据源。Ros2BagSource 之类会直接报"数据源未打开"。
        self._source_opened = False
        self._registry: Optional[ConverterRegistry] = None
        self._backends: List[Backend] = []
        self._channel_map: dict[str, dict[int, ChannelId]] = {}
        self._playback = PlaybackControl(speed=config.playback_speed)
        self._stats = RunStats()
        self._stopped = False
        self._last_published_ts: int = 0   # R4: 最后一条消息的传感器时间戳

    # ------------------------------------------------------------------
    # 工厂方法
    # ------------------------------------------------------------------

    @classmethod
    def from_config(cls, config: Config) -> "Context":
        ctx = cls(config)
        ctx._init_components()
        return ctx

    @classmethod
    def from_yaml(cls, path: str) -> "Context":
        import yaml
        with open(path, "r") as f:
            data = yaml.safe_load(f)
        config = Config(
            source_path=data.get("source", {}).get("path", ""),
            source_type=data.get("source", {}).get("type", "auto"),
            topic_filter=set(data.get("source", {}).get("topic_filter", [])) or None,
            start_time_ns=data.get("source", {}).get("start_time_ns"),
            end_time_ns=data.get("source", {}).get("end_time_ns"),
            max_frames=data.get("source", {}).get("max_frames", -1),
            backend=data.get("backend", "zmq"),
            playback_speed=data.get("playback", {}).get("speed", 1.0),
        )
        # 后端配置
        bc = data.get("backend_config", {})
        if bc:
            config.backend_config = BackendConfig(
                name=config.backend,
                zmq_bind_addr=bc.get("zmq_bind_addr", "tcp://*:5555"),
                zmq_hwm=bc.get("zmq_hwm", 10000),
                zmq_ipc=bc.get("zmq_ipc", False),
                ecal_process_name=bc.get("ecal_process_name", "data_bridge"),
                ws_host=bc.get("ws_host", "0.0.0.0"),
                ws_port=bc.get("ws_port", 8765),
            )
        return cls.from_config(config)

    def _init_components(self) -> None:
        # 1. 数据源
        if self._config.source_type == "mcap":
            self._source = McapSource(self._config.source_path)
        elif self._config.source_type == "rosbag":
            self._source = RosbagSource(self._config.source_path)
        else:  # auto
            self._source = RosbagSource(self._config.source_path)

        # 2. 转换器（R6.2：time_mode 下沉到 converter 层，正式链路也能拿到外推）
        self._registry = ConverterRegistry()
        self._registry.register_standard_types(
            time_mode=self._config.time_mode,
            n_scans=self._config.n_scans,
            scan_rate=self._config.scan_rate,
        )

        # 3. 后端 (支持多后端；把 CLI/YAML 的 backend_config 作为模板传入，
        # 否则 --bind/--ws-port 等参数会被默认值静默覆盖)
        #
        # ⚠️ R5 背压参数必须在建后端**之前**写进 backend_config：后端在 __init__
        # 里就把 max_inflight 读进 AckBackpressure 了，建完之后再改
        # backend._config.zmq_max_inflight 是无效的（这里曾经就是这么写的，
        # 结果 --max-inflight 一直是死参数，CLI 却照样打印 "Backpressure: ..."）。
        bc = self._config.backend_config
        if self._config.max_inflight > 0:
            bc.zmq_max_inflight = self._config.max_inflight
            bc.zmq_ack_timeout = self._config.ack_timeout
        if self._config.ecal_max_inflight > 0:
            bc.ecal_max_inflight = self._config.ecal_max_inflight
            bc.ecal_ack_timeout = self._config.ack_timeout

        self._backends = BackendFactory.create_from_strings(
            self._config.backend, base_config=bc)

    # ------------------------------------------------------------------
    # 公共 API
    # ------------------------------------------------------------------

    def start(self) -> None:
        """打开数据源 + 启动所有后端。"""
        self._ensure_source_open()
        topics = self._source.discover()
        _logger.info("[ctx] Discovered %d topics: %s", len(topics), [t.name for t in topics])

        for backend in self._backends:
            backend.start()
            # 为每个 topic 注册 channel
            self._channel_map[backend.name] = {}
            for t in topics:
                if self._config.topic_filter and t.name not in self._config.topic_filter:
                    continue
                ch = backend.advertise(t.name, _schema_desc_for(t.schema_name))
                self._channel_map[backend.name][t.name] = ch
            _logger.info("[ctx] Backend '%s' started with %d channels", backend.name, len(self._channel_map[backend.name]))

    def stop(self) -> None:
        """停止所有后端 + 关闭数据源。"""
        for backend in self._backends:
            backend.stop()
        if self._source:
            self._source.close()
        self._source_opened = False
        self._stopped = True
        _logger.info("[ctx] Context stopped")

    # seek 支持（R8：真 seek 时由 run 循环外的控制线程调用）
    def request_seek(self, target_ns: int) -> bool:
        """R8: 真 seek——数据源定位 + 重置回放时钟；返回是否支持真定位。"""
        seek_to = getattr(self._source, "seek_to", None)
        ok = bool(callable(seek_to) and seek_to(target_ns))
        self._playback.request_seek(target_ns)
        return ok

    def step(self, n: int = 1) -> None:
        """R8: 单步推进 n 条消息（暂停中调用有效；run 循环消费）。"""
        self._playback.step(n)

    def run(self, stop_event: Optional[asyncio.Event] = None) -> RunStats:
        """
        主循环：读取 → 转换 → 发布。

        支持倍速（speed>1 跳过消息、speed<1 放慢）、暂停/恢复、seek。
        阻塞直到数据读完或 stop_event 被设置。
        """
        self._stats.start_time = time.time()

        # R5: speed=0 表示全速回放（不 sleep），靠 tick 内部短路实现
        full_speed = self._playback.speed == 0.0

        # R8: --start 快速定位——数据源支持 seek 时，先跳到目标时间所在
        # chunk/位置再开始迭代（MCAP 跳 chunk、ROS1 跳 chunk、rosbag2 本就
        # 走 SQL WHERE），而不是从头读完整个区间再逐条过滤。
        start_ns = self._config.start_time_ns
        if start_ns is not None:
            seek_to = getattr(self._source, "seek_to", None)
            if callable(seek_to):
                try:
                    seek_to(start_ns)
                except Exception as exc:  # seek 失败不阻塞回放，退化为线性
                    _logger.warning("[ctx] seek_to(%d) failed: %s", start_ns, exc)

        for idx, raw in enumerate(
            self._source.iter_messages(
                topic_filter=self._config.topic_filter,
                start_time_ns=start_ns,
                end_time_ns=self._config.end_time_ns,
                max_frames=self._config.max_frames,
            )
        ):
            # 检查停止信号
            if stop_event is not None and stop_event.is_set():
                break

            # 回放时间控制（含暂停等待 + 倍速 sleep）；全速模式直接跳过
            if not full_speed:
                self._playback.tick(raw.log_time_ns)

            # 如果当前暂停，阻塞等待恢复（R8: 有单步请求时放行一条）
            while self._playback.is_paused and self._playback.steps_pending == 0:
                time.sleep(0.1)
            if self._playback.steps_pending > 0:
                self._playback.consume_step()

            self._stats.messages_read += 1

            # 高倍速跳过（speed >= 2 时，每 speed 条消息发 1 条）
            if self._playback.speed >= 2.0:
                skip_interval = int(self._playback.speed)
                if idx % skip_interval != 0:
                    self._stats.messages_skipped += 1
                    continue

            # 转换
            converted = self._registry.convert(raw)
            if converted is None:
                self._stats.messages_skipped += 1
                continue
            self._stats.messages_converted += 1

            # 发布到所有后端
            for backend in self._backends:
                ch_map = self._channel_map.get(backend.name, {})
                ch = ch_map.get(converted.topic)
                if ch is not None:
                    backend.publish(ch, converted.payload, converted.timestamp_ns)
                    self._stats.messages_published += 1
            self._last_published_ts = converted.timestamp_ns

        # R4: 数据源读完 → 发流结束控制帧（消费端仍须实现超时兜底）
        if not self._stopped:
            for backend in self._backends:
                eof = getattr(backend, "publish_eof", None)
                if callable(eof):
                    eof(self._last_published_ts)

        self._stats.end_time = time.time()
        _logger.info("[ctx] Run complete: %s", self._stats.summary())
        return self._stats

    @property
    def stats(self) -> RunStats:
        return self._stats

    @property
    def backends(self) -> List[Backend]:
        return self._backends

    @property
    def source(self) -> Optional[DataSource]:
        return self._source

    @property
    def source(self) -> Optional[DataSource]:
        return self._source

    # ------------------------------------------------------------------
    # 回放控制 (供外部调用)
    # ------------------------------------------------------------------

    def playback_control(self) -> PlaybackControl:
        """返回当前 PlaybackControl 实例，可调用 set_speed / pause / resume / tick。"""
        return self._playback

    def pause(self) -> None:
        """暂停回放。"""
        self._playback.pause()

    def resume(self) -> None:
        """恢复回放。"""
        self._playback.resume()

    def set_speed(self, speed: float) -> None:
        """设置回放倍速（0 = 全速，0.1 ~ 100.0 = 倍速）。"""
        if speed == 0.0:
            self._playback.speed = 0.0
        else:
            self._playback.set_speed(speed)

    def seek(self, target_ns: int) -> bool:
        """
        R8: 真 seek 到指定时间戳（纳秒）。

        数据源支持 seek_to() 时先定位（下次 run() 迭代从目标处继续），
        再重置回放时钟；不支持时仅重置时钟（软 seek，旧行为）。
        返回是否执行了真定位。
        """
        seek_to = getattr(self._source, "seek_to", None)
        ok = bool(callable(seek_to) and seek_to(target_ns))
        self._playback.request_seek(target_ns)
        _logger.info("[ctx] Seek requested → %d ns (hard=%s)", target_ns, ok)
        return ok

    def _ensure_source_open(self) -> None:
        """幂等地确保数据源已打开（start() 与 discover_topics() 共用）。"""
        if self._source is None:
            self._init_components()
        if not self._source_opened:
            self._source.open()
            self._source_opened = True

    def discover_topics(self) -> List:
        self._ensure_source_open()
        return self._source.discover()
