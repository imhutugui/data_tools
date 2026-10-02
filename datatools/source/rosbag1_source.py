"""
datatools.source.rosbag1_source — ROS1 bag (rosbag v2.0) 容器数据源。

**纯标准库实现**，不依赖 ROS 环境或第三方 rosbag 库。

容器格式（rosbag v2.0，小端）::

    #ROSBAG V2.0\\n            ← 文件头一行
    <record>...                ← 紧随其后的记录流

每个 record::

    uint32 header_len | header(header_len 字节) | uint32 data_len | data(data_len 字节)

header 是若干 ``name=value`` 字段的串联（每项 ``uint32 field_len | "name=value"``），
其中 ``op`` 标识记录类型：

    ============ ==========================================================
    op          含义
    ============ ==========================================================
    0x02        MSG_DATA    消息：header 有 ``conn``；``time`` 为 secs+nsecs，data 为序列化字节
    0x03        BAG_HEADER  容器头：``index_pos``/``conn_count``/``chunk_count``
    0x04        INDEX_DATA  索引（本读取器不需要，仅跳过）
    0x05        CHUNK       数据块：``compression``(none|bz2|lz4)/``size``，data 为压缩后的记录流    0x06        CHUNK_INFO  块信息：header 有 ``chunk_pos``/``start_time``/``end_time``(secs+nsecs)/``count``，
                            data 为 count 组 ``(uint32 连接号, uint32 消息数)`` → 统计每 topic 消息数
    0x07        CONNECTION  连接：header 有 ``conn``/``topic``，data 含 ``type``/``message_definition`` 等
    ============ ==========================================================

消息实际存放位置：通常所有 MSG_DATA 都在 CHUNK 内部（``compression`` 可能为
``none``/``bz2``/``lz4``）；未分块的 bag 则直接位于顶层。

读取策略（两遍扫描）：
  1. ``open()`` 顺序扫一遍记录的 header（跳过 data，不解压），收集 connection、
     分块位置与 CHUNK_INFO 统计 → ``discover()`` 可给出各 topic 消息数；
  2. ``iter_messages()`` 按文件顺序流式读取分块并解压，逐条 yield ``RawMessage``。

迭代顺序为**文件顺序**（chunk 顺序 + chunk 内记录顺序）。正常 rosbag 的写入顺序
即接收时间顺序，因此与时间顺序基本一致；本读取器不做额外排序以保持流式与低
内存占用。

产出与 MCAP 路径完全一致：``message_encoding="ros1"`` 且 ``schema_definition``
携带 bag 内嵌的 ``ros1msg`` 定义文本，因此下游的专用转换器与通用 ROS1
解析器（``datatools.transform.ros1_parser``）都无需改动即可消费。

用法::

    from datatools.source.rosbag1_source import Ros1BagSource

    src = Ros1BagSource("data.bag")
    src.open()
    for topic in src.discover():
        print(topic.name, topic.message_count)
    src.close()
"""

from __future__ import annotations

import bisect
import bz2
import io
from datatools.lpp_log import get_logger
import struct
from dataclasses import dataclass
from typing import Dict, Iterator, List, Optional, Set, Tuple

from datatools.source.base import DataSource, RawMessage, TopicInfo

_logger = get_logger(__name__)

BAG_MAGIC = b"#ROSBAG V2.0"

_OP_MSG_DATA = 0x02
_OP_BAG_HEADER = 0x03
_OP_INDEX_DATA = 0x04
_OP_CHUNK = 0x05
_OP_CHUNK_INFO = 0x06
_OP_CONNECTION = 0x07

_OP_NAMES = {
    _OP_MSG_DATA: "MSG_DATA",
    _OP_BAG_HEADER: "BAG_HEADER",
    _OP_INDEX_DATA: "INDEX_DATA",
    _OP_CHUNK: "CHUNK",
    _OP_CHUNK_INFO: "CHUNK_INFO",
    _OP_CONNECTION: "CONNECTION",
}

#: 记录类型标记：(op, header, data 偏移, data 长度)
_Record = Tuple[int, Dict[str, bytes], int, int]


class Ros1BagError(RuntimeError):
    """ROS1 bag 容器格式错误。"""


# ═══════════════════════════════════════════════════════════
# 低层读取
# ═══════════════════════════════════════════════════════════
def is_rosbag1(path: str) -> bool:
    """文件头是否 ROS1 bag（``#ROSBAG V2.0``）。"""
    try:
        with open(path, "rb") as f:
            return f.read(len(BAG_MAGIC)) == BAG_MAGIC
    except OSError:
        return False


def _parse_fields(buf: bytes) -> Dict[str, bytes]:
    """解析 ``name=value`` 字段串（header 与 connection data 共用同一布局）。"""
    out: Dict[str, bytes] = {}
    off, total = 0, len(buf)
    while off + 4 <= total:
        flen = struct.unpack_from("<I", buf, off)[0]
        off += 4
        if off + flen > total:
            raise Ros1BagError(
                f"字段越界: len={flen} @off={off}, 段长 {total}"
            )
        name, _, value = buf[off:off + flen].partition(b"=")
        out[name.decode("utf-8", "replace")] = value
        off += flen
    return out


def _iter_records(f, end: Optional[int] = None) -> Iterator[_Record]:
    """
    顺序读取记录流，yield ``(op, header, data_off, data_len)``。

    调用方需自行 ``seek``：本生成器读取 header 后停在 data 起始处，
    并在下次迭代前跳到该记录末尾。
    """
    while True:
        pos = f.tell()
        if end is not None and pos >= end:
            return
        raw = f.read(4)
        if len(raw) < 4:
            return
        hlen = struct.unpack("<I", raw)[0]
        hbuf = f.read(hlen)
        if len(hbuf) < hlen:
            return
        raw = f.read(4)
        if len(raw) < 4:
            return
        dlen = struct.unpack("<I", raw)[0]
        header = _parse_fields(hbuf)
        op_val = header.get("op", b"\xff")
        op = op_val[0] if op_val else 0xFF
        data_off = f.tell()
        yield op, header, data_off, dlen
        f.seek(data_off + dlen)


def _u32(value: Optional[bytes], default: int = 0) -> int:
    if value is None or len(value) < 4:
        return default
    return struct.unpack_from("<I", value, 0)[0]


def _u64(value: Optional[bytes], default: int = 0) -> int:
    """64 位整数（如 chunk_pos / index_pos）。"""
    if value is None or len(value) < 8:
        return default
    return struct.unpack_from("<Q", value, 0)[0]


def _time_ns(value: Optional[bytes], default: int = 0) -> int:
    """
    时间字段 → 纳秒。

    ROS1 bag 的时间字段（``time`` / ``start_time`` / ``end_time``）并非单个
    uint64 纳秒，而是 **uint32 secs + uint32 nsecs** 两个字段（官方实现与
    rosbags 一致），此处按此组合。
    """
    if value is None or len(value) < 8:
        return default
    secs, nsecs = struct.unpack_from("<II", value, 0)
    return secs * 1_000_000_000 + nsecs


def _text(value: Optional[bytes]) -> str:
    return (value or b"").decode("utf-8", "replace")


def _decompress(raw: bytes, compression: str, uncompressed_size: int) -> bytes:
    """按 chunk 声明的压缩方式解压。"""
    if compression in ("", "none"):
        return raw
    if compression == "bz2":
        return bz2.decompress(raw)
    if compression == "lz4":
        try:
            import lz4.frame  # type: ignore
        except ImportError as exc:  # pragma: no cover - 取决环境
            raise Ros1BagError(
                "该 bag 的 chunk 使用 lz4 压缩，需安装 lz4 才能读取："
                "pip install lz4"
            ) from exc
        return lz4.frame.decompress(raw)
    raise Ros1BagError(f"不支持的 chunk 压缩方式: {compression!r}")


# ═══════════════════════════════════════════════════════════
# 连接信息
# ═══════════════════════════════════════════════════════════
@dataclass
class Ros1Connection:
    """一条 topic 的连接信息（来自 CONNECTION 记录）。"""

    conn_id: int
    topic: str
    msgtype: str
    md5sum: str = ""
    message_definition: bytes = b""
    callerid: str = ""
    latching: int = 0


# ═══════════════════════════════════════════════════════════
# 数据源
# ═══════════════════════════════════════════════════════════
class Ros1BagSource(DataSource):
    """ROS1 bag (rosbag v2.0) 数据源，纯标准库实现。"""

    def __init__(self, path: str):
        self._path = path
        self._file = None
        self._connections: Dict[int, Ros1Connection] = {}
        # 文件顺序片段：("chunk", data_off, data_len, compression, size)
        #             / ("msg", conn_id, time_ns, data_off, data_len)
        self._segments: List[tuple] = []
        self._chunk_infos: List[Tuple[int, List[Tuple[int, int]]]] = []
        # R8: chunk 时间索引 [(chunk_start_ns, chunk_end_ns, chunk_pos)]，
        # 按 start 升序（来自 CHUNK_INFO 的 start_time/end_time + chunk_pos）。
        # 顶层 MSG_DATA（未分块 bag）归入 end=+inf 的“顶层段”。
        self._chunk_times: List[Tuple[int, int, int]] = []
        self._counts: Dict[str, int] = {}
        self._opened = False
        # R8: seek 状态（一次迭代消费后失效）
        self._seek_target_ns: Optional[int] = None
        self._seek_eof = False

    # ------------------------------------------------------------------
    # 元信息
    # ------------------------------------------------------------------
    @property
    def connections(self) -> Dict[int, Ros1Connection]:
        return self._connections

    # ------------------------------------------------------------------
    # 生命周期
    # ------------------------------------------------------------------
    def open(self) -> None:
        if self._opened:
            return
        self._file = open(self._path, "rb")
        magic = self._file.readline()
        if not magic.startswith(BAG_MAGIC):
            self.close()
            raise Ros1BagError(
                f"不是 ROS1 bag v2.0 文件（文件头 {magic[:13]!r}）: {self._path}"
            )
        self._scan_top_level()
        self._compute_counts()
        self._opened = True
        _logger.info(
            "[source] Opened ROS1 bag %s: %d connections, %d segments",
            self._path, len(self._connections), len(self._segments),
        )

    def close(self) -> None:
        if self._file is not None:
            self._file.close()
        self._file = None
        self._connections.clear()
        self._segments.clear()
        self._chunk_infos.clear()
        self._chunk_times.clear()
        self._counts.clear()
        self._opened = False

    # ------------------------------------------------------------------
    # 第一遍扫描：connections / chunk 位置 / CHUNK_INFO 统计
    # ------------------------------------------------------------------
    def _scan_top_level(self) -> None:
        f = self._file
        chunk_infos: List[Tuple[int, List[Tuple[int, int]]]] = self._chunk_infos
        n_chunks = 0

        for op, header, doff, dlen in _iter_records(f, None):
            if op == _OP_CONNECTION:
                conn = self._read_connection(header, doff, dlen)
                self._connections[conn.conn_id] = conn
            elif op == _OP_CHUNK:
                compression = _text(header.get("compression")) or "none"
                usize = _u32(header.get("size"))
                self._segments.append(("chunk", doff, dlen, compression, usize))
                n_chunks += 1
            elif op == _OP_CHUNK_INFO:
                f.seek(doff)
                data = f.read(dlen)
                count = _u32(header.get("count"), len(data) // 8)
                entries: List[Tuple[int, int]] = []
                for i in range(count):
                    if (i + 1) * 8 > len(data):
                        break
                    entries.append(struct.unpack_from("<II", data, i * 8))
                chunk_infos.append((_u64(header.get("chunk_pos")), entries))
                # R8: 建 chunk 时间索引（start/end 来自 CHUNK_INFO 头部）
                self._chunk_times.append((
                    _time_ns(header.get("start_time")),
                    _time_ns(header.get("end_time")),
                    _u64(header.get("chunk_pos")),
                ))
            elif op == _OP_MSG_DATA:
                # 未分块的 bag：消息直接位于顶层
                self._segments.append((
                    "msg",
                    _u32(header.get("conn")),
                    _time_ns(header.get("time")),
                    doff,
                    dlen,
                ))
            elif op == _OP_BAG_HEADER:
                _logger.debug(
                    "[source] BAG_HEADER: conn=%d chunk=%d",
                    _u32(header.get("conn_count")), _u32(header.get("chunk_count")),
                )
            else:
                _logger.debug("[source] 忽略记录 op=0x%02x (%s)", op, _OP_NAMES.get(op, "?"))

        if not self._connections:
            _logger.warning(
                "[source] bag 顶层未发现 CONNECTION 记录，将在读取 chunk 时惰性补全"
            )
        if n_chunks and not chunk_infos:
            _logger.warning("[source] bag 缺少 CHUNK_INFO 记录，消息计数将不可用")

    def _compute_counts(self) -> None:
        """由 CHUNK_INFO 统计每 topic 消息数；顶层消息直接计数。"""
        counts: Dict[str, int] = {}
        for _, entries in self._chunk_infos:
            for conn_id, n in entries:
                conn = self._connections.get(conn_id)
                if conn is not None:
                    counts[conn.topic] = counts.get(conn.topic, 0) + n
        for seg in self._segments:
            if seg[0] == "msg":
                conn = self._connections.get(seg[1])
                if conn is not None:
                    counts[conn.topic] = counts.get(conn.topic, 0) + 1
        self._counts = counts

    def _read_connection(self, header, doff: int, dlen: int, f=None) -> Ros1Connection:
        """解析 CONNECTION 记录（header 有 conn/topic，data 有 type/definition）。"""
        f = f or self._file
        pos = f.tell()
        f.seek(doff)
        try:
            fields = _parse_fields(f.read(dlen))
        finally:
            f.seek(pos)
        return Ros1Connection(
            conn_id=_u32(header.get("conn")),
            topic=_text(header.get("topic")) or _text(fields.get("topic")),
            msgtype=_text(fields.get("type")),
            md5sum=_text(fields.get("md5sum")),
            message_definition=fields.get("message_definition", b""),
            callerid=_text(fields.get("callerid")),
            latching=int(_text(fields.get("latching")) or 0),
        )

    # ------------------------------------------------------------------
    # 发现 topic
    # ------------------------------------------------------------------
    def discover(self) -> List[TopicInfo]:
        if not self._opened:
            self.open()
        return [
            TopicInfo(
                name=conn.topic,
                schema_name=conn.msgtype,
                schema_encoding="ros1msg",
                message_count=self._counts.get(conn.topic, 0),
                schema_definition=conn.message_definition,
            )
            for conn in self._connections.values()
        ]

    # ------------------------------------------------------------------
    # D-1: 首末消息时间——CHUNK_INFO 记录自带 start_time/end_time（容器索引，
    # open() 时已读入 _chunk_times），未分块的 bag 用顶层 MSG_DATA 的时间。
    # 不解压任何 chunk、不读载荷。
    # ------------------------------------------------------------------

    def time_range_ns(self) -> Optional[Tuple[int, int]]:
        if not self._opened:
            self.open()
        starts: List[int] = []
        ends: List[int] = []
        for start_ns, end_ns, _pos in self._chunk_times:
            if start_ns > 0:
                starts.append(start_ns)
            if end_ns > 0:
                ends.append(end_ns)
        for seg in self._segments:
            if seg[0] == "msg" and seg[2] > 0:
                starts.append(seg[2])
                ends.append(seg[2])
        if not starts or not ends:
            return None
        first, last = min(starts), max(ends)
        return (first, last) if last > first else None

    # ------------------------------------------------------------------
    # 迭代消息
    # ------------------------------------------------------------------
    def iter_messages(
        self,
        topic_filter: Optional[Set[str]] = None,
        start_time_ns: Optional[int] = None,
        end_time_ns: Optional[int] = None,
        max_frames: int = -1,
    ) -> Iterator[RawMessage]:
        if not self._opened:
            self.open()

        # R8: seek_to() 设置的目标优先——从定位到的 segment 起读（跳过更早的
        # segment）；目标 segment 内更早的消息靠提升 start_time_ns 过滤掉。
        # 一次迭代消费后即失效。
        segments = self._segments
        seek_target: Optional[int] = None
        if self._seek_eof:
            return
        if self._seek_target_ns is not None:
            seek_target = self._seek_target_ns
            self._seek_target_ns = None
            segments = self._segments_after_seek(seek_target)
            # 目标 chunk 内可能含早于目标时间的消息：提升过滤下限。
            # （调用方显式给的 start_time_ns 更晚时以调用方为准）
            if start_time_ns is None or seek_target > start_time_ns:
                start_time_ns = seek_target

        emitted = 0
        for seg in segments:
            if max_frames > 0 and emitted >= max_frames:
                return

            if seg[0] == "msg":
                _, conn_id, time_ns, doff, dlen = seg
                self._file.seek(doff)
                raw = self._file.read(dlen)
                msg = self._make_raw(conn_id, time_ns, raw, topic_filter,
                                     start_time_ns, end_time_ns)
                if msg is not None:
                    yield msg
                    emitted += 1
                continue

            _, doff, dlen, compression, usize = seg
            self._file.seek(doff)
            payload = _decompress(self._file.read(dlen), compression, usize)
            for msg in self._iter_chunk(payload, topic_filter,
                                        start_time_ns, end_time_ns):
                if max_frames > 0 and emitted >= max_frames:
                    return
                yield msg
                emitted += 1

    def _segments_after_seek(self, target_ns: int) -> List[tuple]:
        """R8: 返回从目标时间所在 segment 起的片段列表。

        chunk 用 _chunk_times 二分定位；未命中（无索引的未分块 bag）返回
        全部 segments，靠 start_time_ns 过滤兜底（退化为线性，正确性不变）。
        """
        if not self._chunk_times:
            return self._segments
        # 找最后一个 start_time <= target 的 chunk；目标时间落在其 [start, end]
        # 内或之前（chunk 边界按时间排序，顺序块的语义即如此）
        starts = [ct[0] for ct in self._chunk_times]
        i = bisect.bisect_right(starts, target_ns) - 1
        if i < 0:
            # 目标早于所有 chunk：从头读（代价可忽略——目标本来就接近起点）
            return self._segments
        chunk_pos = self._chunk_times[i][2]
        for idx, seg in enumerate(self._segments):
            if seg[0] == "chunk" and seg[1] == chunk_pos:
                return self._segments[idx:]
        return self._segments

    # ------------------------------------------------------------------
    # 真 seek（R8）：CHUNK_INFO 的 start/end_time + chunk_pos 构成时间索引，
    # bisect 定位目标 chunk；未分块 bag 无索引，退化为线性过滤。
    # ------------------------------------------------------------------

    def supports_seek(self) -> bool:
        return True

    def seek_to(self, timestamp_ns: int) -> bool:
        """定位到 timestamp_ns 的下一条消息（按消息录制时间）。

        记录目标时间；下一次 iter_messages() 从目标 chunk 起读，并用
        start_time_ns 过滤掉 chunk 内更早的消息。目标晚于全部数据时
        置 EOF 标记（下次迭代为空）。
        """
        if not self._opened:
            self.open()
        if not self._chunk_times:
            # 未分块 bag：没有 chunk 级索引，无法跳读——但不报错，
            # 记目标时间让迭代线性走到位（正确性优先于速度）。
            self._seek_target_ns = int(timestamp_ns)
            self._seek_eof = False
            return True
        last_end = max(ct[1] for ct in self._chunk_times)
        if timestamp_ns > last_end:
            self._seek_target_ns = None
            self._seek_eof = True
            return True
        self._seek_target_ns = int(timestamp_ns)
        self._seek_eof = False
        return True

    def _iter_chunk(
        self,
        payload: bytes,
        topic_filter: Optional[Set[str]],
        start_time_ns: Optional[int],
        end_time_ns: Optional[int],
    ) -> Iterator[RawMessage]:
        """解析 chunk 内部的记录流（CONNECTION + MSG_DATA）。"""
        with io.BytesIO(payload) as chunk:
            for op, header, doff, dlen in _iter_records(chunk, None):
                if op == _OP_CONNECTION:
                    conn = self._read_connection(header, doff, dlen, chunk)
                    self._connections[conn.conn_id] = conn
                elif op == _OP_MSG_DATA:
                    chunk.seek(doff)
                    msg = self._make_raw(
                        _u32(header.get("conn")), _time_ns(header.get("time")),
                        chunk.read(dlen), topic_filter, start_time_ns, end_time_ns,
                    )
                    if msg is not None:
                        yield msg

    def _make_raw(
        self,
        conn_id: int,
        time_ns: int,
        data: bytes,
        topic_filter: Optional[Set[str]],
        start_time_ns: Optional[int],
        end_time_ns: Optional[int],
    ) -> Optional[RawMessage]:
        conn = self._connections.get(conn_id)
        if conn is None:
            _logger.warning("[source] 未知连接号 %d，跳过该消息", conn_id)
            return None
        if topic_filter is not None and conn.topic not in topic_filter:
            return None
        if start_time_ns is not None and time_ns < start_time_ns:
            return None
        if end_time_ns is not None and time_ns > end_time_ns:
            return None
        return RawMessage(
            topic=conn.topic,
            schema_name=conn.msgtype,
            timestamp_ns=time_ns,
            log_time_ns=time_ns,
            data=data,
            message_encoding="ros1",
            schema_definition=conn.message_definition,
        )
