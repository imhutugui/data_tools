"""
datatools.source.rosbag2_source — rosbag2 旧版 SQLite (``.db3``) 容器数据源。

rosbag2 在 Foxy / Galactic 时代默认用 SQLite 存储插件，产物是单个 ``.db3``
文件（Humble 之后默认改成 MCAP，但仍可用 ``--storage sqlite`` 录出 db3）。
本模块用标准库 ``sqlite3`` 直接读，不依赖 ROS2 环境。

表结构（两种年代都要兼容）::

    CREATE TABLE topics (
        id                    INTEGER PRIMARY KEY,
        name                  TEXT NOT NULL,
        type                  TEXT NOT NULL,
        serialization_format  TEXT NOT NULL,          -- "cdr"
        offered_qos_profiles  TEXT                    -- 新版才有
    );
    CREATE TABLE messages (
        id        INTEGER PRIMARY KEY,
        topic_id  INTEGER NOT NULL,
        timestamp INTEGER NOT NULL,                   -- 纳秒，自 epoch
        data      BLOB NOT NULL,
        encoding  TEXT                                -- 新版才有
    );

⚠️ 与 MCAP 的关键差异：**db3 里没有消息定义文本**（只有 type 名，如
``sensor_msgs/msg/Imu``），所以 :attr:`TopicInfo.schema_definition` 恒为
``b""``，schema_encoding 记为 ``"ros2msg"`` 只表示"按类型名解析"。
需要真正解码的下游得自己按 type 名拿 .msg 定义（见
``datatools.transform.registry`` 与 ``proto/interfaces``）。

用法::

    from datatools.source import RosbagSource

    src = RosbagSource("data.db3")   # 自动嗅探到 sqlite 容器
    src.open()
    topics = src.discover()
    for raw in src.iter_messages():
        ...
    src.close()
"""

from __future__ import annotations

from datatools.lpp_log import get_logger
import os
import sqlite3
from typing import Dict, Iterator, List, Optional, Set, Tuple

from datatools.source.base import DataSource, RawMessage, TopicInfo

_logger = get_logger(__name__)

# SQLite 文件头，用于容器嗅探（与 rosbag_source._SQLITE_MAGIC 一致）
DB3_MAGIC = b"SQLite format 3\x00"


class Ros2BagError(RuntimeError):
    """rosbag2 SQLite 容器读取失败。"""


def is_rosbag2_sqlite(path: str) -> bool:
    """判断 path 是否是 SQLite 容器（rosbag2 旧版 .db3）。"""
    try:
        with open(path, "rb") as f:
            return f.read(len(DB3_MAGIC)) == DB3_MAGIC
    except OSError:
        return False


class Ros2BagSource(DataSource):
    """rosbag2 SQLite (.db3) 数据源，纯标准库实现。"""

    def __init__(self, path: str):
        self._path = path
        self._conn: Optional[sqlite3.Connection] = None
        # topic_id -> (name, type, serialization_format)
        self._topics: Dict[int, tuple] = {}
        self._counts: Dict[int, int] = {}
        self._has_encoding_col = False  # 新版 messages 表才有 encoding 列
        self._opened = False
        self._seek_start_ns: Optional[int] = None   # R8: seek 目标

    # ------------------------------------------------------------------
    # 生命周期
    # ------------------------------------------------------------------
    def open(self) -> None:
        if self._opened:
            return
        if not os.path.isfile(self._path):
            raise Ros2BagError(f"不是文件（rosbag2 目录形式暂不支持）: {self._path}")
        with open(self._path, "rb") as f:
            if f.read(len(DB3_MAGIC)) != DB3_MAGIC:
                raise Ros2BagError(
                    f"不是 SQLite 容器（文件头非 SQLite format 3）: {self._path}"
                )

        # 只读打开：uri + mode=ro，避免误改录制数据，也不锁文件
        self._conn = sqlite3.connect(f"file:{self._path}?mode=ro", uri=True)
        try:
            self._load_topics()
            self._load_counts()
        except sqlite3.Error as e:
            self.close()
            raise Ros2BagError(
                f"不是 rosbag2 SQLite 容器（缺 topics/messages 表）: {self._path} [{e}]"
            ) from e
        self._opened = True
        _logger.info("[source] Opened rosbag2 db3 %s: %d topics, %d messages",
                     self._path, len(self._topics), sum(self._counts.values()))

    def close(self) -> None:
        if self._conn is not None:
            self._conn.close()
        self._conn = None
        self._topics.clear()
        self._counts.clear()
        self._opened = False
        self._seek_start_ns = None   # R8: seek 目标（iter_messages() 消费）

    # ------------------------------------------------------------------
    # 真 seek（R8）：db3 是 SQLite，WHERE timestamp >= ? 即随机访问
    # ------------------------------------------------------------------

    def supports_seek(self) -> bool:
        return True

    def seek_to(self, timestamp_ns: int) -> bool:
        """定位到 timestamp_ns 的下一条消息（SQL 索引级，O(log n)）。"""
        self._check_open()
        self._seek_start_ns = int(timestamp_ns)
        return True

    # ------------------------------------------------------------------
    # 元信息加载
    # ------------------------------------------------------------------
    def _load_topics(self) -> None:
        cur = self._conn.execute(
            "SELECT id, name, type, serialization_format FROM topics ORDER BY id"
        )
        for tid, name, type_, ser in cur.fetchall():
            self._topics[int(tid)] = (name, type_, ser or "cdr")
        # 新版 schema 多了 encoding 列；没有就按 serialization_format 走
        cols = {r[1] for r in self._conn.execute("PRAGMA table_info(messages)")}
        self._has_encoding_col = "encoding" in cols

    def _load_counts(self) -> None:
        cur = self._conn.execute(
            "SELECT topic_id, COUNT(*) FROM messages GROUP BY topic_id"
        )
        self._counts = {int(t): int(c) for t, c in cur.fetchall()}

    # ------------------------------------------------------------------
    # DataSource 接口
    # ------------------------------------------------------------------
    def discover(self) -> List[TopicInfo]:
        self._check_open()
        out: List[TopicInfo] = []
        for tid, (name, type_, ser) in self._topics.items():
            out.append(
                TopicInfo(
                    name=name,
                    schema_name=type_,
                    schema_encoding="ros2msg",
                    message_count=self._counts.get(tid, 0),
                    schema_definition=b"",  # db3 不含消息定义文本
                )
            )
        out.sort(key=lambda t: t.name)
        return out

    # ------------------------------------------------------------------
    # D-1: 首末消息时间。SQLite 直接聚合 timestamp 列——不回读 data BLOB
    # （大载荷在 overflow 页，聚合只取行首前缀），百 MB 级文件实测秒级。
    # ------------------------------------------------------------------

    def time_range_ns(self) -> Optional[Tuple[int, int]]:
        self._check_open()
        try:
            row = self._conn.execute(
                "SELECT MIN(timestamp), MAX(timestamp) FROM messages"
            ).fetchone()
        except sqlite3.Error as e:
            _logger.warning("[source] db3 时间范围读取失败: %s", e)
            return None
        if not row or row[0] is None or row[1] is None:
            return None
        first, last = int(row[0]), int(row[1])
        return (first, last) if last > first else None

    def iter_messages(
        self,
        topic_filter: Optional[Set[str]] = None,
        start_time_ns: Optional[int] = None,
        end_time_ns: Optional[int] = None,
        max_frames: int = -1,
    ) -> Iterator[RawMessage]:
        self._check_open()
        # R8: seek_to() 设置的目标优先（一次迭代消费后即失效）
        if self._seek_start_ns is not None:
            start_time_ns = self._seek_start_ns
            self._seek_start_ns = None
        enc_col = ", m.encoding" if self._has_encoding_col else ""
        sql = (
            "SELECT t.name, t.type, t.serialization_format, m.timestamp, m.data"
            f"{enc_col} "
            "FROM messages m JOIN topics t ON t.id = m.topic_id"
        )
        where: List[str] = []
        args: List[object] = []
        if topic_filter:
            where.append(f"t.name IN ({','.join('?' * len(topic_filter))})")
            args.extend(topic_filter)
        if start_time_ns is not None:
            where.append("m.timestamp >= ?")
            args.append(int(start_time_ns))
        if end_time_ns is not None:
            where.append("m.timestamp <= ?")
            args.append(int(end_time_ns))
        if where:
            sql += " WHERE " + " AND ".join(where)
        # 按时间排序；同时间戳用 id 兜底，保证顺序稳定可复现
        sql += " ORDER BY m.timestamp, m.id"
        if max_frames is not None and max_frames >= 0:
            sql += " LIMIT ?"
            args.append(int(max_frames))

        cur = self._conn.execute(sql, args)
        while True:
            rows = cur.fetchmany(256)
            if not rows:
                break
            for row in rows:
                name, type_, ser, ts_ns, data = row[0], row[1], row[2], row[3], row[4]
                # 新版表有 encoding 列时用列值，否则用 topic 的 serialization_format
                encoding = (row[5] or ser or "cdr") if self._has_encoding_col \
                    else (ser or "cdr")
                yield RawMessage(
                    topic=name,
                    schema_name=type_,
                    timestamp_ns=int(ts_ns),
                    log_time_ns=int(ts_ns),  # db3 没有独立的 log time
                    data=bytes(data),
                    message_encoding=encoding,
                    schema_definition=b"",
                )

    # ------------------------------------------------------------------
    def _check_open(self) -> None:
        if not self._opened or self._conn is None:
            raise Ros2BagError("数据源未打开（先调用 open()）")
