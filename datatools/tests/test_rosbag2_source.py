#!/usr/bin/env python3
"""
datatools rosbag2 旧版 SQLite (``.db3``) 数据源测试。

用**合成 db3**（sqlite3 建表插入）验证 :class:`Ros2BagSource`：

  * 容器嗅探 / :class:`RosbagSource` 委托
  * discover()：topic、类型、消息计数、schema_definition 恒空（db3 不含定义文本）
  * iter_messages()：payload 字节、纳秒时间戳、message_encoding
  * 两种年代的表结构（有无 ``messages.encoding`` 列）
  * topic_filter / start_time_ns / end_time_ns / max_frames 过滤
  * 非 db3 文件的报错
  * CLI：list / topic

用法::

    python -m datatools.tests.test_rosbag2_source
    python datatools/tests/test_rosbag2_source.py

退出码 0 = 通过，1 = 失败。
"""

from __future__ import annotations

import contextlib
import io
import os
import sqlite3
import sys
import tempfile
from typing import List

_PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _PROJECT_ROOT not in sys.path:
    sys.path.insert(0, _PROJECT_ROOT)

from datatools import cli
from datatools.source.rosbag2_source import Ros2BagError, Ros2BagSource, is_rosbag2_sqlite
from datatools.source.rosbag_source import RosbagSource


# ═══════════════════════════════════════════════════════════
# 合成 db3 构造
# ═══════════════════════════════════════════════════════════
_IMU_TOPIC = "/imu"
_IMU_TYPE = "sensor_msgs/msg/Imu"
_ODOM_TOPIC = "/odom"
_ODOM_TYPE = "nav_msgs/msg/Odometry"
_T0 = 1_700_000_000_000_000_000  # 纳秒基准


def _create_db3(path: str, *, new_schema: bool = False,
                n_imu: int = 5, n_odom: int = 3) -> None:
    """建一个 rosbag2 SQLite 容器。

    new_schema=True 时给 messages 表加 encoding 列（Humble+ 的写法）。
    """
    conn = sqlite3.connect(path)
    try:
        conn.execute(
            "CREATE TABLE topics ("
            "  id INTEGER PRIMARY KEY,"
            "  name TEXT NOT NULL,"
            "  type TEXT NOT NULL,"
            "  serialization_format TEXT NOT NULL,"
            "  offered_qos_profiles TEXT NOT NULL)"
        )
        conn.execute(
            "CREATE TABLE messages ("
            "  id INTEGER PRIMARY KEY,"
            "  topic_id INTEGER NOT NULL,"
            "  timestamp INTEGER NOT NULL,"
            "  data BLOB NOT NULL)"
        )
        if new_schema:
            conn.execute("ALTER TABLE messages ADD COLUMN encoding TEXT")

        conn.execute(
            "INSERT INTO topics (id, name, type, serialization_format, "
            "offered_qos_profiles) VALUES (1, ?, ?, 'cdr', '')",
            (_IMU_TOPIC, _IMU_TYPE),
        )
        conn.execute(
            "INSERT INTO topics (id, name, type, serialization_format, "
            "offered_qos_profiles) VALUES (2, ?, ?, 'cdr', '')",
            (_ODOM_TOPIC, _ODOM_TYPE),
        )

        rows = []
        msg_id = 0
        # 故意交错时间戳：验证 ORDER BY 是按时间而非 topic 分组
        for i in range(n_imu):
            msg_id += 1
            rows.append((msg_id, 1, _T0 + i * 1_000_000, f"imu-{i:03d}".encode()))
        for i in range(n_odom):
            msg_id += 1
            rows.append((msg_id, 2, _T0 + i * 500_000, f"odom-{i:03d}".encode()))

        if new_schema:
            conn.executemany(
                "INSERT INTO messages (id, topic_id, timestamp, data, encoding) "
                "VALUES (?, ?, ?, ?, 'cdr')", rows)
        else:
            conn.executemany(
                "INSERT INTO messages (id, topic_id, timestamp, data) "
                "VALUES (?, ?, ?, ?)", rows)
        conn.commit()
    finally:
        conn.close()


# ═══════════════════════════════════════════════════════════
class _Checker:
    def __init__(self) -> None:
        self.failures: List[str] = []

    def check(self, name: str, cond: bool, detail: str = "") -> None:
        if cond:
            print(f"    OK   {name}")
        else:
            msg = f"    FAIL {name}" + (f"  ({detail})" if detail else "")
            print(msg)
            self.failures.append(msg)


def _tmp(suffix: str) -> str:
    fd, path = tempfile.mkstemp(suffix=suffix)
    os.close(fd)
    return path


# ═══════════════════════════════════════════════════════════
# 各项测试
# ═══════════════════════════════════════════════════════════
def _test_container_detection(check: _Checker, db3: str, not_db3: str) -> None:
    print("\n[1] 容器嗅探与委托")
    check.check("is_rosbag2_sqlite(db3)", is_rosbag2_sqlite(db3) is True)
    check.check("is_rosbag2_sqlite(非 db3)", is_rosbag2_sqlite(not_db3) is False)

    src = RosbagSource(db3)
    check.check("RosbagSource 委托到 sqlite", src.format == "sqlite", src.format)

    src_bad = RosbagSource(not_db3)
    check.check("非 db3 落到 mcap 回退", src_bad.format == "mcap", src_bad.format)

    # 直接构造 Ros2BagSource 打开非 SQLite 文件要报错，不能静默
    bad = Ros2BagSource(not_db3)
    raised = False
    try:
        bad.open()
    except Ros2BagError:
        raised = True
    finally:
        bad.close()
    check.check("非 SQLite 打开抛 Ros2BagError", raised)

    # 是 SQLite 但不是 rosbag2（缺表）也要报错
    plain = _tmp(".db3")
    try:
        c = sqlite3.connect(plain)
        c.execute("CREATE TABLE unrelated (x INTEGER)")
        c.commit()
        c.close()
        s = Ros2BagSource(plain)
        raised2 = False
        try:
            s.open()
        except Ros2BagError:
            raised2 = True
        finally:
            s.close()
        check.check("SQLite 但缺 topics 表 → 报错", raised2)
    finally:
        try:
            os.unlink(plain)
        except OSError:
            pass


def _test_discover(check: _Checker, db3: str) -> None:
    print("\n[2] discover()")
    src = Ros2BagSource(db3)
    src.open()
    try:
        topics = src.discover()
        check.check("2 个 topic", len(topics) == 2, str([t.name for t in topics]))
        by_name = {t.name: t for t in topics}
        imu = by_name.get(_IMU_TOPIC)
        check.check("imu topic 存在", imu is not None)
        if imu:
            check.check("imu schema_name", imu.schema_name == _IMU_TYPE, imu.schema_name)
            check.check("imu message_count=5", imu.message_count == 5, str(imu.message_count))
            check.check("schema_encoding=ros2msg", imu.schema_encoding == "ros2msg",
                        imu.schema_encoding)
            # db3 不含消息定义文本，这里必须为空而不是瞎填
            check.check("schema_definition 为空", imu.schema_definition == b"",
                        repr(imu.schema_definition))
        odom = by_name.get(_ODOM_TOPIC)
        check.check("odom message_count=3", odom is not None and odom.message_count == 3)
    finally:
        src.close()


def _test_iter_messages(check: _Checker, db3: str) -> None:
    print("\n[3] iter_messages()")
    src = Ros2BagSource(db3)
    src.open()
    try:
        msgs = list(src.iter_messages())
        check.check("共 8 条", len(msgs) == 8, str(len(msgs)))

        imus = [m for m in msgs if m.topic == _IMU_TOPIC]
        check.check("imu 5 条", len(imus) == 5, str(len(imus)))
        if imus:
            check.check("首条 payload", imus[0].data == b"imu-000", repr(imus[0].data))
            check.check("末条 payload", imus[-1].data == b"imu-004", repr(imus[-1].data))
            check.check("首条时间戳", imus[0].timestamp_ns == _T0, str(imus[0].timestamp_ns))
            check.check("时间戳递增", imus[-1].timestamp_ns == _T0 + 4_000_000,
                        str(imus[-1].timestamp_ns))
            check.check("log_time == timestamp",
                        imus[0].log_time_ns == imus[0].timestamp_ns)
            check.check("message_encoding=cdr", imus[0].message_encoding == "cdr",
                        imus[0].message_encoding)
            check.check("schema_name", imus[0].schema_name == _IMU_TYPE)

        # 全量顺序必须按时间排，而不是先 imu 后 odom 的 topic 分组顺序
        ts = [m.timestamp_ns for m in msgs]
        check.check("全局按时间有序", ts == sorted(ts), str(ts))
    finally:
        src.close()


def _test_filters(check: _Checker, db3: str) -> None:
    print("\n[4] 过滤")
    src = Ros2BagSource(db3)
    src.open()
    try:
        only_imu = list(src.iter_messages(topic_filter={_IMU_TOPIC}))
        check.check("topic_filter 只剩 imu", len(only_imu) == 5 and
                    all(m.topic == _IMU_TOPIC for m in only_imu), str(len(only_imu)))

        two = list(src.iter_messages(topic_filter={_IMU_TOPIC, _ODOM_TOPIC}))
        check.check("topic_filter 两个 topic", len(two) == 8, str(len(two)))

        none = list(src.iter_messages(topic_filter={"/nonexistent"}))
        check.check("topic_filter 无匹配", len(none) == 0, str(len(none)))

        win = list(src.iter_messages(start_time_ns=_T0 + 1_000_000,
                                     end_time_ns=_T0 + 2_000_000))
        check.check("时间窗过滤", all(_T0 + 1_000_000 <= m.timestamp_ns <= _T0 + 2_000_000
                                     for m in win) and len(win) > 0, str(len(win)))

        three = list(src.iter_messages(max_frames=3))
        check.check("max_frames=3", len(three) == 3, str(len(three)))
    finally:
        src.close()


def _test_new_schema(check: _Checker) -> None:
    print("\n[5] 新版表结构（messages.encoding 列）")
    path = _tmp(".db3")
    try:
        _create_db3(path, new_schema=True)
        src = Ros2BagSource(path)
        src.open()
        try:
            check.check("识别到 encoding 列", src._has_encoding_col is True)
            msgs = list(src.iter_messages())
            check.check("仍读出 8 条", len(msgs) == 8, str(len(msgs)))
            check.check("encoding 取自列值",
                        bool(msgs) and msgs[0].message_encoding == "cdr",
                        msgs[0].message_encoding if msgs else "")
            check.check("discover 正常", len(src.discover()) == 2)
        finally:
            src.close()
    finally:
        try:
            os.unlink(path)
        except OSError:
            pass


def _test_cli(check: _Checker, db3: str) -> None:
    print("\n[6] CLI：list / topic")
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        cli._cmd_list(db3, None, False)
    out = buf.getvalue()
    check.check("cli list: 列出 imu", _IMU_TOPIC in out, out[:200])
    check.check("cli list: 列出 odom", _ODOM_TOPIC in out, out[:200])

    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        cli._cmd_topic(db3, _IMU_TOPIC, False)
    out = buf.getvalue()
    check.check("cli topic: 显示类型", _IMU_TYPE in out, out[:200])
    check.check("cli topic: message_count=5", "5" in out, out[:200])


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    print("=" * 64)
    print("  datatools rosbag2 SQLite (.db3) 数据源测试")
    print("=" * 64)

    db3 = _tmp(".db3")
    not_db3 = _tmp(".txt")
    try:
        _create_db3(db3)
        with open(not_db3, "wb") as f:
            f.write(b"this is not a db3\n")

        check = _Checker()
        _test_container_detection(check, db3, not_db3)
        _test_discover(check, db3)
        _test_iter_messages(check, db3)
        _test_filters(check, db3)
        _test_new_schema(check)
        _test_cli(check, db3)
    finally:
        for p in (db3, not_db3):
            try:
                os.unlink(p)
            except OSError:
                pass

    print("-" * 64)
    if check.failures:
        print(f"❌ FAILED: {len(check.failures)} check(s)")
        return 1
    print("✅ ALL ROSBAG2 SQLITE SOURCE TESTS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
