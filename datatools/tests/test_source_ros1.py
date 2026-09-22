#!/usr/bin/env python3
"""
datatools 数据源 ROS1 集成测试。

验证：
  * McapSource.discover() 返回带 schema_definition 的 TopicInfo
  * iter_messages() 的 RawMessage 携带 schema_definition / message_encoding
  * 通用解析器可直接用 RawMessage 内嵌定义反序列化
  * CLI `list --definitions` 与 `topic` 能打印定义文本

用法::

    python -m datatools.tests.test_source_ros1
    python datatools/tests/test_source_ros1.py

退出码 0 = 通过，1 = 失败。
"""

from __future__ import annotations

import argparse
import contextlib
import io
import json
import os
import struct
import sys
import tempfile
from typing import List

_PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _PROJECT_ROOT not in sys.path:
    sys.path.insert(0, _PROJECT_ROOT)

from datatools.source.mcap_source import McapSource
from datatools.transform.ros1_parser import Ros1Schema
from datatools import cli


_DEFINITION = """\
uint32 a
float32[2] b
string s
"""
_ROOT_TYPE = "my_pkg/Simple"


def _pack() -> bytes:
    s = "x".encode("utf-8")
    return struct.pack("<I", 42) + struct.pack("<2f", 1.5, 2.5) + struct.pack("<I", len(s)) + s


def _create_mcap(path: str, n: int = 2) -> None:
    from mcap.writer import Writer
    data = _pack()
    with open(path, "wb") as f:
        w = Writer(f)
        w.start()
        sid = w.register_schema(name=_ROOT_TYPE, encoding="ros1msg",
                                data=_DEFINITION.encode("utf-8"))
        cid = w.register_channel(topic="/simple", message_encoding="ros1", schema_id=sid)
        for i in range(n):
            w.add_message(channel_id=cid,
                          log_time=(1700000000 + i) * 1_000_000_000,
                          publish_time=(1700000000 + i) * 1_000_000_000,
                          data=data)
        w.finish()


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


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    print("=" * 64)
    print("  datatools source ROS1 integration test")
    print("=" * 64)
    check = _Checker()

    tmp = tempfile.NamedTemporaryFile(suffix=".mcap", delete=False)
    tmp.close()
    path = tmp.name
    try:
        _create_mcap(path, n=2)

        # --- discover ---
        src = McapSource(path)
        src.open()
        topics = src.discover()
        check.check("discover: 1 topic", len(topics) == 1, str([t.name for t in topics]))
        t = topics[0]
        check.check("discover: topic 名", t.name == "/simple", t.name)
        check.check("discover: schema 名", t.schema_name == _ROOT_TYPE, t.schema_name)
        check.check("discover: message_encoding=='ros1'", t.schema_encoding == "ros1", t.schema_encoding)
        check.check("discover: 携带定义文本",
                    t.schema_definition.decode() == _DEFINITION,
                    repr(t.schema_definition[:40]))
        check.check("discover: message_count==2", t.message_count == 2, str(t.message_count))

        # --- iter_messages + generic parse ---
        raws = list(src.iter_messages())
        check.check("iter: 2 条消息", len(raws) == 2, str(len(raws)))
        raw = raws[0]
        check.check("iter: RawMessage.message_encoding", raw.message_encoding == "ros1")
        check.check("iter: RawMessage.schema_definition",
                    raw.schema_definition.decode() == _DEFINITION)
        msg = Ros1Schema(raw.schema_definition.decode(), root_type=raw.schema_name).deserialize(raw.data)
        check.check("generic parse: a==42", msg["a"] == 42, str(msg.get("a")))
        check.check("generic parse: b==[1.5,2.5]", msg["b"] == [1.5, 2.5], str(msg.get("b")))
        check.check("generic parse: s=='x'", msg["s"] == "x", repr(msg.get("s")))
        src.close()

        # --- CLI: list --definitions ---
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            cli._cmd_list(path, None, True)
        out = buf.getvalue()
        check.check("cli list --definitions: 含 topic 行", "/simple" in out)
        check.check("cli list --definitions: 含定义文本", "float32[2] b" in out, out[-200:])

        # --- CLI: topic ---
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            cli._cmd_topic(path, "/simple", False)
        out = buf.getvalue()
        check.check("cli topic: 显示 message", _ROOT_TYPE in out)
        check.check("cli topic: 显示定义", "float32[2] b" in out)

        # --- CLI: topic --no-definition ---
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            cli._cmd_topic(path, "/simple", True)
        out = buf.getvalue()
        check.check("cli topic --no-definition: 不显示定义", "float32[2] b" not in out)
        check.check("cli topic --no-definition: 仍显示元信息", "message_count   : 2" in out, out)

        # --- CLI: decode（通用解析器） ---
        ns = argparse.Namespace(file=path, topic="/simple", count=1, skip=0,
                                json=False, full=False, max_list=3)
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            cli._cmd_decode(ns)
        out = buf.getvalue()
        check.check("cli decode: 含 topic", "/simple" in out)
        check.check("cli decode: a==42", '"a": 42' in out, out[-200:])
        check.check("cli decode: s=='x'", '"s": "x"' in out)

        # --- CLI: decode --json --full ---
        ns = argparse.Namespace(file=path, topic=None, count=1, skip=0,
                                json=True, full=True, max_list=3)
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            cli._cmd_decode(ns)
        recs = [json.loads(l) for l in buf.getvalue().splitlines()
                if l.strip().startswith("{")]
        check.check("cli decode --json: 1 条记录", len(recs) == 1, str(len(recs)))
        if recs:
            r = recs[0]
            check.check("cli decode --json: kind==ros1", r.get("kind") == "ros1", str(r.get("kind")))
            check.check("cli decode --json: a==42", r["message_fields"].get("a") == 42)
            check.check("cli decode --json: b==[1.5,2.5]", r["message_fields"].get("b") == [1.5, 2.5])
    finally:
        try:
            os.unlink(path)
        except OSError:
            pass

    print("-" * 64)
    if check.failures:
        print(f"❌ FAILED: {len(check.failures)} check(s)")
        return 1
    print("✅ ALL SOURCE ROS1 TESTS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
