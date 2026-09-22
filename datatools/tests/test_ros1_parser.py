#!/usr/bin/env python3
"""
datatools 通用 ROS1 解析器测试。

两部分：
  1) 合成定义 + 合成字节：覆盖基础类型、定长/变长/有界数组、字符串、time、
     常量、嵌套消息、消息数组、Header。
  2) 真实数据（可选）：从 231224-B3.mcap 的 ros1msg schema 定义解析首帧
     CustomMsg 与首条 Imu，校验结构自洽（无文件则跳过）。

用法::

    python -m datatools.tests.test_ros1_parser
    python datatools/tests/test_ros1_parser.py

退出码 0 = 通过，1 = 失败。
"""

from __future__ import annotations

import os
import struct
import sys
from typing import Any, Dict, List

_PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _PROJECT_ROOT not in sys.path:
    sys.path.insert(0, _PROJECT_ROOT)

from datatools.transform.ros1_parser import Ros1Schema, deserialize_ros1


# ═══════════════════════════════════════════════════════════
# 合成定义
# ═══════════════════════════════════════════════════════════
_DEFINITION = """\
# synthetic test message
std_msgs/Header header
uint8 MODE=7
string GREETING=hi there
float64 SCALE=1.5
string label
int32 count
float32[3] fixed_vec
uint16[] var_nums
uint8[<=3] bounded_nums
Nested nested
Nested[] nesteds
float64[] scales
time stamp

================================================================================
MSG: std_msgs/Header
uint32 seq
time stamp
string frame_id

================================================================================
MSG: my_pkg/Nested
bool flag
string name
float64[2] pair
"""


def _pack_string(s: str) -> bytes:
    b = s.encode("utf-8")
    return struct.pack("<I", len(b)) + b


def _pack_nested(flag: bool, name: str, pair: List[float]) -> bytes:
    return struct.pack("<B", 1 if flag else 0) + _pack_string(name) + struct.pack("<2d", *pair)


def _build_expected_data() -> bytes:
    out = bytearray()
    # Header
    out += struct.pack("<I", 5)                 # seq
    out += struct.pack("<II", 10, 20)           # stamp.secs, nsecs
    out += _pack_string("world")                # frame_id
    # 主消息字段（常量 MODE/GREETING/SCALE 不序列化）
    out += _pack_string("hello")                # label
    out += struct.pack("<i", -3)                # count
    out += struct.pack("<3f", 1.0, 2.0, 3.0)    # fixed_vec
    out += struct.pack("<I", 3) + struct.pack("<3H", 10, 20, 30)   # var_nums
    out += struct.pack("<I", 2) + struct.pack("<2B", 7, 8)         # bounded_nums
    out += _pack_nested(True, "n", [4.5, 5.5])                     # nested
    out += struct.pack("<I", 2)                                    # nesteds[]
    out += _pack_nested(False, "a", [1.0, 2.0])
    out += _pack_nested(True, "b", [3.0, 4.0])
    out += struct.pack("<I", 2) + struct.pack("<2d", 0.1, 0.2)     # scales
    out += struct.pack("<II", 100, 200)                            # stamp
    return bytes(out)


_EXPECTED: Dict[str, Any] = {
    "header": {"seq": 5, "stamp": {"secs": 10, "nsecs": 20}, "frame_id": "world"},
    "MODE": 7,
    "GREETING": "hi there",
    "SCALE": 1.5,
    "label": "hello",
    "count": -3,
    "fixed_vec": [1.0, 2.0, 3.0],
    "var_nums": [10, 20, 30],
    "bounded_nums": [7, 8],
    "nested": {"flag": True, "name": "n", "pair": [4.5, 5.5]},
    "nesteds": [
        {"flag": False, "name": "a", "pair": [1.0, 2.0]},
        {"flag": True, "name": "b", "pair": [3.0, 4.0]},
    ],
    "scales": [0.1, 0.2],
    "stamp": {"secs": 100, "nsecs": 200},
}


# ═══════════════════════════════════════════════════════════
# 检查器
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


def _deep_eq(a: Any, b: Any, eps: float = 1e-9) -> bool:
    if isinstance(a, float) and isinstance(b, float):
        return abs(a - b) <= eps
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(_deep_eq(a[k], b[k]) for k in a)
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(_deep_eq(x, y) for x, y in zip(a, b))
    if isinstance(a, bool) or isinstance(b, bool):
        return a == b
    return a == b


# ═══════════════════════════════════════════════════════════
# 用例 1：合成
# ═══════════════════════════════════════════════════════════
def test_synthetic(check: _Checker) -> None:
    print("  [合成定义：全特性覆盖]")
    data = _build_expected_data()
    schema = Ros1Schema(_DEFINITION, root_type="my_pkg/TestMsg")
    msg = schema.deserialize(data)

    check.check("字段集合与顺序", list(msg.keys()) == list(_EXPECTED.keys()),
                f"got={list(msg.keys())}")
    check.check("整体深度相等", _deep_eq(msg, _EXPECTED),
                f"\n got={msg}\n want={_EXPECTED}")

    # 逐项（便于定位失败）
    for k, want in _EXPECTED.items():
        check.check(f"{k}", _deep_eq(msg.get(k), want), f"got={msg.get(k)!r} want={want!r}")

    # 边界：截断数据应报错而非静默错误
    try:
        schema.deserialize(data[:20])
        check.check("截断数据应抛异常", False, "未抛异常")
    except Exception:
        check.check("截断数据应抛异常", True)

    # 便捷函数等价
    msg2 = deserialize_ros1(_DEFINITION, data, root_type="my_pkg/TestMsg")
    check.check("deserialize_ros1 便捷函数等价", _deep_eq(msg2, _EXPECTED))


# ═══════════════════════════════════════════════════════════
# 用例 2：真实数据（可选）
# ═══════════════════════════════════════════════════════════
_MCAP = os.environ.get("DATATOOLS_MCAP_FILE", r"E:\dataset\wuqiong_EDU\231224-B3.mcap")


def _load_schemas(path: str) -> Dict[str, bytes]:
    from mcap.reader import make_reader
    with open(path, "rb") as f:
        reader = make_reader(f)
        out: Dict[str, bytes] = {}
        for schema, _ch, _msg in reader.iter_messages():
            if schema and schema.name not in out:
                out[schema.name] = schema.data
            if len(out) >= 2:
                break
    return out


def test_real_data(check: _Checker) -> None:
    print("  [真实数据：ros1msg schema 定义]")
    if not os.path.exists(_MCAP):
        print(f"    SKIP 未找到数据集: {_MCAP}")
        return
    schemas = _load_schemas(_MCAP)
    if not schemas:
        print("    SKIP 未读到 schema")
        return

    from mcap.reader import make_reader

    # 读首条 CustomMsg / Imu 的消息字节
    first: Dict[str, bytes] = {}
    with open(_MCAP, "rb") as f:
        for schema, ch, msg in make_reader(f).iter_messages():
            if schema and schema.name not in first:
                first[schema.name] = msg.data
            if "CustomMsg" in "".join(first) and any("Imu" in k for k in first):
                break

    # --- CustomMsg ---
    cm_name = next((n for n in schemas if "CustomMsg" in n), None)
    if cm_name and cm_name in first:
        schema = Ros1Schema(schemas[cm_name].decode("utf-8", "replace"), root_type=cm_name)
        m = schema.deserialize(first[cm_name])
        check.check("CustomMsg: frame_id=='livox_frame'",
                    m["header"]["frame_id"] == "livox_frame", str(m["header"]["frame_id"]))
        check.check("CustomMsg: timebase 为 epoch 纳秒",
                    m["timebase"] > 1_700_000_000 * 1_000_000_000, str(m["timebase"]))
        check.check("CustomMsg: point_num 合理 (1k~100k)",
                    1_000 < m["point_num"] < 100_000, str(m["point_num"]))
        check.check("CustomMsg: rsvd 定长数组长度 3",
                    isinstance(m["rsvd"], list) and len(m["rsvd"]) == 3, str(m["rsvd"]))
        check.check("CustomMsg: points 数量 == point_num",
                    len(m["points"]) == m["point_num"],
                    f"len={len(m['points'])} point_num={m['point_num']}")
        p0 = m["points"][0]
        check.check("CustomMsg: 点字段完整",
                    set(p0.keys()) == {"offset_time", "x", "y", "z",
                                       "reflectivity", "tag", "line"}, str(p0.keys()))
        check.check("CustomMsg: 首点坐标有限且在合理范围",
                    abs(p0["x"]) < 300 and abs(p0["y"]) < 300 and abs(p0["z"]) < 300,
                    f"({p0['x']},{p0['y']},{p0['z']})")
    else:
        print("    SKIP 未找到 CustomMsg")

    # --- Imu ---
    imu_name = next((n for n in schemas if "Imu" in n), None)
    if imu_name and imu_name in first:
        schema = Ros1Schema(schemas[imu_name].decode("utf-8", "replace"), root_type=imu_name)
        m = schema.deserialize(first[imu_name])
        acc = m["linear_acceleration"]
        mag = (acc["x"] ** 2 + acc["y"] ** 2 + acc["z"] ** 2) ** 0.5
        check.check("Imu: linear_acceleration 模长≈1 (g)", 0.5 < mag < 2.0, f"|a|={mag:.3f}")
        check.check("Imu: orientation_covariance 长度 9",
                    len(m["orientation_covariance"]) == 9)
        check.check("Imu: header.stamp.secs 为 epoch",
                    m["header"]["stamp"]["secs"] > 1_700_000_000,
                    str(m["header"]["stamp"]["secs"]))
    else:
        print("    SKIP 未找到 Imu")


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    print("=" * 64)
    print("  datatools generic ROS1 parser test")
    print("=" * 64)
    check = _Checker()
    test_synthetic(check)
    test_real_data(check)
    print("-" * 64)
    if check.failures:
        print(f"❌ FAILED: {len(check.failures)} check(s)")
        return 1
    print("✅ ALL ROS1 PARSER TESTS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
