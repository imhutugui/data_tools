"""生成 C++ / Python 通用转换器逐字节交叉比对数据（Step 5 验收红线）。

读 ZF0701_0.db3（或任意 rosbag2 sqlite），对每个 topic 取前 --limit 条消息，
用 GenericRosConverter（通用转换链路，**不走手写 converter**）把 ROS2 CDR 转成
protobuf，输出 TSV：

    <schema_name>\t<cdr_bytes_hex>\t<expected_proto_bytes_hex>

每一行是一条独立记录；cdr_bytes 是原始 CDR（含 4 字节封装头），expected 是
Python 侧 SerializeToString() 的字节。供 datatools_cpp/tests/test_crosscheck.cpp
重放：对每行用 C++ 通用转换器把 cdr 转成 protobuf，比对 SerializeToString 与
expected。有差异 = bug，不放过。

schema_name 形如 ``sensor_msgs/msg/Imu``（与 db3 topics.type 同款），C++ 侧
normalize_schema_name → proto_full_name 后按名找 gencode，链路与 Python 对称。

用法::

    python gen_crosscheck_data.py \
        --out ../datatools_cpp/tests/crosscheck_data.tsv --limit 20
"""
from __future__ import annotations

import argparse
import os
import sqlite3
import sys

# 文件位于 datatools/tests/ → 仓库根在三级之上
# (gen_crosscheck_data.py → tests → datatools → <repo root>)。
_REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, _REPO)

from datatools.transform.converters.generic import GenericRosConverter  # noqa: E402

DEFAULT_DB = "E:/dataset/ZF0701/ZF0701_0.db3"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--db", default=DEFAULT_DB, help="rosbag2 sqlite 路径")
    ap.add_argument("--out", required=True, help="输出 TSV 路径")
    ap.add_argument("--limit", type=int, default=20,
                    help="每个 topic 最多取多少条（PointCloud2 较大，别设太大）")
    args = ap.parse_args()

    if not os.path.isfile(args.db):
        print(f"ERROR: db not found: {args.db}", file=sys.stderr)
        return 2

    conv = GenericRosConverter()
    con = sqlite3.connect(args.db)
    cur = con.cursor()
    cur.execute("SELECT id, name, type FROM topics ORDER BY id")
    topics = cur.fetchall()

    n_ok = 0
    n_skip = 0
    with open(args.out, "w") as f:
        for tid, name, typ in topics:
            cur.execute(
                "SELECT data, timestamp FROM messages WHERE topic_id=? "
                "ORDER BY id LIMIT ?", (tid, args.limit))
            for data, ts in cur.fetchall():
                # 通用链路：schema_name 走 typ，无内联 schema_definition（db3 不存）
                cm = conv.convert(name, data, ts, "cdr", b"", typ)
                if cm is None:
                    n_skip += 1
                    continue
                f.write(f"{typ}\t{data.hex()}\t{cm.payload.hex()}\n")
                n_ok += 1
    con.close()
    print(f"written {n_ok} records ({n_skip} skipped) -> {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
