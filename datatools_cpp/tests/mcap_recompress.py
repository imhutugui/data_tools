#!/usr/bin/env python3
"""
datatools_cpp/tests/mcap_recompress.py — 把 MCAP 转存为指定 chunk 压缩格式（支持切片）。

用途
----
MCAP 的 chunk 压缩可以是 ``none`` / ``lz4`` / ``zstd``。C++ 侧（datatools_cpp）
自带的读取器只依赖 ``lz4``（离线可得），因此需要把 zstd 压缩的 mcap 转存成
``lz4`` 或 ``none`` 才能被 C++ 直接读取；本工具也用于生成小体积切片，便于
快速做 C++ 侧解析验证。

用法::

    # 全量转存为 lz4
    python datatools_cpp/tests/mcap_recompress.py in.mcap out_lz4.mcap --compression lz4

    # 只取前 30 帧 LiDAR（到达上限即停止，尾部 IMU 丢弃）
    python datatools_cpp/tests/mcap_recompress.py in.mcap slice.mcap --compression lz4 --max-lidar 30

    # 分别限制各 topic 条数
    python datatools_cpp/tests/mcap_recompress.py in.mcap slice.mcap --max-lidar 30 --max-imu 3000

    # 看输入文件的压缩方式/统计
    python datatools_cpp/tests/mcap_recompress.py in.mcap --info
"""

from __future__ import annotations

import argparse
import sys
from collections import Counter

try:
    from mcap.reader import make_reader
    from mcap.writer import CompressionType, Writer
except ImportError:  # pragma: no cover
    print("error: 需要 mcap 库（pip install mcap）", file=sys.stderr)
    sys.exit(1)

_COMPRESSION = {
    "none": CompressionType.NONE,
    "lz4": CompressionType.LZ4,
    "zstd": CompressionType.ZSTD,
}

# topic 关键词 → 限制参数名（与 --max-lidar / --max-imu 对应）
_TOPIC_KINDS = (("lidar", "max_lidar"), ("points", "max_lidar"), ("imu", "max_imu"))


def _kind_of(topic: str) -> str:
    for keyword, kind in _TOPIC_KINDS:
        if keyword in topic.lower():
            return kind
    return ""


def show_info(path: str) -> None:
    """打印容器统计信息（压缩方式、schema、各 topic 条数）。"""
    with open(path, "rb") as f:
        summary = make_reader(f).get_summary()
    if summary is None:
        print(f"{path}: 无 summary 段（流式写入的 mcap）")
        return
    print(f"file            : {path}")
    print(f"chunk_count     : {len(summary.chunk_indexes)}")
    print(f"chunk compress  : {dict(Counter(c.compression for c in summary.chunk_indexes))}")
    print(f"schemas         : {[(s.name, s.encoding) for s in summary.schemas.values()]}")
    print(f"channels        : {[(c.topic, c.message_encoding) for c in summary.channels.values()]}")
    st = summary.statistics
    if st is not None:
        by_channel = {
            summary.channels[cid].topic: n
            for cid, n in st.channel_message_counts.items()
            if cid in summary.channels
        }
        print(f"messages        : {st.message_count} {by_channel}")


def recompress(src: str, dst: str, compression: str, max_lidar: int, max_imu: int) -> None:
    limits = {"max_lidar": max_lidar, "max_imu": max_imu}
    written: Counter = Counter()
    read = 0

    with open(src, "rb") as fin, open(dst, "wb") as fout:
        writer = Writer(fout, compression=_COMPRESSION[compression])
        writer.start()

        schema_ids: dict = {}
        channel_ids: dict = {}

        for schema, channel, message in make_reader(fin).iter_messages():
            read += 1
            key = schema.id if schema is not None else None
            if key not in schema_ids:
                schema_ids[key] = (
                    writer.register_schema(
                        name=schema.name, encoding=schema.encoding, data=schema.data
                    )
                    if schema is not None
                    else 0
                )
            if channel.id not in channel_ids:
                channel_ids[channel.id] = writer.register_channel(
                    topic=channel.topic,
                    message_encoding=channel.message_encoding,
                    schema_id=schema_ids[key],
                    metadata=dict(channel.metadata),
                )

            kind = _kind_of(channel.topic)
            limit = limits.get(kind, -1)
            if limit >= 0 and written[channel.topic] >= limit:
                continue

            writer.add_message(
                channel_id=channel_ids[channel.id],
                log_time=message.log_time,
                publish_time=message.publish_time,
                data=message.data,
                sequence=message.sequence,
            )
            written[channel.topic] += 1

            # LiDAR 到达上限即停止：尾部 IMU 对解析验证无用，可省去大文件的顺序读取
            if kind == "max_lidar" and limit >= 0 and written[channel.topic] >= limit:
                break

        writer.finish()

    print(f"read {read} messages -> wrote {sum(written.values())} {dict(written)}")
    print(f"output: {dst} (chunk compression = {compression})")


def main() -> int:
    ap = argparse.ArgumentParser(description="MCAP 转存/切片（chunk 压缩格式可切换）")
    ap.add_argument("input", help="输入 .mcap")
    ap.add_argument("output", nargs="?", help="输出 .mcap（--info 时可省略）")
    ap.add_argument("--compression", choices=sorted(_COMPRESSION), default="lz4",
                    help="输出 chunk 压缩（默认 lz4）")
    ap.add_argument("--max-lidar", type=int, default=-1,
                    help="LiDAR 类 topic 最多写入多少条（-1 = 不限）")
    ap.add_argument("--max-imu", type=int, default=-1,
                    help="IMU 类 topic 最多写入多少条（-1 = 不限）")
    ap.add_argument("--info", action="store_true", help="只打印输入文件信息后退出")
    args = ap.parse_args()

    if args.info:
        show_info(args.input)
        return 0
    if not args.output:
        ap.error("需要 output（除非使用 --info）")

    recompress(args.input, args.output, args.compression, args.max_lidar, args.max_imu)
    return 0


if __name__ == "__main__":
    sys.exit(main())
