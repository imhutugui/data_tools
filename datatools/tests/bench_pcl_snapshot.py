"""
PointCloud2 解析向量化 —— 零偏差对拍工具。

改 cdr_parser 之前先跑一次生成基准快照，改完再跑一次做逐值比对：

    python bench_pcl_snapshot.py save    # 生成 build/pcl_baseline.pkl（旧实现）
    # ...改代码...
    python bench_pcl_snapshot.py cmp     # 与新实现逐值比对，报告最大偏差
    python bench_pcl_snapshot.py bench   # 计时对比

比对的是 parse_cdr_pointcloud2() 的完整返回值（x/y/z/intensity/time_offset/line
/has_time_field/num_points），以及下游 _pack_point_blob 产出的 blob 字节。
"""

from __future__ import annotations

import os
import pickle
import sqlite3
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))))

from datatools.transform.cdr_parser import parse_cdr_pointcloud2  # noqa: E402
from datatools.transform.converters.pointcloud2 import (  # noqa: E402
    _pack_point_blob)

DATA = r"E:\dataset\ZF0701\ZF0701_0.db3"
TOPIC = "/vanjee_points722f"
N_FRAMES = 8
OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))), "build", "pcl_baseline.pkl")


def load_frames(n: int = N_FRAMES):
    """从 db3 取前 n 帧 PointCloud2 的原始 CDR 字节。"""
    db = sqlite3.connect(DATA)
    rows = db.execute(
        "SELECT m.data FROM messages m JOIN topics t ON m.topic_id=t.id "
        "WHERE t.name=? ORDER BY m.timestamp LIMIT ?", (TOPIC, n)).fetchall()
    db.close()
    return [r[0] for r in rows]


def snapshot():
    """对每帧跑解析 + 打包，返回可 pickle 的快照。"""
    frames = load_frames()
    out = []
    for raw in frames:
        p = parse_cdr_pointcloud2(raw)
        if p is None:
            out.append(None)
            continue
        item = {
            "num_points": p["num_points"],
            "has_time_field": p["has_time_field"],
            "x": list(p["x"]),
            "y": list(p["y"]),
            "z": list(p["z"]),
            "intensity": list(p["intensity"]),
            "time_offset": list(p["time_offset"]),
            "line": None if p.get("line") is None else list(p["line"]),
            "is_dense": p.get("is_dense"),
            "timestamp": p.get("timestamp"),
        }
        # 下游 blob（覆盖 _pack_point_blob 的打包路径）
        item["blob"] = _pack_point_blob(
            item["x"], item["y"], item["z"],
            item["intensity"], item["time_offset"])
        out.append(item)
    return out


def cmp():
    """与基准快照逐值比对。"""
    if not os.path.exists(OUT):
        print(f"没有基准文件 {OUT}，先跑 save")
        return 1
    with open(OUT, "rb") as f:
        base = pickle.load(f)
    cur = snapshot()
    if len(base) != len(cur):
        print(f"FAIL 帧数不同: base={len(base)} cur={len(cur)}")
        return 1

    worst = 0.0
    bad = 0
    for i, (b, c) in enumerate(zip(base, cur)):
        if (b is None) != (c is None):
            print(f"FAIL 帧{i}: None 不一致 base={b is None} cur={c is None}")
            return 1
        if b is None:
            continue
        if b["num_points"] != c["num_points"]:
            print(f"FAIL 帧{i}: num_points {b['num_points']} != {c['num_points']}")
            return 1
        if b["has_time_field"] != c["has_time_field"]:
            print(f"FAIL 帧{i}: has_time_field 不一致")
            return 1
        if (b["line"] is None) != (c["line"] is None):
            print(f"FAIL 帧{i}: line 有无不一致")
            return 1
        for key in ("x", "y", "z", "intensity", "time_offset"):
            for j, (bv, cv) in enumerate(zip(b[key], c[key])):
                d = abs(bv - cv)
                if d > worst:
                    worst = d
                if d != 0.0:
                    bad += 1
        if b["line"] is not None:
            for j, (bv, cv) in enumerate(zip(b["line"], c["line"])):
                if bv != cv:
                    print(f"FAIL 帧{i}: line[{j}] {bv} != {cv}")
                    return 1
        if b["blob"] != c["blob"]:
            # 定位第一个不同的字节
            for j, (bb, cb) in enumerate(zip(b["blob"], c["blob"])):
                if bb != cb:
                    print(f"FAIL 帧{i}: blob 字节{j} {bb:#04x} != {cb:#04x}")
                    return 1
            print(f"FAIL 帧{i}: blob 长度不同")
            return 1

    npts = sum(b["num_points"] for b in base if b)
    print(f"PASS  {len(base)} 帧 / {npts} 点全部一致；最大偏差={worst:g}，"
          f"非零偏差项={bad}")
    return 0


def bench():
    """计时：解析 + 打包，跑 N_FRAMES 帧。"""
    frames = load_frames()
    t0 = time.perf_counter()
    for raw in frames:
        p = parse_cdr_pointcloud2(raw)
        if p is None:
            continue
        _pack_point_blob(p["x"], p["y"], p["z"],
                         p["intensity"], p["time_offset"])
    dt = time.perf_counter() - t0
    npts = sum(parse_cdr_pointcloud2(r)["num_points"] for r in frames)
    print(f"{len(frames)} 帧 / {npts} 点：{dt:.3f}s "
          f"（{npts / dt:.0f} 点/s）")
    return dt


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "cmp"
    if cmd == "save":
        os.makedirs(os.path.dirname(OUT), exist_ok=True)
        snap = snapshot()
        with open(OUT, "wb") as f:
            pickle.dump(snap, f)
        npts = sum(s["num_points"] for s in snap if s)
        print(f"基准已保存: {OUT}（{len(snap)} 帧 / {npts} 点）")
    elif cmd == "bench":
        bench()
    else:
        sys.exit(cmp())
