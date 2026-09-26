#!/usr/bin/env python3
"""
slam_quality_report.py — standalone_odometry 回放结果的轨迹 / 建图质量报告。

从 result 目录与 odometry 日志汇总：
  * 轨迹（TUM）：位姿数、时长、累计路径长度、范围、起终点、速度统计
  * 建图（PCD）：文件数、总点数、总大小、地图范围（由轨迹近似）
  * 前端/后端：处理帧数、关键帧数、子地图数、回环边数
  * 配准质量：每次 ESKF 点面匹配的 success/down 点数比（来自日志）

用法::

    python slam_quality_report.py                    # 自动取最新结果
    python slam_quality_report.py --result-dir standalone_odometry/result \
        --log odometry_test.log --out quality_report.md
"""

from __future__ import annotations

import argparse
import glob
import math
import os
import re
import sys
from typing import Dict, List, Optional, Tuple


# ═══════════════════════════════════════════════════════════
# 轨迹
# ═══════════════════════════════════════════════════════════
def load_tum(path: str) -> List[Tuple[float, float, float, float]]:
    poses: List[Tuple[float, float, float, float]] = []
    with open(path, "r", errors="replace") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            p = line.split()
            if len(p) < 8:
                continue
            try:
                poses.append((float(p[0]), float(p[1]), float(p[2]), float(p[3])))
            except ValueError:
                continue
    return poses


def traj_stats(poses: List[Tuple[float, float, float, float]]) -> Dict:
    if not poses:
        return {}
    xs = [p[1] for p in poses]
    ys = [p[2] for p in poses]
    zs = [p[3] for p in poses]
    dist = sum(
        math.dist(poses[i][1:4], poses[i - 1][1:4]) for i in range(1, len(poses))
    )
    duration = poses[-1][0] - poses[0][0]
    speeds: List[float] = []
    for i in range(1, len(poses)):
        dt = poses[i][0] - poses[i - 1][0]
        if dt > 0:
            speeds.append(math.dist(poses[i][1:4], poses[i - 1][1:4]) / dt)
    return {
        "poses": len(poses),
        "duration": duration,
        "path_length": dist,
        "x_range": (min(xs), max(xs)),
        "y_range": (min(ys), max(ys)),
        "z_range": (min(zs), max(zs)),
        "start": poses[0][1:4],
        "end": poses[-1][1:4],
        "speed_mean": sum(speeds) / len(speeds) if speeds else 0.0,
        "speed_max": max(speeds) if speeds else 0.0,
    }


# ═══════════════════════════════════════════════════════════
# PCD 头部
# ═══════════════════════════════════════════════════════════
def read_pcd_header(path: str) -> Dict[str, object]:
    """只读 PCD 头部，返回 {points, data, fields}（不解析二进制体）。"""
    info: Dict[str, object] = {}
    with open(path, "rb") as f:
        for _ in range(20):
            raw = f.readline()
            if not raw:
                break
            try:
                line = raw.decode("ascii", errors="ignore").strip()
            except Exception:
                break
            if line.startswith("POINTS"):
                info["points"] = int(line.split()[1])
            elif line.startswith("DATA"):
                info["data"] = line.split()[1]
                break
            elif line.startswith("FIELDS"):
                info["fields"] = line.split()[1:]
            elif line.startswith("WIDTH"):
                info["width"] = int(line.split()[1])
    return info


def mapping_stats(pcd_dir: str) -> Dict:
    files = sorted(glob.glob(os.path.join(pcd_dir, "*.pcd")))
    total_points = 0
    total_bytes = 0
    data_fmt = ""
    for fp in files:
        total_bytes += os.path.getsize(fp)
        h = read_pcd_header(fp)
        total_points += int(h.get("points", 0))
        data_fmt = str(h.get("data", data_fmt))
    return {
        "dir": pcd_dir,
        "files": len(files),
        "points": total_points,
        "bytes": total_bytes,
        "data": data_fmt,
    }


# ═══════════════════════════════════════════════════════════
# temp CSV / 日志
# ═══════════════════════════════════════════════════════════
def csv_row_count(path: str) -> int:
    if not os.path.isfile(path):
        return 0
    with open(path, "r", errors="replace") as f:
        rows = sum(1 for line in f if line.strip())
    return max(0, rows - 1)  # 减去表头


def keyframe_count(path: str) -> int:
    if not os.path.isfile(path):
        return 0
    n = 0
    with open(path, "r", errors="replace") as f:
        header = f.readline()
        cols = header.strip().split(",")
        try:
            idx = cols.index("is_keyframe")
        except ValueError:
            return 0
        for line in f:
            p = line.strip().split(",")
            if len(p) > idx and p[idx] in ("1", "true", "True"):
                n += 1
    return n


_PROC_RE = re.compile(
    r"ProcessResult:.*valid:\s*(true|false).*down_pts_size:\s*(\d+).*success_pts_size:\s*(\d+)"
)


def log_match_stats(path: str) -> Dict:
    if not os.path.isfile(path):
        return {}
    ratios: List[float] = []
    n_valid = n_total = 0
    with open(path, "r", errors="replace") as f:
        for line in f:
            m = _PROC_RE.search(line)
            if not m:
                continue
            n_total += 1
            if m.group(1) == "true":
                n_valid += 1
            down = int(m.group(2))
            succ = int(m.group(3))
            if down > 0:
                ratios.append(succ / down)
    if not ratios:
        return {}
    return {
        "samples": n_total,
        "valid": n_valid,
        "ratio_mean": sum(ratios) / len(ratios),
        "ratio_min": min(ratios),
        "ratio_max": max(ratios),
    }


# ═══════════════════════════════════════════════════════════
# 报告
# ═══════════════════════════════════════════════════════════
def _fmt(v, nd=2):
    return f"{v:.{nd}f}" if isinstance(v, (int, float)) else str(v)


def build_report(result_dir: str, log_path: str) -> str:
    traj_dir = os.path.join(result_dir, "traj")
    trajs = sorted(glob.glob(os.path.join(traj_dir, "*.tum")))
    pcd_root = os.path.join(result_dir, "PCD")
    pcd_dirs = sorted(glob.glob(os.path.join(pcd_root, "*")))

    lines: List[str] = []
    lines.append("# standalone_odometry 回放质量报告")
    lines.append("")
    lines.append(f"- result dir: `{result_dir}`")
    lines.append(f"- log: `{log_path}`")
    lines.append("")

    # 轨迹
    lines.append("## 1. 轨迹（TUM）")
    if not trajs:
        lines.append("⚠️ 未找到轨迹文件。")
        tstats = {}
    else:
        tf = trajs[-1]
        poses = load_tum(tf)
        tstats = traj_stats(poses)
        lines.append(f"- 文件: `{os.path.basename(tf)}`")
        if tstats:
            lines.append(f"- 位姿数: **{tstats['poses']}**")
            lines.append(f"- 时长: {_fmt(tstats['duration'],1)} s")
            lines.append(f"- 累计路径长度: {_fmt(tstats['path_length'])} m")
            lines.append(f"- X 范围: [{_fmt(tstats['x_range'][0])}, {_fmt(tstats['x_range'][1])}] m")
            lines.append(f"- Y 范围: [{_fmt(tstats['y_range'][0])}, {_fmt(tstats['y_range'][1])}] m")
            lines.append(f"- Z 范围: [{_fmt(tstats['z_range'][0])}, {_fmt(tstats['z_range'][1])}] m")
            lines.append(f"- 起点 (x,y,z): ({_fmt(tstats['start'][0])}, {_fmt(tstats['start'][1])}, {_fmt(tstats['start'][2])})")
            lines.append(f"- 终点 (x,y,z): ({_fmt(tstats['end'][0])}, {_fmt(tstats['end'][1])}, {_fmt(tstats['end'][2])})")
            lines.append(f"- 速度: 均值 {_fmt(tstats['speed_mean'])} m/s, 最大 {_fmt(tstats['speed_max'])} m/s")
    lines.append("")

    # 建图
    lines.append("## 2. 建图（PCD）")
    if pcd_dirs:
        mstats = mapping_stats(pcd_dirs[-1])
        lines.append(f"- 目录: `{os.path.basename(str(mstats['dir']))}`")
        lines.append(f"- 文件数: {mstats['files']}")
        lines.append(f"- 总点数: **{mstats['points']}**")
        lines.append(f"- 总大小: {_fmt(mstats['bytes']/1024/1024)} MB")
        lines.append(f"- 存储格式: {mstats['data']}")
    else:
        lines.append("⚠️ 未找到 PCD 输出。")
    lines.append("")

    # 前后端
    lines.append("## 3. 前端 / 后端")
    frames = csv_row_count(os.path.join(result_dir, "temp", "frontend_frames.csv"))
    kfs = keyframe_count(os.path.join(result_dir, "temp", "frontend_frames.csv"))
    submaps = csv_row_count(os.path.join(result_dir, "temp", "submaps.csv"))
    loops = csv_row_count(os.path.join(result_dir, "temp", "loop_edges.csv"))
    lines.append(f"- 前端处理帧数: {frames}")
    lines.append(f"- 关键帧数: {kfs}")
    lines.append(f"- 子地图数: {submaps}")
    lines.append(f"- 回环边数: {loops}")
    lines.append("")

    # 配准质量
    lines.append("## 4. 配准质量（ESKF 点面匹配）")
    mstats2 = log_match_stats(log_path)
    if mstats2:
        lines.append(f"- 采样次数: {mstats2['samples']}（valid: {mstats2['valid']}）")
        lines.append(f"- 匹配率 (success/down): 均值 **{_fmt(mstats2['ratio_mean'],3)}**, "
                     f"min {_fmt(mstats2['ratio_min'],3)}, max {_fmt(mstats2['ratio_max'],3)}")
    else:
        lines.append("⚠️ 日志中未找到 ProcessResult 记录。")
    lines.append("")

    # 结论
    lines.append("## 5. 结论")
    ok = bool(tstats) and mstats2 and tstats.get("poses", 0) > 0
    if ok:
        lines.append(
            f"✅ 回放成功：{tstats['poses']} 个位姿、{_fmt(tstats['path_length'])} m 轨迹、"
            f"配准率均值 {_fmt(mstats2['ratio_mean'],3)}。"
        )
    else:
        lines.append("⚠️ 结果不完整，请检查日志。")
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    root = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description="standalone_odometry quality report")
    ap.add_argument("--result-dir", default=os.path.join(root, "standalone_odometry", "result"))
    ap.add_argument("--log", default=os.path.join(root, "odometry_test.log"))
    ap.add_argument("--out", default=None, help="写入 Markdown 文件（默认仅打印）")
    args = ap.parse_args()

    report = build_report(args.result_dir, args.log)
    print(report)
    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            f.write(report)
        print(f"\n[已写入 {args.out}]")
    return 0


if __name__ == "__main__":
    sys.exit(main())
