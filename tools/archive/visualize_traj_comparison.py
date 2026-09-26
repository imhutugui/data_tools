#!/usr/bin/env python3
"""
多轨迹对比分析工具
将多个 SLAM 测试运行的轨迹画在同一张图上进行对比，
支持自动对齐起点、计算轨迹偏差和 RMSE。

用法:
  python3 visualize_traj_comparison.py                                     # 对比 result/traj/ 下所有轨迹
  python3 visualize_traj_comparison.py --files traj1.tum traj2.tum         # 指定文件
  python3 visualize_traj_comparison.py --labels "配置A" "配置B" --files ... # 自定义标签
"""

import os
import sys
import re
import argparse
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties, findfont
from pathlib import Path
from scipy.spatial.transform import Rotation

# ============ 中文字体 ============
_chinese_fonts = ['PingFang SC', 'PingFang HK', 'STHeiti', 'Heiti SC',
                  'Microsoft YaHei', 'SimHei', 'WenQuanYi Micro Hei',
                  'Noto Sans CJK SC', 'Source Han Sans SC']
for _fname in _chinese_fonts:
    try:
        _fp = FontProperties(family=_fname)
        _f = findfont(_fp, fallback_to_default=False)
        if _f and 'DejaVu' not in _f:
            plt.rcParams['font.sans-serif'] = [_fname] + plt.rcParams['font.sans-serif']
            plt.rcParams['axes.unicode_minus'] = False
            break
    except Exception:
        continue

# ============ 配置 ============
TRAJ_DIR = "standalone_odometry/result/traj"
OUTPUT_DIR = "standalone_odometry/result/visualization"
OUTPUT_DIR_PATH = Path(OUTPUT_DIR)
OUTPUT_DIR_PATH.mkdir(parents=True, exist_ok=True)


def load_trajectory(filepath):
    """加载 TUM 格式轨迹文件"""
    name = Path(filepath).stem
    rows = []
    with open(filepath) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            parts = line.split()
            if len(parts) == 8:
                rows.append([float(p) for p in parts])

    if len(rows) < 2:
        print(f"  ⚠️  跳过 {name}: 只有 {len(rows)} 个有效位姿")
        return None, None, None

    data = np.array(rows)
    timestamps = data[:, 0]
    positions = data[:, 1:4]
    quaternions = data[:, 4:8]

    return timestamps, positions, quaternions


def extract_label_from_filename(filename):
    """从文件名自动提取有意义的标签"""
    stem = Path(filename).stem  # e.g. traj_20260716_155013
    # 去掉 traj_ 前缀
    name = re.sub(r'^traj_', '', stem)

    # 尝试解析日期时间
    m = re.match(r'(\d{4})(\d{2})(\d{2})[_\s]?(\d{2})(\d{2})(\d{2})', name)
    if m:
        y, mo, d, h, mi, s = m.groups()
        return f"{y}-{mo}-{d} {h}:{mi}"

    return stem


def align_trajectories(trajs):
    """将多条轨迹对齐到同一原点（以第一条轨迹为参考）"""
    if not trajs:
        return trajs

    # 取第一条轨迹的第一个位置作为原点
    ref_start = trajs[0]['positions'][0].copy()

    # 取第一条轨迹的第一帧姿态作为参考朝向
    ref_q = trajs[0]['quaternions'][0].copy()
    ref_rot = Rotation.from_quat(ref_q)

    for traj in trajs:
        # 平移对齐
        traj['positions_aligned'] = traj['positions'] - ref_start

        # 旋转对齐: 将轨迹旋转到参考朝向
        # 实际上对于对比分析，我们只做平移对齐即可
        # 旋转对齐会改变相对关系，不适合对比

    return trajs


def compute_relative_trajectory_error(trajs):
    """计算各轨迹相对于第一条轨迹的 RMSE 和终点误差"""
    if len(trajs) < 2:
        return {}, {}

    ref = trajs[0]
    errors = {}
    endpoint_errors = {}

    for i, traj in enumerate(trajs[1:], 1):
        name = traj['name']
        t_pos = traj['positions_aligned']
        r_pos = ref['positions_aligned']

        # 使用时间戳对齐 - 对每一帧找参考轨迹中最近的时间点
        # 简单方法: 按帧数对齐（假设帧率基本相同）
        min_len = min(len(t_pos), len(r_pos))

        if min_len < 10:
            errors[name] = None
            endpoint_errors[name] = None
            continue

        # 截取相同长度
        t_sub = t_pos[:min_len]
        r_sub = r_pos[:min_len]

        # 逐点距离误差
        point_errors = np.linalg.norm(t_sub - r_sub, axis=1)

        # RMSE
        rmse = np.sqrt(np.mean(point_errors ** 2))
        max_err = np.max(point_errors)
        mean_err = np.mean(point_errors)
        std_err = np.std(point_errors)

        errors[name] = {
            'rmse': rmse,
            'max': max_err,
            'mean': mean_err,
            'std': std_err,
        }

        # 终点误差
        end_err = np.linalg.norm(t_pos[-1] - r_pos[-1])
        endpoint_errors[name] = end_err

    return errors, endpoint_errors


def compute_stats(timestamps, positions):
    """计算单条轨迹的统计信息"""
    if timestamps is None or len(timestamps) < 2:
        return None

    deltas = np.diff(positions, axis=0)
    distances = np.linalg.norm(deltas, axis=1)
    total_distance = np.sum(distances)
    duration = timestamps[-1] - timestamps[0]

    return {
        'poses': len(positions),
        'distance': total_distance,
        'duration': duration,
        'x_range': (float(positions[:, 0].min()), float(positions[:, 0].max())),
        'y_range': (float(positions[:, 1].min()), float(positions[:, 1].max())),
        'z_range': (float(positions[:, 2].min()), float(positions[:, 2].max())),
    }


# ---------- 调色板 ----------
COLORS = [
    '#1f77b4', '#ff7f0e', '#2ca02c', '#d62728', '#9467bd',
    '#8c564b', '#e377c2', '#7f7f7f', '#bcbd22', '#17becf',
    '#aec7e8', '#ffbb78', '#98df8a', '#ff9896', '#c5b0d5',
]


def plot_comparison_3d(trajs, errors, output_dir):
    """3D + 俯视图对比"""
    n_trajs = len(trajs)
    if n_trajs == 0:
        return None

    fig = plt.figure(figsize=(24, 12))

    # ===== 3D 视图 =====
    ax1 = fig.add_subplot(1, 2, 1, projection='3d')

    for i, traj in enumerate(trajs):
        color = COLORS[i % len(COLORS)]
        pos = traj['positions_aligned']
        name = traj['name']

        ax1.plot(pos[:, 0], pos[:, 1], pos[:, 2],
                 color=color, linewidth=1.5, alpha=0.8, label=name)
        # 起点
        ax1.scatter([pos[0, 0]], [pos[0, 1]], [pos[0, 2]],
                    color=color, s=80, marker='o', edgecolors='black', zorder=5)
        # 终点
        ax1.scatter([pos[-1, 0]], [pos[-1, 1]], [pos[-1, 2]],
                    color=color, s=100, marker='*', edgecolors='black', zorder=5)

    ax1.set_xlabel('X (m)', fontsize=12)
    ax1.set_ylabel('Y (m)', fontsize=12)
    ax1.set_zlabel('Z (m)', fontsize=12)
    ax1.set_title('多轨迹对比 — 3D 视图', fontweight='bold', fontsize=14)

    # 等比例
    all_pos = np.vstack([t['positions_aligned'] for t in trajs])
    max_range = max(np.ptp(all_pos[:, 0]), np.ptp(all_pos[:, 1]), np.ptp(all_pos[:, 2])) / 2
    mid_pt = np.mean(all_pos, axis=0)
    ax1.set_xlim(mid_pt[0] - max_range, mid_pt[0] + max_range)
    ax1.set_ylim(mid_pt[1] - max_range, mid_pt[1] + max_range)
    ax1.set_zlim(mid_pt[2] - max_range, mid_pt[2] + max_range)
    ax1.view_init(elev=20, azim=-60)
    ax1.legend(fontsize=9, loc='upper left')

    # ===== 俯视图 XY =====
    ax2 = fig.add_subplot(1, 2, 2)

    for i, traj in enumerate(trajs):
        color = COLORS[i % len(COLORS)]
        pos = traj['positions_aligned']
        name = traj['name']

        ax2.plot(pos[:, 0], pos[:, 1], color=color, linewidth=1.5, alpha=0.8, label=name)
        ax2.scatter([pos[0, 0]], [pos[0, 1]], color=color, s=100,
                    marker='o', edgecolors='black', zorder=5)
        ax2.scatter([pos[-1, 0]], [pos[-1, 1]], color=color, s=120,
                    marker='*', edgecolors='black', zorder=5)

    ax2.set_xlabel('X (m)', fontsize=12)
    ax2.set_ylabel('Y (m)', fontsize=12)
    ax2.set_title('多轨迹对比 — 俯视图 XY', fontweight='bold', fontsize=14)
    ax2.set_aspect('equal')
    ax2.grid(True, alpha=0.3, linestyle=':')
    ax2.legend(fontsize=9, loc='upper left')

    plt.tight_layout(pad=2)
    path = output_dir / "trajectory_comparison_3d.png"
    fig.savefig(path, dpi=200, bbox_inches='tight', facecolor='white')
    plt.close(fig)
    print(f"  ✅ 3D 对比图: {path}")
    return path


def plot_comparison_2d(trajs, errors, output_dir):
    """XY 俯视图 + 误差分析面板"""
    n_trajs = len(trajs)
    if n_trajs == 0:
        return None

    fig = plt.figure(figsize=(24, 14))

    # ===== (1) 俯视图 XY (粗线) =====
    ax1 = fig.add_subplot(2, 3, 1)

    for i, traj in enumerate(trajs):
        color = COLORS[i % len(COLORS)]
        pos = traj['positions_aligned']
        name = traj['name']

        ax1.plot(pos[:, 0], pos[:, 1], color=color, linewidth=2.0, alpha=0.85, label=name)
        ax1.scatter([pos[0, 0]], [pos[0, 1]], color=color, s=120,
                    marker='o', edgecolors='black', zorder=5)
        ax1.scatter([pos[-1, 0]], [pos[-1, 1]], color=color, s=150,
                    marker='*', edgecolors='black', zorder=5)

    ax1.set_xlabel('X (m)', fontsize=12)
    ax1.set_ylabel('Y (m)', fontsize=12)
    ax1.set_title('俯视图 XY 对比', fontweight='bold', fontsize=13)
    ax1.set_aspect('equal')
    ax1.grid(True, alpha=0.3, linestyle=':')
    ax1.legend(fontsize=8, loc='upper left')

    # ===== (2) Z 高度对比 =====
    ax2 = fig.add_subplot(2, 3, 2)

    for i, traj in enumerate(trajs):
        color = COLORS[i % len(COLORS)]
        pos = traj['positions_aligned']
        t = np.arange(len(pos))
        name = traj['name']

        ax2.plot(t, pos[:, 2], color=color, linewidth=1.5, alpha=0.8, label=name)

    ax2.set_xlabel('帧序号', fontsize=11)
    ax2.set_ylabel('Z (m)', fontsize=11)
    ax2.set_title('高度变化对比', fontweight='bold', fontsize=13)
    ax2.grid(True, alpha=0.3, linestyle=':')
    ax2.legend(fontsize=8)

    # ===== (3) 累计距离对比 =====
    ax3 = fig.add_subplot(2, 3, 3)

    for i, traj in enumerate(trajs):
        color = COLORS[i % len(COLORS)]
        pos = traj['positions_aligned']
        deltas = np.diff(pos, axis=0)
        dists = np.linalg.norm(deltas, axis=1)
        cum_dist = np.concatenate([[0], np.cumsum(dists)])
        name = traj['name']

        ax3.plot(cum_dist, color=color, linewidth=1.5, alpha=0.8, label=name)

    ax3.set_xlabel('帧序号', fontsize=11)
    ax3.set_ylabel('累计距离 (m)', fontsize=11)
    ax3.set_title('累计距离对比', fontweight='bold', fontsize=13)
    ax3.grid(True, alpha=0.3, linestyle=':')
    ax3.legend(fontsize=8)

    # ===== (4) 速度对比 =====
    ax4 = fig.add_subplot(2, 3, 4)

    for i, traj in enumerate(trajs):
        color = COLORS[i % len(COLORS)]
        pos = traj['positions_aligned']
        t = traj['timestamps']
        deltas = np.diff(pos, axis=0)
        dt = np.diff(t)
        # 避免除零
        dt[dt < 1e-6] = 1e-6
        speed = np.linalg.norm(deltas, axis=1) / dt
        name = traj['name']

        # 滑动平均平滑
        window = min(5, len(speed))
        if window > 1:
            kernel = np.ones(window) / window
            speed = np.convolve(speed, kernel, mode='valid')

        ax4.plot(speed, color=color, linewidth=1.5, alpha=0.8, label=name)

    ax4.set_xlabel('帧序号', fontsize=11)
    ax4.set_ylabel('速度 (m/s)', fontsize=11)
    ax4.set_title('速度对比', fontweight='bold', fontsize=13)
    ax4.grid(True, alpha=0.3, linestyle=':')
    ax4.legend(fontsize=8)

    # ===== (5) 轨迹偏差热图 / 逐点误差 =====
    ax5 = fig.add_subplot(2, 3, 5)

    if errors:
        for i, (name, err) in enumerate(errors.items()):
            if err is None:
                continue
            color = COLORS[(i + 1) % len(COLORS)]
            metrics = [err['mean'], err['rmse'], err['max'], err['std']]
            labels = ['均值', 'RMSE', '最大', '标准差']
            x_pos = np.arange(len(metrics)) + i * 0.2
            ax5.bar(x_pos, metrics, width=0.15, color=color, alpha=0.8, label=name)

        ax5.set_xticks(np.arange(len(metrics)) + 0.1)
        ax5.set_xticklabels(labels, fontsize=10)
        ax5.set_ylabel('误差 (m)', fontsize=11)
        ax5.set_title('相对于参考轨迹的误差', fontweight='bold', fontsize=13)
        ax5.legend(fontsize=8)
        ax5.grid(True, alpha=0.3, linestyle=':', axis='y')
    else:
        ax5.text(0.5, 0.5, '仅有单条轨迹\n无法计算误差',
                 ha='center', va='center', fontsize=12, transform=ax5.transAxes)
        ax5.set_title('轨迹误差分析', fontweight='bold', fontsize=13)

    # ===== (6) 统计信息汇总表 =====
    ax6 = fig.add_subplot(2, 3, 6)
    ax6.axis('off')

    col_labels = ['轨迹', '位姿', '距离(m)', '时长(s)']
    cell_text = []
    for traj in trajs:
        stats = traj['stats']
        if stats:
            cell_text.append([
                traj['label_short'],
                str(stats['poses']),
                f"{stats['distance']:.1f}",
                f"{stats['duration']:.0f}",
            ])

    if cell_text:
        table = ax6.table(cellText=cell_text, colLabels=col_labels,
                          loc='center', cellLoc='center')
        table.auto_set_font_size(False)
        table.set_fontsize(10)
        table.scale(1.0, 1.6)

        # 表头着色
        for j in range(len(col_labels)):
            table[0, j].set_facecolor('#4472C4')
            table[0, j].set_text_props(color='white', fontweight='bold')

        # 行着色
        for i in range(len(cell_text)):
            color = COLORS[i % len(COLORS)]
            # 仅给第一列着色
            table[i + 1, 0].set_facecolor(color)
            table[i + 1, 0].set_text_props(color='white', fontweight='bold')

    ax6.set_title('轨迹统计汇总', fontweight='bold', fontsize=13)

    plt.tight_layout(pad=2)
    path = output_dir / "trajectory_comparison_detail.png"
    fig.savefig(path, dpi=200, bbox_inches='tight', facecolor='white')
    plt.close(fig)
    print(f"  ✅ 详细对比图: {path}")
    return path


def main():
    parser = argparse.ArgumentParser(description="多轨迹对比分析")
    parser.add_argument("--files", nargs="+", default=None,
                        help="轨迹文件路径列表 (默认: result/traj/ 下所有 .tum)")
    parser.add_argument("--labels", nargs="+", default=None,
                        help="每条轨迹的标签 (与 --files 一一对应)")
    parser.add_argument("--no-align", action="store_true",
                        help="不对齐起点（保留原始坐标）")
    parser.add_argument("--labels-short", nargs="+", default=None,
                        help="短标签用于表格显示")
    args = parser.parse_args()

    print("=" * 60)
    print("🗺️  多轨迹对比分析工具")
    print("=" * 60)

    # ---- 1. 收集轨迹文件 ----
    if args.files:
        filepaths = [Path(f) for f in args.files]
    else:
        traj_dir = Path(TRAJ_DIR)
        filepaths = sorted(traj_dir.glob("*.tum"))

    if not filepaths:
        print(f"❌ 未找到轨迹文件 ({TRAJ_DIR}/)")
        sys.exit(1)

    print(f"\n📥 加载 {len(filepaths)} 条轨迹...")

    # ---- 2. 加载轨迹 ----
    trajs = []
    for i, fp in enumerate(filepaths):
        timestamps, positions, quaternions = load_trajectory(fp)
        if timestamps is None:
            continue

        # 标签
        if args.labels and i < len(args.labels):
            label = args.labels[i]
        else:
            label = extract_label_from_filename(fp)

        if args.labels_short and i < len(args.labels_short):
            label_short = args.labels_short[i]
        else:
            label_short = label

        stats = compute_stats(timestamps, positions)

        trajs.append({
            'name': label,
            'label_short': label_short,
            'filepath': str(fp),
            'timestamps': timestamps,
            'positions': positions,
            'quaternions': quaternions,
            'stats': stats,
        })
        print(f"  [{i+1}/{len(filepaths)}] {label}: {stats['poses'] if stats else 0} 位姿, "
              f"{stats['distance']:.1f} m" if stats else "")

    if len(trajs) < 1:
        print("❌ 没有有效的轨迹")
        sys.exit(1)

    # ---- 3. 对齐 ----
    if not args.no_align:
        align_trajectories(trajs)
    else:
        for traj in trajs:
            traj['positions_aligned'] = traj['positions'].copy()

    # ---- 4. 计算误差 ----
    errors, endpoint_errors = compute_relative_trajectory_error(trajs)

    if errors:
        print(f"\n📊 相对于「{trajs[0]['name']}」的误差:")
        for name, err in errors.items():
            if err:
                print(f"  {name}:")
                print(f"    均值误差: {err['mean']:.3f} m")
                print(f"    RMSE:    {err['rmse']:.3f} m")
                print(f"    最大误差: {err['max']:.3f} m")
                if name in endpoint_errors and endpoint_errors[name] is not None:
                    print(f"    终点偏差: {endpoint_errors[name]:.3f} m")

    # ---- 5. 生成图表 ----
    print("\n🎨 生成对比图...")
    plot_comparison_3d(trajs, errors, OUTPUT_DIR_PATH)
    plot_comparison_2d(trajs, errors, OUTPUT_DIR_PATH)

    print(f"\n{'=' * 60}")
    print(f"✅ 对比分析完成!")
    print(f"📁 输出目录: {OUTPUT_DIR}/")
    print(f"{'=' * 60}")


if __name__ == "__main__":
    main()
