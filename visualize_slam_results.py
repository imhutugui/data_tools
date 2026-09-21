#!/usr/bin/env python3
"""
SLAM 结果可视化工具
绘制生成的轨迹 (TUM 格式) 和点云地图 (PCD binary_compressed 格式)
输出：高分辨率 PNG 图像
"""

import os
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')

# ============ 中文字体配置 ============
# macOS PingFang SC
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties, findfont, fontManager

# 尝试自动检测系统可用的中文字体
_chinese_fonts = ['PingFang SC', 'PingFang HK', 'STHeiti', 'Heiti SC',
                  'Microsoft YaHei', 'SimHei', 'WenQuanYi Micro Hei',
                  'Noto Sans CJK SC', 'Noto Sans CJK', 'Source Han Sans SC']
_available_font = None
for _fname in _chinese_fonts:
    try:
        _fp = FontProperties(family=_fname)
        _f = findfont(_fp, fallback_to_default=False)
        if _f and 'DejaVu' not in _f:
            _available_font = _fname
            break
    except Exception:
        continue

if _available_font:
    plt.rcParams['font.sans-serif'] = [_available_font] + plt.rcParams['font.sans-serif']
    plt.rcParams['axes.unicode_minus'] = False
    print(f"  ✅ 中文字体: {_available_font}")
else:
    print("  ⚠️ 未找到中文字体，中文可能显示为方块")
    print("     建议安装: brew install font-noto-sans-cjk")

from matplotlib.colors import Normalize
from mpl_toolkits.mplot3d import Axes3D
from pathlib import Path
from pypcd4 import PointCloud

# ============ CLI 参数 ============
import argparse

parser = argparse.ArgumentParser(description="SLAM 结果可视化工具")
parser.add_argument("--traj", type=str,
                    default="standalone_odometry/result/traj/traj_20260716_155013.tum",
                    help="轨迹 TUM 文件路径")
parser.add_argument("--pcd-dir", type=str,
                    default="standalone_odometry/result/PCD/20260716_155013",
                    help="PCD 点云目录路径")
parser.add_argument("--output-dir", type=str,
                    default="standalone_odometry/result/visualization",
                    help="输出目录")
_args = parser.parse_args()

TRAJ_FILE = _args.traj
PCD_DIR = _args.pcd_dir
OUTPUT_DIR = _args.output_dir
OUTPUT_DIR_PATH = Path(OUTPUT_DIR)
OUTPUT_DIR_PATH.mkdir(parents=True, exist_ok=True)


def load_trajectory(filepath):
    """加载 TUM 格式轨迹文件（逐行解析，跳过不完整行）"""
    rows = []
    with open(filepath) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            parts = line.split()
            if len(parts) == 8:
                rows.append([float(p) for p in parts])
            else:
                print(f"  ⚠️ 跳过不完整行: {len(parts)} 列 → '{line[:60]}...'")

    data = np.array(rows)
    timestamps = data[:, 0]
    positions = data[:, 1:4]   # x, y, z
    quaternions = data[:, 4:8] # qx, qy, qz, qw
    print(f"  📍 轨迹点: {len(positions)} 个位姿")
    return timestamps, positions, quaternions


def compute_trajectory_stats(positions, timestamps):
    """计算轨迹统计信息"""
    # 累计距离
    deltas = np.diff(positions, axis=0)
    distances = np.linalg.norm(deltas, axis=1)
    total_distance = np.sum(distances)

    # 边界
    bounds = {
        'x': (float(np.min(positions[:, 0])), float(np.max(positions[:, 0]))),
        'y': (float(np.min(positions[:, 1])), float(np.max(positions[:, 1]))),
        'z': (float(np.min(positions[:, 2])), float(np.max(positions[:, 2]))),
    }

    # 时长
    duration = timestamps[-1] - timestamps[0]

    return total_distance, bounds, duration


def read_pcd_points(filepath, max_points=None):
    """使用 pypcd4 读取 PCD 点云数据（支持 binary_compressed 格式）"""
    try:
        pc = PointCloud.from_path(filepath)
        arr = pc.numpy()  # shape: (N, 8) — x, y, z, normal_x, normal_y, normal_z, intensity, curvature
        n_points = arr.shape[0]

        if max_points and max_points < n_points:
            idx = np.random.choice(n_points, max_points, replace=False)
            arr = arr[idx]

        return {
            'x': arr[:, 0],
            'y': arr[:, 1],
            'z': arr[:, 2],
            'intensity': arr[:, 6],
            'point_count': n_points,
        }
    except Exception as e:
        print(f"    ❌ 读取 PCD 失败 ({filepath}): {e}")
        return None


def plot_trajectory_3d(positions, quaternions, timestamps, output_dir):
    """绘制 3D 轨迹视图"""
    # 归一化时间用于着色
    t_norm = (timestamps - timestamps[0]) / (timestamps[-1] - timestamps[0])

    fig = plt.figure(figsize=(18, 14))
    
    # ===== 3D 轨迹 + 方向 =====
    ax1 = fig.add_subplot(2, 2, 1, projection='3d')
    
    # 轨迹路径
    sc = ax1.scatter(positions[:, 0], positions[:, 1], positions[:, 2],
                     c=t_norm, cmap='turbo', s=2, alpha=0.8)
    ax1.plot(positions[:, 0], positions[:, 1], positions[:, 2],
             'k-', alpha=0.3, linewidth=0.5)
    
    # 起点 (绿色) 和 终点 (红色)
    ax1.scatter([positions[0, 0]], [positions[0, 1]], [positions[0, 2]],
                c='lime', s=100, marker='o', edgecolors='black', zorder=5, label='起点')
    ax1.scatter([positions[-1, 0]], [positions[-1, 1]], [positions[-1, 2]],
                c='red', s=100, marker='*', edgecolors='black', zorder=5, label='终点')
    
    cbar = plt.colorbar(sc, ax=ax1, shrink=0.6, pad=0.1)
    cbar.set_label('时间归一化', fontsize=10)
    
    ax1.set_xlabel('X (m)', fontsize=11)
    ax1.set_ylabel('Y (m)', fontsize=11)
    ax1.set_zlabel('Z (m)', fontsize=11)
    ax1.set_title('3D 轨迹 (按时间着色)', fontweight='bold', fontsize=13)
    ax1.legend(fontsize=9)
    
    # 等比例
    max_range = max(np.ptp(positions[:, 0]), np.ptp(positions[:, 1]), np.ptp(positions[:, 2])) / 2
    mid_x = np.mean(positions[:, 0])
    mid_y = np.mean(positions[:, 1])
    mid_z = np.mean(positions[:, 2])
    ax1.set_xlim(mid_x - max_range, mid_x + max_range)
    ax1.set_ylim(mid_y - max_range, mid_y + max_range)
    ax1.set_zlim(mid_z - max_range, mid_z + max_range)
    ax1.view_init(elev=20, azim=-60)

    # ===== 俯视图 XY (按时间着色) =====
    ax2 = fig.add_subplot(2, 2, 2)
    sc2 = ax2.scatter(positions[:, 0], positions[:, 1],
                      c=t_norm, cmap='turbo', s=3, alpha=0.8)
    ax2.plot(positions[:, 0], positions[:, 1], 'k-', alpha=0.2, linewidth=0.5)
    ax2.scatter([positions[0, 0]], [positions[0, 1]], c='lime', s=120, marker='o', edgecolors='black', zorder=5, label='起点')
    ax2.scatter([positions[-1, 0]], [positions[-1, 1]], c='red', s=120, marker='*', edgecolors='black', zorder=5, label='终点')
    cbar2 = plt.colorbar(sc2, ax=ax2, shrink=0.8)
    cbar2.set_label('时间归一化', fontsize=10)
    ax2.set_xlabel('X (m)', fontsize=11)
    ax2.set_ylabel('Y (m)', fontsize=11)
    ax2.set_title('俯视图 XY (按时间着色)', fontweight='bold', fontsize=13)
    ax2.set_aspect('equal')
    ax2.grid(True, alpha=0.3, linestyle=':')
    ax2.legend(fontsize=9)

    # ===== 轨迹高度变化 =====
    ax3 = fig.add_subplot(2, 2, 3)
    # 使用相对于起始位置
    time_sec = timestamps - timestamps[0]
    ax3.plot(time_sec, positions[:, 2], 'b-', linewidth=1.5, alpha=0.8)
    ax3.fill_between(time_sec, positions[:, 2], alpha=0.2, color='steelblue')
    ax3.set_xlabel('时间 (s)', fontsize=11)
    ax3.set_ylabel('Z (m)', fontsize=11)
    ax3.set_title('轨迹高度变化', fontweight='bold', fontsize=13)
    ax3.grid(True, alpha=0.3, linestyle=':')
    
    # 计算速度和累计距离
    deltas = np.diff(positions, axis=0)
    distances = np.linalg.norm(deltas, axis=1)
    cum_dist = np.concatenate([[0], np.cumsum(distances)])
    
    ax4 = fig.add_subplot(2, 2, 4)
    ax4.plot(cum_dist, 'g-', linewidth=1.5, alpha=0.8)
    ax4.fill_between(range(len(cum_dist)), cum_dist, alpha=0.2, color='green')
    ax4.set_xlabel('帧序号', fontsize=11)
    ax4.set_ylabel('累计距离 (m)', fontsize=11)
    ax4.set_title('累计行驶距离', fontweight='bold', fontsize=13)
    ax4.grid(True, alpha=0.3, linestyle=':')
    
    plt.tight_layout(pad=2)
    output_path = output_dir / "trajectory_analysis.png"
    fig.savefig(output_path, dpi=200, bbox_inches='tight', facecolor='white')
    plt.close(fig)
    print(f"  ✅ 轨迹分析图: {output_path}")
    return output_path


def plot_pointcloud_map(pcd_dir, output_dir, max_points_per_file=50000):
    """绘制点云地图"""
    pcd_files = sorted(Path(pcd_dir).glob("*.pcd"))
    print(f"\n📂 加载 {len(pcd_files)} 个 PCD 点云文件...")

    all_points = []
    for i, pcd_file in enumerate(pcd_files):
        data = read_pcd_points(str(pcd_file), max_points=max_points_per_file)
        if data is None or 'x' not in data:
            continue
        
        pts = np.column_stack([data['x'], data['y'], data['z']])
        all_points.append(pts)
        
        if (i + 1) % 5 == 0:
            print(f"  [{i+1}/{len(pcd_files)}] 加载完成")

    if not all_points:
        print("❌ 未加载到任何点云数据!")
        return None

    points = np.vstack(all_points)
    print(f"  ✅ 总点数: {len(points):,}")

    # 子采样到最多 30 万点以保持性能
    if len(points) > 300000:
        idx = np.random.choice(len(points), 300000, replace=False)
        points = points[idx]
        print(f"  ⚠️ 子采样到 300,000 点用于可视化")

    # 按高度着色
    z_min, z_max = np.percentile(points[:, 2], [2, 98])
    z_vals = np.clip(points[:, 2], z_min, z_max)

    fig = plt.figure(figsize=(20, 16))
    
    # ===== 俯视图 =====
    ax1 = fig.add_subplot(2, 2, 1)
    sc1 = ax1.scatter(points[:, 0], points[:, 1], c=z_vals,
                      cmap='viridis', s=0.3, alpha=0.6, rasterized=True)
    cbar1 = plt.colorbar(sc1, ax=ax1, shrink=0.8)
    cbar1.set_label('Z (m)', fontsize=10)
    ax1.set_xlabel('X (m)', fontsize=11)
    ax1.set_ylabel('Y (m)', fontsize=11)
    ax1.set_title(f'点云地图 — 俯视图 XY (按 Z 着色)', fontweight='bold', fontsize=13)
    ax1.set_aspect('equal')
    ax1.grid(True, alpha=0.2, linestyle=':')

    # ===== 3D 视图 =====
    ax2 = fig.add_subplot(2, 2, 2, projection='3d')
    # 对 3D 视图进一步子采样
    if len(points) > 100000:
        idx3d = np.random.choice(len(points), 100000, replace=False)
        pts3d = points[idx3d]
        z3d = z_vals[idx3d]
    else:
        pts3d = points
        z3d = z_vals
    
    sc2 = ax2.scatter(pts3d[:, 0], pts3d[:, 1], pts3d[:, 2],
                      c=z3d, cmap='viridis', s=0.5, alpha=0.6, rasterized=True)
    ax2.set_xlabel('X (m)', fontsize=11)
    ax2.set_ylabel('Y (m)', fontsize=11)
    ax2.set_zlabel('Z (m)', fontsize=11)
    ax2.set_title('点云地图 — 3D 视图', fontweight='bold', fontsize=13)
    
    # 等比例 3D
    max_range = max(np.ptp(points[:, 0]), np.ptp(points[:, 1]), np.ptp(points[:, 2])) / 2
    mid_x = np.mean(points[:, 0])
    mid_y = np.mean(points[:, 1])
    mid_z = np.mean(points[:, 2])
    ax2.set_xlim(mid_x - max_range, mid_x + max_range)
    ax2.set_ylim(mid_y - max_range, mid_y + max_range)
    ax2.set_zlim(mid_z - max_range, mid_z + max_range)
    ax2.view_init(elev=25, azim=-45)

    # ===== 侧视图 XZ =====
    ax3 = fig.add_subplot(2, 2, 3)
    sc3 = ax3.scatter(points[:, 0], points[:, 2], c=points[:, 1],
                      cmap='plasma', s=0.3, alpha=0.6, rasterized=True)
    cbar3 = plt.colorbar(sc3, ax=ax3, shrink=0.8)
    cbar3.set_label('Y (m)', fontsize=10)
    ax3.set_xlabel('X (m)', fontsize=11)
    ax3.set_ylabel('Z (m)', fontsize=11)
    ax3.set_title('点云地图 — 侧视图 XZ (按 Y 着色)', fontweight='bold', fontsize=13)
    ax3.grid(True, alpha=0.2, linestyle=':')

    # ===== Z 直方图 =====
    ax4 = fig.add_subplot(2, 2, 4)
    ax4.hist(points[:, 2], bins=80, color='steelblue', alpha=0.7, edgecolor='white', linewidth=0.5)
    ax4.axvline(np.median(points[:, 2]), color='red', linestyle='--', alpha=0.8, linewidth=1.5,
                label=f"中位数: {np.median(points[:, 2]):.2f} m")
    ax4.axvline(z_min, color='orange', linestyle=':', alpha=0.6, label=f"2%分位: {z_min:.2f} m")
    ax4.axvline(z_max, color='orange', linestyle=':', alpha=0.6, label=f"98%分位: {z_max:.2f} m")
    ax4.set_xlabel('Z (m)', fontsize=11)
    ax4.set_ylabel('点数量', fontsize=11)
    ax4.set_title(f'高度分布 (总 {len(points):,} 点)', fontweight='bold', fontsize=13)
    ax4.legend(fontsize=9)
    ax4.grid(True, alpha=0.3, linestyle=':')

    plt.tight_layout(pad=2)
    output_path = output_dir / "pointcloud_map.png"
    fig.savefig(output_path, dpi=200, bbox_inches='tight', facecolor='white')
    plt.close(fig)
    print(f"  ✅ 点云地图: {output_path}")
    return output_path, points


def plot_combined(positions, points, output_dir):
    """绘制轨迹 + 点云叠加图"""
    # 子采样点云
    if len(points) > 150000:
        idx = np.random.choice(len(points), 150000, replace=False)
        pts = points[idx]
    else:
        pts = points

    fig = plt.figure(figsize=(24, 10))

    # ===== 3D 叠加 =====
    ax1 = fig.add_subplot(1, 2, 1, projection='3d')
    
    # 点云
    ax1.scatter(pts[:, 0], pts[:, 1], pts[:, 2],
                c=pts[:, 2], cmap='gray', s=0.3, alpha=0.4, rasterized=True)
    
    # 轨迹
    ax1.plot(positions[:, 0], positions[:, 1], positions[:, 2],
             'b-', linewidth=2, alpha=0.9, label='轨迹')
    ax1.scatter(positions[::50, 0], positions[::50, 1], positions[::50, 2],
                c='cyan', s=8, alpha=0.6, label='每50帧采样')
    ax1.scatter([positions[0, 0]], [positions[0, 1]], [positions[0, 2]],
                c='lime', s=150, marker='o', edgecolors='black', zorder=10, label='起点')
    ax1.scatter([positions[-1, 0]], [positions[-1, 1]], [positions[-1, 2]],
                c='red', s=150, marker='*', edgecolors='black', zorder=10, label='终点')
    
    ax1.set_xlabel('X (m)', fontsize=12)
    ax1.set_ylabel('Y (m)', fontsize=12)
    ax1.set_zlabel('Z (m)', fontsize=12)
    ax1.set_title('轨迹 + 点云地图 — 3D 叠加', fontweight='bold', fontsize=14)
    ax1.legend(fontsize=9, loc='upper left')
    
    max_range = max(np.ptp(positions[:, 0]), np.ptp(positions[:, 1]), np.ptp(positions[:, 2])) / 2
    mid_x = np.mean(positions[:, 0])
    mid_y = np.mean(positions[:, 1])
    mid_z = np.mean(positions[:, 2])
    ax1.set_xlim(mid_x - max_range, mid_x + max_range)
    ax1.set_ylim(mid_y - max_range, mid_y + max_range)
    ax1.set_zlim(mid_z - max_range, mid_z + max_range)
    ax1.view_init(elev=20, azim=-45)

    # ===== 俯视图 2D 叠加 =====
    ax2 = fig.add_subplot(1, 2, 2)
    
    # 点云
    ax2.scatter(pts[:, 0], pts[:, 1], c=pts[:, 2],
                cmap='viridis', s=0.5, alpha=0.5, rasterized=True)
    
    # 轨迹
    sc_traj = ax2.scatter(positions[:, 0], positions[:, 1],
                          c=range(len(positions)), cmap='hot', s=5, alpha=0.8, label='轨迹')
    ax2.plot(positions[:, 0], positions[:, 1], 'r-', linewidth=1, alpha=0.5)
    ax2.scatter([positions[0, 0]], [positions[0, 1]], c='lime', s=150, marker='o',
                edgecolors='black', zorder=10, label='起点')
    ax2.scatter([positions[-1, 0]], [positions[-1, 1]], c='red', s=150, marker='*',
                edgecolors='black', zorder=10, label='终点')
    
    ax2.set_xlabel('X (m)', fontsize=12)
    ax2.set_ylabel('Y (m)', fontsize=12)
    ax2.set_title('轨迹 + 点云地图 — 俯视图', fontweight='bold', fontsize=14)
    ax2.set_aspect('equal')
    ax2.grid(True, alpha=0.2, linestyle=':')
    ax2.legend(fontsize=9, loc='upper left')

    plt.tight_layout(pad=2)
    output_path = output_dir / "combined_overlay.png"
    fig.savefig(output_path, dpi=200, bbox_inches='tight', facecolor='white')
    plt.close(fig)
    print(f"  ✅ 叠加图: {output_path}")
    return output_path


def main():
    print("=" * 60)
    print("🗺️  SLAM 结果可视化工具")
    print("=" * 60)

    # 1. 加载轨迹
    print("\n📥 加载轨迹...")
    if not os.path.exists(TRAJ_FILE):
        print(f"❌ 轨迹文件不存在: {TRAJ_FILE}")
        sys.exit(1)
    timestamps, positions, quaternions = load_trajectory(TRAJ_FILE)

    # 计算统计
    total_distance, bounds, duration = compute_trajectory_stats(positions, timestamps)
    print(f"\n📊 轨迹统计:")
    print(f"    位姿数:      {len(positions):,}")
    print(f"    行驶距离:    {total_distance:.2f} m")
    print(f"    持续时间:    {duration:.1f} s ({duration/60:.1f} min)")
    print(f"    X 范围:      [{bounds['x'][0]:.2f}, {bounds['x'][1]:.2f}] m")
    print(f"    Y 范围:      [{bounds['y'][0]:.2f}, {bounds['y'][1]:.2f}] m")
    print(f"    Z 范围:      [{bounds['z'][0]:.2f}, {bounds['z'][1]:.2f}] m")

    # 2. 绘制轨迹分析
    print("\n🎨 生成轨迹分析图...")
    plot_trajectory_3d(positions, quaternions, timestamps, OUTPUT_DIR_PATH)

    # 3. 加载并绘制点云地图
    print("\n🎨 生成点云地图...")
    result = plot_pointcloud_map(PCD_DIR, OUTPUT_DIR_PATH)
    
    if result is not None:
        _, points = result
        
        # 4. 绘制叠加图
        print("\n🎨 生成轨迹 + 点云叠加图...")
        plot_combined(positions, points, OUTPUT_DIR_PATH)

    print(f"\n{'=' * 60}")
    print(f"✅ 可视化完成!")
    print(f"📁 输出目录: {OUTPUT_DIR}/")
    print(f"{'=' * 60}")


if __name__ == '__main__':
    main()
