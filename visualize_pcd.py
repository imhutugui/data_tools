#!/usr/bin/env python3
"""
点云质量可视化与分析脚本
读取 PCD 文件，生成多角度可视化图像和统计报告。
"""

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import Normalize
from pathlib import Path
import sys
import json
import argparse
import warnings
warnings.filterwarnings('ignore')

# 默认取最近一次里程计输出的 PCD 目录；可用命令行参数覆盖：
#   python3 visualize_pcd.py [--pcd-dir DIR] [--output-dir DIR]
_parser = argparse.ArgumentParser(description="PCD 点云质量可视化与分析")
_parser.add_argument("--pcd-dir", default="standalone_odometry/result/PCD",
                     help="PCD 文件目录（默认 standalone_odometry/result/PCD）")
_parser.add_argument("--output-dir", default="pcd_analysis",
                     help="分析图输出目录（默认 ./pcd_analysis）")
_args = _parser.parse_args()


def _latest_pcd_dir(base: Path):
    """base 下有子目录时取最新的子目录（如 result/PCD/<时间戳>/），否则用 base 本身。"""
    subs = [p for p in base.iterdir() if p.is_dir()] if base.is_dir() else []
    return max(subs, key=lambda p: p.name) if subs else base


PCD_DIR = _latest_pcd_dir(Path(_args.pcd_dir))
OUTPUT_DIR = Path(_args.output_dir)
OUTPUT_DIR.mkdir(parents=True, exist_ok=True)


def parse_pcd(filepath):
    """解析 ASCII PCD 文件（binary/binary_compressed 格式给出明确提示）"""
    with open(filepath, 'rb') as f:
        head = f.read(4096)
    if b'DATA binary' in head:
        raise ValueError("PCD 为 binary/binary_compressed 格式，本脚本仅支持 ASCII"
                         "（可用 pcl_convert_pcd_ascii_binary 转换）")
    with open(filepath) as f:
        lines = f.readlines()

    data_start = 0
    point_count = 0
    fields = []
    for i, line in enumerate(lines):
        line = line.strip()
        if line.startswith('FIELDS'):
            fields = line.split()[1:]
        elif line.startswith('POINTS'):
            point_count = int(line.split()[1])
        elif line.startswith('DATA ascii'):
            data_start = i + 1
            break

    if not fields:
        raise ValueError("No FIELDS found in PCD header")

    data_lines = lines[data_start:data_start + point_count]

    # Parse line by line for robustness
    parsed = np.zeros((len(data_lines), len(fields)), dtype=np.float64)
    for i, line in enumerate(data_lines):
        vals = line.strip().split()
        for j in range(min(len(vals), len(fields))):
            parsed[i, j] = float(vals[j])

    # Build structured array
    dtype_list = [(f, 'f8') for f in fields]
    structured = np.zeros(len(parsed), dtype=dtype_list)
    for j, f in enumerate(fields):
        structured[f] = parsed[:, j]

    return structured, fields


def analyze_pointcloud(pc, fields, label, output_dir):
    """生成分析报告和可视化"""
    x = np.asarray(pc['x'], dtype=np.float64)
    y = np.asarray(pc['y'], dtype=np.float64)
    z = np.asarray(pc['z'], dtype=np.float64)

    # Validate data - check for NaN/Inf
    valid = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    nan_count = np.sum(~valid)

    if nan_count > 0:
        print(f"  ⚠️ {nan_count} 个无效点 (NaN/Inf), 已过滤")
        x = x[valid]
        y = y[valid]
        z = z[valid]
        if len(x) == 0:
            raise ValueError("所有点均为无效值!")

    has_intensity = 'intensity' in fields
    has_ring = 'ring' in fields
    has_timestamp = 'timestamp' in fields

    if has_intensity:
        intensity = np.asarray(pc['intensity'], dtype=np.float64)[valid]
    if has_ring:
        ring = np.asarray(pc['ring'], dtype=np.int32)[valid]
    if has_timestamp:
        timestamp = np.asarray(pc['timestamp'], dtype=np.float64)[valid]

    n_points = len(x)

    # ===== 统计报告 =====
    stats = {
        'file': label,
        'num_points': int(n_points),
        'nan_points': int(nan_count),
        'x': {
            'min': float(np.round(np.min(x), 4)),
            'max': float(np.round(np.max(x), 4)),
            'mean': float(np.round(np.mean(x), 4)),
            'std': float(np.round(np.std(x), 4)),
        },
        'y': {
            'min': float(np.round(np.min(y), 4)),
            'max': float(np.round(np.max(y), 4)),
            'mean': float(np.round(np.mean(y), 4)),
            'std': float(np.round(np.std(y), 4)),
        },
        'z': {
            'min': float(np.round(np.min(z), 4)),
            'max': float(np.round(np.max(z), 4)),
            'mean': float(np.round(np.mean(z), 4)),
            'std': float(np.round(np.std(z), 4)),
        },
    }

    bbox_min = np.array([np.min(x), np.min(y), np.min(z)])
    bbox_max = np.array([np.max(x), np.max(y), np.max(z)])
    bbox_diag = np.linalg.norm(bbox_max - bbox_min)
    stats['bbox_diagonal'] = float(np.round(bbox_diag, 4))

    # 密度估算
    if bbox_diag > 0:
        sx = bbox_max[0] - bbox_min[0]
        sy = bbox_max[1] - bbox_min[1]
        sz = bbox_max[2] - bbox_min[2]
        surface_area = 2 * (sx*sy + sx*sz + sy*sz)
        volume = sx * sy * sz if sx > 0 and sy > 0 and sz > 0 else surface_area * 0.1
        if surface_area > 0:
            stats['density_points_per_m2'] = float(np.round(n_points / surface_area, 1))
            stats['density_points_per_m3'] = float(np.round(n_points / volume, 1)) if volume > 0 else None
        else:
            stats['density_points_per_m2'] = None
            stats['density_points_per_m3'] = None
    else:
        stats['density_points_per_m2'] = None
        stats['density_points_per_m3'] = None

    # 离群点检测（基于Z-score）
    zscore_threshold = 3.5
    x_zscore = np.abs((x - np.mean(x)) / np.std(x)) if np.std(x) > 1e-8 else np.zeros_like(x)
    y_zscore = np.abs((y - np.mean(y)) / np.std(y)) if np.std(y) > 1e-8 else np.zeros_like(y)
    z_zscore = np.abs((z - np.mean(z)) / np.std(z)) if np.std(z) > 1e-8 else np.zeros_like(z)
    outlier_mask = (x_zscore > zscore_threshold) | (y_zscore > zscore_threshold) | (z_zscore > zscore_threshold)
    stats['outlier_count'] = int(np.sum(outlier_mask))
    stats['outlier_pct'] = float(np.round(np.sum(outlier_mask) / n_points * 100, 2))

    # 强度统计
    if has_intensity:
        stats['intensity'] = {
            'min': float(np.round(np.min(intensity), 1)),
            'max': float(np.round(np.max(intensity), 1)),
            'mean': float(np.round(np.mean(intensity), 1)),
            'std': float(np.round(np.std(intensity), 1)),
        }

    # Ring 统计
    if has_ring:
        unique_rings = np.unique(ring)
        stats['ring_count'] = int(len(unique_rings))
        stats['ring_ids'] = [int(r) for r in sorted(unique_rings)]
        stats['points_per_ring'] = {
            f'ring_{int(r)}': int(np.sum(ring == r))
            for r in sorted(unique_rings)
        }

    # 范围统计
    ptp_x = stats['x']['max'] - stats['x']['min']
    ptp_y = stats['y']['max'] - stats['y']['min']
    ptp_z = stats['z']['max'] - stats['z']['min']
    max_range = max(ptp_x, ptp_y, ptp_z)

    # 打印报告
    print("=" * 60)
    print(f"📊 点云分析报告: {label}")
    print("=" * 60)
    print(f"  点数:       {n_points:,}")
    print(f"  无效点:     {nan_count} (已过滤)")
    print(f"  包围盒:     X[{stats['x']['min']:.2f}, {stats['x']['max']:.2f}]  "
          f"Y[{stats['y']['min']:.2f}, {stats['y']['max']:.2f}]  "
          f"Z[{stats['z']['min']:.2f}, {stats['z']['max']:.2f}]")
    print(f"  范围 (X/Y/Z):  {ptp_x:.2f} / {ptp_y:.2f} / {ptp_z:.2f} m")
    print(f"  对角线:     {bbox_diag:.2f} m")
    if stats['density_points_per_m3']:
        print(f"  体积密度:   {stats['density_points_per_m3']:.0f} 点/m³")
    print(f"  离群点:     {stats['outlier_count']:,} ({stats['outlier_pct']:.2f}%)")
    if has_intensity:
        print(f"  强度:       [{stats['intensity']['min']:.1f}, {stats['intensity']['max']:.1f}]  "
              f"均值={stats['intensity']['mean']:.1f}  σ={stats['intensity']['std']:.1f}")
    if has_ring:
        print(f"  扫描线:     {stats['ring_count']} 条 (ID: {stats['ring_ids'][0]}~{stats['ring_ids'][-1]})")
    print()

    # 保存统计
    with open(output_dir / f"{Path(label).stem}_stats.json", 'w') as f:
        json.dump(stats, f, indent=2)

    # ===== 可视化 =====
    fig = plt.figure(figsize=(22, 26))

    # 根据范围调整点大小
    pt_size = max(0.1, min(1.0, 30.0 / np.sqrt(n_points)))

    # --- (1) 俯视图 XY (按高度着色) ---
    ax1 = fig.add_subplot(4, 2, 1)
    sc1 = ax1.scatter(x, y, c=z, s=pt_size, cmap='viridis', alpha=0.6)
    cbar1 = plt.colorbar(sc1, ax=ax1, label='Z (m)', shrink=0.8)
    ax1.set_xlabel('X (m)')
    ax1.set_ylabel('Y (m)')
    ax1.set_title(f'俯视图 XY (按 Z 着色) — {n_points:,} 点', fontweight='bold')
    ax1.set_aspect('equal')
    ax1.grid(True, alpha=0.3)

    # --- (2) 侧视图 XZ ---
    ax2 = fig.add_subplot(4, 2, 2)
    sc2 = ax2.scatter(x, z, c=y, s=pt_size, cmap='plasma', alpha=0.6)
    cbar2 = plt.colorbar(sc2, ax=ax2, label='Y (m)', shrink=0.8)
    ax2.set_xlabel('X (m)')
    ax2.set_ylabel('Z (m)')
    ax2.set_title(f'侧视图 XZ (按 Y 着色)', fontweight='bold')
    ax2.set_aspect('equal') if max_range < 100 else None
    ax2.grid(True, alpha=0.3)

    # --- (3) 前视图 YZ ---
    ax3 = fig.add_subplot(4, 2, 3)
    sc3 = ax3.scatter(y, z, c=x, s=pt_size, cmap='inferno', alpha=0.6)
    cbar3 = plt.colorbar(sc3, ax=ax3, label='X (m)', shrink=0.8)
    ax3.set_xlabel('Y (m)')
    ax3.set_ylabel('Z (m)')
    ax3.set_title(f'前视图 YZ (按 X 着色)', fontweight='bold')
    ax3.set_aspect('equal') if max_range < 100 else None
    ax3.grid(True, alpha=0.3)

    # --- (4) 俯视图 XY (按强度着色) ---
    if has_intensity:
        ax4 = fig.add_subplot(4, 2, 4)
        vmin = np.percentile(intensity, 1)
        vmax = np.percentile(intensity, 99)
        sc4 = ax4.scatter(x, y, c=intensity, s=pt_size, cmap='hot',
                          alpha=0.6, norm=Normalize(vmin=vmin, vmax=vmax))
        cbar4 = plt.colorbar(sc4, ax=ax4, label='Intensity', shrink=0.8)
        ax4.set_xlabel('X (m)')
        ax4.set_ylabel('Y (m)')
        ax4.set_title(f'俯视图 XY (按强度着色)', fontweight='bold')
        ax4.set_aspect('equal')
        ax4.grid(True, alpha=0.3)
    else:
        ax4 = fig.add_subplot(4, 2, 4)
        ax4.text(0.5, 0.5, '无强度数据', ha='center', va='center', fontsize=16)
        ax4.set_title('强度着色 — 不可用')

    # --- (5) 雷达扫描剖面 (径向距离 vs Z) ---
    ax5 = fig.add_subplot(4, 2, 5)
    dist = np.sqrt(x**2 + y**2)
    sc5 = ax5.scatter(dist, z, c=dist, s=pt_size, cmap='Spectral', alpha=0.5)
    cbar5 = plt.colorbar(sc5, ax=ax5, label='径向距离 (m)', shrink=0.8)
    ax5.set_xlabel('径向距离 $\\sqrt{X^2+Y^2}$ (m)')
    ax5.set_ylabel('Z (m)')
    ax5.set_title(f'扫描剖面 (径向距离 vs Z)', fontweight='bold')
    ax5.grid(True, alpha=0.3)

    # --- (6) 强度直方图 ---
    if has_intensity:
        ax6 = fig.add_subplot(4, 2, 6)
        ax6.hist(intensity, bins=100, color='firebrick', alpha=0.7, log=True)
        ax6.axvline(stats['intensity']['mean'], color='blue', linestyle='--',
                    alpha=0.8, label=f"均值={stats['intensity']['mean']:.1f}")
        ax6.axvline(stats['intensity']['min'], color='green', linestyle=':', alpha=0.6, label=f"min={stats['intensity']['min']:.0f}")
        ax6.axvline(stats['intensity']['max'], color='red', linestyle=':', alpha=0.6, label=f"max={stats['intensity']['max']:.0f}")
        ax6.set_xlabel('Intensity')
        ax6.set_ylabel('Count (log scale)')
        ax6.set_title('强度分布', fontweight='bold')
        ax6.legend(fontsize=8)
        ax6.grid(True, alpha=0.3)
    else:
        ax6 = fig.add_subplot(4, 2, 6)
        ax6.text(0.5, 0.5, '无强度数据', ha='center', va='center', fontsize=16)
        ax6.set_title('强度分布 — 不可用')

    # --- (7) 扫描线着色 ---
    if has_ring:
        unique_rings_sorted = sorted(np.unique(ring))
        n_rings = len(unique_rings_sorted)
        ax7 = fig.add_subplot(4, 2, 7, projection='3d')
        cmap_ring = plt.cm.tab20 if n_rings <= 20 else plt.cm.gist_ncar
        for idx, r_id in enumerate(unique_rings_sorted):
            mask = (ring == r_id)
            pts = np.sum(mask)
            # 对少量点取子采样避免过密
            if pts > 5000:
                sub = np.random.choice(pts, 5000, replace=False)
                mask_idx = np.where(mask)[0][sub]
                x_sub = x[mask_idx]
                y_sub = y[mask_idx]
                z_sub = z[mask_idx]
            else:
                x_sub, y_sub, z_sub = x[mask], y[mask], z[mask]
            color_val = idx / max(n_rings - 1, 1)
            ax7.scatter(x_sub, y_sub, z_sub,
                       c=[cmap_ring(color_val)], s=0.8, alpha=0.6,
                       label=f'#{int(r_id)}')
        ax7.set_xlabel('X (m)')
        ax7.set_ylabel('Y (m)')
        ax7.set_zlabel('Z (m)')
        ax7.set_title(f'3D 扫描线着色 ({n_rings} 线, 每线子采样≤5000点)', fontweight='bold')
        if n_rings <= 16:
            ax7.legend(loc='upper right', markerscale=3, fontsize=5, ncol=2)
    else:
        ax7 = fig.add_subplot(4, 2, 7)
        ax7.text(0.5, 0.5, '无 Ring 数据', ha='center', va='center', fontsize=16)
        ax7.set_title('3D 扫描线 — 不可用')

    # --- (8) 高度与径向距离分布 ---
    ax8 = fig.add_subplot(4, 2, 8)
    # 双轴直方图
    ax8.hist(z, bins=60, color='steelblue', alpha=0.6, density=True,
             label=f'Z (μ={np.mean(z):.2f}, σ={np.std(z):.2f})')
    ax8_2 = ax8.twinx()
    ax8_2.hist(dist, bins=60, color='coral', alpha=0.4, density=True,
               label=f'距离 (μ={np.mean(dist):.2f}, σ={np.std(dist):.2f})')
    lines1, labels1 = ax8.get_legend_handles_labels()
    lines2, labels2 = ax8_2.get_legend_handles_labels()
    ax8.legend(lines1 + lines2, labels1 + labels2, fontsize=8)
    ax8.set_xlabel('Z / 径向距离 (m)')
    ax8.set_ylabel('密度 (Z)')
    ax8_2.set_ylabel('密度 (距离)')
    ax8.set_title(f'高度与径向距离分布', fontweight='bold')
    ax8.grid(True, alpha=0.3)

    plt.tight_layout(pad=2.5)
    output_path = output_dir / f"{Path(label).stem}_analysis.png"
    fig.savefig(output_path, dpi=180, bbox_inches='tight', facecolor='white')
    plt.close(fig)
    print(f"  ✅ 可视化保存: {output_path}")
    print()

    return stats


def main():
    pcd_files = sorted(PCD_DIR.glob("*.pcd"))

    if not pcd_files:
        print("❌ 未找到 PCD 文件!")
        sys.exit(1)

    # 只分析前 3 帧（如果超过 3 帧）
    if len(pcd_files) > 3:
        print(f"📂 共 {len(pcd_files)} 个 PCD 文件，分析前 3 帧作为样本\n")
        pcd_files = pcd_files[:3]
    else:
        print(f"📂 共 {len(pcd_files)} 个 PCD 文件\n")

    all_stats = []
    for i, pcd_file in enumerate(pcd_files):
        print(f"[{i+1}/{len(pcd_files)}] 处理: {pcd_file.name}")
        try:
            pc, fields = parse_pcd(pcd_file)
            print(f"   字段: {fields}")
            print(f"   点数: {len(pc):,}")
            stats = analyze_pointcloud(pc, fields, pcd_file.stem, OUTPUT_DIR)
            all_stats.append(stats)
        except Exception as e:
            print(f"   ❌ 错误: {e}")
            import traceback
            traceback.print_exc()

    # ===== 汇总报告 =====
    print("\n" + "=" * 60)
    print("📋 点云质量综合汇总")
    print("=" * 60)

    if all_stats:
        point_counts = [s['num_points'] for s in all_stats]
        print(f"  分析帧数:           {len(all_stats)}")
        consistent = len(set(point_counts)) == 1
        if consistent:
            print(f"  每帧点数:           {point_counts[0]:,}  ✅ 全部一致")
        else:
            print(f"  每帧点数:           {min(point_counts):,} ~ {max(point_counts):,}  ⚠️ 不一致!")

        x_ranges = [s['x']['max'] - s['x']['min'] for s in all_stats]
        y_ranges = [s['y']['max'] - s['y']['min'] for s in all_stats]
        z_ranges = [s['z']['max'] - s['z']['min'] for s in all_stats]
        print(f"  X 范围:             {min(x_ranges):.2f} ~ {max(x_ranges):.2f} m")
        print(f"  Y 范围:             {min(y_ranges):.2f} ~ {max(y_ranges):.2f} m")
        print(f"  Z 范围:             {min(z_ranges):.2f} ~ {max(z_ranges):.2f} m")

        outlier_pcts = [s['outlier_pct'] for s in all_stats]
        print(f"  离群点比例:         {min(outlier_pcts):.2f}% ~ {max(outlier_pcts):.2f}%")

        if 'intensity' in all_stats[0]:
            int_means = [s['intensity']['mean'] for s in all_stats]
            print(f"  强度均值范围:       {min(int_means):.1f} ~ {max(int_means):.1f}")
            int_stds = [s['intensity']['std'] for s in all_stats]
            print(f"  强度标准差范围:     {min(int_stds):.1f} ~ {max(int_stds):.1f}")

        if 'ring_count' in all_stats[0]:
            print(f"  扫描线数:           {all_stats[0]['ring_count']} 条")

        print(f"\n  📁 分析输出: {OUTPUT_DIR}/")

    # 保存汇总
    with open(OUTPUT_DIR / "summary_report.json", 'w') as f:
        json.dump({
            'num_files': len(all_stats),
            'consistent_points': len(set(point_counts)) == 1 if all_stats else False,
            'point_counts': point_counts if all_stats else [],
            'files_analyzed': [s['file'] for s in all_stats],
        }, f, indent=2)

    print("\n✅ 分析完成!")


if __name__ == '__main__':
    main()
