#!/usr/bin/env python3
"""
SLAM 结果交互式 3D 可视化 (基于 PyVista)
支持鼠标拖拽旋转/平移/缩放，实时查看轨迹和点云地图

用法:
  python3 visualize_slam_interactive.py                    # 启动交互式窗口
  python3 visualize_slam_interactive.py --screenshot       # 截图保存
  python3 visualize_slam_interactive.py --animate          # 录制轨迹回放动画
"""

import os
import sys
import argparse
import numpy as np
from pathlib import Path
from pypcd4 import PointCloud
import pyvista as pv

# ============ 配置 ============
TRAJ_FILE = "standalone_odometry/result/traj/traj_20260716_155013.tum"
PCD_DIR = "standalone_odometry/result/PCD/20260716_155013"
OUTPUT_DIR = "standalone_odometry/result/visualization"

OUTPUT_DIR_PATH = Path(OUTPUT_DIR)
OUTPUT_DIR_PATH.mkdir(parents=True, exist_ok=True)

# macOS 离屏渲染检测
_IS_MACOS = sys.platform == "darwin"
if _IS_MACOS:
    print("  ℹ️  macOS 检测: 离屏截图/动画模式需要 Xvfb 支持")


def load_trajectory(filepath):
    """加载 TUM 格式轨迹，文件不存在时返回 None"""
    if not os.path.exists(filepath):
        print(f"  ⚠️  轨迹文件不存在: {filepath}")
        return None, None, None

    rows = []
    with open(filepath) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            parts = line.split()
            if len(parts) == 8:
                rows.append([float(p) for p in parts])
            elif len(parts) > 0:
                # 忽略不完整的最后一行
                pass

    if len(rows) < 2:
        print(f"  ⚠️  轨迹有效位姿不足: {len(rows)} 个")
        return None, None, None

    data = np.array(rows)
    timestamps = data[:, 0]
    positions = data[:, 1:4]
    quaternions = data[:, 4:8]
    print(f"  📍 轨迹: {len(positions)} 个位姿")
    return timestamps, positions, quaternions


def load_pointclouds(pcd_dir, max_points_total=1_000_000):
    """加载所有 PCD 文件并合并成一个点云，自动子采样"""
    pcd_files = sorted(Path(pcd_dir).glob("*.pcd"))
    print(f"  📂 加载 {len(pcd_files)} 个 PCD 文件...")

    # 先扫描总点数
    total_points = 0
    for f in pcd_files:
        pc = PointCloud.from_path(str(f))
        total_points += pc.numpy().shape[0]

    print(f"     总点数: {total_points:,}")

    sample_ratio = min(1.0, max_points_total / total_points) if total_points > 0 else 1.0
    if sample_ratio < 1.0:
        print(f"     子采样至 ~{int(total_points * sample_ratio):,} 点")

    all_points = []
    all_intensities = []

    for f in pcd_files:
        pc = PointCloud.from_path(str(f))
        arr = pc.numpy()

        if sample_ratio < 1.0:
            n = arr.shape[0]
            keep = max(1, int(n * sample_ratio))
            idx = np.random.choice(n, keep, replace=False)
            arr = arr[idx]

        all_points.append(arr[:, :3])
        all_intensities.append(arr[:, 6])

    points = np.vstack(all_points)
    intensities = np.concatenate(all_intensities)

    print(f"     加载完成: {len(points):,} 点")
    return points, intensities


def compute_stats(positions, timestamps, points):
    """计算统计信息"""
    deltas = np.diff(positions, axis=0)
    distances = np.linalg.norm(deltas, axis=1)
    total_distance = np.sum(distances)
    duration = timestamps[-1] - timestamps[0]

    return {
        "poses": len(positions),
        "distance": total_distance,
        "duration": duration,
        "points": len(points),
        "x_range": (float(positions[:, 0].min()), float(positions[:, 0].max())),
        "y_range": (float(positions[:, 1].min()), float(positions[:, 1].max())),
        "z_range": (float(positions[:, 2].min()), float(positions[:, 2].max())),
    }


def create_plotter(pc_mesh, stats, offscreen=False,
                   traj_line=None, start_marker=None,
                   end_marker=None, sample_markers=None):
    """创建并配置 PyVista 绘图器

    traj_line / start_marker / end_marker / sample_markers 可选
    当没有轨迹时传 None，跳过轨迹相关元素的渲染。
    """
    pv.set_plot_theme("document")

    plotter = pv.Plotter(
        window_size=[1920, 1080],
        off_screen=offscreen,
        title="SLAM 结果 — 3D 交互式可视化",
        lighting="three lights",
    )

    # ---- 1) 点云地图 (按高度着色) ----
    plotter.add_mesh(
        pc_mesh,
        scalars="height",
        cmap="viridis",
        point_size=2.0,
        style="points",
        opacity=0.7,
        render_points_as_spheres=False,
        lighting=False,
        name="pointcloud",
    )

    # ---- 2) 轨迹相关 (如有) ----
    has_traj = traj_line is not None

    if has_traj:
        plotter.add_mesh(
            traj_line,
            color="red",
            line_width=3.0,
            label="轨迹路径",
            name="trajectory",
        )
        if sample_markers is not None:
            plotter.add_mesh(
                sample_markers,
                color="orange",
                point_size=6.0,
                style="points",
                label="每100帧采样",
                name="samples",
            )
        if start_marker is not None:
            plotter.add_mesh(
                start_marker,
                color="lime",
                point_size=20.0,
                style="points",
                label="起点",
                name="start",
            )
        if end_marker is not None:
            plotter.add_mesh(
                end_marker,
                color="red",
                point_size=25.0,
                style="points",
                label="终点",
                name="end",
            )

    # ---- 场景配置 ----
    center = np.mean(pc_mesh.points, axis=0) if pc_mesh.n_points > 0 else np.zeros(3)
    plotter.camera_position = [
        center + np.array([40, 30, 25]),
        center,
        np.array([0, 0, 1]),
    ]
    plotter.camera.zoom(0.85)

    # 坐标轴
    plotter.show_grid(
        color="gray",
        grid="back",
        location="outer",
        xtitle="X (m)",
        ytitle="Y (m)",
        ztitle="Z (m)",
        font_size=10,
    )
    plotter.add_axes(
        line_width=2, labels_off=False,
        x_color="red", y_color="green", z_color="blue",
    )

    # 图例 (仅在有轨迹时显示)
    if has_traj:
        plotter.add_legend(border=True, size=(0.15, 0.15))

    # 统计信息叠加
    info_lines = [
        "SLAM 结果摘要",
        "─" * 25,
    ]
    if stats.get("poses"):
        info_lines.append(f"位姿:      {stats['poses']:,}")
    if stats.get("distance"):
        info_lines.append(f"距离:      {stats['distance']:.1f} m")
    if stats.get("duration"):
        info_lines.append(f"时长:      {stats['duration']:.0f} s ({stats['duration']/60:.1f} min)")
    if stats.get("points"):
        info_lines.append(f"地图点:    {stats['points']:,}")
    if stats.get("x_range"):
        info_lines.append(f"X范围:    [{stats['x_range'][0]:.1f}, {stats['x_range'][1]:.1f}] m")
    if stats.get("y_range"):
        info_lines.append(f"Y范围:    [{stats['y_range'][0]:.1f}, {stats['y_range'][1]:.1f}] m")
    if stats.get("z_range"):
        info_lines.append(f"Z范围:    [{stats['z_range'][0]:.2f}, {stats['z_range'][1]:.2f}] m")
    plotter.add_text(
        "\n".join(info_lines), position="upper_left",
        font_size=12, color="black", shadow=True,
    )

    # 快捷键提示
    help_text = (
        "快捷键\n"
        " [Q] 退出  [R] 重置视图\n"
        " [W] 线框  [S] 截图  [H] 帮助"
    )
    plotter.add_text(
        help_text, position="lower_right",
        font_size=10, color="gray", shadow=True,
    )

    return plotter


def setup_key_callbacks(plotter, initial_cam_pos):
    """注册键盘快捷键"""
    def screenshot():
        path = OUTPUT_DIR_PATH / "interactive_screenshot.png"
        plotter.screenshot(str(path))
        print(f"  📸 截图保存至: {path}")

    def reset_view():
        plotter.camera_position = initial_cam_pos
        print("  🔄 视角已重置")

    try:
        plotter.add_key_event("s", screenshot)
        plotter.add_key_event("S", screenshot)
        plotter.add_key_event("r", reset_view)
        plotter.add_key_event("R", reset_view)
        plotter.add_key_event("q", lambda: plotter.close())
        plotter.add_key_event("Q", lambda: plotter.close())
    except AttributeError:
        print("  ⚠️  当前 PyVista 版本不支持键盘快捷键绑定")


def visualize_interactive(*args, **kwargs):
    """启动交互式可视化窗口"""
    print("\n" + "=" * 60)
    print("🚀 启动交互式 3D 可视化...")
    print("   🖱️  左键拖拽: 旋转 | 滚轮: 缩放 | 中键: 平移")
    print("   ⌨️  Q: 退出  S: 截图  R: 重置视角")
    print("=" * 60 + "\n")

    plotter = create_plotter(*args, **kwargs, offscreen=False)
    # 记录初始视角用于重置
    init_cam = list(plotter.camera_position)
    setup_key_callbacks(plotter, init_cam)
    plotter.show()


def save_screenshot(*args, dataset_name="unknown", **kwargs):
    """截图保存"""
    print("  📸 生成截图...")

    plotter = create_plotter(*args, **kwargs, offscreen=True)
    path = OUTPUT_DIR_PATH / f"interactive_{dataset_name}.png"
    try:
        plotter.screenshot(str(path), window_size=[2560, 1440])
        print(f"  ✅ 截图保存至: {path}")
    except RuntimeError:
        # off_screen 失败时，改用 show + screenshot
        try:
            print("     启动临时窗口进行截图（窗口会自动关闭）...")
            plotter.show(auto_close=False)
            plotter.screenshot(str(path), window_size=[2560, 1440])
            plotter.close()
            print(f"  ✅ 截图保存至: {path}")
        except Exception as e:
            print(f"  ❌ 截图失败: {e}")
            print("     请尝试: brew install xvfb && xvfb-run python3 visualize_slam_interactive.py --screenshot")
            sys.exit(1)
    else:
        plotter.close()
    return path


def render_animation(traj_points, *args, **kwargs):
    """生成轨迹回放动画"""
    print("  🎬 生成轨迹回放动画...")

    if len(traj_points) < 3:
        print("  ❌ 轨迹点太少，无法生成动画")
        return

    # macOS 离屏渲染不可靠
    if _IS_MACOS:
        print("     ⚠️  macOS 动画模式需要 Xvfb: brew install xvfb")
        print("     当前尝试 off_screen 模式...")

    plotter = create_plotter(*args, **kwargs, offscreen=True)

    n_frames = min(200, len(traj_points))
    step = max(1, len(traj_points) // n_frames)

    # 预先创建轨迹进度线，后续只更新点
    progress_line = pv.lines_from_points(traj_points[:1])
    plotter.add_mesh(progress_line, color="red", line_width=4.0, name="progress")

    orig_cam = list(plotter.camera_position)
    center = np.mean(traj_points, axis=0)

    try:
        movie_path = str(OUTPUT_DIR_PATH / "trajectory_animation.mp4")
        plotter.open_movie(movie_path, framerate=30)

        focus_pos = center.copy()
        for i in range(0, len(traj_points), step):
            # 更新轨迹进度线
            plotter.remove_actor(progress_line, render=False)
            progress_line = pv.lines_from_points(traj_points[: i + 1])
            plotter.add_mesh(progress_line, color="red", line_width=4.0,
                             name="progress", render=False)

            # 平滑跟踪相机
            if i > 0:
                focus_pos = focus_pos * 0.9 + traj_points[i] * 0.1
            try:
                plotter.set_focus(focus_pos)
            except AttributeError:
                pass

            plotter.write_frame()

        plotter.close()
        print(f"  ✅ 动画保存至: {movie_path}")
    except Exception as e:
        print(f"  ❌ 动画生成失败: {e}")
        print("     请尝试在完整桌面环境下运行，或安装 ffmpeg")
        plotter.close()


def main():
    parser = argparse.ArgumentParser(description="SLAM 交互式 3D 可视化 (PyVista)")
    parser.add_argument("--traj", type=str, default=TRAJ_FILE,
                        help=f"轨迹 TUM 文件路径 (默认: {TRAJ_FILE})")
    parser.add_argument("--pcd-dir", type=str, default=PCD_DIR,
                        help=f"PCD 点云目录路径 (默认: {PCD_DIR})")
    parser.add_argument("--screenshot", action="store_true", help="截图模式")
    parser.add_argument("--animate", action="store_true", help="轨迹回放动画模式")
    parser.add_argument("--max-points", type=int, default=1_000_000,
                        help="最大可视化点数 (默认 1,000,000)")
    args = parser.parse_args()

    # === 解析数据集 ===
    traj_path = args.traj
    pcd_dir_path = args.pcd_dir

    dataset_name = Path(pcd_dir_path).name if os.path.exists(pcd_dir_path) else Path(traj_path).stem

    print("=" * 60)
    print(f"🗺️  SLAM 结果 — 交互式 3D 可视化 [数据集: {dataset_name}]")
    print("=" * 60)

    # 1. 检查数据
    print("\n📥 加载数据...")
    if not os.path.exists(pcd_dir_path):
        print(f"❌ PCD 目录不存在: {pcd_dir_path}")
        sys.exit(1)

    # 加载轨迹（可选）
    timestamps, positions, quaternions = load_trajectory(traj_path)
    has_traj = positions is not None

    if not has_traj:
        print("  ℹ️  无轨迹数据，仅显示点云地图")

    # 加载点云
    points, intensities = load_pointclouds(pcd_dir_path, max_points_total=args.max_points)

    # 2. 创建网格
    print("\n🔧 构建场景...")
    pc_mesh = pv.PolyData(points)
    pc_mesh.point_data["intensity"] = intensities
    pc_mesh.point_data["height"] = points[:, 2]

    # 轨迹线 + 标记（可选）
    traj_line = start_marker = end_marker = sample_markers = None
    if has_traj:
        traj_line = pv.lines_from_points(positions)
        start_marker = pv.PolyData(positions[:1])
        end_marker = pv.PolyData(positions[-1:])
        sample_indices = np.arange(0, len(positions), 100)
        sample_markers = pv.PolyData(positions[sample_indices])

    # 3. 计算统计
    stats = compute_stats(positions, timestamps, points) if has_traj else {
        "points": len(points),
    }
    if has_traj:
        print(f"\n📊 统计:")
        print(f"  位姿:  {stats['poses']:,}  距离: {stats['distance']:.1f} m  "
              f"时长: {stats['duration']:.0f}s ({stats['duration']/60:.1f} min)")
        print(f"  地图:  {stats['points']:,} 点")
    else:
        print(f"\n📊 统计: 点云 {stats['points']:,} 点")

    # 4. 场景公共参数
    scene_args = (pc_mesh, stats)
    scene_kwargs = {
        "traj_line": traj_line,
        "start_marker": start_marker,
        "end_marker": end_marker,
        "sample_markers": sample_markers,
    }

    # 5. 执行模式
    if args.screenshot:
        save_screenshot(*scene_args, dataset_name=dataset_name, **scene_kwargs)
    elif args.animate:
        if not has_traj:
            print("  ❌ 无轨迹数据，无法生成动画")
            sys.exit(1)
        render_animation(positions, *scene_args, **scene_kwargs)
    else:
        visualize_interactive(*scene_args, **scene_kwargs)

    print("\n✅ 完成!")


if __name__ == "__main__":
    main()
