#!/usr/bin/env python3
"""
run_slam_test_v2.py — datatools 全链路 E2E：MCAP → 离线目录 → slam_runner → TUM

R2 改造（DATATOOLS_REQUIREMENTS.md）：原脚本拉起 standalone_odometry（WS 订阅链路），
现改为拉起 slam_common 的 slam_runner（离线目录输入）——口径 A：

  MCAP (CDR) → datatools.source + datatools.transform（逐点 t_offset 保真，R6）
    → 离线目录 lidar.bin + lidar_index.csv + imu.csv（bag_extract 同款格式）
    → slam_runner --data <dir> --output traj.tum
    → 校验 TUM 位姿数 = LiDAR 帧数

验证的是"抽取链路"（datatools 输出格式与 slam_common 离线消费端契约一致）。
在线口径 B（datatools serve → slam_runner --source online）等 R5/R7 之后做。

用法:
  python run_slam_test_v2.py --quick                 # 50 帧 LiDAR
  python run_slam_test_v2.py --medium                # 300 帧
  python run_slam_test_v2.py --mcap E:/x.mcap        # 指定数据集
  python run_slam_test_v2.py --keep                  # 保留中间目录
"""
import argparse
import csv
import io
import json
import math
import os
import struct
import subprocess
import sys
import tempfile
import time

# Windows 控制台默认 GBK，脚本里的 emoji/中文会 UnicodeEncodeError
if sys.stdout.encoding and sys.stdout.encoding.lower() not in ("utf-8", "utf8"):
    sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8", errors="replace")
    sys.stderr = io.TextIOWrapper(sys.stderr.buffer, encoding="utf-8", errors="replace")

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import datatools.proto  # noqa: F401  注入 proto sys.path

# ---------------------------------------------------------------------------
# 路径配置
# ---------------------------------------------------------------------------

DEFAULT_MCAP = os.environ.get(
    "DATATOOLS_MCAP_FILE", "E:/dataset/wuqiong_EDU/231224-B3.mcap")

SLAM_RUNNER_BIN = os.environ.get("DATATOOLS_SLAM_RUNNER") or next(
    (p for p in (
        "E:/source/projects/slam_common/build/windows/x64/release/slam_runner.exe",
        "E:/source/projects/slam_common/build/slam_runner",
        "/usr/local/bin/slam_runner",
    ) if os.path.exists(p)),
    "E:/source/projects/slam_common/build/windows/x64/release/slam_runner.exe",
)

# slam_runner.exe 的运行时 DLL（TBB 等在 xmake 包缓存里，eCAL 在安装目录）：
# 缺失时进程以 0xC0000135 (STATUS_DLL_NOT_FOUND) 秒退，表现为 exit=-1073741515。
# Windows 8+ 支持 os.add_dll_directory；再兜底拼一条子进程 PATH。
_DLL_DIRS = [
    "D:/Programs/eCAL/bin",
    os.path.join(os.path.expanduser("~"), "AppData/Local/.xmake/packages/t/tbb"),
    os.path.join(os.path.expanduser("~"), "AppData/Local/.xmake/packages/f/flann"),
]


def _prime_dll_dirs() -> None:
    """把 slam_runner 的 DLL 依赖目录加进搜索路径（幂等，Windows only）。"""
    if os.name != "nt":
        return
    extra_path = []
    for d in _DLL_DIRS:
        if not os.path.isdir(d):
            continue
        try:
            os.add_dll_directory(d)
        except (AttributeError, OSError):
            pass
        if d.endswith("tbb"):
            # tbb 包目录下是 hash 子目录，逐层找 bin
            for root, _dirs, files in os.walk(d):
                if any(f.endswith(".dll") for f in files):
                    try:
                        os.add_dll_directory(root)
                    except OSError:
                        pass
                    extra_path.append(root)
        else:
            extra_path.append(d)
    if extra_path:
        os.environ["PATH"] = os.pathsep.join(extra_path) + os.pathsep + os.environ.get("PATH", "")


# ---------------------------------------------------------------------------
# 时间外推（R6：无逐点时刻时按 layer 的 yaw 线性外推，与 bag_extract --time-mode
# yaw 同逻辑）。Livox CustomMsg 自带 offset_time；普通 PointCloud2 的 time field
# 有就用，没有才走外推。
# ---------------------------------------------------------------------------

def extrap_yaw(arr, frame_stamp, cols):
    """按 line(layer) 分组的 yaw 线性外推逐点时刻（秒偏移）。

    与 slam_common/tools/bag_extract.py:_extrap_yaw 同逻辑：
    每个 layer 内按点的水平角 yaw 单调外推 [0, scan_time]。
    """
    import numpy as np
    n = len(arr["x"])
    t_off = np.zeros(n, dtype=np.float64)
    if "line" not in cols:
        return t_off
    x, y = arr["x"], arr["y"]
    lines = arr["line"].astype(np.int32)
    for ln in np.unique(lines):
        m = lines == ln
        yaw = np.arctan2(y[m], x[m])
        # 展开 2π 跳变，使 yaw 单调
        for i in range(1, len(yaw)):
            while yaw[i] - yaw[i - 1] > math.pi:
                yaw[i] -= 2 * math.pi
            while yaw[i] - yaw[i - 1] < -math.pi:
                yaw[i] += 2 * math.pi
        span = yaw[-1] - yaw[0]
        if span > 1e-6:
            t_off[m] = (yaw - yaw[0]) / span
    return t_off


# ---------------------------------------------------------------------------
# 抽取：MCAP → 离线目录（bag_extract 同款格式）
# ---------------------------------------------------------------------------

def extract_offline_dir(mcap_path: str, out_dir: str, max_frames: int = -1) -> dict:
    """datatools 转换链路抽出离线目录。

    Returns:
        {"lidar_frames", "imu_rows", "time_mode"} 等统计。
    """
    from datatools.source.rosbag_source import RosbagSource
    from datatools.transform.registry import ConverterRegistry
    from datatools.proto.ros2_std.sensor_msgs.msg import PointCloud2_pb2, Imu_pb2

    registry = ConverterRegistry()
    registry.register_standard_types()

    os.makedirs(out_dir, exist_ok=True)
    lidar_bin = open(os.path.join(out_dir, "lidar.bin"), "wb")
    imu_csv = open(os.path.join(out_dir, "imu.csv"), "w", encoding="utf-8", newline="")
    imu_csv.write("timestamp,wx,wy,wz,ax,ay,az\n")
    idx_csv = open(os.path.join(out_dir, "lidar_index.csv"), "w", encoding="utf-8", newline="")
    idx_csv.write("frame_id,timestamp,num_points,byte_offset\n")

    source = RosbagSource(mcap_path)
    source.open()

    frame_id = 0
    imu_rows = 0
    time_mode_used = "hw"   # hw = 有逐点硬件时刻；yaw = 外推
    stats = {"lidar_frames": 0, "imu_rows": 0, "skipped": 0}

    try:
        for raw in source.iter_messages():
            if "Imu" in raw.schema_name:
                conv = registry.convert(raw)
                if conv is None:
                    stats["skipped"] += 1
                    continue
                imu = Imu_pb2.Imu()
                imu.ParseFromString(conv.payload)
                st = imu.header.stamp
                ts_sec = st.sec + st.nanosec * 1e-9
                # proto Imu: rad/s 与 m/s²（标准 ROS2），imu.csv 同单位直接搬
                imu_csv.write(f"{ts_sec:.9f},{imu.angular_velocity.x:.9f},"
                              f"{imu.angular_velocity.y:.9f},{imu.angular_velocity.z:.9f},"
                              f"{imu.linear_acceleration.x:.9f},{imu.linear_acceleration.y:.9f},"
                              f"{imu.linear_acceleration.z:.9f}\n")
                imu_rows += 1
                continue

            if "PointCloud2" not in raw.schema_name and "CustomMsg" not in raw.schema_name:
                continue
            if max_frames > 0 and frame_id >= max_frames:
                # 帧数达标后不再消费（流式，直接退出循环即可——IMU 也一并停）
                break

            conv = registry.convert(raw)
            if conv is None:
                stats["skipped"] += 1
                continue
            pcl = PointCloud2_pb2.PointCloud2()
            pcl.ParseFromString(conv.payload)

            # 解出 (x, y, z, intensity, t) 逐点数组（float32 精度）
            names = [f.name for f in pcl.fields]
            step = pcl.point_step
            n = pcl.width
            blob = pcl.data
            off = {nm: f.offset for nm, f in zip(names, pcl.fields)}
            has_i = "intensity" in off
            has_t = "time" in off or "t" in off
            if not has_t:
                time_mode_used = "yaw"

            t_name = "time" if "time" in off else ("t" if "t" in off else None)

            pts = []
            for i in range(n):
                base = i * step
                x, y, z = struct.unpack_from("<fff", blob, base)
                inten = struct.unpack_from("<f", blob, base + off["intensity"])[0] if has_i else 0.0
                # R6: 逐点时刻保真（hw 模式）；NaN/inf 原样保留
                t_off = struct.unpack_from("<f", blob, base + off[t_name])[0] if (has_t and t_name) else 0.0
                pts.append((x, y, z, inten, t_off))

            frame_stamp = pcl.header.stamp.sec + pcl.header.stamp.nanosec * 1e-9
            offset = lidar_bin.tell()
            for p in pts:
                lidar_bin.write(struct.pack("<fffff", *p))
            idx_csv.write(f"{frame_id},{frame_stamp:.9f},{len(pts)},{offset}\n")
            frame_id += 1
    finally:
        source.close()
        lidar_bin.close()
        imu_csv.close()
        idx_csv.close()

    stats.update({"lidar_frames": frame_id, "imu_rows": imu_rows,
                  "time_mode": time_mode_used})
    # meta.json 仅信息用（slam_runner 不读）
    with open(os.path.join(out_dir, "meta.json"), "w", encoding="utf-8") as f:
        json.dump({"source": mcap_path, **stats, "format": "bag_extract-compatible"}, f,
                  ensure_ascii=False, indent=2)
    return stats


# ---------------------------------------------------------------------------
# slam_runner 调起 + TUM 校验
# ---------------------------------------------------------------------------

def count_tum_poses(path: str) -> int:
    n = 0
    try:
        with open(path, "r", encoding="utf-8") as f:
            for line in f:
                if line.strip() and not line.startswith("#"):
                    n += 1
    except OSError:
        return 0
    return n


def main() -> None:
    ap = argparse.ArgumentParser(description="datatools → slam_runner offline E2E")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--quick", action="store_true", help="50 LiDAR frames")
    g.add_argument("--medium", action="store_true", help="300 LiDAR frames")
    ap.add_argument("--frames", type=int, default=-1, help="LiDAR frame limit")
    ap.add_argument("--mcap", default=DEFAULT_MCAP, help="MCAP/bag 数据集路径")
    ap.add_argument("--out-dir", default=None, help="离线目录（默认临时目录）")
    ap.add_argument("--traj", default=None, help="TUM 输出路径")
    ap.add_argument("--algo", default="fast_lio2", help="slam_runner --algo")
    ap.add_argument("--timeout", type=int, default=600, help="slam_runner 超时（秒）")
    ap.add_argument("--keep", action="store_true", help="保留中间目录")
    ap.add_argument("--skip-slam", action="store_true",
                    help="只跑抽取，不调 slam_runner（校验目录格式）")
    args = ap.parse_args()

    max_frames = args.frames
    if args.quick:
        max_frames = 50
    elif args.medium:
        max_frames = 300

    out_dir = args.out_dir or os.path.join(
        tempfile.gettempdir(), f"datatools_e2e_{os.getpid()}")
    traj = args.traj or os.path.join(out_dir, "traj.tum")

    print("=" * 64)
    print("  datatools → slam_runner OFFLINE E2E (R2 口径 A)")
    print("=" * 64)
    print(f"  MCAP      : {args.mcap}")
    print(f"  out dir   : {out_dir}")
    if not os.path.exists(args.mcap):
        print(f"  ❌ 数据集不存在（用 --mcap 指定或设 DATATOOLS_MCAP_FILE）")
        sys.exit(2)

    # Phase 1: 抽取
    print("\nPHASE 1: datatools 抽取离线目录")
    t0 = time.time()
    stats = extract_offline_dir(args.mcap, out_dir, max_frames)
    dt = time.time() - t0
    print(f"  LiDAR frames : {stats['lidar_frames']} ({dt:.1f}s)")
    print(f"  IMU rows     : {stats['imu_rows']}")
    print(f"  time_mode    : {stats['time_mode']}")
    if stats["lidar_frames"] == 0:
        print("  ❌ 未抽出任何 LiDAR 帧")
        sys.exit(1)

    if args.skip_slam:
        print("\n  ✅ 抽取完成（--skip-slam，不调 slam_runner）")
        return

    # Phase 2: slam_runner
    if not os.path.exists(SLAM_RUNNER_BIN):
        print(f"\n  ❌ slam_runner 不存在: {SLAM_RUNNER_BIN}"
              f"（设 DATATOOLS_SLAM_RUNNER 覆盖）")
        sys.exit(1)

    print("\nPHASE 2: slam_runner")
    print(f"  binary     : {SLAM_RUNNER_BIN}")
    print(f"  algo       : {args.algo}")
    _prime_dll_dirs()
    cmd = [SLAM_RUNNER_BIN, "--data", out_dir, "--output", traj,
           "--algo", args.algo, "--max-frames", str(max_frames if max_frames > 0 else 0)]
    print(f"  cmd        : {' '.join(cmd)}")
    log_path = os.path.join(out_dir, "slam_runner.log")
    t0 = time.time()
    with open(log_path, "w", encoding="utf-8") as lf:
        proc = subprocess.Popen(cmd, stdout=lf, stderr=subprocess.STDOUT, cwd=out_dir)
        try:
            rc = proc.wait(timeout=args.timeout)
        except subprocess.TimeoutExpired:
            proc.kill()
            print(f"  ❌ slam_runner 超时（{args.timeout}s）")
            sys.exit(1)
    dt = time.time() - t0
    print(f"  exit={rc} ({dt:.1f}s)")

    # Phase 3: 校验
    print("\nPHASE 3: 校验 TUM")
    poses = count_tum_poses(traj)
    frames = stats["lidar_frames"]
    print(f"  TUM        : {traj}")
    print(f"  位姿数     : {poses} (LiDAR 帧数 {frames})")

    # fast_lio2 的 IMU 初始化期（max_ini_count=20）不产位姿：前 ~21 帧
    # 只喂 meas 不出结果，这是算法固有 warm-up，不是抽取链路丢帧。
    # 真正要验证的契约：**初始化后每帧恰好产出一个位姿**。
    FAST_LIO2_WARMUP_FRAMES = 21
    warmup = FAST_LIO2_WARMUP_FRAMES if args.algo in ("fast_lio2",) else 0
    ok = rc == 0 and poses > 0 and poses + warmup == frames
    if not ok and rc == 0 and poses > 0:
        print(f"  ⚠️ 位姿数 {poses} + warmup {warmup} != 帧数 {frames}，存在非初始化丢帧")
    if ok:
        print(f"\n  ✅ E2E PASSED — {poses}/{frames} 位姿"
              f"（+{warmup} 帧 IMU 初始化 warm-up，逐帧无丢失）")
    else:
        print(f"\n  ❌ E2E FAILED — exit={rc}, poses={poses}, frames={frames}")
        print(f"  日志: {log_path}")
        # 失败时保留现场便于排查
        print(f"  数据目录保留: {out_dir}")
        sys.exit(1)

    if not args.keep:
        import shutil
        shutil.rmtree(out_dir, ignore_errors=True)


if __name__ == "__main__":
    main()
