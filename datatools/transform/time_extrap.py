"""
datatools.transform.time_extrap — R6.2 无逐点硬件时刻时的时间外推。

背景（为什么这里错一点就跑飞）
------------------------------
slam_common 的 ``lidar.bin`` 每点 5 个 float32 = ``(x, y, z, intensity, t_offset_sec)``，
``t_offset_sec`` 供**去畸变**使用，**单位必须是秒**。

三条供货路径：

==============================  =========================  ======================
数据来源                        逐点时刻                    本模块职责
==============================  =========================  ======================
Livox CustomMsg                 ``offset_time``（ns）     不涉及，converter 已 *1e-9
PointCloud2 带 time field       ``time`` / ``t``          不涉及，直接透传
PointCloud2 **无** time field   需要 yaw 外推             **本模块**
==============================  =========================  ======================

基准实现
--------
``slam_common/tools/bag_extract.py::yaw_time_offsets()``
（本地 ``E:/source/projects/slam_common/tools/bag_extract.py``）。

本模块是它的**逐行复刻**，四条语义一个都不能漏（漏任何一条都会与基准对不上）：

1. **返回单位是秒** —— ``cur * 1e-3``（cur 是毫秒）。
   第一次写错时就栽在这里：写成了按 yaw 极差归一化到 ``[0,1]``，
   把 0.1 s 的扫描当成 1 s，去畸变尺度错 10 倍，轨迹必崩。
2. **ω 是固定角速度** ``0.361 * scan_rate`` deg/ms，不是"按实测极差线性拉伸"。
   用实测极差会被遮挡/剔除点影响：极差收缩 → 时间轴被拉伸。
3. **``layer >= n_scans`` 的点丢弃** —— n_scans 按雷达型号定（MID360 默认 6）。
4. **每条 line 的首点作锚点且丢弃**（返回数组比输入短）。

⚠️ 因此本函数返回的数组**比输入短**，调用方必须用返回的 keep_mask 同步裁剪
其它列，否则整帧逐点对齐会整体错位。

验收判据（写进测试，不要靠人眼）
--------------------------------
对一个 10 Hz 雷达的帧，``max(t_off)`` 应在 **0.1 s 量级**。
**若 ``max(t_off) ≈ 1.0``，就是又写成了归一化值** —— 这是上次失败的确切样子。
"""

from __future__ import annotations

from typing import Optional, Tuple

import numpy as np

# 基准里的默认参数（MID360）
DEFAULT_N_SCANS = 6
DEFAULT_SCAN_RATE = 10.0

# 固定角速度系数（deg/ms per Hz），来自原版 fast_lio2_mapping_and_localization
# mid360_handler。改这个值就等于改物理模型，不要随手调。
OMEGA_COEF = 0.361


class TimeExtrapError(ValueError):
    """逐点时刻外推无法进行（缺少必要字段或参数非法）。

    刻意不静默降级：静默返回全 0 会让 SLAM 拿到"所有点都在同一时刻"的错误输入，
    表现为去畸变失效但**不报错**，极难定位。
    """


def yaw_time_offsets(
    xyz: np.ndarray,
    line,
    n_scans: int = DEFAULT_N_SCANS,
    scan_rate: float = DEFAULT_SCAN_RATE,
    with_mask: bool = False,
):
    """按 layer 的 yaw 外推逐点时刻（相对帧头的**秒**偏移）。

    与 ``slam_common/tools/bag_extract.py::yaw_time_offsets`` 逐行等价。

    Args:
        xyz:        (N, 3+) 数组，前 4 列为 x, y, z, intensity（float32）
        line:       (N,) layer/ring 号；**必填**，缺失时抛 TimeExtrapError
        n_scans:    雷达线数，layer >= n_scans 的点被丢弃
        scan_rate:  扫描频率 (Hz)，用于算固定角速度 ω = 0.361 * scan_rate deg/ms
        with_mask:  True 时额外返回 (N,) 的 bool mask，标记哪些点被保留

    Returns:
        (M, 5) float32 数组 [x, y, z, intensity, t_offset_sec]，M <= N
        （越界 layer 与每条 line 的锚点被丢弃）；
        with_mask=True 时返回 ((M,5), mask)。

    Raises:
        TimeExtrapError: line 缺失，或与 xyz 长度不一致
    """
    out, mask = _yaw_extrap_core(xyz, line, n_scans, scan_rate)
    if with_mask:
        return out, mask
    return out


def _yaw_extrap_core(
    xyz: np.ndarray,
    line,
    n_scans: int,
    scan_rate: float,
) -> Tuple[np.ndarray, np.ndarray]:
    """核心循环，返回 (out(M,5), keep_mask(N,))。"""
    if line is None:
        raise TimeExtrapError(
            "yaw 外推需要 line/ring 字段（layer 号），但当前点云没有该字段。"
            "请确认数据源（普通机械雷达的 PointCloud2 应有 ring 或 line 字段），"
            "或改用带硬件时刻的数据源 / --time-mode hw。"
        )
    if n_scans <= 0:
        raise TimeExtrapError(f"n_scans 必须为正，实际 {n_scans}")
    if scan_rate <= 0:
        raise TimeExtrapError(f"scan_rate 必须为正，实际 {scan_rate}")

    xyz = np.asarray(xyz)
    line = np.asarray(line)
    n_in = xyz.shape[0]
    if line.shape[0] != n_in:
        raise TimeExtrapError(
            f"line 长度 {line.shape[0]} 与点数 {n_in} 不一致")

    omega = OMEGA_COEF * scan_rate          # deg/ms
    is_first = [True] * n_scans
    yaw_fp = [0.0] * n_scans
    time_last = [0.0] * n_scans

    # 与基准一致：out 预分配为 N 行，实际写入 M 行后截断
    out = np.empty((n_in, 5), dtype=np.float32)
    keep = np.zeros(n_in, dtype=bool)
    n = 0

    for i in range(n_in):
        layer = int(line[i])
        if layer >= n_scans:
            continue                        # 语义 3：越界 layer 丢弃
        yaw = float(np.degrees(np.arctan2(xyz[i, 1], xyz[i, 0])))
        if is_first[layer]:
            yaw_fp[layer] = yaw
            is_first[layer] = False
            time_last[layer] = 0.0
            continue                        # 语义 4：锚点不入输出
        # 注意方向：是 (yaw_fp - yaw)，不是 (yaw - yaw_fp)
        if yaw <= yaw_fp[layer]:
            cur = (yaw_fp[layer] - yaw) / omega
        else:
            cur = (yaw_fp[layer] - yaw + 360.0) / omega
        if cur < time_last[layer]:
            cur += 360.0 / omega            # 单调修正
        time_last[layer] = cur
        out[n, 0] = xyz[i, 0]
        out[n, 1] = xyz[i, 1]
        out[n, 2] = xyz[i, 2]
        out[n, 3] = xyz[i, 3] if xyz.shape[1] > 3 else 0.0
        out[n, 4] = np.float32(cur * 1e-3)  # 语义 1：ms → 秒，绝不能省
        keep[i] = True
        n += 1

    return out[:n], keep


def time_offsets_for_frame(
    xyzi: np.ndarray,
    line: Optional[np.ndarray],
    has_hw_time: bool,
    time_mode: str = "hw",
    n_scans: int = DEFAULT_N_SCANS,
    scan_rate: float = DEFAULT_SCAN_RATE,
) -> Tuple[np.ndarray, np.ndarray, str]:
    """按 time_mode 决定一帧点云的逐点时刻，返回 (xyzit, keep_mask, 实际模式)。

    Args:
        xyzi:        (N, 4) x, y, z, intensity
        line:        (N,) layer 号，可为 None（无该字段）
        has_hw_time: 源数据是否自带逐点时刻
        time_mode:   "hw"  = 有硬件时刻用它，没有则**报错**（不静默降级）
                     "yaw" = 强制走 yaw 外推（即使有硬件时刻）
                     "auto"= 有硬件时刻用它，没有则走 yaw 外推

    Returns:
        (xyzit (M,5) float32, keep_mask (N,) bool, 实际使用的模式)
    """
    if time_mode == "yaw":
        out, mask = _yaw_extrap_core(xyzi, line, n_scans, scan_rate)
        return out, mask, "yaw"

    if has_hw_time:
        # 硬件时刻已在 xyzi 之后的第 5 列由调用方拼好，这里只做保真透传
        mask = np.ones(xyzi.shape[0], dtype=bool)
        return xyzi, mask, "hw"

    if time_mode == "auto":
        out, mask = _yaw_extrap_core(xyzi, line, n_scans, scan_rate)
        return out, mask, "yaw"

    raise TimeExtrapError(
        f"time_mode={time_mode!r} 但当前帧没有逐点硬件时刻（无 time/t 字段）。"
        "要么改用 --time-mode yaw 走外推，要么用 --time-mode auto 自动降级。"
        "不做静默返回全 0 —— 那会让去畸变拿到错误的输入且不报错。"
    )
