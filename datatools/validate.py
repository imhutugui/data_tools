"""
datatools.validate — R11 契约自检。

动机（slam_common 侧的原话）：
    "能在抽取阶段就发现字段缺失，而不是等 SLAM 跑飞"

逐点时刻这类问题特别阴——缺 time 又缺 line 时，转换器如果静默给全 0，SLAM 会
拿到"所有点都在同一时刻"的输入：**不报错**，表现为去畸变失效、轨迹偶发漂移，
极难定位。所以在开跑前先把契约过一遍。

用法::

    datatools validate <bag> --time-mode yaw
    datatools serve <bag> --validate --time-mode yaw      # 有 FAIL 就不启动

校验项
------
针对 PointCloud2：

1. 有没有 converter 能处理（schema 是否受支持）
2. 有没有逐点时刻来源：``time``/``t`` 字段，或者能做 yaw 外推的 ``line``/``ring``
3. yaw 外推产出的 ``t_off`` 量级是否合理 —— **若 max(t_off) 落在 1.0 附近，
   就是又写成了归一化值**（R6.2 的历史错误形态），直接判 FAIL
4. 外推后有没有点被整层丢光（line 全越界等）

针对 Imu：

5. 加速度量级自检：静止时应为 |g|。落在 1.0 附近说明单位是 g 而下游要 m/s²
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional

from datatools.lpp_log import get_logger

_logger = get_logger(__name__)

# 10 Hz 雷达一帧 0.1 s；给到 0.5 s 是留余量（5 Hz 也过得去）。
# 超过这个值几乎可以肯定是单位错了（归一化到 [0,1] 时 max ≈ 1.0）。
MAX_SANE_T_OFFSET_SEC = 0.5
# 归一化错误的典型指纹
NORMALIZED_FINGERPRINT_LO, NORMALIZED_FINGERPRINT_HI = 0.9, 1.1


@dataclass
class CheckResult:
    topic: str
    schema: str
    status: str                 # PASS / WARN / FAIL
    message: str
    fields: List[str] = field(default_factory=list)

    def __str__(self) -> str:
        return f"[{self.status:4}] {self.topic:<32} {self.message}"


def _open_source(path: str):
    """按扩展名选择数据源。MCAP 走 McapSource，其它（db3 / ROS1 bag）走 RosbagSource。"""
    from datatools.source.mcap_source import McapSource
    from datatools.source.rosbag_source import RosbagSource

    if path.lower().endswith(".mcap"):
        return McapSource(path)
    return RosbagSource(path)


def validate_contract(
    source_path: str,
    time_mode: str = "auto",
    n_scans: int = 6,
    scan_rate: float = 10.0,
    samples: int = 3,
    max_scan_messages: int = 5000,
) -> List[CheckResult]:
    """对数据文件做契约自检。

    Args:
        source_path:        MCAP / rosbag2 / ROS1 bag 路径
        time_mode:          R6.2 逐点时刻策略（与 serve 一致）
        n_scans / scan_rate: yaw 外推参数
        samples:            每个 topic 抽几条
        max_scan_messages:  最多扫多少条消息（防止大包文件扫太久）

    Returns:
        CheckResult 列表；任一 FAIL 表示不该直接喂给 SLAM。
    """
    from datatools.transform.registry import ConverterRegistry
    from datatools.transform.cdr_parser import parse_cdr_pointcloud2
    from datatools.transform.time_extrap import TimeExtrapError

    registry = ConverterRegistry()
    registry.register_standard_types(
        time_mode=time_mode, n_scans=n_scans, scan_rate=scan_rate)

    source = _open_source(source_path)
    source.open()

    per_topic_count: dict = {}
    results: List[CheckResult] = []
    scanned = 0
    try:
        for raw in source.iter_messages():
            scanned += 1
            if scanned > max_scan_messages:
                break
            topic = raw.topic
            if per_topic_count.get(topic, 0) >= samples:
                continue
            per_topic_count[topic] = per_topic_count.get(topic, 0) + 1

            schema = getattr(raw, "schema_name", "") or ""

            # ── 1. converter 是否能处理 ──
            if not any(c.can_convert(schema) for c in registry._converters):
                results.append(CheckResult(
                    topic, schema, "WARN",
                    "无匹配 converter，该 topic 会被丢弃（不影响其它 topic）"))
                continue

            # ── PointCloud2 专项 ──
            if "PointCloud2" in schema:
                parsed = parse_cdr_pointcloud2(raw.data)
                if parsed is None or parsed.get("num_points", 0) == 0:
                    results.append(CheckResult(
                        topic, schema, "FAIL", "CDR 解析失败或点数为 0"))
                    continue

                has_time = bool(parsed.get("has_time_field", False))
                line = parsed.get("line")
                n_pts = parsed["num_points"]

                if has_time:
                    results.append(CheckResult(
                        topic, schema, "PASS",
                        f"有硬件逐点时刻（time field），{n_pts} 点，"
                        f"time_mode 将走 hw",
                        fields=[f["name"] if isinstance(f, dict) else str(f)
                                for f in []],
                    ))
                    # 仍然验证一下转换器真跑得通
                    _verify_convert(registry, raw, topic, schema, results)
                    continue

                # 无 time field：必须能外推
                if line is None:
                    results.append(CheckResult(
                        topic, schema, "FAIL",
                        f"既没有 time/t 字段，也没有 line/ring 字段 —— "
                        f"逐点时刻无来源。time_mode={time_mode} 下转换会直接报错"
                        "（不会静默给全 0）。请改用带硬件时刻的数据源，"
                        "或确认雷达驱动是否输出 ring/line。"))
                    continue

                if time_mode == "hw":
                    results.append(CheckResult(
                        topic, schema, "FAIL",
                        "该 topic 无 time 字段，而 time_mode=hw 只认硬件时刻。"
                        "请改用 --time-mode yaw 或 auto。"))
                    continue

                results.append(CheckResult(
                    topic, schema, "PASS",
                    f"无 time 字段但有 line/ring，将走 yaw 外推"
                    f"（n_scans={n_scans}, scan_rate={scan_rate}Hz），{n_pts} 点",
                ))
                _verify_convert(registry, raw, topic, schema, results,
                                expect_extrap=True)
                continue

            # ── Imu 专项：加速度单位自检 ──
            if "Imu" in schema:
                _verify_convert(registry, raw, topic, schema, results,
                                imu_unit_check=True)
                continue

            # ── 其它类型：只验证能转换 ──
            _verify_convert(registry, raw, topic, schema, results)
    finally:
        source.close()

    if not results:
        results.append(CheckResult("-", "-", "WARN",
                                   "文件里没有扫到任何消息（空包或路径有误？）"))
    return results


def _verify_convert(registry, raw, topic: str, schema: str,
                    results: List[CheckResult],
                    expect_extrap: bool = False,
                    imu_unit_check: bool = False) -> None:
    """真正跑一次转换，捕获 TimeExtrapError（这是最容易静默失败的一环）。"""
    from datatools.transform.time_extrap import TimeExtrapError
    from datatools.proto.ros2_std.sensor_msgs.msg import PointCloud2_pb2, Imu_pb2
    import struct

    try:
        conv = registry.convert(raw)
    except TimeExtrapError as e:
        results.append(CheckResult(topic, schema, "FAIL", f"转换报错：{e}"))
        return
    except Exception as e:  # noqa: BLE001
        results.append(CheckResult(topic, schema, "FAIL",
                                   f"转换抛出异常：{type(e).__name__}: {e}"))
        return

    if conv is None:
        results.append(CheckResult(topic, schema, "WARN",
                                   "converter 返回 None（该条被丢弃）"))
        return

    if expect_extrap:
        _check_t_offset_magnitude(conv.payload, topic, schema, results)
        return

    if imu_unit_check:
        _check_imu_unit(conv.payload, topic, schema, results)
        return

    results.append(CheckResult(topic, schema, "PASS",
                               f"转换通过（{len(conv.payload)} 字节）"))


def _check_t_offset_magnitude(payload: bytes, topic: str, schema: str,
                              results: List[CheckResult]) -> None:
    """校验外推出的 t_off 量级 —— 专门盯死"归一化到 [0,1]"这个历史错误。"""
    import struct

    from datatools.proto.ros2_std.sensor_msgs.msg import PointCloud2_pb2

    pcl = PointCloud2_pb2.PointCloud2()
    pcl.ParseFromString(payload)
    names = [f.name for f in pcl.fields]
    if "time" not in names:
        results.append(CheckResult(topic, schema, "FAIL",
                                   "外推后仍没有 time 列 —— 下游第 5 列会是 0"))
        return
    off = {nm: f.offset for nm, f in zip(names, pcl.fields)}
    step = pcl.point_step
    t_max = 0.0
    for i in range(pcl.width):
        v = struct.unpack_from("<f", pcl.data, i * step + off["time"])[0]
        if v > t_max:
            t_max = v

    if NORMALIZED_FINGERPRINT_LO < t_max < NORMALIZED_FINGERPRINT_HI:
        results.append(CheckResult(
            topic, schema, "FAIL",
            f"max(t_off)={t_max:.4f}s 落在 1.0 附近 —— 这是把时间又写成了"
            "归一化比例（去畸变尺度会错 10 倍）。单位必须是秒。"))
        return
    if t_max > MAX_SANE_T_OFFSET_SEC:
        results.append(CheckResult(
            topic, schema, "FAIL",
            f"max(t_off)={t_max:.4f}s 超过 {MAX_SANE_T_OFFSET_SEC}s，"
            "不是合理扫描周期量级（10 Hz 雷达约 0.1 s）"))
        return
    if t_max <= 0.0:
        results.append(CheckResult(
            topic, schema, "FAIL",
            "max(t_off)=0 —— 外推没产出有效时刻（line 可能全越界或被全丢）"))
        return
    results.append(CheckResult(
        topic, schema, "PASS",
        f"yaw 外推通过：{pcl.width} 点，max(t_off)={t_max:.4f}s（10 Hz 雷达约 0.1 s）"))


def _check_imu_unit(payload: bytes, topic: str, schema: str,
                    results: List[CheckResult]) -> None:
    """加速度量级自检：静止时应为 |g|≈9.81 m/s²；≈1.0 说明单位是 g。"""
    import statistics

    from datatools.proto.ros2_std.sensor_msgs.msg import Imu_pb2

    imu = Imu_pb2.Imu()
    imu.ParseFromString(payload)
    a = imu.linear_acceleration
    mag = (a.x ** 2 + a.y ** 2 + a.z ** 2) ** 0.5
    if mag <= 0.0:
        results.append(CheckResult(topic, schema, "WARN",
                                   f"加速度模长为 0（{mag}），疑似空数据"))
        return
    if 0.5 < mag < 2.0:
        results.append(CheckResult(
            topic, schema, "FAIL",
            f"加速度模长 {mag:.3f} 接近 1.0 —— 单位疑似是 g，"
            "而下游要 m/s²（差 9.81 倍会让里程计尺度全错）"))
        return
    results.append(CheckResult(topic, schema, "PASS",
                               f"转换通过，加速度模长 {mag:.3f}（≈g，单位 m/s²）"))


def summarize(results: List[CheckResult]) -> bool:
    """打印汇总，返回是否全部通过（无 FAIL）。"""
    n_fail = sum(1 for r in results if r.status == "FAIL")
    n_warn = sum(1 for r in results if r.status == "WARN")
    print("=" * 72)
    print("  R11 契约自检")
    print("=" * 72)
    for r in results:
        print(r)
    print("-" * 72)
    print(f"  FAIL={n_fail}  WARN={n_warn}  PASS={len(results) - n_fail - n_warn}")
    if n_fail:
        print("  结论：存在 FAIL，不要直接喂给 SLAM。")
    elif n_warn:
        print("  结论：无 FAIL，可跑；WARN 需人工确认。")
    else:
        print("  结论：全部通过。")
    return n_fail == 0
