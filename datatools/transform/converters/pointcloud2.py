"""
datatools.transform.converters.pointcloud2 — sensor_msgs/PointCloud2 →
sensor_msgs.msg.pb.PointCloud2 protobuf（标准 ROS2 定义）。

保留原始的 PointField + 二进制 data blob，不做解析转换，
消费端通过 PointField 描述自行解包。
"""

from __future__ import annotations

from typing import Optional

import numpy as np

from datatools.transform.base import ConvertedMessage, TopicConverter
from datatools.transform.cdr_parser import parse_cdr_pointcloud2
from datatools.transform.time_extrap import TimeExtrapError, time_offsets_for_frame

try:
    from datatools.proto.ros2_std.sensor_msgs.msg import PointCloud2_pb2

    # 必须用 PointCloud2 描述符里登记的那个 PointField 具体类：
    # 生成代码内部以顶层模块名 ``sensor_msgs.msg.PointField_pb2`` 引用它，
    # 若此处改用 ``datatools.proto.ros2_std...`` 包路径 import，会重复加载出
    # 第二个同名类，``pcl.fields.extend()`` 会因 "same class" 校验失败。
    _PointField = (
        PointCloud2_pb2.PointCloud2.DESCRIPTOR
        .fields_by_name["fields"].message_type._concrete_class
    )
    _PROTO_AVAILABLE = True
except (ImportError, AttributeError):
    _PROTO_AVAILABLE = False


def _pack_point_blob(
    x: list[float], y: list[float], z: list[float],
    intensity: list[float], time_offset: list[float],
) -> bytes:
    """
    将解析后的 x/y/z/intensity/time_offset 打包为 PointField 兼容的二进制 blob。

    字段布局 (每 point 20 bytes, little-endian):
      x: float32  @ 0
      y: float32  @ 4
      z: float32  @ 8
      intensity:  float32 @ 12
      time_offset: float32 @ 16
    """
    n = len(x)
    if n == 0:
        return b""

    # 逐点 struct.pack_into 是第二个瓶颈（解析向量化后它反而成了大头）。
    # 整列一次性转 float32 后 tobytes() 即可，字节序/精度与原实现一致
    # （<f4 小端，round-to-nearest），bench_pcl_snapshot.py 逐字节对拍验证。
    def _col(vals) -> np.ndarray:
        # 原语义：vals 比 x 短时，尾部补 0.0（前 len(vals) 个照用）
        if len(vals) == n:
            return np.asarray(vals, dtype="<f4")
        a = np.zeros(n, dtype="<f4")
        m = min(len(vals), n)
        if m:
            a[:m] = np.asarray(vals[:m], dtype="<f4")
        return a

    out = np.empty((n, 5), dtype="<f4")
    out[:, 0] = _col(x)
    out[:, 1] = _col(y)
    out[:, 2] = _col(z)
    out[:, 3] = _col(intensity)
    out[:, 4] = _col(time_offset)
    return out.tobytes()


class PointCloud2Converter(TopicConverter):
    """将 CDR 编码的 sensor_msgs/PointCloud2 转换为标准 PointCloud2 protobuf。

    R6.2 逐点时刻（2026-09-29 下沉到 converter 层）：

        之前这块逻辑只在 e2e 脚本 ``run_slam_test_v2.py`` 里有一份**死代码**
        ``extrap_yaw``（零调用点），而且单位写错了（归一化到 [0,1] 而不是秒）。
        正式链路（``datatools serve`` / ``RosbagSource``）根本拿不到这个能力。
        现在外推由 ``transform/time_extrap.py`` 提供，converter 按 ``time_mode``
        决定用哪个：

        ============  =====================================================
        ``time_mode``  行为
        ============  =====================================================
        ``"hw"``       只认硬件时刻；源数据没有 time/t 字段 → 报错
        ``"yaw"``      强制走 yaw 外推（即使源数据有硬件时刻）
        ``"auto"``     有硬件时刻就用，没有则走 yaw 外推（**默认**）
        ============  =====================================================

        三种情况都**不静默返回全 0** —— 那会让去畸变拿到错误输入且不报错。

    Args:
        time_mode: 见上表
        n_scans:   雷达线数（yaw 外推用，MID360 = 6）
        scan_rate: 扫描频率 Hz（yaw 外推用，决定固定角速度 ω）
    """

    def __init__(
        self,
        time_mode: str = "auto",
        n_scans: int = 6,
        scan_rate: float = 10.0,
    ):
        if time_mode not in ("hw", "yaw", "auto"):
            raise ValueError(
                f"time_mode 必须是 hw/yaw/auto 之一，实际 {time_mode!r}")
        self.time_mode = time_mode
        self.n_scans = n_scans
        self.scan_rate = scan_rate
        # 实际使用的模式（供 --validate / 统计上报）
        self.last_time_mode: Optional[str] = None

    def can_convert(self, schema_name: str) -> bool:
        return "PointCloud2" in schema_name

    def convert(
        self,
        topic: str,
        data: bytes,
        timestamp_ns: int,
        message_encoding: str = "cdr",
        schema_definition: bytes = b"",
        schema_name: str = "",
    ) -> Optional[ConvertedMessage]:
        if not _PROTO_AVAILABLE:
            return None

        parsed = parse_cdr_pointcloud2(data)
        if parsed is None or parsed.get("num_points", 0) == 0:
            return None

        num_points = parsed["num_points"]
        has_intensity = len(parsed.get("intensity", [])) > 0
        # R6.2：用解析器给的显式标志，不要用 len(time_offset) —— 后者在无 time
        # 字段时也是长度 N 的全 0 列表，判不出"有没有字段"。
        has_time = bool(parsed.get("has_time_field", False))

        x = parsed["x"]
        y = parsed["y"]
        z = parsed["z"]
        intensity = parsed.get("intensity", [])
        time_offset = parsed.get("time_offset", [])
        line = parsed.get("line")           # R6.2：无该字段时为 None

        if self.time_mode == "hw" and not has_time:
            raise TimeExtrapError(
                f"topic={topic}：time_mode=hw 但该帧 PointCloud2 没有 time/t 字段，"
                "无法给出逐点时刻。请改用 --time-mode yaw（yaw 外推）或 "
                "--time-mode auto（有硬件时刻就用，没有就外推）。"
                "不做静默返回全 0 —— 那会让去畸变拿到错误输入且不报错。"
            )

        need_extrap = (self.time_mode == "yaw") or (
            self.time_mode == "auto" and not has_time)
        if need_extrap:
            xyzi = np.column_stack([
                np.asarray(x, dtype=np.float32),
                np.asarray(y, dtype=np.float32),
                np.asarray(z, dtype=np.float32),
                np.asarray(intensity, dtype=np.float32) if has_intensity
                else np.zeros(num_points, dtype=np.float32),
            ])
            out, _keep, used = time_offsets_for_frame(
                xyzi, line, has_hw_time=has_time,
                time_mode=self.time_mode,
                n_scans=self.n_scans, scan_rate=self.scan_rate,
            )
            self.last_time_mode = used
            # 外推会丢点（越界 layer + 每条 line 的锚点），Blob 必须同步裁剪，
            # 否则整帧逐点对齐会整体错位。
            x = out[:, 0].tolist()
            y = out[:, 1].tolist()
            z = out[:, 2].tolist()
            intensity = out[:, 3].tolist()
            time_offset = out[:, 4].tolist()
            has_time = True
            has_intensity = True
            num_points = out.shape[0]
        else:
            self.last_time_mode = "hw"

        if num_points == 0:
            return None

        # 二进制 blob: x,y,z[,intensity[,time]]
        blob = _pack_point_blob(x, y, z, intensity, time_offset)

        # 构建 PointField 描述
        point_fields = []
        offset = 0
        for name, dt in (("x", 7), ("y", 7), ("z", 7)):
            # datatype: 7 = float32, count=1, offset 字节
            pf = _PointField()
            pf.name     = name
            pf.offset   = offset
            pf.datatype = 7   # FLOAT32
            pf.count    = 1
            point_fields.append(pf)
            offset += 4
        if has_intensity:
            pf = _PointField()
            pf.name     = "intensity"
            pf.offset   = offset
            pf.datatype = 7
            pf.count    = 1
            point_fields.append(pf)
            offset += 4
        if has_time:
            pf = _PointField()
            pf.name     = "time"
            pf.offset   = offset
            pf.datatype = 7
            pf.count    = 1
            point_fields.append(pf)

        point_step = 4 * (3 + (1 if has_intensity else 0) + (1 if has_time else 0))

        pcl = PointCloud2_pb2.PointCloud2()
        # header.stamp 优先用 CDR 内的传感器时间戳；publish_time 与传感器时钟
        # 存在系统性偏差（本数据集 ~134ms），会破坏与 IMU 的时序对齐。
        sensor_t = parsed.get("timestamp")
        stamp_ns = int(sensor_t * 1_000_000_000) if sensor_t else timestamp_ns
        pcl.header.stamp.sec     = stamp_ns // 1_000_000_000
        pcl.header.stamp.nanosec = stamp_ns % 1_000_000_000
        pcl.height                = 1
        pcl.width                 = num_points
        pcl.is_bigendian          = False
        pcl.point_step            = point_step
        pcl.row_step              = point_step * num_points
        pcl.data                  = blob
        # R6: 数据源本身可能含 NaN/inf（原样保留，不做清洗），
        # is_dense 只在源头声明 dense 时才为 True。
        pcl.is_dense              = parsed.get("is_dense", False)

        # 注：protobuf 3.6.1 的 C++ 扩展 RepeatedCompositeContainer 无 append()，
        # 需用 extend()/add()（path.py 等已用 add()）。
        pcl.fields.extend(point_fields)

        return ConvertedMessage(
            topic=topic,
            payload=pcl.SerializeToString(),
            timestamp_ns=timestamp_ns,
        )
