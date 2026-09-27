#!/usr/bin/env python3
"""R8 收尾验证：--start 快速定位计时 + step 单步 + MCAP/ROS1 seek 回归。"""
from __future__ import annotations

import os
import sys
import time

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

from datatools.context import Config, Context
from datatools.source.rosbag1_source import Ros1BagSource

DATASET = "E:/dataset/wuqiong_EDU/231224-B3.mcap"

passed = 0
failed = 0


def check(name: str, cond: bool, detail: str = "") -> None:
    global passed, failed
    tag = "OK  " if cond else "FAIL"
    print(f"  {tag} {name}" + (f"  ({detail})" if detail else ""))
    if cond:
        passed += 1
    else:
        failed += 1


def bench_mcap_seek() -> None:
    """MCAP：seek 到 300s 的第一条消息时间误差 + 耗时。"""
    print("\n[mcap] --start 快速定位（真实数据集）")
    from datatools.source.mcap_source import McapSource
    src = McapSource(DATASET)
    src.open()
    # 先摸到数据时间范围（用 discover 后第一条）
    first = next(iter(src.iter_messages(max_frames=1)))
    t0_ns = first.timestamp_ns
    target = t0_ns + int(300 * 1e9)

    # seek 路径
    t_start = time.perf_counter()
    assert src.seek_to(target), "seek_to returned False"
    first_after = next(iter(src.iter_messages()), None)
    seek_cost = time.perf_counter() - t_start

    check("MCAP seek_to 成功", first_after is not None)
    if first_after is not None:
        delta = (first_after.timestamp_ns - target) / 1e9
        check("MCAP seek 后首条误差 < 1s（R8 验收）", 0 <= delta < 1.0,
              f"delta={delta:.3f}s, locate_cost={seek_cost:.3f}s")
    src.close()

    # 对照：线性路径（不过滤从头数到目标区间首条）的耗时量级
    src2 = McapSource(DATASET)
    src2.open()
    t_start = time.perf_counter()
    n = 0
    for m in src2.iter_messages(start_time_ns=target, max_frames=1):
        n = 1  # 生成器被消费到第一条即停
        break
    linear_cost = time.perf_counter() - t_start
    src2.close()
    print(f"  (对照) 线性过滤到目标区间首条耗时 {linear_cost:.3f}s，"
          f"seek 定位耗时 {seek_cost:.3f}s")


def bench_rosbag1_seek() -> None:
    """ROS1：合成 bag 的 chunk 跳转语义（已在套件覆盖，这里验证 context 接线）。"""
    print("\n[rosbag1] context.run() --start 前置 seek")
    import tempfile
    sys.path.insert(0, os.path.join(_ROOT, "datatools", "tests"))
    from test_rosbag1_source import _create_bag, _ns, _T_LIVOX

    fd, path = tempfile.mkstemp(suffix=".bag")
    os.close(fd)
    _create_bag(path, chunked=True)
    try:
        src = Ros1BagSource(path)
        ctx = Context.__new__(Context)  # 不走 from_config 的后端初始化
        # 直接验证 run 的前置 seek 行为：用最小 Config + no backend
        cfg = Config(source_path=path, start_time_ns=_ns(_T_LIVOX[1]),
                     playback_speed=0.0)
        ctx2 = Context.from_config(cfg)
        stats = ctx2.run()
        # chunk2 有 3 条消息，start 过滤后 = 3
        check("context.run 前置 seek 后消息数正确（3）",
              stats.messages_read == 3, f"read={stats.messages_read}")
        ctx2.stop()
    finally:
        os.unlink(path)


def test_step() -> None:
    """R8: step 单步——暂停中每次放行一条。"""
    print("\n[step] PlaybackControl 单步")
    from datatools.control.playback import PlaybackControl
    pb = PlaybackControl(speed=1.0)
    pb.pause()
    pb.step()
    check("step 后 steps_pending==1", pb.steps_pending == 1)
    pb.consume_step()
    check("consume 后 steps_pending==0", pb.steps_pending == 0)
    pb.step(3)
    check("step(3) 后 pending==3", pb.steps_pending == 3)
    for _ in range(3):
        pb.consume_step()
    check("消费 3 次后 pending==0", pb.steps_pending == 0)


def main() -> int:
    print("=" * 64)
    print("  R8 收尾验证: seek / --start / step")
    print("=" * 64)
    bench_rosbag1_seek()
    test_step()
    if os.path.exists(DATASET):
        bench_mcap_seek()
    else:
        print(f"\n[mcap] SKIP: 数据集不存在 {DATASET}")
    print("-" * 64)
    print(f"RESULT: {'PASS' if failed == 0 else 'FAIL'}  ({passed} passed, {failed} failed)")
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
