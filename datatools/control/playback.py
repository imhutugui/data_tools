"""
datatools.control.playback — 回放控制 (倍速/暂停/seek)。

集成到 Context.run() 主循环后，支持：
  - speed > 1:  跳过消息（不 sleep），保持实时时钟对齐
  - speed < 1:  按消息间隔 sleep，让回放变慢
  - speed = 1:  按录制时的真实间隔 sleep，保持实时
  - pause/resume: 时间戳对齐（暂停期间不消耗消息时间）
  - seek(target_ns): 通过 seek 过滤条件跳转到目标时间戳
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Optional


@dataclass
class PlaybackControl:
    """
    控制回放速度、暂停/恢复、seek。

    使用方式 (在 Context.run 主循环中)::

        playback = PlaybackControl(speed=1.0)
        ...
        # 每条消息前
        playback.tick(raw.log_time_ns)   # 计算并执行 sleep
    """

    speed: float = 1.0

    # 内部状态
    _clock_t0: Optional[float] = field(default=None, repr=False)   # 第一次 tick 的墙钟
    _base_ns: Optional[int] = field(default=None, repr=False)      # 第一次 tick 的录制时间戳
    _last_ns: Optional[int] = field(default=None, repr=False)      # 上一条消息的录制时间戳
    _pause_start_t0: Optional[float] = field(default=None, repr=False)
    _paused_ns: int = field(default=0, repr=False)                 # 累计暂停的录制时间偏移
    # R8: 单步请求计数（暂停中 >0 时 run 循环放行一条消息后自减）
    _steps_pending: int = field(default=0, repr=False)

    # ------------------------------------------------------------------
    # 公共 API
    # ------------------------------------------------------------------

    def set_speed(self, speed: float) -> None:
        """设置回放倍速（0 = 全速不 sleep，0.1 ~ 100.0）。"""
        if speed == 0.0:
            self.speed = 0.0
        else:
            self.speed = max(0.1, min(speed, 100.0))

    def pause(self) -> None:
        """暂停回放。"""
        if self._pause_start_t0 is None:
            self._pause_start_t0 = time.time()

    def resume(self) -> None:
        """恢复回放。"""
        if self._pause_start_t0 is not None:
            paused_s = time.time() - self._pause_start_t0
            self._paused_ns += int(paused_s * 1_000_000_000)
            self._pause_start_t0 = None

    @property
    def is_paused(self) -> bool:
        return self._pause_start_t0 is not None

    def step(self, n: int = 1) -> None:
        """R8: 单步推进 n 条消息（暂停中有效；run 循环消费）。"""
        self._steps_pending += max(1, n)

    def tick(self, log_time_ns: int) -> None:
        """
        在每条消息前调用，根据录制时间戳计算应 sleep 的时间。

        算法：
          1. 墙钟起点 t0 = _clock_t0
          2. 基准录制时间戳 base = _base_ns
          3. 本次消息的"目标墙钟" = t0 + (log_time_ns - base) / 1e9 / speed - paused_ns/1e9
          4. sleep(max(0, target_wall - now))
        """
        if self.speed == 0.0:
            # 全速回放：只推进 last，不 sleep（R5）
            self._last_ns = log_time_ns
            return

        if self._clock_t0 is None:
            self._clock_t0 = time.time()
            self._base_ns = log_time_ns
            self._last_ns = log_time_ns
            return

        if log_time_ns < self._last_ns:
            # log_time 回退（真乱序 / 不同时钟域）：立即发（不 sleep），
            # 等价于补发迟到消息；不更新基准 _base_ns，后续消息节拍不受影响。
            # 注意：有序数据流（mcap 录制器保证 / db3 ORDER BY timestamp）
            # 不会触发此分支，多 topic 交替时 log_time 仍单调递增。
            self._last_ns = log_time_ns
            return

        elapsed_replay_ns = log_time_ns - self._base_ns
        target_wall = self._clock_t0 + (elapsed_replay_ns / 1e9) / self.speed
        # 减去暂停期间累计的时间（暂停期间不消耗 wall clock）
        target_wall -= self._paused_ns / 1e9

        now = time.time()
        if self._pause_start_t0 is not None:
            # 暂停中 → 不 sleep，等待 resume
            return

        sleep_s = target_wall - now
        if sleep_s > 0:
            time.sleep(sleep_s)

        self._last_ns = log_time_ns

    @property
    def steps_pending(self) -> int:
        """R8: 待放行的单步数（run 循环消费）。"""
        return self._steps_pending

    def consume_step(self) -> None:
        """R8: run 循环放行一条消息后调用。"""
        if self._steps_pending > 0:
            self._steps_pending -= 1

    # ------------------------------------------------------------------
    # seek 支持 (由 Context 调用)
    # ------------------------------------------------------------------

    def request_seek(self, target_ns: int) -> None:
        """
        请求 seek 到 target_ns。
        Context 会调用 source.seek(target_ns) 后重置 tick 状态。
        """
        self._clock_t0 = None
        self._base_ns = None
        self._last_ns = None
        self._pause_start_t0 = None
        self._paused_ns = 0
