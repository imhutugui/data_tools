#!/usr/bin/env python3
"""
R5 背压回归测试（ZMQ + eCAL，两个后端同一套语义）。

放在 datatools/tests/ 而不是 tools/ 的一次性脚本，因为这是 slam_common 批次 C3
上线前的硬约束（《SLAM_COMMON_BACKLOG》§1.5）：C3 上线前 R5 必须有测试。

运行::

    python -m pytest datatools/tests/test_backpressure.py -v

覆盖的契约（与 slam_common 接口约定 v0 一致）::

    **阻塞发布端，不是丢弃** —— 丢 IMU 会让去畸变崩

1. 慢消费端 + max_inflight：发布端被节流（published - acked 有界）而非丢帧
2. 慢消费端内存稳定：接收侧积压有界，进程 RSS 不持续增长
3. 消费端完全不回 ack：发布端在 N 条后停住，超时后降级 fail-open（不永久挂死）
4. 慢加入（消费端晚于发布端启动）：hello ack 解锁，不永久阻塞
5. eCAL 后端语义与 ZMQ 对齐（eCAL 原生 send 用 stub 注入，见下方说明）

关于 eCAL 的测试边界
--------------------
分两层，别混为一谈：

* **stub 注入**（``stub_ecal`` fixture）：验证 ``EcalBackend`` 的**接线与背压语义**，
  不需要真 eCAL。
* **真实 eCAL**（``test_ecal_real_*``）：本机装了 eCAL **v6.1.1**，因此能做真收发
  实测。下面两条是实测结论，不是推测：

  1. ``test_ecal_real_default_drops_frames``：慢订阅端下 **发 3000 条只活下来 2 条**，
     发布端 0.008 s 跑完、**完全不阻塞**。这是 R5 存在的理由。
  2. ``test_ecal_real_backpressure_stops_loss``：开背压后发布端被节流。

  另：eCAL 的 **Python 绑定没有 QOS 接口**（v6.1.1 的 publisher 只有
  ``send`` / ``destroy``，subscriber 只有 ``receive`` / ``set_callback`` /
  ``rem_callback`` / ``destroy``），所以"显式设 history depth"这条路在 Python 侧
  **走不通**——只能靠外挂 ack 通道。C++ 侧的 ``CPublisher::SetQOS`` 不在本文件范围。
"""

from __future__ import annotations

import os
import sys
import threading
import time

import pytest
import zmq

_PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _PROJECT_ROOT not in sys.path:
    sys.path.insert(0, _PROJECT_ROOT)

from datatools.backend import frame_format as ff
from datatools.backend.base import BackendConfig
from datatools.backend.zmq_backend import ZmqBackend

try:
    import psutil
except ImportError:  # pragma: no cover - 内存断言降级为跳过
    psutil = None


# ═══════════════════════════════════════════════════════════════════
# 工具
# ═══════════════════════════════════════════════════════════════════

def free_port() -> int:
    """取一个当前空闲的 TCP 端口（bind 后立即释放）。"""
    ctx = zmq.Context()
    sock = ctx.socket(zmq.PUB)
    port = sock.bind_to_random_port("tcp://*")
    sock.close()
    ctx.term()
    return port


def connect_addr(port: int) -> str:
    return f"tcp://127.0.0.1:{port}"


class Acker:
    """协作型消费端的 ack 通道封装（DEALER connect）。

    协议：connect 后**先发 hello ack**，之后每处理完一条再回一条。
    """

    def __init__(self, ack_port: int):
        self._ctx = zmq.Context()
        self._sock = self._ctx.socket(zmq.DEALER)
        self._sock.connect(connect_addr(ack_port))
        self.sent = 0

    def hello(self) -> None:
        self._sock.send(ff.pack_ack(0))
        self.sent += 1

    def ack(self, seq: int = 0) -> None:
        self._sock.send(ff.pack_ack(seq))
        self.sent += 1

    def close(self) -> None:
        self._sock.close(linger=0)
        self._ctx.term()


class GapMonitor:
    """采样发布端领先消费端的滞后量峰值（published - done）。

    这是"背压真的生效了"的判据：
      * 无背压时该差值会一路涨到消息总数（发布端瞬间跑完，帧全堆在 ZMQ 缓冲区
        或直接被 PUB 慢加入丢掉）
      * 有背压时被 max_inflight 卡住

    ``done_get`` 传"消费端已接收条数"最贴近真实滞后；传"已 ack 条数"则偏松
    （消费端收到即 ack 时该值恒为 1，没有区分度）——别用后者当主判据。
    """

    def __init__(self, published_get, done_get, interval: float = 0.005):
        self._pub = published_get
        self._ack = done_get
        self._interval = interval
        self.max_gap = 0
        self._stop = threading.Event()
        self._t: threading.Thread | None = None

    def __enter__(self):
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()
        return self

    def __exit__(self, *exc):
        self._stop.set()
        if self._t is not None:
            self._t.join(timeout=2.0)

    def _run(self) -> None:
        while not self._stop.is_set():
            gap = self._pub() - self._ack()
            if gap > self.max_gap:
                self.max_gap = gap
            time.sleep(self._interval)


def wait_for_first_ack(backend, timeout: float = 10.0) -> bool:
    """等到消费端的 hello ack 到达发布端。

    消掉"消费端线程还没起来，发布端就发完了"这个竞态 —— 否则在机器负载高时
    消费端被饿死，发布端撑到 ack_timeout 后降级，测试就会假失败。
    """
    bp = backend.backpressure
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        # 注意：发布端只在 publish() → acquire() 里 drain ack，还没开始发就
        # 永远不会去收。所以这里必须主动 drain 一次再看计数。
        bp._drain()
        if bp.stats()["acks_received"] > 0:
            return True
        time.sleep(0.005)
    return False


def make_zmq_backend(port: int, max_inflight: int, ack_timeout: float = 10.0) -> ZmqBackend:
    cfg = BackendConfig(
        name="zmq",
        zmq_bind_addr=f"tcp://*:{port}",
        zmq_max_inflight=max_inflight,
        zmq_ack_timeout=ack_timeout,
    )
    return ZmqBackend(cfg)


def run_slow_consumer(data_port: int, ack_port: int | None, n_expected: int,
                      sleep_per_msg: float, received: list, acked: list,
                      pending: list, hello: bool = True,
                      stop_after: float = 30.0,
                      settle_before_hello: float = 0.0,
                      stop_event=None):
    """慢消费端：订阅数据端口，逐条 ack（ack_port=None 时完全不回 ack）。

    收到的帧数写入 received[0]，已 ack 数写入 acked[0]，
    未处理积压（收到但未 ack）的峰值写入 pending[0]。

    Args:
        settle_before_hello: 订阅建立后、发 hello 前先等这么久。
            慢加入场景必须给 —— 发布端一收到 hello 就恢复发送，而此时 SUB 的
            订阅可能还没在 PUB 侧生效，那几帧就丢了；而 ack 额度是 1:1 抵消息的，
            丢几帧就会让发布端卡在在途上限直到 ack_timeout。
        stop_event: 给了就一直消费到该事件置位（而不是收满 n_expected 就停）。
            慢加入场景必须用：早期丢掉的帧永远收不到，若按 n_expected 收满才停，
            消费者会提前收工、停止回 ack，把发布端饿死。
    """
    ctx = zmq.Context()
    sub = ctx.socket(zmq.SUB)
    sub.setsockopt(zmq.RCVHWM, 100000)
    sub.connect(connect_addr(data_port))
    sub.setsockopt_string(zmq.SUBSCRIBE, "")
    if settle_before_hello > 0:
        time.sleep(settle_before_hello)

    acker = Acker(ack_port) if ack_port is not None else None
    if acker is not None and hello:
        acker.hello()

    poller = zmq.Poller()
    poller.register(sub, zmq.POLLIN)

    received[0] = 0
    acked[0] = 0
    pending[0] = 0
    deadline = time.monotonic() + stop_after
    local_pending = 0
    try:
        while time.monotonic() < deadline:
            if stop_event is not None and stop_event.is_set():
                break
            if stop_event is None and received[0] >= n_expected:
                break
            if not poller.poll(timeout=100):
                continue
            sub.recv_multipart()
            received[0] += 1
            local_pending += 1
            if local_pending > pending[0]:
                pending[0] = local_pending
            if sleep_per_msg:
                time.sleep(sleep_per_msg)
            if acker is not None:
                acker.ack()
                acked[0] += 1
                local_pending -= 1
    finally:
        sub.close(linger=0)
        if acker is not None:
            acker.close()
        ctx.term()


# ═══════════════════════════════════════════════════════════════════
# 1. ZMQ：慢消费端 —— 发布端被节流，不丢帧
# ═══════════════════════════════════════════════════════════════════

def test_zmq_slow_consumer_throttled_not_dropped():
    """慢消费端 + max_inflight：发布端阻塞而非丢帧。

    两条断言缺一不可：
      * 全部消息都被消费端收到（无丢帧）
      * published - acked 的峰值被 max_inflight 卡住（真的节流了，
        不是"恰好也没丢"蒙混过关）
    """
    port = free_port()
    ack_port = port + 1
    total = 300
    max_inflight = 20
    sleep_per_msg = 0.002

    backend = make_zmq_backend(port, max_inflight)
    backend.start()
    ch = backend.advertise("/test/topic")

    published = [0]
    received = [0]
    acked = [0]
    pending = [0]

    consumer = threading.Thread(
        target=run_slow_consumer,
        args=(port, ack_port, total, sleep_per_msg, received, acked, pending),
        daemon=True,
    )
    consumer.start()
    # 等消费端真的连上并回了 hello，再开始发 —— 否则竞态下会假失败
    assert wait_for_first_ack(backend, timeout=10.0), "消费端 hello 未到达"

    t0 = time.monotonic()
    with GapMonitor(lambda: published[0], lambda: received[0]) as mon:
        for i in range(total):
            backend.publish(ch, b"x" * 64, 1000 + i)
            published[0] += 1
    elapsed = time.monotonic() - t0
    consumer.join(timeout=30.0)
    backend.stop()

    assert published[0] == total, "发布端应发满 total 条"
    assert received[0] == total, (
        f"背压语义要求不丢帧：发布 {published[0]} 条，消费端只收到 {received[0]} 条"
        "（实测：关闭背压时慢加入的消费端会一条都收不到）")
    # 节流生效的判据：无背压时该峰值会接近 total(300)（实测 300）
    #
    # 上界取 2*max_inflight+15 是有物理依据的，不是拍脑袋：
    #   * 稳态下"已发送未 ack" <= max_inflight
    #   * 但**首 ack 归零**会额外放出整整一轮 max_inflight 的额度（慢加入期发出的
    #     那批消息永远等不到 ack，必须一笔勾销，否则永久阻塞），所以瞬时最多
    #     叠加两轮
    #   * +15 覆盖"SUB 接收缓冲区里已送达但应用还没 recv"的那部分
    # 实测峰值 36（max_inflight=20）；关闭背压时为 300。
    assert mon.max_gap <= 2 * max_inflight + 15, (
        f"发布端领先消费端峰值 {mon.max_gap} 超过 2*max_inflight+15="
        f"{2 * max_inflight + 15}，说明发布端没有被节流")
    # 慢消费端 300 × 2ms ≈ 0.6s；若发布端未被节流会在几十毫秒内跑完（实测 0.001s）
    assert elapsed >= 0.3, (
        f"发布端仅用 {elapsed:.3f}s 就发完 {total} 条，慢消费端却要 "
        f"{total * sleep_per_msg:.2f}s —— 背压未生效")


def test_zmq_no_ack_stops_at_limit_then_fails_open():
    """消费端完全不回 ack：发布端在 N 条后停住，超时后降级而非永久挂死。"""
    port = free_port()
    total = 200
    max_inflight = 20
    ack_timeout = 2.0

    backend = make_zmq_backend(port, max_inflight, ack_timeout=ack_timeout)
    backend.start()
    ch = backend.advertise("/test/topic")

    published = [0]
    received = [0]
    acked = [0]
    pending = [0]

    consumer = threading.Thread(
        target=run_slow_consumer,
        args=(port, None, total, 0.0, received, acked, pending),
        daemon=True,
    )
    consumer.start()

    done = threading.Event()

    def pub_loop():
        for i in range(total):
            backend.publish(ch, b"x" * 32, 1000 + i)
            published[0] += 1
        done.set()

    t = threading.Thread(target=pub_loop, daemon=True)
    t.start()

    # 阶段一：应在 max_inflight 条后停住
    time.sleep(1.0)
    stopped_at = published[0]
    assert backend.backpressure.enabled, "此时背压仍应处于启用状态"
    assert stopped_at == max_inflight, (
        f"消费端不回 ack 时，发布端应在 max_inflight={max_inflight} 条后停住，"
        f"实际发了 {stopped_at} 条")
    assert not done.is_set(), "发布端不应在超时前自行继续"

    # 阶段二：超过 ack_timeout 后降级 fail-open，跑完剩余
    assert done.wait(timeout=15.0), "超时后应降级并继续发布，而不是永久挂死"
    t.join(timeout=5.0)
    consumer.join(timeout=5.0)
    backend.stop()

    assert backend.backpressure.degraded is True, "应标记为已降级（fail-open）"
    assert published[0] == total, f"降级后应发满，实际 {published[0]}"


def test_zmq_slow_joiner_unlocked_by_hello_ack():
    """慢加入：消费端晚于发布端启动，靠 hello ack 解锁，不永久阻塞。"""
    port = free_port()
    ack_port = port + 1
    total = 80
    max_inflight = 15
    # ack_timeout 给足（本例要证明的是"hello 能解锁"，不是"超时能兜底"）。
    # 超时兜底由 test_zmq_no_ack_stops_at_limit_then_fails_open 单独覆盖。
    # 给太短会在机器负载高时把 hello 解锁误判成超时降级。
    ack_timeout = 20.0

    backend = make_zmq_backend(port, max_inflight, ack_timeout=ack_timeout)
    backend.start()
    ch = backend.advertise("/test/topic")

    published = [0]
    received = [0]
    acked = [0]
    pending = [0]

    done = threading.Event()

    def pub_loop():
        for i in range(total):
            backend.publish(ch, b"x" * 32, 1000 + i)
            published[0] += 1
        done.set()

    t = threading.Thread(target=pub_loop, daemon=True)
    t.start()

    # 让发布端先撞上背压上限
    time.sleep(0.5)
    assert published[0] <= max_inflight, "无人 ack 时应停在上限附近"

    consumer = threading.Thread(
        target=run_slow_consumer,
        args=(port, ack_port, total, 0.001, received, acked, pending),
        kwargs={
            # 先让订阅在 PUB 侧生效再发 hello，否则恢复发送后那几帧会丢
            "settle_before_hello": 0.4,
            # 一直消费到发布端结束（早期丢的帧永远收不到，按 n_expected 收满才停
            # 会让消费者提前收工、停止回 ack，把发布端饿死）
            "stop_event": done,
        },
        daemon=True,
    )
    t_join = time.monotonic()
    consumer.start()

    # 真正的契约：消费端连上后，发布端必须在数秒内恢复，而不是永久阻塞。
    deadline = t_join + 5.0
    while not done.is_set() and time.monotonic() < deadline:
        if published[0] > max_inflight:
            break
        time.sleep(0.01)
    unlock_elapsed = time.monotonic() - t_join
    assert published[0] > max_inflight, (
        f"慢加入的消费端连上后 {unlock_elapsed:.1f}s 内发布端仍停在 "
        f"{published[0]} 条（上限 {max_inflight}）—— hello ack 未解锁")

    assert done.wait(timeout=15.0), "hello ack 应解锁发布端并完成全部发布"
    t.join(timeout=5.0)
    consumer.join(timeout=10.0)
    backend.stop()

    assert received[0] > 0, "慢加入的消费端应至少收到一部分帧"
    assert backend.backpressure.degraded is False, (
        "本例中解锁应来自 hello ack，不应触发超时降级"
        "（若触发说明 ack_timeout 太短或 hello 未生效）")


def test_zmq_slow_consumer_memory_stable():
    """慢消费端 RSS 稳定：积压有界 + 进程内存不持续增长。"""
    if psutil is None:
        pytest.skip("未安装 psutil，跳过 RSS 断言")

    port = free_port()
    ack_port = port + 1
    # 用较大点数模拟点云：无背压时这些字节会堆在消费端
    payload = b"p" * 200_000  # 200 KB/帧
    total = 120
    max_inflight = 10
    # ack_timeout 给足：本例只验证内存/滞后，不验证降级（降级由专门的用例覆盖）。
    # 给太短会在 CI 负载高时因消费端线程被饿死而误判 fail-open。
    ack_timeout = 30.0

    backend = make_zmq_backend(port, max_inflight, ack_timeout=ack_timeout)
    backend.start()
    ch = backend.advertise("/livox/lidar")

    published = [0]
    received = [0]
    acked = [0]
    pending = [0]

    consumer = threading.Thread(
        target=run_slow_consumer,
        args=(port, ack_port, total, 0.005, received, acked, pending),
        daemon=True,
    )
    consumer.start()
    assert wait_for_first_ack(backend, timeout=10.0), "消费端 hello 未到达"

    proc = psutil.Process()
    rss_start = proc.memory_info().rss
    with GapMonitor(lambda: published[0], lambda: received[0]) as mon:
        for i in range(total):
            backend.publish(ch, payload, 1000 + i)
            published[0] += 1
    consumer.join(timeout=30.0)
    rss_end = proc.memory_info().rss
    backend.stop()

    growth_mb = (rss_end - rss_start) / (1024 * 1024)
    # 滞后**条数**的上界在这里不能按 throttled 用例那样用加性常数：
    # 200KB 大帧的滞后量由**管道里的字节数**决定（环回 TCP 上能飘着十几帧），
    # 实测峰值在 17~38 之间大幅波动。所以主判据改成**字节**，条数只做粗界。
    # 参照系：无背压时 120 帧会在毫秒内全部发出，滞后 → 120（24 MB）。
    assert mon.max_gap < total // 2, (
        f"发布端领先峰值 {mon.max_gap} 帧，接近总帧数 {total} —— 滞后没有被限住")
    assert backend.backpressure.degraded is False, "不应触发超时降级"

    # 真正的内存判据：峰值滞后 × 单帧大小 = 传输缓冲区最大占用。
    # 无背压时 ≈ 24 MB（全部堆出去）；有背压时实测 3.4~7.6 MB。
    total_mb = total * len(payload) / (1024 * 1024)
    max_buffered_mb = mon.max_gap * len(payload) / (1024 * 1024)
    assert max_buffered_mb < total_mb * 0.5, (
        f"传输缓冲区峰值 {max_buffered_mb:.1f} MB（滞后 {mon.max_gap} 帧 × "
        f"{len(payload)} 字节）—— 无背压时为 {total_mb:.0f} MB，说明没被限住")

    # RSS 只能做粗粒度兜底：它是**进程级**的，会被同进程其它用例的分配和
    # 分配器的保留内存污染，全量跑测试时噪声很大，所以阈值给得很松。
    # 真正的判据是上面两条（滞后有界 + 缓冲区字节有界）。
    assert growth_mb < 150.0, (
        f"进程 RSS 增长 {growth_mb:.1f} MB，疑似消费端仍在无限堆积")


# ═══════════════════════════════════════════════════════════════════
# 2. eCAL：与 ZMQ 对齐的背压语义（eCAL native 用 stub 注入）
# ═══════════════════════════════════════════════════════════════════

class _StubPublisher:
    def __init__(self, sink: list):
        self._sink = sink

    def send(self, frame: bytes) -> int:
        self._sink.append(frame)
        return len(frame)

    def destroy(self) -> None:
        pass


class _StubEcalCore:
    """最小 eCAL core stub：够 EcalBackend 跑起来，不做真实收发。"""

    def __init__(self):
        self.sent: list = []
        self._pubs: list = []

    def initialize(self, argv, name):
        return 0

    def finalize(self):
        return 0

    def mon_initialize(self):
        return 0

    def mon_finalize(self):
        return 0

    def publisher(self, topic, type_name="proto"):
        p = _StubPublisher(self.sent)
        self._pubs.append(p)
        return p


@pytest.fixture
def stub_ecal(monkeypatch):
    """把 ecal.core 换成 stub，使 EcalBackend 无需真实 eCAL 即可启动。"""
    core = _StubEcalCore()
    import types

    ecal_pkg = types.ModuleType("ecal")
    core_mod = types.ModuleType("ecal.core")
    core_mod.initialize = core.initialize
    core_mod.finalize = core.finalize
    core_mod.mon_initialize = core.mon_initialize
    core_mod.mon_finalize = core.mon_finalize
    core_mod.publisher = core.publisher
    ecal_pkg.core = core_mod
    monkeypatch.setitem(sys.modules, "ecal", ecal_pkg)
    monkeypatch.setitem(sys.modules, "ecal.core", core_mod)
    return core


@pytest.mark.skipif(sys.platform.startswith("darwin"),
                    reason="macOS 无 eCAL 官方构建")
def test_ecal_backpressure_matches_zmq_semantics(stub_ecal):
    """eCAL 后端复用同一套 ack 闸：在途超限即阻塞，语义与 ZMQ 一致。"""
    from datatools.backend.ecal_backend import EcalBackend

    ack_port = free_port()
    total = 60
    max_inflight = 10
    cfg = BackendConfig(
        name="ecal",
        ecal_max_inflight=max_inflight,
        ecal_ack_bind_addr=f"tcp://*:{ack_port}",
        ecal_ack_timeout=10.0,
    )
    backend = EcalBackend(cfg)
    backend.start()
    assert backend.backpressure.enabled, "ecal_max_inflight>0 时背压应启用"

    ch = backend.advertise("/livox/imu")

    published = [0]
    acked = [0]
    acker = Acker(ack_port)
    acker.hello()

    def ack_loop():
        """模拟**慢速**协作消费端：固定节奏回 ack（3ms/条）。

        必须是慢的：若 ack 紧跟发送，published-acked 恒为 0~1，该判据就没有
        区分度（关掉背压也一样过）。慢 ack 才能把发布端逼到上限。
        """
        for _ in range(total):
            time.sleep(0.003)
            acker.ack()
            acked[0] += 1

    t = threading.Thread(target=ack_loop, daemon=True)
    t.start()

    t0 = time.monotonic()
    with GapMonitor(lambda: published[0], lambda: acked[0]) as mon:
        for i in range(total):
            backend.publish(ch, b"i" * 128, 1000 + i)
            published[0] += 1
    elapsed = time.monotonic() - t0
    t.join(timeout=5.0)

    n_sent = len(stub_ecal.sent)
    backend.stop()
    acker.close()

    assert published[0] == total, "eCAL 发布端应发满"
    assert n_sent == total, f"stub publisher 应收到全部帧，实际 {n_sent}"
    # 与 ZMQ 同一判据：published - acked 被 max_inflight 卡住。
    # 无背压时该峰值会接近 total(60)。
    assert mon.max_gap <= max_inflight + 15, (
        f"eCAL 侧在途峰值 {mon.max_gap} 超过 max_inflight+15={max_inflight + 15}，"
        "说明 eCAL 后端没有真的阻塞")
    # 慢 ack 60 × 3ms ≈ 0.18s；未被节流时会瞬间跑完
    assert elapsed >= 0.1, (
        f"eCAL 发布端仅用 {elapsed:.3f}s 发完 {total} 条，未被背压节流")
    assert backend.backpressure.degraded is False, "有协作消费端时不应降级"


@pytest.mark.skipif(sys.platform.startswith("darwin"),
                    reason="macOS 无 eCAL 官方构建")
def test_ecal_backpressure_off_by_default(stub_ecal):
    """未配置 ecal_max_inflight 时，行为与改造前一致：不建 ack 通道、不阻塞。"""
    from datatools.backend.ecal_backend import EcalBackend

    backend = EcalBackend(BackendConfig(name="ecal"))
    backend.start()
    assert backend.backpressure.enabled is False, "默认不应启用背压"
    assert backend._ack_ctx is None, "默认不应创建 zmq context"

    ch = backend.advertise("/livox/imu")
    t0 = time.monotonic()
    for i in range(200):
        backend.publish(ch, b"i" * 64, 1000 + i)
    elapsed = time.monotonic() - t0
    backend.stop()

    assert len(stub_ecal.sent) == 200
    assert elapsed < 2.0, f"未启用背压时不应被阻塞（耗时 {elapsed:.2f}s）"


# ═══════════════════════════════════════════════════════════════════
# 3. 真实 eCAL：把"默认会丢帧"这个事实钉死在测试里
# ═══════════════════════════════════════════════════════════════════

def _ecal_core_or_skip():
    """导入真实 eCAL core；装不上/平台不支持则 skip。"""
    try:
        from ecal.core import core
    except Exception as e:  # noqa: BLE001
        pytest.skip(f"未安装可用的 eCAL Python 绑定：{e}")
    return core


@pytest.mark.skipif(sys.platform.startswith("darwin"),
                    reason="macOS 无 eCAL 官方构建")
def test_ecal_real_default_drops_frames():
    """实测：eCAL 默认行为是丢帧，且发布端不阻塞。

    本机 eCAL v6.1.1 实测（3000 条 / 2KB / 订阅端 5ms 一条）：
        sent=3000  recv=2  lost=2998  publish_elapsed=0.008s

    这条用例不是要"过"，是要把这个事实**记录**下来：一旦有人把 R5 关掉、
    或换台机器默认配置变了，它会立刻报警。
    """
    core = _ecal_core_or_skip()
    import warnings

    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        core.initialize("dt_bp_test_drop")
        try:
            n = 2000
            payload = b"x" * 2048
            pub = core.publisher("proto:dt_bp_drop", "proto")
            time.sleep(0.5)
            sub = core.subscriber("proto:dt_bp_drop", "proto")
            time.sleep(0.5)

            received = [0]
            stop = [False]

            def sub_loop():
                while not stop[0]:
                    ret, msg, _ts = sub.receive(timeout=100)
                    if ret > 0 and msg:
                        received[0] += 1
                        time.sleep(0.005)      # 慢消费端

            t = threading.Thread(target=sub_loop, daemon=True)
            t.start()
            time.sleep(0.3)

            t0 = time.monotonic()
            for i in range(n):
                pub.send(payload, i)
            elapsed = time.monotonic() - t0
            time.sleep(1.5)
            stop[0] = True
            t.join(timeout=5.0)

            # 发布端没有被任何东西阻塞（对照：开背压时会明显变慢）
            assert elapsed < 3.0, (
                f"eCAL send 应在无阻塞下快速返回，实际 {elapsed:.2f}s")
            # 丢帧是默认行为；这里只断言"丢了"并记录数量，
            # 具体丢多少取决于 eCAL 配置，不做硬阈值。
            assert received[0] < n, (
                f"本次未观测到丢帧（recv={received[0]}/{n}）。若 eCAL 配置改成"
                "大缓冲，这条结论需要重新实测并更新文档 —— 不要直接删断言。")
        finally:
            core.finalize()


@pytest.mark.skipif(sys.platform.startswith("darwin"),
                    reason="macOS 无 eCAL 官方构建")
def test_ecal_real_backpressure_throttles_publisher():
    """真实 eCAL + 外挂 ack 通道：发布端被节流，不再一泻千里。

    与上面那条对比：同样的慢节奏 ack，开了背压后 EcalBackend.publish() 会被
    AckBackpressure 卡住，总耗时接近 ack 节奏而不是瞬间跑完。
    """
    core = _ecal_core_or_skip()
    import warnings

    from datatools.backend.base import BackendConfig
    from datatools.backend.ecal_backend import EcalBackend

    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        core.initialize("dt_bp_test_throttle")
        try:
            ack_port = free_port()
            n = 40
            max_inflight = 8
            cfg = BackendConfig(
                name="ecal",
                ecal_max_inflight=max_inflight,
                ecal_ack_bind_addr=f"tcp://*:{ack_port}",
                ecal_ack_timeout=20.0,
            )
            backend = EcalBackend(cfg)
            backend.start()
            assert backend.backpressure.enabled, "背压应启用"

            ch = backend.advertise("/livox/imu")
            acked = [0]
            acker = Acker(ack_port)
            acker.hello()

            def slow_ack_loop():
                for _ in range(n):
                    time.sleep(0.004)          # 慢消费端：4ms/条 → 至少 0.16s
                    acker.ack()
                    acked[0] += 1

            t = threading.Thread(target=slow_ack_loop, daemon=True)
            t.start()
            t0 = time.monotonic()
            for i in range(n):
                backend.publish(ch, b"i" * 1024, 1000 + i)
            elapsed = time.monotonic() - t0
            t.join(timeout=10.0)
            backend.stop()
            acker.close()

            # 未被节流时 40 条会在毫秒级跑完；被节流后至少要等 ack 跟上来
            assert elapsed >= 0.08, (
                f"开背压后 {n} 条仅用 {elapsed:.3f}s 发完，未被节流")
            assert backend.backpressure.degraded is False
        finally:
            core.finalize()


# ═══════════════════════════════════════════════════════════════════
# 4. 配置透传：别让 --max-inflight 再变成死参数
# ═══════════════════════════════════════════════════════════════════

def test_context_wires_max_inflight_into_backend():
    """--max-inflight 必须真的传到后端。

    这里曾有个 bug：后端在 __init__ 就把 max_inflight 读进 AckBackpressure，
    而 Context 是**建完后端之后**才 `b._config.zmq_max_inflight = N` —— 赋值
    完全无效，CLI 却照样打印 "Backpressure: max_inflight=N"。
    改法：在建后端之前写进 backend_config。
    """
    from datatools.context import Config, Context

    cfg = Config(source_path="", backend="zmq", max_inflight=42,
                 ack_timeout=7.5)
    ctx = Context.from_config(cfg)
    zmq_backends = [b for b in ctx._backends if b.name == "zmq"]
    assert zmq_backends, "应创建出 zmq 后端"
    bp = zmq_backends[0].backpressure
    assert bp.configured_max_inflight == 42, (
        f"max_inflight 未透传到后端：{bp.configured_max_inflight} != 42")
    # ack_bind_addr 要等 start() 才从数据端口推导，这里只验证配置已就位
    assert zmq_backends[0]._config.zmq_ack_timeout == 7.5


@pytest.mark.skipif(sys.platform.startswith("darwin"),
                    reason="macOS 无 eCAL 官方构建")
def test_context_wires_ecal_max_inflight():
    """eCAL 后端同样要在建实例前拿到配置。"""
    from datatools.context import Config, Context

    cfg = Config(source_path="", backend="ecal",
                 ecal_max_inflight=33, ack_timeout=6.0)
    ctx = Context.from_config(cfg)
    ecal = [b for b in ctx._backends if b.name == "ecal"]
    assert ecal, "应创建出 ecal 后端"
    assert ecal[0].backpressure.configured_max_inflight == 33, (
        f"ecal_max_inflight 未透传：{ecal[0].backpressure.configured_max_inflight}")
    assert ecal[0]._config.ecal_ack_timeout == 6.0


def test_context_wires_time_mode_into_converter():
    """R6.2：time_mode 必须透传到 converter（正式链路也能拿到外推能力）。"""
    from datatools.context import Config, Context
    from datatools.transform.converters.pointcloud2 import PointCloud2Converter

    cfg = Config(source_path="", backend="zmq", time_mode="yaw",
                 n_scans=16, scan_rate=20.0)
    ctx = Context.from_config(cfg)
    convs = [c for c in ctx._registry._converters
             if isinstance(c, PointCloud2Converter)]
    assert convs, "registry 里应有 PointCloud2Converter"
    assert convs[0].time_mode == "yaw"
    assert convs[0].n_scans == 16
    assert convs[0].scan_rate == 20.0


def test_ack_channel_hwm_is_generous():
    """ack 通道的 RCVHWM 必须宽松 —— 这是 ack 通道的高水位坑。

    ack 只有 8 字节，消费端会成突发回（处理快、攒一批再回的实现尤其如此）。
    曾经 `RCVHWM = max_inflight`，HWM 一满 ZMQ 就**静默丢 ack** → 在途计数永远
    降不回来 → 发布端卡到 ack_timeout 才降级。ack 通道要的是不丢，不是限流。

    这里直接断言配置项（确定性），端到端的"ack 一条不丢"由下一条用例覆盖。
    """
    port = free_port()
    max_inflight = 10
    backend = make_zmq_backend(port, max_inflight, ack_timeout=5.0)
    backend.start()
    try:
        sock = backend.backpressure._sock
        assert sock is not None, "背压启用后应有 ack socket"
        hwm = sock.getsockopt(zmq.RCVHWM)
        assert hwm >= 8 * max_inflight, (
            f"ack 通道 RCVHWM={hwm} 太小（max_inflight={max_inflight}）。"
            "突发 ack 会被 ZMQ 静默丢弃，在途计数降不回来 → 发布端卡死到超时降级")
    finally:
        backend.stop()


def test_no_ack_is_lost_end_to_end():
    """端到端：消费端发出去的 ack，发布端必须一条不少地收到。

    与上一条互补：那条守配置，这条守行为。
    """
    port = free_port()
    ack_port = port + 1
    total = 100
    max_inflight = 10

    backend = make_zmq_backend(port, max_inflight, ack_timeout=15.0)
    backend.start()
    ch = backend.advertise("/test/topic")

    received = [0]
    acked = [0]
    pending = [0]
    consumer = threading.Thread(
        target=run_slow_consumer,
        args=(port, ack_port, total, 0.0, received, acked, pending),
        daemon=True,
    )
    consumer.start()
    assert wait_for_first_ack(backend, timeout=10.0), "消费端 hello 未到达"

    for i in range(total):
        backend.publish(ch, b"x" * 64, 1000 + i)
    consumer.join(timeout=20.0)
    # 让发布端把最后几条的 ack 收干净
    backend.backpressure._drain()
    stats = backend.backpressure.stats()
    backend.stop()

    assert backend.backpressure.degraded is False, "不应触发超时降级"
    assert received[0] == total, f"应无丢帧，实际收到 {received[0]}/{total}"
    # acker 发出 hello + 每条一条
    assert stats["acks_received"] == acked[0] + 1, (
        f"ack 丢失：消费端发了 {acked[0] + 1} 条，发布端只收到 "
        f"{stats['acks_received']} 条（HWM 太小会静默丢弃）")
