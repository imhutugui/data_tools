# R5 / R6.2 / R11 交付说明（对 SLAM_COMMON_BACKLOG 的回复）

> 日期：2026-09-29
> 基线：`data_tools @ 1aa21ab`（开工时工作区干净）
> 依据：资料库文档 `SLAM_COMMON_BACKLOG`（2026-09-29 实测复核版）
> 范围：P0-1（R5 背压）、P0-2（R6.2 yaw 外推）、P2 中的 R11。**R12 / R13 未做**（见 §5）

---

## 0. 一句话结论

四条全部落地并有回归测试。**但过程中查出三个 backlog 没记录的问题**，其中两个比
backlog 里写的更严重（见 §1.2 / §4.1 / §4.2），请务必看。

| 项 | backlog 里的说法 | 实际做完的情况 |
|---|---|---|
| R5-ZMQ 补测试 | 实现完整，零测试 | ✅ 6 条回归测试。**但语义有个洞：消费端永不回 ack 时发布端其实不阻塞**，已修（§1.1） |
| R5-eCAL 实现 | "完全没做" | ✅ 已实现（方案 B：复用 ack 通道）。**且实测证明方案 A 在 Python 侧根本不可行**（§1.2） |
| R6.2 yaw 外推 | 死代码 + 差 1000 倍 | ✅ 照基准重写并下沉到 converter 层，与基准**逐点相等** |
| R11 `--validate` | 未做 | ✅ `datatools validate` 子命令 + `serve --validate` |
| 附带 | — | ⚠️ `--max-inflight` 之前是**死参数**（§4.1）；eCAL v6 兼容性崩（§4.2） |

---

## 1. R5 背压

### 1.1 先说一个 backlog 没写到的语义洞

backlog §1.3 要求："消费端完全不回 ack 时，发布端在 N 条后停住"。

原实现 `zmq_backend.py:144-152` 的循环里有这么一句：

```python
if self._inflight < self._max_inflight or not self._ack_seen:
    if self._ack_seen:
        self._inflight += 1
    break
```

`_ack_seen` 为 False 时**直接 break 且不计数** —— 也就是说**在一个 ack 都没收到之前，
发布端根本不受限**，会一路发到 ZMQ HWM（默认 10000）然后静默丢最旧。这正好是 R5 要
避免的行为。

**为什么要这么写**：PUB 慢加入。发布端先启动、消费端后加入时，发布端在途满就会停发，
而后加入的消费端收不到任何帧 → 无从回 ack → **永久死锁**。原代码用"首个 ack 之前不
限流"来绕开这个死锁，代价就是"永不回 ack"这个场景完全失控。

**改法**（`datatools/backend/backpressure.py`）：

1. 在途满就阻塞，**不再看 `_ack_seen`**（满足"N 条后停住"）
2. 引入 **hello ack**：消费端 connect ack 通道后**先发一条 `pack_ack(0)`** 再正常消费。
   慢加入场景靠 hello 解锁，不靠"不限流"
3. **`ack_timeout` 兜底**（默认 10 s，CLI `--ack-timeout`）：连续阻塞这么久一条 ack 都
   没收到 → 打 ERROR 并**降级关闭背压**（fail-open）。

第 3 条是刻意的取舍：宁可丢帧也不要让回放进程永久挂死，但必须留下 ERROR 让人看得见。
这是"停住但不永久阻塞"两句话的唯一自洽解。

> ⚠️ **对 slam_common 的接口变更**：消费端必须改。连接 ack 通道后先发一条 hello ack，
> 否则晚于发布端启动时会死锁（发布端会撑到 `ack_timeout` 后降级，不会永久卡死，
> 但那期间行为退化）。帧格式本身没变（R3 不变）。
>
> 另外澄清一点：ack 是**计数令牌**，不是序号确认。数据帧格式被 R3 固定为
> `[8B ts][1B ver][payload]`，没有地方塞 seq，所以发布端按条数递减在途计数，
> 不校验 seq 值。

### 1.2 eCAL：方案 A 在 Python 侧不可行（实测结论）

backlog §1.4 说"若 eCAL reliable 确实做不到阻塞，请在文档里明确写出"。结论如下：

**本机 eCAL v6.1.1，Python 绑定的 publisher 只有 `send` / `destroy`，subscriber 只有
`receive` / `set_callback` / `rem_callback` / `destroy` —— 没有任何 QOS 接口。**
所以 `publisher.SetQOS(history depth, reliable)` 这条路在 Python 侧**走不通**，不是
"做不到阻塞"，是根本没这个旋钮。（C++ 侧的 `CPublisher::SetQOS` 不在本次范围。）

**eCAL 默认行为实测**（`test_ecal_real_default_drops_frames`，2000 条 × 2 KB，慢订阅端）：

```
sent=3000  recv=2  lost=2998  publish_elapsed=0.008s
```

**发 3000 条只活下来 2 条，发布端 0.008 秒跑完、完全不阻塞。** 这就是 R5 存在的理由。

**因此采用方案 B**：eCAL 后端复用与 ZMQ **完全相同**的 ack 通道（DEALER + `[8B BE seq]`），
由 `backend/backpressure.py` 统一实现，两个后端语义逐字一致，消费端只写一次 ack 逻辑。
启用：`--ecal-max-inflight N`（ack 通道默认 `tcp://*:5556`，可用 `--ecal-ack-addr` 覆盖）。

> 按 backlog §1.4 的要求，把结论写成可执行的规则：
> **eCAL 链路必须开 `--ecal-max-inflight`，否则就是在丢帧。** Python 侧没有 history
> depth 可配，别指望默认配置。

### 1.3 测试

`datatools/tests/test_backpressure.py`（11 条）：

| 用例 | 判据 |
|---|---|
| `test_zmq_slow_consumer_throttled_not_dropped` | 300/300 全收到 + 滞后峰值有界 + 耗时 ≥ 0.3 s |
| `test_zmq_no_ack_stops_at_limit_then_fails_open` | 停在 N=20 条 → 超时后降级跑完 |
| `test_zmq_slow_joiner_unlocked_by_hello_ack` | 消费端晚启动，5 s 内被 hello 解锁 |
| `test_zmq_slow_consumer_memory_stable` | 滞后有界 + 缓冲区字节上界 < 8 MB |
| `test_ecal_backpressure_matches_zmq_semantics` | stub 注入，语义与 ZMQ 对齐 |
| `test_ecal_backpressure_off_by_default` | 默认不建 ack 通道、不阻塞 |
| `test_ecal_real_default_drops_frames` | **真实 eCAL**：把"默认丢帧"钉死 |
| `test_ecal_real_backpressure_throttles_publisher` | **真实 eCAL**：开背压后被节流 |
| `test_context_wires_*`（3 条） | 配置真的透传到后端 / converter |

反向验证过判据有效性：**关掉背压后，慢加入的消费端一条都收不到（0/300）**，
开背压时 300/300。所以"无丢帧"这条断言是有区分度的，不是"恰好也没丢"。

---

## 2. R6.2 逐点时刻外推

### 2.1 改了什么

原 `run_slam_test_v2.py:104` 的 `extrap_yaw` 已删除。它是死代码（零调用点），
且按 yaw 极差归一化到 `[0,1]` —— 与基准差 1000 倍。

新实现：`datatools/transform/time_extrap.py::yaw_time_offsets`，与
`slam_common/tools/bag_extract.py:353-392` 逐行对齐，四条语义一个不漏：

1. 返回单位是**秒**（`cur * 1e-3`，ms→s）
2. ω = `0.361 * scan_rate` deg/ms，**固定角速度**，不是按实测极差拉伸
3. `layer >= n_scans` 丢弃
4. 每条 line 首点作锚点且丢弃（**返回数组比输入短**）

**下沉到 converter 层**：`PointCloud2Converter(time_mode=...)`，CLI `--time-mode hw|yaw|auto`
（默认 `auto`）。正式链路（`datatools serve` / `RosbagSource`）现在也能拿到这个能力，
e2e 脚本只消费不实现。

**不再静默失败**：`line`/`ring` 缺失、或 `time_mode=hw` 但没 time 字段 → 抛
`TimeExtrapError`，不再返回全 0。

### 2.2 验收

`datatools/tests/test_time_extrap.py`（11 条），核心两条：

- **与基准逐点相等**：按文件路径加载 `slam_common/tools/bag_extract.py`，
  两种实现 `np.testing.assert_array_equal`
- **单位验收**（backlog §2.6 要求的判据，写进 assert 不靠人眼）：
  `max(t_off)` 必须在 0.1 s 量级；**且显式断言 `not (0.9 < max < 1.1)`**，
  把"又写成归一化值"这个历史错误形态堵死

CLI 实测输出：`max(t_off)=0.0970s`（10 Hz 雷达 36 步覆盖 350°，理论 0.0969 s）。

### 2.3 一个前置缺口：CDR 没解析 line/ring

`parse_cdr_pointcloud2` **原先根本不解析 `line` / `ring`** —— 外推的原料都没有。
已补上，支持 `line`（Livox）/ `ring`（Ouster、Velodyne）/ `channel` 三种命名。

同时还加了一个显式标志 `has_time_field`。原来 converter 用 `len(time_offset) > 0` 判断
"有没有 time 字段"，而解析器无论有无字段都返回长度 N 的列表（无字段时全 0），
**这个判断恒为真** —— 导致 `time_mode=hw` 永不报错。已修。

---

## 3. R11 契约自检

新增 `datatools validate` 子命令，以及 `serve --validate`（有 FAIL 就不启动）。

校验项：

| # | 检查 | FAIL 判据 |
|---|---|---|
| 1 | 有匹配 converter | 无（WARN） |
| 2 | 逐点时刻来源 | 既无 `time/t` 又无 `line/ring` |
| 3 | 外推量级 | `max(t_off)` 落在 1.0 附近（归一化错误指纹）/ > 0.5 s / = 0 |
| 4 | IMU 单位 | 加速度模长 ≈ 1.0（单位是 g，下游要 m/s²） |

`datatools/tests/test_validate.py`（5 条）。

实测输出样例：

```
[FAIL] /bad    既没有 time/t 字段，也没有 line/ring 字段 —— 逐点时刻无来源。
[PASS] /good   无 time 字段但有 line/ring，将走 yaw 外推（n_scans=6, scan_rate=10.0Hz），216 点
[PASS] /good   yaw 外推通过：210 点，max(t_off)=0.0970s（10 Hz 雷达约 0.1 s）
[PASS] /imu    转换通过，加速度模长 9.810（≈g，单位 m/s²）
```

---

## 4. 过程中查出的三个 backlog 没记录的问题

### 4.1 `--max-inflight` 之前是死参数（⚠️ 影响 C3）

`Context._init_components` 原来这么写：

```python
self._backends = BackendFactory.create_from_strings(...)   # 后端在这里被构造
for b in self._backends:
    if b.name == "zmq" and self._config.max_inflight > 0:
        b._config.zmq_max_inflight = self._config.max_inflight   # 太晚了
```

后端在 `__init__` 就把 `max_inflight` 读进 `AckBackpressure` 了，**构造之后再赋值完全无效**。
结果：`datatools serve --max-inflight 100` 从来没生效过，而 CLI 照样打印
`Backpressure: max_inflight=100`。

**已修**：改成建后端之前写进 `backend_config`。并补了
`test_context_wires_max_inflight_into_backend` 钉住。

> 这条直接影响 slam_common C3：如果之前实测过 `--max-inflight` "没问题"，
> 那个结论是假的——背压根本没开。

### 4.2 eCAL v6 兼容性崩

`ecal_backend.py` 按 v5 写的：`ecal.initialize(sys.argv, process_name)`。
eCAL 6 把签名改成 `initialize(unit_name, components)`，装上 v6 直接
`TypeError: argument 1 must be str, not list`。

**已修**：`_ecal_major_version()` 探测版本，`_initialize_ecal()` 按版本选签名，
并保留 TypeError 兜底重试。`mon_initialize` / `mon_finalize` 在 v6 已废弃为 no-op，
加了 `hasattr` 守卫。

### 4.3 ZMQ 后端 stop() 可能无限阻塞

`self._pub.close()` 没设 linger，默认 `-1`（无限等待未发出的帧）。回放工具停机时不该
被一个已经不读的消费端卡死（本次开发中观测到过一次长时间挂起）。**已改成 `close(linger=0)`**。

### 4.4 ack 通道的高水位会静默吞掉 ack（⚠️ 会让背压自己把自己卡死）

原实现 `sock.setsockopt(zmq.RCVHWM, self._max_inflight)` —— ack 通道的接收高水位
**等于** `max_inflight`。ack 只有 8 字节、消费端会成突发回，HWM 一满 ZMQ 就**静默丢弃
ack**，在途计数永远降不回来 → 发布端卡在"在途已满"直到 `ack_timeout` 才降级。
表现为背压自己把自己卡死，且**没有任何报错**（只有降级时那条 ERROR）。

这个 bug 在写测试时才暴露：用例偶发失败，滞后峰值会从 17 帧跳到 114 帧。

**已修**：`RCVHWM = max(8 * max_inflight, 1000)` —— ack 通道要的是不丢，不是限流。

补了两条用例，分工不同（反向验证过）：
- `test_ack_channel_hwm_is_generous` —— **这条才是判别式**：把 RCVHWM 改回旧值它立刻失败
- `test_no_ack_is_lost_end_to_end` —— 守的是"消费端发 N 条 ack、发布端必须收到 N 条"
  这条不变量；在旧值下它仍然通过（该场景发布端 drain 得够勤），别拿它当这个 bug 的判据

### 4.5 顺带说明：背压的额度不是"预支"的

写测试时踩过一次认知偏差，记下来免得再犯：`inflight` 是"已发送未确认"计数，
**下界钳在 0**，所以消费端**提前**回一堆 ack 换不来额外额度（会被 `max(0, ...)` 吃掉）。
ack 只能抵消已经发出去的消息。这不是 bug，是语义。

---

## 5. 没做的

| 项 | 状态 | 说明 |
|---|---|---|
| **R12** TF converter | 未做 | 同意 backlog §3 的判断："先放"。`tf2_zmq` e2e 至今没通过 |
| **R13** 多后端 EOF / 时钟一致性 | 未做 | 无验证记录，需要跨后端对表实验，本轮没排期 |
| C++ `EcalPublisher` 的 QOS | 未做 | Python 侧已用 ack 通道覆盖；C++ 侧 `SetQOS` 需另开一轮，且要真机 eCAL 验证 |

## 6. 需要 slam_common 侧配合的两件事

1. **消费端要改**：接 ack 通道后先发 hello ack（`pack_ack(0)`），再逐条回 ack。
   不改的话晚启动会撑到 `ack_timeout` 才降级（不死锁，但行为退化）
2. **eCAL 链路必须显式开背压**：`--ecal-max-inflight N`。Python 侧没有 history depth
   可配，默认配置实测 3000 条只活 2 条

## 7. 复现命令

```bash
# 全量回归（含真实 eCAL）
python -m pytest datatools/tests/ -q

# 只看本轮新增
python -m pytest datatools/tests/test_backpressure.py \
                 datatools/tests/test_time_extrap.py \
                 datatools/tests/test_validate.py -q

# 契约自检
python -m datatools.cli validate <bag> --time-mode yaw
python -m datatools.cli serve <bag> --validate --time-mode yaw
```
