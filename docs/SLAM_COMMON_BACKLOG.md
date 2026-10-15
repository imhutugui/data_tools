# slam_common 侧遗留：推送给 data_tools 的工作清单

> **日期**：2026-09-29 实测复核
> **基线**：`data_tools @ 1aa21ab`（工作区干净）｜ `slam_common @ 0ab9f2e`
> **立场**：站在消费方（slam_common）立场提需求，每条给「现状实测 → 要改什么 → 验收标准」
> **优先级**：P0 两条（一条带 deadline），P2 三条长尾，**其余已验收的不要再动**（见 §4）
>
> ⚠️ 本清单的每一条结论都经过**实测 grep / 读代码**复核（commit `1aa21ab`），
> 不是从 09-27 的旧验收文档转述。**其中有一条比旧文档记录的更严重**：
> R5 的 eCAL 侧不是"未验证"，是**根本没实现**（见 §1.2）。

---

## 0. 一句话结论

| 项 | 状态 | 有没有 deadline |
|---|---|---|
| **R5 背压** | 🟡 ZMQ 有实现零测试；**eCAL 完全没做** | ✅ **有**（C3 上线前） |
| **R6.2 yaw 外推** | 🔴 是假的，且与基准**差 1000 倍** | ⏳ 待定，不阻塞现有数据集 |
| R11 / R12 / R13 | ⚪ 长尾 | 无 |

**阻塞 slam_common 批次 C3（在线数据源上线的）只有 R5 一条。**

---

## 1. P0-1　R5 背压 —— ZMQ 补测试，eCAL 从零实现

### 1.1 现状 A：ZMQ 侧实现完整，但是**零测试覆盖**

| 项 | 位置 |
|---|---|
| 配置 | `datatools/backend/zmq_backend.py:56` `_max_inflight`、`:59` `_inflight` |
| ack 通道 bind | `:99-112`（`:103-105` 无法推导地址时自降级为禁用，合理） |
| ack 接收线程 | `:68-136`（`:129-132` 首 ack 归零，解决 PUB slow-joiner 死锁 —— 这个设计是对的） |
| 阻塞发布 | `:158-186`（`while True` 等 in-flight 下降，**不是丢帧**，语义正确） |
| CLI | `datatools/cli.py:118` `--max-inflight` |

**实测缺口**（2026-09-29）：

```bash
grep -rln "max_inflight\|backpressure\|背压" datatools/tests/ datatools_cpp/tests/ tools/
# → 全部零命中
```

与 09-27 那次复核结论一致 —— **两个 commit 周期过去没有任何进展**。

### 1.2 现状 B：eCAL 侧**完全不存在背压 / 缓冲策略**

这条是本次复核的新发现，比旧记录（"未验证"）更严重：

```bash
grep -rn "history\|depth\|max_inflight\|backpressure\|QOS\|qos" \
     datatools/backend/ecal_backend.py \
     datatools_cpp/src/ecal_publisher.cpp \
     datatools_cpp/include/datatools_cpp/ecal_publisher.hpp
# → 全部零命中
```

发布路径就是裸 send，没有任何 QOS / history / depth 设置：

- `datatools/backend/ecal_backend.py:226`　`pub.send(payload)`（2026-10-14 起裸发，无帧头）
- `datatools/backend/ecal_backend.py:229`　`publish_eof()` 已随帧头取消，不再发送任何东西

`datatools/backend/frame_format.py:30` 的 docstring 自己也写明了这条界线：

> `ZMQ ack 语义（R5，**仅 ZMQ**，可选启用）`

**为什么这条必须补**：eCAL 默认 publisher history 是小缓冲、满载丢最旧。对 SLAM 而言
**丢 IMU 会让去畸变直接崩**，而点云丢帧表现为"轨迹偶发漂移"——**不报错，且极难定位**。
slam_common 的批次 C3 接上 eCAL 时，这就是第一批会被踩的坑。

### 1.3 要改什么

1. **ZMQ 补自动化测试**（先做，成本低）。至少覆盖三条：
   - `--max-inflight N` 配一个慢消费端（`time.sleep` 模拟），发布端**阻塞而不丢帧**
   - 慢消费端 RSS 在长时间运行下**稳定不增长**
   - 消费端完全不回 ack 时，发布端在 N 条后停住（而非死锁或崩）；慢加入场景（消费端
     晚于发布端启动）不触发永久阻塞 —— 现有 `:129-132` 首 ack 归零设计就是要管这个
2. **eCAL 侧实现等价语义**。两种做法，任选但要写清取舍：
   - **A：显式 `publisher.SetQOS(...)` 设 history depth + `reliable`**，并实测满载行为
     —— 注意 eCAL 的 reliable 语义是"重传保序"，**不等于背压**，要确认是否会阻塞发布端
   - **B：复用 ZMQ 那套 ack 通道**（跨传输语义一致，消费端只写一次）——
     推荐这条，与 `frame_format.py:30` 现有抽象契合
3. **两个后端的语义必须对齐**，否则 slam_common 侧要写两套消费逻辑

### 1.4 验收标准

- ZMQ：慢消费端 + `--max-inflight 100`，**发布端阻塞而非丢帧**，消费端 RSS 稳定
- eCAL：同上，**穷尽直到有结论** —— 若 eCAL reliable 模式确实做不到阻塞，
  请在文档里明确写出"eCAL 下必须显式配 history depth ≥ XX"，不要留默认
- 两侧都有回归测试（放 `datatools/tests/`，别再只放 `tools/` 的一次性脚本）

### 1.5 deadline

`slam_common/docs/PROJECT_STATUS.md:645`（2026-09-26 王工拍板）：
**"C3 上线前 R5 必须有测试"**。这是目前唯一带硬约束的 data_tools 遗留。

---

## 2. P0-2　R6.2 逐点时刻外推（yaw 模式）—— 现在是假的

### 2.1 背景：为什么这条重要（做错直接跑飞）

slam_common 的 `lidar.bin` 每点 5 个 float32 = `(x, y, z, intensity, t_offset_sec)`，
`t_offset_sec` 供**去畸变**使用。**单位必须是秒。**

供货路径分三种，现状：

| 数据来源 | 逐点时刻 | 现状 |
|---|---|---|
| Livox `CustomMsg` | `offset_time`（纳秒） | ✅ **正确**。`livox_custommsg.py:155,166,214-220` 已 `* 1e-9` 转秒 |
| PointCloud2 **带** time field | `time` / `t` | ✅ **正确**。`pointcloud2.py:35-45` 打进 blob |
| PointCloud2 **无** time field | 需 yaw 外推 | ❌ **假的，且错得离谱**（见 §2.3） |

**注意第三条的影响面**：当前三个可用数据集（含 RESPLE）都是 Livox CustomMsg 或带硬件
时刻，**恰好测不出这个缺口**。一旦换普通机械雷达的 PointCloud2 就会踩。

### 2.2 现状（实测 `run_slam_test_v2.py:104-129`）

```bash
grep -rn "extrap_yaw" --include="*.py" .
# → 只命中 :104 定义行 与 :107 docstring。零调用点。
```

**它是死代码。** 而且：

```bash
grep -rn "time_mode" datatools/transform/ datatools/cli.py datatools/node.py
# → 零命中。converter 层与 CLI 层根本没有 time_mode 概念。
```

目前脚本层的处理是 `run_slam_test_v2.py:204-205`：无 time field 时**只把标签打成
`"yaw"`**，然后 `:215` 照样写 `t_off = 0.0` —— **只打标，不外推**。

### 2.3 与基准的 4 处不一致（照现在的样子接上调用点也是错的）

基准：`slam_common/tools/bag_extract.py:353-392` `yaw_time_offsets()`

| 项 | 基准 | data_tools `:104-129` | 后果 |
|---|---|---|---|
| **返回单位** | **秒**（`:390` `cur * 1e-3`，ms→s） | **归一化比例** `(yaw-yaw[0])/span` ∈ **[0,1]** | 🔴 **致命**。把 0.1 s 的扫描当成 1 s，**去畸变尺度错 10 倍，轨迹必崩** |
| 时间模型 | 固定角速度 ω = `0.361 * scan_rate` deg/ms（`:362`），物理模型 | 按实测 yaw 极差线性归一化 | 🟠 帧内点被遮挡/剔除时，极差收缩 → 时间轴被拉伸 |
| layer 越界 | `layer >= n_scans` 丢弃（`:370-371`） | 不校验，`np.unique(lines)` 全处理 | 🟠 `n_scans` 按雷达型号定（MID360 默认 6），越界层不该参与 |
| 锚点语义 | 每条 line **首点作锚点且丢弃**（`:375-378`），返回数组变短 | 全保留 | 🟠 与基准不等长，逐点对齐会整体错位 |

**附**：`:107` 的 docstring 称"与 `slam_common/tools/bag_extract.py:_extrap_yaw` 同逻辑"——
基准里**没有** `_extrap_yaw` 这个函数，真名是 `yaw_time_offsets`。
说明当初是对记忆写的、未拿基准校验。

### 2.4 基准的关键语义（照这个重写，别自己发挥）

```
omega = 0.361 * scan_rate                # deg/ms，scan_rate 默认 10.0
n_scans = 6                              # MID360；按雷达型号可配

对每条 line 独立处理，顺序遍历点：
  layer = int(line[i])           ; layer >= n_scans  → 丢弃
  yaw   = degrees(arctan2(y, x))
  若该 line 首次遇到点：
      yaw_fp[layer] = yaw        ; time_last[layer] = 0.0
      continue                   # ★ 锚点不入输出
  # 注意方向：是 (yaw_fp - yaw)，不是 (yaw - yaw_fp)
  cur = (yaw_fp - yaw) / omega                  if yaw <= yaw_fp
      = (yaw_fp - yaw + 360.0) / omega          otherwise
  if cur < time_last[layer]: cur += 360.0 / omega   # 单调修正
  time_last[layer] = cur
  out_t = cur * 1e-3                            # ★ ms → 秒，绝不能省
```

完整实现见 `slam_common/tools/bag_extract.py:353-392`（本地路径
`E:/source/projects/slam_common/tools/bag_extract.py`），搬之前请对着读一遍。

### 2.5 要改什么

1. **照基准重写**，四条语义一个都不能漏：单位为秒、ω 固定角速度、`layer >= n_scans`
   丢弃、锚点丢弃
2. **下沉到 converter 层**并暴露 `time_mode`（CLI `--time-mode hw|yaw`）。
   e2e 脚本（`run_slam_test_v2.py`）**只消费不实现** —— 现在反过来依赖脚本层，
   正式链路（`datatools serve` / `RosbagSource`）根本拿不到这个能力
3. **`line` / `ring` 字段缺失时显式报错或降级**，不要静默返回全 0
   （现状 `:113-114` 就是 `return t_off` 全零，silent failure）

### 2.6 验收标准（防止"值非 0 就算过"蒙混过关）

取一个**无 time field 的 PointCloud2** 数据集，两条路分别走：

- data_tools 抽取（`--time-mode yaw`）
- `python E:/source/projects/slam_common/tools/bag_extract.py --time-mode yaw`

比对两边 `lidar.bin` 的 `t_off` 列 **逐点相等**，且 `max(t_off)` 落在合理扫描周期量级
（10 Hz 雷达约 **0.1 s**）。

> ⚠️ **若 `max(t_off) ≈ 1.0`，就是又写成了归一化值** —— 这是上次失败的确切样子，
> 请把这个判据写进测试用例的 assert，不要靠人眼看。

### 2.7 deadline

⏳ 待定（`slam_common/docs/PROJECT_STATUS.md:645`：**不阻塞 C1/C3**）。
现有数据集全是 Livox / 带硬件时刻，暂时由 `bag_extract.py` 代偿即可。
但**换普通 PointCloud2 之前必须修**。

---

## 3. P2 长尾（不排期，条件触发）

这三条原始数据仍在 `slam_common/docs/DATATOOLS_REQUIREMENTS.md` §3，
此处只记录 2026-09-29 复核后的**当前状态**：

| # | 需求 | 现状（实测） |
|---|---|---|
| **R11** | `--validate` 契约自检 | ❌ 未做。`grep validate datatools/cli.py` 零命中 |
| **R12** | TF converter（`tf2_msgs/TFMessage`） | ❌ 未做。`datatools/transform/` 下 grep `TFMessage\|tf2_msgs` 零命中 |
| **R13** | 多后端发布时的 EOF / 时钟一致性 | ❌ 未测。理论上多后端共享回放时钟应一致，无验证记录 |

**补充说明**：

- R11 对 slam_common 接入时很有用（能在抽取阶段就发现字段缺失，而不是等 SLAM 跑飞），
  成本低，建议顺手做。
- R12 建议**先放**：slam_common 的 `thirdparty/tf2` 目前仍是零引用，
  先解决"有没有"再解决"怎么传"。`tf2_zmq` 子项目完整 e2e 至今没通过，不值得投入。

---

## 4. 已验收、**不需要再动**的部分

避免重复劳动，以下均已 2026-09-26/27 实测通过，本次复核无回退：

| 需求 | 内容 | 关键位置 |
|---|---|---|
| **R1** | 解耦 `standalone_odometry`（4 处硬依赖） | 已完成。`standalone_odometry/` **目录保留**（拍板：作为测试工具单独推进） |
| **R2** | `run_slam_test_v2.py` 改指 `slam_runner` | `:54-58`；`--quick` 实测 50 帧 → TUM 29 位姿 |
| **R3** | 帧格式统一 `[8B BE ts][1B ver][proto]` | `backend/frame_format.py` 单一事实来源 |
| **R4** | EOF 语义 + 超时兜底 | `frame_format.py:41,63-65`；三个订阅端均以 `("__eof", b"", ts)` 分发 |
| **R7** | Service / RPC 12 method | `proto/slam_common/` + C++/Python 双侧 server/client + 跨语言 e2e |
| **R8** | 真 seek + step（三容器） | `source/base.py:96-110`；实测 seek 定位 0.011 s |
| **R9** | Linux 全量验证 | `RESULT: PASS / FINAL_EXIT=0` |
| **R10** | C++ 侧 rosbag2 `.db3` | `datatools_cpp/include/datatools_cpp/source/rosbag2_reader.hpp:65` |

### 4.1 两条**已知收缩**（不是缺陷，是边界，slam_common 侧已承接）

1. **macOS 无 RPC** —— `docs/R7_RPC_PLAN.md:4` 明确 ZMQ 版不实现，macOS 上 eCAL 被
   显式拒绝、service 不编译。slam_common 侧应对：macOS 走 WS 命令通道 + REST sidecar，
   macOS 构建显式 `--ecal=n`。
2. **R7 交付的是 SDK 不是服务** —— 12 个 handler 与 slam_common 内部实现的映射
   （= slam_common 的 T32）**尚未开始**，属 slam_common 批次 C2，不在本清单范围。

---

## 5. 执行顺序建议

```
① R5-ZMQ 补测试          ← 半天，纯增量，先把带 deadline 的那条风险降下来
   ↓
② R5-eCAL 实现 + 测试    ← 真正的空白/data_tools 侧最大的未知，建议优先于 ③
   ↓
③ R6.2 照基准重写并下沉  ← 有明确基准可对照，机械劳动，但没人做就是一直错的
   ↓
④ R11 --validate         ← 顺手，接入时能省掉大量排查时间
```

> **为什么 ② 排在 ③ 前面**：③ 影响的只是"非 Livox 数据集"，现有数据全部绕得开；
> ② 影响的将是 slam_common 批次 C3 的第一条真实链路，且 eCAL 到底能不能做到
> "阻塞而非丢帧"目前是**未知的**，未知要尽早戳破。

---

## 6. 附：双方接口契约 v0（改之前两边都要点头）

> 完整背景见 `slam_common/docs/DATATOOLS_REQUIREMENTS.md` §5；此处为快照，便于查阅。

| 项 | 约定 |
|---|---|
| proto 单一事实来源 | `data_tools/proto/ros2_std/`。slam_common 侧是**只读镜像** |
| 自定义消息 | `proto/slam_common/`，字段号用**顺序号**；ROS2 上游镜像的 hash 字段号一个都不许改 |
| 帧格式 | `[8B BE ts_ns][1B schema_ver][protobuf]` |
| 时间戳单位 / 来源 | 纳秒 uint64；**取 CDR 载荷内的传感器 stamp**，禁用 `publish_time` |
| topic 命名 | 沿用 ROS 风格（`/livox/lidar`、`/livox/imu`、`/scan`、`/odom`），不改 |
| EOF | topic `__eof` + 消费端超时兜底 |
| 逐点时刻 | 有 time field 就用；没有则按 `--time-mode` 外推并标明。**单位：秒** |
| NaN / inf | **原样保留，不做清洗** |
| 背压语义 | **阻塞发布端，不是丢弃** —— 丢 IMU 会让去畸变崩 |
| RPC 超时 | 异步 + 超时 + 失败也回包 |

> **2026-10-14 更新**：上表「帧格式」「EOF」两行已被**载荷级裸 proto** 取代 ——
> eCAL/ZMQ 线上无帧头（帧头仅 WS 保留），EOF 控制帧取消、流结束只靠消费端
> 空闲超时。现行事实来源：`slam_common/docs/PAYLOAD_LEVEL_WIRE_FORMAT.md`。
