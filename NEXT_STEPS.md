# 项目现状梳理与下一步任务

> 梳理日期: 2026-09-25
> 方法: 代码级核查 + 全量测试实测复跑（不引用文档结论）
> 配套: `PROJECT_SUMMARY.md`（交接文档）、`datatools/ARCHITECTURE.md`（架构文档）

---

## 0. 结论（先看这里）

**框架主体已经做完了，而且是扎实的。真正的缺口只剩一个。**

1. **~~`rosservice` 类服务 = 0 行实现~~** ✅ **2026-09-26 已落地（R7 三期收官）**：
   eCAL service 双侧 SDK + 12 服务契约 + 跨语言 e2e，见 §3.1。
2. **~~C++ 侧缺 rosbag2 (.db3) 数据源~~** ✅ **2026-09-26 已补齐（P1-1）**：
   `Ros2BagReader`（sqlite3 只读），见 §3.2。
3. 其余（SLAM 回环为 0、真实数据全链路 E2E）属于风险与质量问题，不是功能缺口。

---

## 1. 实测证据（2026-09-25 复跑，非引用文档）

| 侧 | 套件 | 结果 |
|---|---|---|
| Python | e2e / node / cross / ws | **4/4 PASS** |
| Python | converters / ros1_parser / source_ros1 / rosbag1 / rosbag2 | **5/5 PASS** |
| C++ | unit / proto / source / ws / ws_sub / ecal / xlang | **7/7 PASS**（2m37s） |

两侧合计 **16/16 全绿**，`PROJECT_SUMMARY.md` 0.2 节的结论成立。

> 注：上表为 2026-09-25 快照。R7 落地后（2026-09-26）C++ 侧增至 **9/9**
> （新增 service 套件），且 `xmake e2e` 全链路 9 套件实测全 PASS。

### 1.1 修正：不是"并发 flaky"，是两处真实缺陷（本轮已修）

首次批量跑 Python 套件时 `e2e` FAILED。当时我判为"并发干扰"，**这个判断是错的**。
深入复现后确认是两处独立缺陷，其中一处是**产品代码 bug**：

**缺陷 A —— `test_e2e.py` 的 ZMQ 慢加入等待写反了（测试缺陷）**

`test_e2e.py:304` 原本是 `time.sleep(0.1)`，且放在 `consumer_thread.start()`
**之前** —— 那时消费者根本没启动，纯属白等；消费者启动后一秒都不等就开始发布。

而 ZMQ PUB/SUB 是 at-most-once：PUB 在收到 SUB 的订阅消息之前**直接丢弃**消息。
发布一轮只要 ~10ms，握手没完成就全丢光。症状是 `Published 15 msgs` 但
`Validation` 报 `no message received`。

> 对照：`node` 场景等 1.0s、`cross` 场景等 1.5s，**只有 e2e 是 0.1s** 且位置还错。

**缺陷 B —— `WsSubBackend.subscribe()` 竞态，订阅永久丢失（产品 bug）**

`datatools/subscriber/ws_subscriber.py` 的 Foxglove 握手原本只有两条路径，且都可能失效：

1. 连接建立时发一次初始 subscribe（`:156`）—— 但那一刻 `_handles` 往往是空的
   （调用方"先 `start()` 再 `subscribe()`"是常见顺序），`_subscribe_payload()`
   直接返回 `None`（`:198`），一条都不发。
2. 收到 `advertise` 后补发（`:255`）—— 但**服务端若在客户端连上之前就已 advertise
   完毕**（单 channel 短生命周期场景很常见），客户端永远等不到 advertise，
   这条补救路径同样失效。

两条都断 → **订阅永久丢失**。服务端日志表现：有 `Connection opened`、**没有**
`Got message: subscribe`，客户端稳定收 0 帧。本机 3 轮复现 2 次。

**关键对照：C++ 侧本来就是对的。** `datatools_cpp/src/ws_subscriber.cpp:239`
对用户未订阅的 channel"只记下、不订阅"，并在用户调用 `subscribe()` 时**主动补订**
（`:361-362`）。Python 侧就是漏了这一步 —— 不是设计取舍，是漏实现。

**修复**：

| 文件 | 改动 |
|---|---|
| `datatools/tests/test_e2e.py` | 等待移到 `consumer_thread.start()` **之后**并延到 1.0s；发布改为"转换缓存 + 未收齐则重发（最多 3 轮）" |
| `datatools/subscriber/ws_subscriber.py` | 新增 `_resend_subscribe_async()`，`subscribe()` 里线程安全补发一次，与 C++ 行为对齐 |
| `tools/verify_linux.sh` | ① 阶段 1 前 `cd` 到项目根 ② `run_ctest.sh` 的退出码 77（SKIP）不再记成 FAIL ③ 检测 `/mnt/*` 9p 挂载并告警 |

**验证**：ws 套件连跑 **5 轮全过**（收帧 20/20、30/30 满额；失败时是 0/30）；
完整套件连跑 **3 轮 3/3 PASS**（修复前 3 轮挂 2 轮）。

> ⚠️ **这条直接决定 Linux 验证的成败**：修复前 `tools/verify_linux.sh` 在 Linux 上
> 大概率报假的 `python-suites FAIL`，把时序问题误判成移植问题。所以**必须先修、
> 再跑 Linux 验证**。

---

## 2. 能力矩阵（Python `datatools` vs C++ `datatools_cpp`）

| 能力 | Python | C++ | 证据 |
|---|---|---|---|
| MCAP 数据源 | ✅ | ✅ | `datatools/source/mcap_source.py` / `datatools_cpp/src/source/mcap_reader.cpp` |
| ROS1 bag 数据源 | ✅ | ✅ | `rosbag1_source.py` / `rosbag1_reader.cpp` |
| **rosbag2 .db3 数据源** | ✅ | ✅ | Python: `datatools/source/rosbag2_source.py`；C++: `src/source/rosbag2_reader.cpp`（2026-09-26 补齐） |
| CDR → proto 转换 | ✅ | ✅ | `transform/converters/`（6 个）/ `src/transform/convert.cpp` |
| ROS1 msg → proto 转换 | ✅ | ✅ | `transform/ros1_parser.py` / `src/transform/ros1_decode.cpp` |
| ZMQ 发布 / 订阅 | ✅ | ✅ | `backend/zmq_backend.py` / `message_publisher.cpp` + `message_consumer.cpp` |
| eCAL 发布 / 订阅 | ✅ | ✅ | `backend/ecal_backend.py` / `ecal_publisher.cpp` + `ecal_consumer.cpp` |
| WebSocket 发布 / 订阅 | ✅ | ✅ | `backend/ws_backend.py` / `ws_publisher.cpp` + `ws_subscriber.cpp` |
| ROS 风格 Node API | ✅ | — | `datatools/node.py:193`（rclpy 风格） |
| 回放控制（倍速/暂停/**真 seek**/**step**） | ✅ | — | `datatools/control/playback.py`；R8 已落地（见 §3.5a） |
| **Service / RPC** | ✅ | ✅ | R7 已落地：`datatools/service/slam_service_{client,server}.py` /
`datatools_cpp/src/service_{server,client}.cpp`，eCAL service 传输，见 §3.1 |

**已打通的关键链路**（2026-09-26 更新）：`run_slam_test_v2.py` 走
`datatools.source` + `datatools.transform` 读 MCAP → 抽取 slam_runner 离线目录 →
`slam_runner --data <dir>` → 校验 TUM（R2 口径 A，位姿数+初始化帧数=帧数）。
即 **SLAM 消费端已经在吃 datatools 的输出**，这条线是通的。
（原 WebSocket → standalone_odometry 链路随 R1 归档。）

---

## 3. 缺口清单（按严重度）

### 3.1 ~~【需求漏项】Service / RPC 层完全缺失~~ ✅ **2026-09-26 已落地（R7）**

- **交付**（三期，commits `0dc2f72`/`00f2a59`/`7eb7e6f`）：
  - 契约：`proto/slam_common/` 12 服务（GetPose/Relocalize/SetNavGoal/GetCostmap
    分片/SetParam/GetParam/SaveMap/Optimize/GetStatus 等），规划与排障手册
    `docs/R7_RPC_PLAN.md`；
  - Python：`datatools/service/slam_service_{client,server}.py`（client 内置暖机
    等待；server 测试桩可编程故障注入）；
  - C++：`SlamServiceServer`/`SlamServiceClient` + mock provider 与 selfcheck
    两个 example；
  - e2e：`datatools_cpp/tests/service_e2e.py` 双场景跨语言对拍（A：C++ server ↔
    Python client；B：Python 桩 ↔ C++ selfcheck 24 断言），`run_tests.py` 新增
    `service` 套件进矩阵与 `xmake e2e`，Windows + WSL 双平台 PASS。
- **两条关键红线**（同进程单测测不出，跨进程才暴露）：`CServiceClient` 必须在
  `eCAL::Initialize` 之后构造；eCAL 6.1 client 注册暖机 ~1-2s（双平台一致）。
  完整排障（netstat 法 + 已排除假因）见 `docs/R7_RPC_PLAN.md` §8。
- **剩余**（属 slam_common 侧，非本项目）：slam_runner 接线 `SlamServiceServer`
  + 12 handler 映射（接口都在 `ILocalizer`/`INavigationManager` 上，纯适配代码；
  data_tools 侧 SDK/example/契约文档已交付）。传输选型注：走 eCAL 原生 service
  而非 NEXT_STEPS 早前建议的 ZMQ REQ/REP——slam_runner 侧已是 eCAL 环境，
  原生 service 免自建超时/序列化层，且双平台验证零额外依赖。

### 3.2 ~~【能力不对称】C++ 侧缺 rosbag2 (.db3)~~ ✅ **2026-09-26 已补齐**

- **交付**：`datatools_cpp/include/datatools_cpp/source/rosbag2_reader.hpp` +
  `src/source/rosbag2_reader.cpp`（`Ros2BagReader`，sqlite3 只读，与 Python 端
  `rosbag2_source.py` 同构）。
- **兼容两种年代 schema**（有无 `messages.encoding` 列，`PRAGMA table_info` 探测）；
  encoding 优先级与 Python 端一致（列值 > serialization_format > "cdr"）。
- **测试**：`test_source.cpp` 内置合成 db3 双 schema 用例（13 项：discover/时间序/
  过滤/坏容器错误路径）+ 真实数据（RESPLE HelmDyn01，49248 条，与 Python 侧逐
  topic 计数对拍一致）；`run_tests.py` source 套件加 `db3` 用例（数据集存在时校验，
  `DATATOOLS_DB3_DIR` 可显式指定）。双平台 PASS（Windows xrepo sqlite3 预编译 /
  WSL 系统 libsqlite3-dev）。
- **选型注**：Linux 走系统 sqlite3（`system = is_plat("linux")`），与 protobuf 3.12.4
  同理避开 xrepo 源码编译的 abseil 链。

### 3.3 ~~【最大风险敞口】Linux 从未验证~~ ✅ **2026-09-26 已消除**

- WSL 黑名单已解除，`tools/verify_linux.sh --skip-odometry` **首次全绿**
  （Python 11 套件 + datatools_cpp build/8 套件 + tf2_zmq，RESULT: PASS）。
- 根因方案（缺陷 A）：Linux 弃用 xrepo protobuf-cpp 22+（abseil 静态库循环依赖），
  改用**系统 protobuf 3.12.4**（与 eCAL deb 同源）；`--ecal=y` 走 eCAL 6.1.1 deb。
  缺陷 B（tf2_zmq GCC 两阶段查找）已修。详见 PROJECT_SUMMARY.md §0.3。

### 3.4 【质量问题】SLAM 侧

- `quality_report.md`（09-21 跑）：3931 位姿、394.80 m、配准率均值 0.799，
  但 **回环边数 = 0**、`standalone_odometry` 无自动化测试。
- 回环为 0 有两种可能：394 m 的 L 形路径本就没有回环（正常），或回环检测有 bug。
  **先确认需求，再决定是否投入** —— 不要先动代码。

### 3.5 ~~【协议不一致】ZMQ 帧格式与 eCAL/WS 不统一~~ ✅ **2026-09-26 已统一（R3）**

- 三后端统一为 `[8B BE ts][1B schema_ver][proto]`（ZMQ 由 `[1B schema][proto]` 升级，
  破坏性变更在消费端未写时落地 = 零存量成本），单一事实来源 `backend/frame_format.py`。
- 连带补齐：EOF 控制帧（R4）、`--max-inflight` 背压（R5，阻塞而非丢弃）。
- C++ ↔ Python 跨语言套件在新格式下 8/8 PASS（Win/Linux 双平台）。

### 3.5a ~~【软 seek】回放无随机访问~~ ✅ **2026-09-26 已落地（R8）**

- **MCAP**：seek 改走 mcap 库 `iter_messages(start_time=...)` 的 summary 二分定位
  （手工按 `chunk_start_offset` 算记录边界不可行——该字段在部分写入器上指向
  ChunkIndex 记录，实测踩坑）。1GB 数据集定位 300s 处 **13ms、首条误差 1ms**。
- **rosbag2 .db3**：SQL `WHERE timestamp >= ?`（原有）。
- **ROS1 bag**：CHUNK_INFO 补齐 start/end_time 解析建 chunk 时间索引，bisect 定位；
  未分块 bag 退化为线性（正确性不变）。
- **接线**：`Context.run()` 对 `--start` 前置 seek_to；`seek()`/`request_seek()`
  统一真 seek 并返回是否支持；`step(n)` 单步（暂停中逐条放行）。
- 测试：`test_rosbag1_source` seek 套件 + `tools/_r8_verify.py`，Python 全量 rc=0。

---

## 4. 下一步任务建议

### P0 — 必须做

**P0-1　~~设计并实现 Service / RPC 层~~** ✅ **2026-09-26 已完成（R7，见 §3.1）**

落地形态与早前建议不同：单后端（eCAL）而非三后端分期——pub/sub 三后端里只有
eCAL 是 slam_runner 部署环境的原生件，service 需求（导航查位姿/下指令/调参）
全部发生在 SLAM 侧，WS/Foxglove 可视化侧无 service call 诉求；契约/排障文档
`docs/R7_RPC_PLAN.md`，e2e 进矩阵。proto 约定与超时语义两条前置已按原建议落实
（顺序字段号 + 全部调用强制有限超时 + 失败也回包）。

**P0-2　~~解除 `wsl.exe` 程序黑名单，跑一次 Linux 全量验证~~** ✅ **2026-09-26 已完成**

- 黑名单已解除；`verify_linux.sh --skip-odometry` 全绿，C++ 侧 Linux 验证补齐。
- 遗留：standalone_odometry 阶段未跑（`--skip-odometry`，该目录按 R1 拍板待删）。

### P1 — 应该做

**P1-1　~~C++ 侧补 rosbag2 (.db3) 数据源~~** ✅ **2026-09-26 已完成（见 §3.2）**

- `Ros2BagReader`（sqlite3 只读）双平台 PASS；source 套件已加 db3 用例
  （内置合成双 schema + 真实 RESPLE 数据对拍）。

**P1-2　~~确认真实数据 E2E（全链路）~~** ✅ **2026-09-26 已完成**

- 链路已打通并脚本化：**真实 `RESPLE HelmDyn01.db3` → `datatools serve --backend ws`
  → C++ `datatools_ws_consumer_example` 消费 + proto 字段值校验**。
- 交付：`tools/verify_real_e2e.sh`（参数化 dataset/port/topics/max_msgs，默认 HelmDyn01），
  WSL 实测 `received=1381 malformed=0 VALIDATE ok=1381 fail=0 topics_validated=2/2`，
  `/livox/imu` 与 `/livox/lidar` 两个 topic 全覆盖。
- `--validate` 已落地（`ws_consumer_example.cpp` 第 6 个参数）：真解析 proto 校验字段，
  IMU 校 `header.stamp` 非零 + 加速度/角速度有限 + `|acc|` 落在 0.5~100；
  PointCloud2 校 `width/height/point_step` 非零 + 含 x/y/z 字段 + `data` 长度足够。
- **踩坑（脚本已规避）**：serve 发完即退出，必须**先启动消费端**再启动 serve，
  否则消费端连上时服务器已关（首次跑即因此 FAIL）。
- 说明：WSL 内未装 `foxglove_websocket`，后端回落 `raw`，故消费端用 `protocol=raw`。

### P2 — 可选

- ~~**P2-1　ZMQ 帧格式统一**（加 8B 时间戳前缀）~~ ✅ **2026-09-26 已做**（R3，
  见 §3.5；消费端未写时落地，零存量成本）
- **P2-2　SLAM 回环**：先确认 394 m 场景是否需要回环，**确认前不要动代码**。
- ~~**P2-3　修 e2e 并发 flaky**~~ ✅ **本轮已修**（实为两处真实缺陷，含 1 个产品 bug，见 §1.1）
- **P2-4　`standalone_odometry` 自动化测试**：依赖重（PCL/Ceres/TBB）+ 需要数据集，
  投入产出比目前偏低，排在最后。

### 不建议现在做

- Prometheus 指标、Docker 化（`ARCHITECTURE.md` P1-7/P1-8）：
  服务还没定型，现在做监控是把临时接口固化。
- Python CDR 解析层性能优化（P1-5）：当前 ~1500 msg/s，对 10Hz LiDAR + 100Hz IMU
  **够用**。没有实测瓶颈前不优化。

---

## 5. 一句话优先级

> **~~Flaky 已修~~ → ~~Linux 验证（2026-09-26 全绿，风险敞口已消）~~ →
> ~~帧格式/EOF/背压/真 seek（2026-09-26 随 R1-R6/R8 落地）~~ →
> ~~Service/RPC（2026-09-26 R7 三期落地，唯一剩余需求缺口已消）~~ →
> 补 C++ 的 db3（2026-09-26 已补齐，当前仅剩）与真实数据全链路 E2E（最后一个缺口）。**

---

## 附：本次核查的原始命令

```bash
# Python 侧 9 套件
C:/Python314/python.exe datatools/tests/test_e2e.py {e2e,node,cross,ws}
C:/Python314/python.exe datatools/tests/test_{converters,ros1_parser,source_ros1,rosbag1_source,rosbag2_source}.py

# C++ 侧 7 套件（约 2.5 分钟）
cd datatools_cpp && C:/Python314/python.exe tests/run_tests.py
```

> ⚠️ 两侧测试**不要并行跑**（见 §1.1），否则 `e2e` 会假失败。
