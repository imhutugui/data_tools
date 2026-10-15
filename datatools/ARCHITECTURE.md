# datatools — 跨平台数据桥接框架
## 架构设计与交接文档

> **版本**: v1.16  
> **v1.16 变更**: 📦 **ROS1 bag (rosbag v2.0) 容器原生支持**：新增纯标准库数据源 `source/rosbag1_source.py`（`Ros1BagSource`）——按 record 流解析 `#ROSBAG V2.0` 容器（`BAG_HEADER`/`CONNECTION`/`CHUNK`(none|bz2|lz4)/`CHUNK_INFO`/`MSG_DATA`/`INDEX_DATA`），两遍扫描：`open()` 只读 record 头（不解压）收集连接与分块位置、由 `CHUNK_INFO` 的 `(conn_id, count)` 对得出每 topic 消息数；`iter_messages()` 按文件顺序流式解压分块并 yield。**关键格式细节**：① 时间字段（`time`/`start_time`/`end_time`）不是 uint64 纳秒，而是 **uint32 secs + uint32 nsecs**（已与 rosbags 读写实现对齐校验）；② `CHUNK_INFO.count` 是“连接数”，其 data 为 `count` 组 `(conn_id u32, msg_count u32)` 对。`RosbagSource` 改为按文件头分派（`#ROSBAG V2.0` → Ros1BagSource，`\x89MCAP0` → McapSource，SQLite → 未支持）；产出 `message_encoding="ros1"` + 内嵌 `schema_definition`，下游专用转换器与通用解析器**零改动**即可消费。实测 `231224-B3.bag`（1.45GB，82557 条）与同数据 mcap **逐字节一致**（条数/定义/原始字节/时间戳/转换后 proto/每帧点数/时间跳度），并完成端到端 SLAM 回放（300 帧→300 位姿，轨迹 21.16m vs mcap 21.15m）；新增 `tests/test_rosbag1_source.py`（合成 bag：chunk none/bz2、未分块、过滤、通用解析、转换器、CLI）入 CTest  
> **日期**: 2026-09-19  
> **范围**: 项目架构设计、模块说明、线上协议、测试验证、后续开发建议  
> **读者**: 新接手开发者、SLAM/导航算法工程师、运维部署人员  
> **v1.15 变更**: 🧩 **通用 ROS1 消息解析器**：新增 `transform/ros1_parser.py` —— 直接以 MCAP 中 `ros1msg` 定义文本（主消息 + `====`/`MSG:` 拼接的依赖定义）驱动，按 ROS1 序列化规则（小端、紧凑无对齐、`string`=u32长+字节、变长数组带 u32 计数、嵌套内联、`time`=secs+nsecs）把**任意** ROS1 消息反序列化为嵌套 dict，无需逐类型手写。API：`Ros1Schema(definition, root_type).deserialize(data)` / `deserialize_ros1(...)`。定义文本现随 `TopicInfo`/`RawMessage`（新增 `schema_definition`，由 McapSource 填充）；新增 CLI：`datatools list <file> --definitions`、`datatools topic <file> <topic>`（定义预览）与 `datatools decode <file> [--topic T] [--count N] [--skip K] [--json] [--full]`（通用消费入口：ROS1 走通用解析器打印解码样例，其他编码退回标准转换器 + proto 文本，长数组默认截断预览）。新增 `tests/test_ros1_parser.py` + `tests/test_source_ros1.py`（合成全特性覆盖 + 真实 mcap schema 集成 + CLI 预览校验，均入 CTest）
> **v1.14 变更**: 🌐 **容器编码感知 + ROS1 (ros1msg) 支持**：① `RawMessage` 新增 `message_encoding`（McapSource 从 `channel.message_encoding` 填充），`ConverterRegistry` → `TopicConverter.convert(..., message_encoding)` 透传；② `LivoxCustomMsgConverter` 新增 ROS1 紧凑分支（无 4B 封装头、无对齐、Header 含 `seq`，每点 19B）、`cdr_parser.parse_ros1_imu`、`ImuConverter` 按编码分派——此前所有解析均硬编码 ROS2 CDR，遇 ROS1 bag 会静默产出乱码；③ 修复 `pointcloud2.py`/`livox_custommsg.py` 的 `PointField` 重复加载（包路径 import 生成第二个类，`fields.extend` 报 `same class`），改从 `PointCloud2` 描述符取具体类；④ 实测 `231224-B3.mcap`（1.1GB，ROS1，CustomMsg+Imu）解析正确并端到端回放至 SLAM（300 帧→300 位姿）
> **v1.13 变更**: ① ♻️ **清理完成**：向后兼容垫片与 `attic/` 归档目录已删除（确认无外部引用；旧版运行器/debug 脚本已移除，历史版本见交付包 v2026-07）② 🔧 **工具硬编码路径修复**：`tools/validate_conversion.py` 与 `tools/test_conversion.py` 去掉写死的 macOS 路径，改 argparse（必填 `--mcap`/`--pcd-dir`）；`visualize_pcd.py` 改参数化并自动取最新 PCD 目录，遇 binary/binary_compressed 格式给出明确报错 ③ ✅ **Python 测试接入 CTest**：新增 `datatools/tests/run_ctest.sh`（缺 Python 依赖退出 77 → Skipped；websockets 缺失时自动剔除 ws 套件），CTest 名 `datatools_py`，一条 `ctest` 命令跑全部 8 个测试  
> **v1.12 变更**: ♻️ **测试文件整合（减少文件数量，覆盖能力不变）**：① C++ `test_json_lite.cpp` + `test_proto_schema.cpp` → **`test_unit.cpp`**（子命令 json/schema，CTest 名 `json_lite`/`proto_schema` 保留）② 根目录 4 个正式 Python 测试 → **`datatools/tests/test_e2e.py` 子命令分发**（e2e/node/cross/ws）③ 旧版 SLAM 运行器 ×3 + 一次性 debug ×5 移出根目录；`test_conversion.py`/`validate_conversion.py`（实为工具）移到 `tools/` ④ 合并时修复 `test_e2e.py` 三处失效断言：废弃 `LidarImuData_pb2` 假断言改真校验、mcap 1.4 需显式 `writer.start()`、合成 CDR 改用 `CdrWriter` 保证对齐 + data 数组长度前缀  
> **v1.11 变更**: 📌 **时间戳语义约定成文（§4.4）+ 流式回放模式（§4.5）+ 真实数据端到端验证**：① `header.stamp` 必须取 CDR 载荷内的**传感器时间戳**，禁止用 MCAP `publish_time` 填充（LiDAR/IMU 上报延迟差 ~120ms，静止回放无异常、运动后 deskew 时序失配 → IESKF 匹配崩塌 → 轨迹发散，实测"200s 走 124km"）；两个转换器已修复 ② `run_slam_test_v2.py` 改为**流式转换**（边读边转边发，内存有界，避免 2003 帧 PointCloud2 全量入队 ~1.6GB OOM）③ `standalone_odometry` WS 客户端新增 **server_closed 语义**：流结束（服务端干净关闭）= 排空队列 → flush 轨迹落盘 → 退出；异常断开才重连，且重连计数成功后归零 ④ 用 ZF0701.mcap 全量验证里程计：2003/2003 位姿、110s、匹配率均值 0.73、轨迹物理合理  
> **v1.10 变更**: ✅ **跨语言互验（C++ ↔ Python）全部实机通过**：新增 `datatools_cpp/tests/test_xlang_interop.sh`（已入 CTest `xlang_interop`）覆盖六个场景 —— C++ `WsPublisher`(raw/foxglove) ↔ Python、Python `WsBackend`(raw) → C++ `WsSubscriber`、C++ eCAL ↔ Python `EcalSubBackend`/`EcalBackend` ↔ C++ eCAL，每场景 100/100 且真解码校验（场景 3 用 advertise 内嵌 FDS 经 `DescriptorPool` 构建消息类）。**发现并修复两个真 bug**：① Python `WsBackend` 把 `{"op":"binary"}` JSON 头以二进制帧发出，Python `WsSubBackend` 把它当数据帧（自家 pub↔sub 不自洽），C++/Python 订阅端两侧都已兼容 ② pip ecal5 (≥5.12) 的 API 在 `ecal.core.core` 子模块且回调为三参，`EcalBackend`/`EcalSubBackend` 加了新旧 API 兼容层  
> **v1.9 变更**: ① ✅ **`WsPublisher` 客户端监控指标**：`stats()`（服务器级 accepted/closed/drops_total/最慢客户端）+ `client_stats()`（每连接远端地址/已发帧字节/**丢帧数**/队列水位/是否订阅）；新增 `examples/flood_example.cpp` 灌帧工具实测丢帧路径（30 000 帧 → 慢客户端 maxq=4096、dropped=25872）② ✅ **CTest 一键测试集成**：`DATATOOLS_CPP_ENABLE_TESTS`（默认 ON）注册全部测试 → `ctest --test-dir build --output-on-failure`；缺依赖自动 Skipped（退出码 77）；脚本用独立构建目录、RUN_SERIAL 防端口冲突，支持 `-L ws/ecal` 标签过滤  
> **v1.8 变更**: ① ✅ **C++ `WsPublisher` advertise 内嵌真实 schema**：新增 `proto_schema.hpp`，用 protobuf 反射生成 `schemaName`（消息 full name）+ **base64 `FileDescriptorSet`**（含递归依赖、拓扑序），`advertise_proto<T>()` 自动填入 → **Foxglove Studio 连上即可直接解码 protobuf**；新增 `tests/test_proto_schema.cpp`，并在 `test_ws_roundtrip.sh` 增加场景用 Python protobuf 独立解码 advertise 里的 FDS ② ✅ **`WsSubscriber` 新增 `wss://`（TLS）与断线自动重连**：OpenSSL 可选启用（找不到则降级 ws://）、`WsTlsOptions` / `WsReconnectOptions`（指数退避）、重连后自动重新 subscribe；`test_ws_subscriber.sh` 新增自签名 wss 与两种重连场景  
> **v1.7 变更**: ✅ **C++ 端补齐 WebSocket 订阅端**：新增 `WsSubscriber`（Boost.Beast 客户端，对齐 Python `WsSubBackend`），支持**标准 Foxglove v1**、**Python WsBackend/WsSubBackend raw**、**1B msg_type 前缀流**（`ws_raw_prefix=True`）三种协议，支持按 topic 订阅过滤与 `is_healthy()`；实现分层为 `ws_subscriber_protocol`（解码/编码，无 Asio）+ `ws_subscriber_session`（连接）+ `ws_subscriber.cpp`（订阅端状态）；新增示例 `ws_consumer_example.cpp` 与测试 `tests/test_ws_subscriber.{cpp,sh}`（含内嵌 1B 前缀流服务端）；至此 **C++ 端 ZMQ/eCAL/WS 三后端的发布与订阅均与 Python 端对齐**  
> **v1.6 变更**: ♻️ **重构（线上行为不变）**：将 686 行的 `datatools_cpp/src/ws_publisher.cpp` 拆为三层 —— `ws_protocol.{hpp,cpp}`（协议编解码，无 Asio 依赖）、`ws_session.{hpp,cpp}`（单连接：握手/读循环/订阅过滤/发送队列）、`ws_publisher.cpp`（服务器 accept + channel 表 + 分发 + 公开 API）；连接层改经由 `WsSessionHost` 接口访问服务器，移除 `friend class WsSession`；eCAL / WS / proto autogen 测试全部回归通过  
> **v1.5 变更**: ① **C++ 端补齐 WebSocket (Foxglove v1) 发布端**：新增 `WsPublisher`（Boost.Beast 服务器 + 手写 `json_lite` JSON，无第三方 JSON 依赖），支持标准 Foxglove v1 与 Python `WsBackend` raw 兼容两种帧格式；② CMake 新增 `DATATOOLS_CPP_ENABLE_WS`（Boost config 模式，兼容 CMake 4.x）；③ 新增 `tests/test_ws_roundtrip.sh`（foxglove/raw × 单/多 topic × 多客户端 + 子协议协商）与 `tests/test_json_lite.cpp`；至此 **C++ 端 ZMQ/eCAL/WS 三后端与 Python 端对齐**  
> **v1.4 变更**: ① **C++ 端补齐 eCAL 后端**：新增 `EcalPublisher` + `EcalConsumer` + `ecal_runtime`（进程级引用计数生命周期），与 Python `EcalBackend`/`EcalSubBackend` 线上格式逐字节对齐；② CMake 新增 `DATATOOLS_CPP_ENABLE_ECAL`，并支持无 `ZMQConfig.cmake` 的发行版（Ubuntu 20.04）；③ 修复 C++ ZMQ 端在 Linux 上的编译错误（`zmq_subscribe` / `socket_options`）；④ 新增 `tests/test_ecal_roundtrip.sh`（跨进程小/大载荷 + 多 topic 同时收发 + 订阅端中途离线/被 kill）；⑤ CMake 自动探测预生成 proto 兼容性，不兼容时用本机 `protoc` 自动生成（新增 `tests/test_proto_autogen.sh`）  
> **v1.3 变更**: ① 新增 Python eCAL/WS 订阅端（`EcalSubBackend` + `WsSubBackend`），修复 websockets v17 兼容性问题；② C++ 端完成 `proto_utils.hpp`（解析工具）+ `MessagePublisher`（ZMQ 发布端）+ `CPP_DESIGN.md`（设计文档）；③ `Node.create_subscription` 现支持 ZMQ + eCAL + WS 三后端

---

## 目录

1. [项目背景与目标](#1-项目背景与目标)
2. [整体架构](#2-整体架构)
3. [模块说明](#3-模块说明)
4. [数据流与线上协议](#4-数据流与线上协议)
5. [跨平台中间件策略](#5-跨平台中间件策略)
6. [Python 包 API 参考](#6-python-包-api-参考)
7. [ROS 风格 Node API](#7-ros-风格-node-api)
8. [C++ 消费端库](#8-c-消费端库)
9. [CLI 使用指南](#9-cli-使用指南)
10. [测试数据与已知限制](#10-测试数据与已知限制)
11. [文件清单](#11-文件清单)
12. [后续开发建议](#12-后续开发建议)
13. [环境搭建](#13-环境搭建)

---

## 1. 项目背景与目标

### 1.1 背景

自动驾驶 / 机器人项目中，传感器数据（LiDAR、IMU、GPS/里程计）通常以 rosbag2 或 MCAP 文件形式记录。下游 SLAM / 导航算法需要以**低延迟、跨平台**的方式实时消费这些数据，用于：

- 仿真回放（离线验证算法）
- 实时数据接入（将传感器数据从数据桥发布到 SLAM 节点）

**痛点**：
- rosbag2 依赖 ROS2 环境，不适合裸机 / 跨平台部署
- 各团队消费端语言不同（C++ SLAM / Python 导航），需要统一二进制格式
- 不同运行平台（Linux 桌面 / Jetson / macOS 开发机）需要不同的中间件

### 1.2 目标

设计并实现一个**纯 Python 核心 + C++ 可选消费端**的数据桥接框架 `datatools`，做到：

| 目标 | 实现方式 |
|---|---|
| 无 ROS 依赖读取 | `mcap` + `mcap_ros2._cdr.CdrReader` 纯 Python CDR 解析 |
| 统一二进制格式 | Protobuf（Python / C++ / Rust 全语言支持） |
| 跨平台发布 | ZMQ（全平台）+ eCAL（Linux/Windows 共享内存）+ WebSocket（远程） |
| 可回放控制 | 倍速（0.1x~100x）、暂停/恢复、seek |
| 多后端同时发布 | `zmq,ws` 等组合，一条消息推送到多个中间件 |

---

## 2. 整体架构

### 2.1 分层设计

```
┌─────────────────────────────────────────────────────────────┐
│                  用户层（CLI / 库 API）                       │
│  python -m datatools list data.mcap                         │
│  python -m datatools serve data.mcap --backend zmq,ws       │
│  datatools::MessageConsumer  (C++ 消费端)                   │
└──────────────────────────────┬──────────────────────────────┘
                               │
┌──────────────────────────────▼──────────────────────────────┐
│              Context 控制器（生命周期管理）                    │
│  start() → 打开数据源 + 启动后端 + advertise topics          │
│  run()   → 主循环：读取 → 转换 → 发布 + 回放时间控制          │
│  stop()  → 停止后端 + 关闭数据源                            │
│  pause()/resume()/set_speed()/seek() → 回放控制              │
└──────────────────────────────┬──────────────────────────────┘
                               │
┌──────────────────────────────▼──────────────────────────────┐
│  DataSource → ConverterRegistry → Backend                   │
│                                                                     │
│  ┌──────────────┐   ┌──────────────────┐   ┌──────────────┐ │
│  │ McapSource   │──▶│  CDR 解析器       │──▶│ ZmqBackend   │ │
│  │ RosbagSource │   │  5 个 Converter  │   │ EcalBackend  │ │
│  │ (预留:LiveSrc)│   │  ConverterRegistry│   │ WsBackend   │ │
│  └──────────────┘   └──────────────────┘   └──────────────┘ │
└───────────────────────────────────────────────────────────────┘
                               │
            ┌──────────────────┼──────────────────┐
            ▼                  ▼                  ▼
       ┌─────────┐      ┌──────────┐       ┌───────────┐
       │  ZMQ    │      │  eCAL   │       │ WebSocket  │
       │ PUB/SUB │      │  SHM    │       │ Foxglove   │
       └────┬────┘      └────┬────┘       └─────┬─────┘
            │                  │                  │
            ▼                  ▼                  ▼
       C++ SLAM          C++ SLAM         Foxglove Studio
       Python 导航       Python 导航      浏览器可视化
```

### 2.2 数据流

```
MCAP 文件（CDR 序列化）
    │
    ▼
McapSource.iter_messages()
    │  yield RawMessage {topic, schema_name, timestamp_ns, data: bytes}
    ▼
ConverterRegistry.convert(raw)
    │  按 schema_name 路由到对应 Converter
    │  调用 CDR 解析函数 → 填充 Proto 对象 → SerializeToString()
    ▼
ConvertedMessage {topic, payload: bytes (protobuf), timestamp_ns}
    │
    ▼
Backend.publish(channel_id, payload, timestamp_ns)
    │
    ├── ZmqBackend:  send_multipart([topic.encode(), [0x01]+payload])
    ├── EcalBackend: pub.send([8B_timestamp]+payload)
    └── WsBackend:   binary frame = [8B_timestamp]+payload
```

**关键原则**：消息内 `timestamp_ns` 永远保留录制时的原始值，不随回放倍速变化。消费端 SLAM 算法依赖原始时间戳做传感器同步。

---

## 3. 模块说明

### 3.1 目录结构

```
datatools/
├── __init__.py
├── __main__.py          # CLI 入口: python -m datatools
├── cli.py               # 命令行解析 (argparse)
├── context.py           # Context 控制器 + Config + RunStats
├── example.yaml         # 示例 YAML 配置
├── pyproject.toml       # Python 打包配置
├── README.md
│
├── source/              # ── 数据源层 ──
│   ├── base.py          #   DataSource ABC, RawMessage, TopicInfo
│   ├── mcap_source.py   #   McapSource（MCAP 文件读取）
│   ├── rosbag1_source.py#   Ros1BagSource（ROS1 bag v2.0，纯标准库）
│   └── rosbag_source.py #   RosbagSource（按文件头分派 mcap / rosbag1）
│
├── transform/           # ── 转换层 ──
│   ├── base.py          #   TopicConverter ABC, ConvertedMessage
│   ├── cdr_parser.py    #   5 个 CDR 解析函数 + ROS1 Imu 解析
│   ├── ros1_parser.py   #   Ros1Schema（ros1msg 定义驱动的通用 ROS1 解析器）
│   ├── registry.py      #   ConverterRegistry（按 schema_name 路由）
│   └── converters/
│       ├── pointcloud2.py  # PointCloud2 → sensor_msgs.msg.pb.PointCloud2 (标准 proto)
│       ├── imu.py          # Imu → sensor_msgs.msg.pb.Imu (标准 proto)
│       ├── odometry.py     # Odometry → nav_msgs.msg.pb.Odometry (标准 proto)
│       ├── path.py         # Path → nav_msgs.msg.pb.Path (标准 proto)
│       └── laser_scan.py   # LaserScan → sensor_msgs.msg.pb.LaserScan (标准 proto)
│
├── backend/             # ── 发布层 ──
│   ├── base.py          #   Backend ABC, BackendConfig, ChannelId
│   ├── factory.py       #   BackendFactory（根据 name 创建实例）
│   ├── zmq_backend.py   #   ZmqBackend（PUB/SUB, TCP+IPC）
│   ├── ecal_backend.py  #   EcalBackend（eCAL 5 共享内存）
│   └── ws_backend.py    #   WsBackend（Foxglove WebSocket）
│
├── control/
│   └── playback.py      #   PlaybackControl（倍速/暂停/seek）
│
├── proto/
│   ├── __init__.py              # sys.path 注入（ros2_std + 根目录）
│   ├── ros2_std/                # ✅ 当前使用：标准 ROS2 proto
│   │   ├── __init__.py
│   │   ├── builtin_interfaces/  #   msg/Time_pb2, msg/Duration_pb2
│   │   ├── std_msgs/            #   msg/Float32_pb2, Float64_pb2, etc.
│   │   ├── geometry_msgs/       #   msg/Point_pb2, Vector3_pb2, Quaternion_pb2
│   │   ├── sensor_msgs/         #   msg/Imu_pb2, PointCloud2_pb2, LaserScan_pb2, ...
│   │   └── nav_msgs/           #   msg/Odometry_pb2, Path_pb2, ...
│   │       (各子包内含 16 个 .proto 源文件 + 16 个 _pb2.py 生成代码)
│   ├── standalone_odometry/     # ⚠️ 已废弃：项目自定义 LidarFrame/ImuData
│   │   └── msg/LidarImuData_pb2.py
│   └── datatools/msg/           # ⚠️ 已废弃：旧版自定义 NavMsgs.proto
│       └── NavMsgs.proto
│
└── tests/
    └── test_e2e.py      # E2E 测试（合成 + 真实 MCAP）
```

### 3.2 各模块职责

#### DataSource（`source/base.py`）

抽象基类，定义所有数据源必须实现的接口：

| 方法 | 说明 |
|---|---|
| `open()` | 打开文件，加载 MCAP 索引 |
| `discover()` | 返回所有 topic 及其 schema 信息（`List[TopicInfo]`） |
| `iter_messages(filter, start, end, max)` | 流式迭代，`yield RawMessage`，不全量读入内存 |
| `close()` | 释放文件句柄 |

`McapSource` 实现要点：
- 使用 `mcap.reader.make_reader()` 打开
- 每次 `open()` 前 `seek(0)`，解决 `InvalidMagic` 问题（mcap 库的已知 quirk）
- `channel.message_encoding`（不是 `channel.encoding`）
- `message.log_time` / `message.publish_time`（纳秒，无 `_ns` 后缀）

`RosbagSource` 实现要点：
- 按文件头分派：`#ROSBAG V2.0` → `Ros1BagSource`；`\x89MCAP0` → `McapSource`；SQLite → 未支持
- 对外暴露 `format` 属性（`"mcap"` / `"rosbag1"`），其余接口与 `DataSource` 一致

`Ros1BagSource` 实现要点（`source/rosbag1_source.py`，纯标准库）：
- **只读 header 不读 data**：`open()` 顺序扫一遍 record 头（跳过 data、不解压）即可列出 topic
  与消息数，对 GB 级文件也是秒级
- **时间字段**：`time` / `start_time` / `end_time` 为 **uint32 secs + uint32 nsecs**（不是
  uint64 纳秒）→ `_time_ns()`；而 `chunk_pos` / `index_pos` 才是真正的 uint64
- **CHUNK_INFO**：`count` 是连接**数量**，data 为 `count` 组 `(conn_id u32, msg_count u32)`，
  两者都要读，否则每 topic 计数会退化成 chunk 数
- **压缩**：`none`（直接读）/ `bz2`（stdlib）/ `lz4`（需 `lz4` 包，缺失时报清晰错误）
- **迭代顺序**：文件顺序（chunk 顺序 + 块内记录顺序），不做排序以保持流式与低内存
- **产出**：`message_encoding="ros1"` + `schema_definition` = 连接记录里的 `message_definition`
  文本 → 下游 `LivoxCustomMsgConverter` / `parse_ros1_imu` / `Ros1Schema` 无需任何改动

#### CDR 解析器（`transform/cdr_parser.py`）

纯 Python，依赖 `mcap_ros2._cdr.CdrReader`，**无需 ROS 环境**。

| 函数 | 输入 schema_name | 输出 dict 关键字段 |
|---|---|---|
| `parse_cdr_imu` | `sensor_msgs/msg/Imu` | `ax/az/az, wx/wy/wz, timestamp` |
| `parse_cdr_pointcloud2` | `sensor_msgs/msg/PointCloud2` | `x/y/z/intensity/time_offset[]` |
| `parse_cdr_odometry` | `nav_msgs/msg/Odometry` | `position[3], orientation[4], pose_covariance[9], linear_velocity[3], angular_velocity[3], twist_covariance[9]` |
| `parse_cdr_path` | `nav_msgs/msg/Path` | `poses[{position[3], orientation[4]}]` |
| `parse_cdr_laser_scan` | `sensor_msgs/msg/LaserScan` | `angle_min/max/increment, ranges[], intensities[]` |

**CDR 解析注意事项**（踩坑记录）：
- `CdrReader` 需要 4 字节 CDR header（`struct.pack("<4B", 0, 1, 0, 0)`），offset 从 4 开始
- `_align` 使用 `(offset - 4) % size` 做对齐
- 空字符串 CDR 编码为 `uint32(0)`（不是 `uint32(1)+'\0'`）
- PointCloud2 的 `data` 数组通过 `r.data[r.offset:r.offset+data_len]` 提取，再用 `r.seek(data_len)` 跳过

#### ConverterRegistry（`transform/registry.py`）

```python
registry = ConverterRegistry()
registry.register_standard_types()  # 注册 5 个内置 Converter
converted = registry.convert(raw)    # 路由 + 转换，失败返回 None
```

按 `raw.schema_name` 子串匹配路由到对应 Converter，**无匹配时 log warning 并返回 None**（该消息被丢弃）。

#### Backend ABC（`backend/base.py`）

```python
class Backend(ABC):
    start() / stop() / advertise() / publish() / is_healthy()
```

**各后端线上消息格式**（消费端需要对应解析）：

eCAL / ZMQ 走**载荷级裸 proto**（2026-10-14 起，取代原 R3 帧头；决策与代价见
`slam_common/docs/PAYLOAD_LEVEL_WIRE_FORMAT.md`）：

```
[protobuf payload]        ← 整段就是 proto 序列化字节，无帧头
```

| 后端 | 线上格式 | 时间戳位置 |
|---|---|---|
| **ZMQ** | 多帧：`[topic_utf8, 裸 proto]` | 消息自己的 `header.stamp`（`TopicMessage.timestamp_ns` 恒为 0） |
| **eCAL** | 单帧：裸 proto | 同上 |
| **WebSocket** | binary frame：仍带 R3 帧头 `[8B BE ts][1B ver][payload]`（raw 协议，仅此通道） | 帧头前 8 字节；Foxglove v1 协议走原生字段，时间戳由协议承载 |

> **设计说明**：R3 曾把时间戳统一写进 8B 前缀（消费端免反序列化），2026-10-14 改回
> 载荷级格式后 eCAL/ZMQ 一律取 `header.stamp`（数据时刻）—— 回放场景下帧头携带的
> 发布时刻与数据时刻无关，不能用来归并多传感器。EOF 控制帧（`schema_ver=0x00`）的
> 载体就是帧头，也随之取消：流结束由消费端空闲超时判定。

#### PlaybackControl（`control/playback.py`）

```python
pb = PlaybackControl(speed=1.0)
pb.tick(log_time_ns)   # 每条消息前调用，自动 sleep 对齐墙钟
pb.pause() / pb.resume()
pb.set_speed(2.0)
pb.request_seek(target_ns)
```

**tick() 算法**（时间戳对齐）：
1. 第一次 tick 时记录 `clock_t0 = wall_clock()`，`base_ns = log_time_ns`
2. 后续 tick：`target_wall = clock_t0 + (log_ns - base_ns)/1e9/speed - paused_ns/1e9`
3. `sleep(max(0, target_wall - now))`
4. 多 topic 时间戳乱序时（`log_ns < last_ns`）跳过 sleep，仅更新 last

高倍速跳过逻辑（在 `context.run()` 中）：`speed >= 2.0` 时，`idx % int(speed) != 0` 的消息直接跳过。

---

## 4. 数据流与线上协议

### 4.1 各后端线上格式详解

#### ZMQ（默认，跨平台）

```
PUB → SUB 多帧消息（载荷级裸 proto，2026-10-14 起）：

Frame 0: topic 名称 (UTF-8 bytes)
         例: b"/vanjee_lidar_imu_packets" —— 寻址，不是信封

Frame 1: 裸 protobuf payload（无任何前缀）
         = 任意 protobuf 消息的 SerializeToString() 结果
```

**Python 消费端**：
```python
import zmq
ctx = zmq.Context()
sub = ctx.socket(zmq.SUB)
sub.connect("tcp://localhost:5555")
sub.setsockopt_string(zmq.SUBSCRIBE, "vanjee")  # 前缀过滤
topic_b, payload = sub.recv_multipart()
topic = topic_b.decode()
proto_bytes = payload      # 整段就是 proto；时间戳在 header.stamp 里
```

#### eCAL（Linux/Windows 共享内存）

```
单帧消息（eCAL 内部传输，共享内存零拷贝）：

[8B big_endian_int64 timestamp_ns] + [protobuf payload]

topic 名称: "proto:{原始topic名去掉/前缀}"
  例: topic "/imu" → eCAL topic "proto:imu"
```

#### WebSocket（Foxglove 协议 v1）

```
连接后首先收到：
  文本帧: {"type":"serverInfo","name":"datatools",...}
  文本帧: {"op":"advertise","channel":{...}}（每个 topic 一条）

消息帧（binary）：
  [8B big_endian_int64 timestamp_ns] + [protobuf payload]
```

> **C++ 端**（v1.5）：`datatools::WsPublisher`（Boost.Beast）同时支持上述
> **raw 兼容格式**与**标准 Foxglove v1**（`{"op":"serverInfo"}`、
> `{"op":"advertise","channels":[...]}`、二进制帧 `[0x01][u32 LE channel][u64 LE ts][payload]`），
> 后者可被 Foxglove Studio 直接连接（需回选子协议 `foxglove.websocket.v1`）。

### 4.2 Protobuf 消息定义

**标准 ROS2 proto（当前使用，来自 `proto/interfaces/proto_from_ros2/`）**

| Proto 包 | 目录 | 包含消息 |
|---|---|---|
| `builtin_interfaces` | `ros2_std/builtin_interfaces/msg/` | `Time`, `Duration` |
| `std_msgs` | `ros2_std/std_msgs/msg/` | `Float32`, `Float64`, `String`, `Header`, ... |
| `geometry_msgs` | `ros2_std/geometry_msgs/msg/` | `Point`, `Vector3`, `Quaternion`, `Pose`, `PoseStamped`, `Twist`, ... |
| `sensor_msgs` | `ros2_std/sensor_msgs/msg/` | `Imu`, `PointCloud2`, `PointField`, `LaserScan`, `CameraInfo`, ... |
| `nav_msgs` | `ros2_std/nav_msgs/msg/` | `Odometry`, `Path`, `LaserScan`（实际用 sensor_msgs 版本）, `LaserScan2D` |

> ⚠️ **已废弃**（文件保留但不被任何 Converter 引用）：
> - `standalone_odometry/msg/LidarImuData_pb2.py` — 项目自定义 `ImuData`/`LidarFrame`
> - `datatools/msg/NavMsgs.proto` — 旧版自包含 `Odometry`/`Path`/`LaserScan` 定义

**sys.path 注入机制**

`datatools/proto/__init__.py` 在包导入时自动将 `datatools/proto/` 和 `datatools/proto/ros2_std/` 加入 `sys.path`，使 protoc 生成代码中的跨包 import（如 `from geometry_msgs.msg import Quaternion_pb2`）可以正常解析。消费端（Python）只需 `import datatools.proto` 或从任意 converter 模块 import 即可，无需手动配置路径。

### 4.3 时间戳一致性

```
录制时 (rosbag2):  消息 timestamp_ns = 原始传感器时间
        │
        ▼  (datatools 转换)
发布时:           payload.timestamp_ns = 原始值（不变）
                  线上附加 timestamp_ns = 原始值（eCAL/WS 前 8B）
        │
        ▼
消费端:           使用消息内时间戳做 IMU/LiDAR 同步
                  回放倍速只影响发送间隔，不影响消息内时间戳
```

#### ⭐ 转换层时间戳语义约定（v1.11，实测教训）

**Converter 填入 proto `header.stamp` 的必须是 CDR 载荷内的传感器时间戳，
禁止用 MCAP 容器的 `publish_time` 填充。**

| 时间源 | 含义 | 用途 |
|---|---|---|
| CDR `header.stamp`（sec+nanosec） | 传感器产生数据的时间（权威） | ✅ 填 `header.stamp`，多传感器同步唯一依据 |
| MCAP `publish_time` / `log_time` | 录制系统收到消息的时间（含上报/驱动延迟） | 仅作 CDR 解析失败时的回退 |

为什么严格（2026-09-19 ZF0701.mcap 实测）：LiDAR 与 IMU 的 publish 延迟不同
（LiDAR +134ms、IMU +13ms，系统性偏差 ~120ms）。用 `publish_time` 填
`header.stamp` 时**静止回放完全无异常**；传感器一旦运动，deskew 时序失配随速度
放大（14 m/s × 120ms ≈ 1.7m），IESKF 点面匹配率从 ~0.8 崩到 0，轨迹呈自由落体式
发散——首跑全量出现"200s 走 124km"。修复（优先传感器时间戳、publish_time 兜底）后
匹配率稳定 0.73±0.1。任何依赖 `header.stamp` 做融合的消费端都受此约束。

### 4.4 流式回放模式（RawPrefix 通道）

`run_slam_test_v2.py`（MCAP → `standalone_odometry` 回放驱动）不用本库三后端，
而走 **RawPrefix 通道**：`[1B msg_type][protobuf]`，无握手、无 advertise。
两个消费端约定同格式：C++ 库 `WsSubscriber`（`WsSubProtocol::RawPrefix` +
`set_type_mapping()`）与里程计内置的 `ws_interface.cc`。

**流式转换**（v1.11）：服务端不攒队列——2003 帧 PointCloud2 proto 全量入队约
1.6GB，必然 OOM（实测机器可用内存 4G）。改为生成器边读 MCAP、边 CDR 解码转换、
边发帧，全程只持有单条消息，内存有界。

**流结束语义（server_closed）**：数据发完 → 服务端正常关闭连接。这是**正常结束
信号**，不是连接故障：

```
服务端 close → 客户端置 server_closed_ → 停止重连 → 排空接收队列
  → （LiDAR 队列空 + 0.5s 宽限；尾部 IMU 无配对 LiDAR 属预期残留，不等待）
  → 停止 SLAM → flush 轨迹（TUM）+ 关键帧 PCD 落盘 → 进程退出
```

区分两种断开：**干净关闭**（WebSocket close 帧）= 数据流结束，走上面的完成路径；
**异常断开**（读错误/超时）= 故障，按 `max_retries` 指数退避重连，且重连成功后
计数归零（修复点：原实现从不重置，一次断线烧光全部重试预算）。

> 轨迹落盘时机：`traj_saver_` 全程只在内存缓冲，**结束时才 flush**——因此
> server_closed 语义修复前，进程被杀或无限重连都会丢失全部轨迹（0 poses）。

---

## 5. 跨平台中间件策略

### 5.1 平台矩阵

| 平台 | 推荐后端 | 备选 | 说明 |
|---|---|---|---|
| **Linux x86_64** | ZMQ (IPC 模式) | eCAL (SHM) | eCAL 共享内存性能最优；IPC ZMQ 其次 |
| **Linux ARM (Jetson)** | ZMQ (TCP) | eCAL | eCAL 支持 ARM64 |
| **macOS** | ZMQ (TCP) | WebSocket | eCAL macOS 支持有限，不推荐 |
| **Windows x86_64** | ZMQ (TCP+Named Pipe) | eCAL | 与 Linux 相同策略 |

### 5.2 性能参考（实测数据）

基于 `ZF0701.mcap`（969MB，40,064 IMU + 2,003 PCL）：

| 指标 | 数值 | 说明 |
|---|---|---|
| 总消息数 | 42,067 | IMU 40,064 + PCL 2,003 |
| Python 处理吞吐 | ~1,500 msg/s | CDR 解析 + proto 序列化 + ZMQ 发布 |
| 完整播放耗时 | ~28s | 全部消息一次读完发布 |
| 单条 IMU proto 大小 | 39B | 极小，网络开销可忽略 |
| 单条 PCL proto 大小 | ~384KB | 主要带宽消耗 |

---

## 6. Python 包 API 参考

### 6.1 快速开始（库 API）

```python
from datatools.context import Context, Config
from datatools.backend.base import BackendConfig

config = Config(
    source_path="/path/to/data.mcap",
    source_type="auto",              # auto / mcap / rosbag
    topic_filter={"/imu", "/lidar"}, # 可选
    start_time_ns=None,              # 可选时间窗口
    end_time_ns=None,
    max_frames=-1,                  # -1 = 全部
    backend="zmq",                  # "zmq" / "ecal" / "ws" / "zmq,ws"
    playback_speed=1.0,
)
config.backend_config = BackendConfig(
    name="zmq",
    zmq_bind_addr="tcp://*:5555",
)

ctx = Context.from_config(config)
ctx.start()
stats = ctx.run()          # 阻塞直到数据读完
print(stats.summary())     # "read=40064 converted=40064 published=40064 ..."
ctx.stop()
```

### 6.2 回放控制

```python
# 运行前设置倍速
ctx.set_speed(2.0)    # 2x 倍速

# 运行中（需在 run 之外调用，或通过 stop_event 机制）
ctx.pause()           # 暂停
ctx.resume()          # 恢复
ctx.seek(target_ns)   # seek 到指定时间戳
```

> C++ 端的等价播放器 `datatools_cpp_play`（命令行、默认实时回放、不支持运行期
> 暂停/seek）见 §6.5。

### 6.3 多后端同时发布

```python
config = Config(source_path="data.mcap", backend="zmq,ws")
# ZMQ 发布到 tcp://*:5555，同时 WS 发布到 ws://0.0.0.0:8765
# 每个后端独立维护自己的 channel_map
```

### 6.4 YAML 配置（推荐生产使用）

```yaml
# config.yaml
source:
  path: /path/to/data.mcap
  type: auto
  topic_filter:
    - /vanjee_lidar_imu_packets
  max_frames: -1

backend: zmq
# 或: backend: zmq,ws

backend_config:
  zmq_bind_addr: "tcp://*:5555"
  ws_port: 8765

playback:
  speed: 2.0
```

```bash
python -m datatools serve --config config.yaml
```

### 6.5 C++ 播放器 `datatools_cpp_play`（实时回放）

C++ 端提供的独立二进制（源码 `datatools_cpp/examples/play.cpp`），等价于 Python
`serve` 的"读取 → 通用转换 → 发布"主循环，但**不依赖 Python、零手写类型代码**。
整条链路：`数据源 → RawMessage → ConverterRegistry::convert（fast path + 通用兜底）
→ 标准 ROS2 proto → MessagePublisher / EcalPublisher（发裸 proto 载荷，无帧头）`。

#### 命令行参数

```bash
datatools_cpp_play <file.mcap | file.db3> [options]
  --backend <b>      zmq / ecal / auto（默认 auto：构建期有 ZMQ 则优先 zmq）
  --endpoint <addr>  ZMQ PUB 绑定地址（默认 tcp://*:5556；仅 zmq 后端）
  --topic <name>    只回放指定 topic（可重复）
  --limit N          最多发布 N 条后退出（0 = 不限）
  --speed X          回放倍速：默认 1.0（按录制频率实时）；
                     0 = 全速不 sleep；>1 快进；<1 慢放
  --hwm N            ZMQ high-water mark（默认 10000）
```

#### 实时回放算法（speed=1.0 的语义）

所有 topic **共享同一条录制时间轴**：以首条消息的 `log_time` 为基准 `base`，
每条消息目标墙钟 `target = t0 + (log_time − base)/1e9/speed`，`sleep_until(target)`。
绝对时间对齐，**单条误差不累计**——录制时 5ms 一条的 IMU 回放就是 5ms 一条、
100ms 一帧的雷达就是 100ms 一帧，1 秒窗口内均匀铺满。

前提：消息流按 `log_time` 全局有序（MCAP 录制器写入即有序；rosbag2 `ORDER BY timestamp`）。
`log_time` 早于 `base` 的乱序脏数据会被**立即补发**并计数告警（这些条目不保证窗口内均匀）。

#### 平台细节

- **Windows 定时器精度**：默认 sleep 粒度 ~15.6ms 扛不住 200Hz（5ms 间隔），
  播放器动态加载 `winmm.dll` 调 `timeBeginPeriod(1)` 提到 ~1–2ms，进程退出前保持。
- **eCAL 后端**：本地发现走 UDP 多播且无确认，必须先 `advertise` 全部待发 topic 并
  轮询 `subscriber_count>0`（10s 超时）再发，否则注册前的帧静默丢失。

#### 实测验证（ZF0701_0.db3，ZMQ，15s 窗口）

| 模式 | IMU | 雷达 | 帧间隔 p50 |
|---|---|---|---|
| 默认 `speed=1.0` | **200.05 Hz**（录制 200.04） | **10.00 Hz**（录制 10.01） | 5.0ms / 100.0ms |
| `--speed 2.0` | 400.06 Hz | 20.00 Hz | 2.4ms / 49.9ms |
| `--speed 0` | ~3789 msg/s 全速 | — | 0.2ms |

验证脚本：`datatools/tests/verify_replay_rate.py`（可复跑，启动播放器 + ZMQ 订阅统计频率）。

---

## 7. ROS 风格 Node API

### 7.1 设计动机

Context 面向"回放 → 发布"流水线；当需要**像 ROS 节点一样实时发布/订阅/定时**时（例如对接 SLAM 节点做在线测试），用 `Node` 类：

```python
from datatools import Node
from datatools.proto.ros2_std.sensor_msgs.msg import Imu_pb2

node = Node(backend="zmq", bind_addr="tcp://*:5555", connect_addr="tcp://localhost:5555")
node.start()

# 发布：传 proto 对象，自动序列化 + 从 header.stamp 取时间戳
pub = node.create_publisher("/imu", Imu_pb2.Imu)
pub.publish(imu_msg)

# 订阅：回调直接拿解析后的 proto 对象（后台线程自动分发）
node.create_subscription("/imu", Imu_pb2.Imu, lambda msg: print(msg.header.stamp.sec))

# 定时器：10Hz
node.create_timer(0.1, tick)

node.spin()     # 可选，阻塞处理
node.destroy()
```

| ROS 概念 | datatools API | 说明 |
|---|---|---|
| `Node` + `init` | `Node(backend=...)` + `start()` | 选中间件 + 建 pub/sub/timer |
| `create_publisher` | `node.create_publisher(topic, msg_type)` | 返回 `Publisher`，`publish(proto_obj)` 自动序列化 |
| `create_subscription` | `node.create_subscription(topic, msg_type, cb)` | 后台线程收消息 + 反序列化，`cb(proto_obj)` |
| `create_timer` | `node.create_timer(period_s, cb)` | 周期回调 |
| `spin` | `node.spin(timeout=None)` | 订阅消息已由后台线程处理，spin 可选阻塞 |
| `shutdown` | `node.destroy()` | 停 timer + 订阅端 + 所有后端 |

### 7.2 文件位置

```
datatools/
├── node.py                          # Node / Publisher / Subscription / Timer
├── subscriber/
│   ├── base.py                      # SubBackend ABC + SubConfig
│   ├── zmq_subscriber.py            # ZmqSubBackend（ZMQ SUB 订阅端）
│   ├── ecal_subscriber.py           # EcalSubBackend（eCAL 订阅端，macOS 不可用时优雅降级）
│   └── ws_subscriber.py             # WsSubBackend（Foxglove WS 订阅端）
```

### 7.3 已知限制

- **订阅端支持 ZMQ + eCAL + WS 三后端**；eCAL 在 macOS 上未安装 eCAL C++ 库时 `start()` 抛 `RuntimeError`（优雅降级，不影响其他后端）
- ZMQ PUB/SUB 有**慢启动**特性：SUB 连接建立前的消息会丢，发布端需等订阅端就绪（测试脚本里 `time.sleep(1.0)`）
- WS 订阅端（`WsSubBackend`）两种模式：`ws_raw_prefix=True` 走 1B-type 前缀流（无握手），`ws_raw_prefix=False` 走标准 Foxglove v1（`serverInfo` + `advertise` 握手 + `[8B_ts + payload]` 帧）
- `Publisher.publish` 自动从 `header.stamp` 读时间戳；若 proto 无该字段则用当前墙钟
- 订阅回调在后台线程执行，注意共享数据的线程安全

### 7.4 测试脚本

| 脚本 | 验证内容 | 结果 |
|---|---|---|
| `datatools.tests.test_e2e node`（v1.12 合并，原 `test_node_api.py`） | 同进程 pub+sub+timer | ✅ 50/50 IMU，16 timer ticks |
| `datatools.tests.test_e2e cross`（原 `test_node_cross_process.py`） | 发布/订阅分离进程 | ✅ 30/30 IMU + 5/5 PCL |
| `datatools.tests.test_e2e ws`（原 `test_ws_subscriber.py`） | WS 订阅端双模式（raw 1B-prefix + 标准 Foxglove v1） | ✅ raw 20/20 + Foxglove 30/30 |

---

## 8. C++ 消费端 / 发布端库

### 8.1 文件位置

```
datatools_cpp/
├── CMakeLists.txt                      # DATATOOLS_CPP_ENABLE_ZMQ / _ECAL / _WS 开关
├── CPP_DESIGN.md                       # C++ 数据解析方案 + 发布/消费端设计文档
├── include/
│   ├── datatools_cpp.hpp              # 统一入口
│   └── datatools_cpp/
│       ├── message_types.hpp           # TopicMessage / MessageCallback（后端共享）
│       ├── message_consumer.hpp        # MessageConsumer 类（ZMQ SUB）
│       ├── message_publisher.hpp       # MessagePublisher 类（ZMQ PUB）
│       ├── proto_utils.hpp             # Proto 解析工具
│       ├── proto_schema.hpp            # proto → schemaName + base64 FileDescriptorSet（v1.8 新增）
│       ├── json_lite.hpp               # 极简 JSON 解析/序列化（v1.5 新增）
│       ├── ecal_runtime.hpp            # eCAL 进程级生命周期 + topic 映射（v1.4 新增）
│       ├── ecal_publisher.hpp          # EcalPublisher 类（eCAL PUB，v1.4 新增）
│       ├── ecal_consumer.hpp           # EcalConsumer 类（eCAL SUB，v1.4 新增）
│       ├── ws_publisher.hpp            # WsPublisher 类（WebSocket/Foxglove v1，v1.5 新增）
│       └── ws_subscriber.hpp           # WsSubscriber 类（WebSocket 订阅端，v1.7 新增）
├── src/
│   ├── message_consumer.cpp            # ZMQ SUB 实现
│   ├── message_publisher.cpp           # ZMQ PUB 实现
│   ├── ecal_runtime.cpp                # eCAL 引用计数生命周期（v1.4 新增）
│   ├── ecal_publisher.cpp              # eCAL PUB 实现（v1.4 新增）
│   ├── ecal_consumer.cpp               # eCAL SUB 实现（v1.4 新增）
│   ├── ws_protocol.hpp                 # [内部] WS 协议编解码声明（v1.6 拆出）
│   ├── ws_protocol.cpp                 # serverInfo / advertise / 消息帧 / subscribe 解析（v1.6 拆出）
│   ├── ws_session.hpp                  # [内部] WsSessionHost 接口 + WsSession 声明（v1.6 拆出）
│   ├── ws_session.cpp                  # 服务端单连接：握手 / 读循环 / 订阅过滤 / 发送队列（v1.6 拆出）
│   ├── ws_publisher.cpp                # 服务器：accept / channel 表 / 分发 + 公开 API（v1.6 拆分后）
│   ├── ws_subscriber_protocol.hpp/cpp  # [内部] 订阅端协议：advertise / 帧解码 + subscribe 编码（v1.7 新增）
│   ├── ws_subscriber_session.hpp/cpp   # [内部] 客户端连接：解析 / TCP / 握手 / 读循环 / 写队列（v1.7 新增）
│   └── ws_subscriber.cpp               # 订阅端：channel 表 / 订阅时机 / 回调分发 + 公开 API（v1.7 新增）
├── examples/
│   ├── consumer_example.cpp            # ZMQ 消费端示例
│   ├── producer_example.cpp            # ZMQ 发布端示例
│   ├── ecal_producer_example.cpp       # eCAL 发布端示例（多 topic，Imu/Odometry）
│   ├── ecal_consumer_example.cpp       # eCAL 消费端示例 / 自检（多 topic + --exit-after）
│   ├── ws_publisher_example.cpp        # WS 发布端示例（foxglove / raw，v1.5 新增）
│   ├── ws_subscriber_example.cpp       # WS 客户端 / 自检（v1.5 新增，独立实现线上格式）
│   └── ws_consumer_example.cpp         # WsSubscriber 公开 API 示例（v1.7 新增）
└── tests/
    ├── test_ecal_roundtrip.sh          # eCAL 跨进程往返测试（v1.4 新增）
    ├── test_ws_roundtrip.sh            # WS 跨进程往返测试（foxglove/raw/多客户端/子协议/schema FDS，v1.5 新增）
    ├── test_unit.cpp                   # 单元自检合集（v1.12 合并：子命令 json/schema）
    ├── test_ws_subscriber.cpp          # WsSubscriber 功能测试 + 内嵌 1B 前缀流服务端（v1.7 新增）
    └── test_ws_subscriber.sh           # WsSubscriber 跨进程测试（foxglove/过滤/raw/rawprefix/TLS/重连，v1.7 新增）
```

### 8.2 核心 API

```cpp
#include <datatools_cpp.hpp>

datatools::MessageConsumer consumer("tcp://localhost:5555", /*hwm=*/10000);
consumer.subscribe({"/imu", "/lidar"});

consumer.on_message([](const datatools::TopicMessage& msg) {
    // msg.topic      — topic 名称
    // msg.payload    — protobuf 二进制（整段即裸 proto，无前缀）
    // msg.timestamp_ns — 恒为 0；时间戳从 payload 内 proto 字段（header.stamp）读取
    auto imu = parse_imu(msg.payload);
});

consumer.start();   // 非阻塞，启动内部线程
// ... SLAM 主循环 ...
consumer.stop();    // 线程安全退出
```

### 8.3 编译方法

```bash
# 依赖: libzmq3-dev（ZMQ）、libprotobuf-dev + protobuf-compiler（proto）
# eCAL 后端额外需要 eCAL 5.x（Linux/Windows）
cd datatools_cpp

# ZMQ only
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)

# ZMQ + eCAL
cmake -B build -DCMAKE_BUILD_TYPE=Release -DDATATOOLS_CPP_ENABLE_ECAL=ON
cmake --build build -j$(nproc)

# 运行示例（ZMQ 需先启动 Python 端）
./build/daatools_consumer_example tcp://localhost:5555
```

> **proto 代码自动生成**（v1.4）：`DATATOOLS_CPP_PROTO_GEN_DIR` 默认指向
> `standalone_odometry/proto_gen/cpp/ros2_std/gen`。CMake 配置时会用一次 `try_compile`
> 探测该预生成代码能否被本机 protobuf 编译；若 gencode 版本与本机 runtime 不匹配
> （如报 `google/protobuf/runtime_version.h` 找不到）或目录缺失，则自动用本机 `protoc`
> 生成到 `build/proto_gen` 并改用该目录，**无需手工预处理**。
>
> - 开关：`DATATOOLS_CPP_PROTO_AUTOGEN`（默认 `ON`）、`DATATOOLS_CPP_PROTO_SRC_DIR`
> - 生成在 build-time 由 `add_custom_command` 完成，增量构建生效
> - 覆盖测试：`tests/test_proto_autogen.sh`（兼容 / 不兼容 / 缺失 / 关闭）

**已知限制**：
- C++ 端支持 ZMQ（公用消费/发布）+ **eCAL**（v1.4，消费 + 发布）+ **WS**（v1.5 发布端 / **v1.7 订阅端**，v1.8 补 schema 内嵌 + wss/自动重连）
- ZMQ 帧内无时间戳前缀，`MessageConsumer::timestamp_ns` 恒为 0，需从 `header.stamp` 读取；eCAL 帧有 8B 前缀，时间戳已自动还原
- ZMQ 消费端忙轮询间隔 1ms，高 HWM 场景建议改为 10ms 降低 CPU 占用
- eCAL 无连接语义，发布端需用 `EcalPublisher::subscriber_count()` 等订阅端就绪后再发（否则丢首批帧）
- 若需 ZMQ 也零解析获取时间戳，可升级帧格式为 `[8B_timestamp][1B_schema][payload]`（与 eCAL/WS 一致），Python 端 `ZmqBackend.publish` 需同步修改

### 8.4 C++ 发布端（MessagePublisher）v1.3 新增

```cpp
#include <datatools_cpp/message_publisher.hpp>
#include "sensor_msgs/msg/Imu.pb.h"

datatools::MessagePublisher pub("tcp://*:5555");

// 构造 Imu proto 消息
sensor_msgs::Imu imu;
imu.mutable_header()->set_frame_id("imu");
imu.mutable_header()->mutable_stamp()->set_sec(100);
imu.mutable_header()->mutable_stamp()->set_nanosec(0);
imu.mutable_angular_velocity()->set_z(0.003f);
imu.mutable_linear_acceleration()->set_z(9.81f);

// 发布（自动序列化 + ZMQ 多帧 [topic, 裸 payload]，无前缀）
pub.publish_proto("/sensor_msgs/Imu", imu);

// 或裸发布（已有 proto bytes）
auto bytes = imu.SerializeAsString();
pub.publish("/sensor_msgs/Imu",
            reinterpret_cast<const uint8_t*>(bytes.data()), bytes.size());

pub.stop();
```

**核心 API 速查**：

| API | 说明 |
|---|---|
| `MessagePublisher(endpoint, hwm)` | ZMQ PUB 绑定，默认 `tcp://*:5555`，HWM 10000 |
| `publish(topic, payload, size, schema_ver)` | 裸发布：`payload` 直接上线（`schema_version` 已不产生任何线上字节） |
| `publish_proto<T>(topic, msg)` | 便捷：`msg.SerializeAsString()` 后裸发布（勿先 `pack_proto` —— 它仍会加 9B 帧头） |
| `stop()` | 关闭 socket + context |

**Proto 解析工具**（`proto_utils.hpp`）：

| API | 说明 |
|---|---|
| `parse_proto<T>(data, size, out)` | 从 payload bytes 解析 proto |
| `parse_zmq_frames(frames, out)` | 从 ZMQ 多帧提取 topic + schema_ver + payload（帧头时代兼容；现役路径 frame[1] 即裸 proto，勿用它砍头） |
| `parse_packed_frame(data, size, out)` | 从 `[8B_ts + 1B_ver + payload]` 提取时间戳 + payload（**仅 WS raw**） |
| `pack_proto<T>(msg)` | 序列化 proto 为 `[8B_ts + 1B_ver + payload]`（**仅 WS**；eCAL/ZMQ 调它会把帧头塞进载荷） |
| `pack_packed_frame<T>(msg, ts_ns)` | 打包为带帧头单帧（**仅 WS**） |

### 8.5 C++ eCAL 后端（v1.4 新增）

对齐 Python `EcalBackend` / `EcalSubBackend`，通过 eCAL 共享内存（本机跨进程零拷贝）传输。

**线上格式**（与 Python 端逐字节一致）：

```
eCAL topic 名: "/imu" → "proto:imu"（去掉前导 '/'）
eCAL 类型名:   "proto"
payload:       裸 protobuf payload（无 8B 时间戳前缀；时间戳在 header.stamp）
```

**发布端**（`ecal_publisher.hpp`）：

```cpp
#include <datatools_cpp/ecal_publisher.hpp>

datatools::EcalPublisher pub("datatools_pub");
pub.advertise("/sensor_msgs/Imu");
// eCAL 无连接语义：等订阅端注册完成再发，否则丢首批帧
while (pub.subscriber_count("/sensor_msgs/Imu") == 0) { /* wait */ }
pub.publish_proto("/sensor_msgs/Imu", imu, ts_ns);  // ts_ns 不上线（时间在 header.stamp）
```

**消费端**（`ecal_consumer.hpp`）：

```cpp
#include <datatools_cpp/ecal_consumer.hpp>

datatools::EcalConsumer sub("datatools_sub");
sub.subscribe({"/sensor_msgs/Imu"});
sub.on_message([](const datatools::TopicMessage& msg) {
    sensor_msgs::msg::pb::Imu imu;
    datatools::parse_proto(msg.payload.data(), msg.payload.size(), imu);
    // msg.timestamp_ns 恒为 0（载荷级格式无前缀；时间在 header.stamp）
});
sub.start();   // 非阻塞（eCAL 接收线程驱动回调）
sub.run();     // 阻塞，直到 stop()
```

| 组件 | 说明 |
|---|---|
| `ecal_runtime.hpp/.cpp` | 进程级引用计数生命周期（`ecal_acquire`/`ecal_release`）+ `to_ecal_topic()` |
| `EcalPublisher` | 多 topic 发布，`advertise` / `publish` / `publish_proto` / `subscriber_count` |
| `EcalConsumer` | 多 topic 订阅，`subscribe` / `on_message` / `start` / `run` / `stop` |
| `message_types.hpp` | `TopicMessage` / `MessageCallback`（ZMQ 与 eCAL 消费端共用） |
| `json_lite.hpp` | 极简 JSON 解析/序列化（WS 用，无第三方依赖） |
| `WsPublisher` | WebSocket 服务器，`advertise` / `publish` / `publish_proto` / `client_count`；两种协议 Foxglove v1 / raw |

**测试**（`tests/test_ecal_roundtrip.sh`，2026-09-18 实测通过）：

| 场景 | 载荷 | 结果 |
|---|---|---|
| 小载荷 | 100 帧 IMU（102 B/帧） | ✅ 100/100，无丢帧、序号连续、时间戳单调 |
| 大载荷 | 20 帧（327,790 B/帧，模拟 PointCloud2） | ✅ 20/20，同上 |
| 多 topic | Imu + Odometry 各 100 帧（交错发布） | ✅ 200/200，每 topic 各 100 帧、`disc=0`、无串流 |
| 订阅端中途离线 | A 收 30 帧后优雅退出，B 重新接入 | ✅ 发布端存活，B 100/100 |
| 订阅端被 SIGKILL | A 收到 ≥20 帧后被 kill -9，B 重新接入 | ✅ 发布端存活，B 100/100 |

> 跨语言互验（C++ ↔ Python eCAL/WS）已实机通过，见 `datatools_cpp/tests/test_xlang_interop.sh`（CTest `xlang_interop`）。

**WebSocket (Foxglove) 测试**（`tests/test_ws_roundtrip.sh`，2026-09-18 实测通过）：

| 场景 | 结果 |
|---|---|
| json_lite 自检（32 checks） | ✅ 含非法输入抛异常用例 |
| foxglove 单/多 topic | ✅ 100/100、200/200（`topics=2`，每 topic `disc=0`） |
| raw 单/多 topic（对齐 Python WsBackend） | ✅ 100/100、200/200 |
| 多客户端扇出 | ✅ 2 个订阅端各自 50/50 |
| 子协议协商 | ✅ 请求 `foxglove.websocket.v1` 时回选；未请求时不回选 |

> 子协议用例用 python3 裸 socket 握手实现，不复用 C++ 客户端代码，作为交叉验证。

详细设计见 `datatools_cpp/CPP_DESIGN.md`。

---

## 9. CLI 使用指南

### 9.1 列出 topic

```bash
# 列出所有 topic
python -m datatools list /path/to/data.mcap

# 按名称过滤
python -m datatools list /path/to/data.mcap --filter imu

# 机器可读输出（供 slam_runner 子进程消费，字段名锁定，详见 §9.4）
python -m datatools list /path/to/data.mcap --json
```

### 9.2 启动服务

```bash
# 默认 ZMQ TCP（端口 5555）
python -m datatools serve /path/to/data.mcap

# 指定 topic 过滤 + ZMQ
python -m datatools serve /path/to/data.mcap --topics /imu,/lidar --bind tcp://*:5555

# 多后端（ZMQ + WebSocket 同时发布）
python -m datatools serve /path/to/data.mcap --backend zmq,ws

# 倍速回放
python -m datatools serve /path/to/data.mcap --speed 2.0

# 时间窗口（从文件起点偏移，单位秒）
python -m datatools serve /path/to/data.mcap --start 100.0 --end 200.0

# 实时监控（每秒打印吞吐量）
python -m datatools serve /path/to/data.mcap --monitor

# 从 YAML 配置启动
python -m datatools serve --config config.yaml

# IPC 模式（Linux 共享内存，性能更高）
python -m datatools serve /path/to/data.mcap --ipc

# 启动就绪行（D-2，供消费端子进程同步，详见 §9.4）：
#   ctx.start() 后、发布循环前，逐后端打印 {"event":"ready","bind":"<实际地址>"}
#   消费端逐行读 stdout 即可做启动同步，不必猜端口再探测
```

#### 9.2.1 C++ 播放器（`datatools_cpp_play`）等价命令

不依赖 Python，直接把 MCAP / rosbag2 转标准 ROS2 proto 并经 ZMQ / eCAL 实时回放
（完整设计见 §6.5 / CPP_DESIGN.md §3.6）：

```bash
# 默认实时回放（--speed 1.0），ZMQ 默认绑定 tcp://*:5556
./datatools_cpp_play /path/to/data.db3

# 后端 / 倍速 / topic 过滤 / 条数上限（可重复 --topic）
./datatools_cpp_play /path/to/data.mcap --backend zmq --speed 2.0 \
    --topic /imu --topic /lidar --limit 1000
./datatools_cpp_play /path/to/data.db3 --backend ecal   # eCAL 后端（先等订阅端）
```

> 与 `serve` 的差异：C++ 播放器是"启动即跑到底"的命令行工具，**不支持运行期
> 暂停/seek**；`serve` 的 `Context` 支持 `pause/resume/seek`。两者默认都按录制频率实时回放。

### 9.3 退出码与信号

- `Ctrl+C` 优雅退出，调用 `ctx.stop()` 释放资源
- 数据源读完后自动退出，打印 `RunStats.summary()`

### 9.4 对外接口契约（子进程对接）

datatools 作为 slam_common `slam_runner` 的数据源子进程，有两个锁定契约
（字段名改动会直接破坏对接）：

**D-1 — `list --json`（机器可读数据集清单）**

向 stdout 打印**单个** JSON 对象：

```json
{"file": "/path/to/data.mcap",
 "duration_ns": 200281791372,
 "topics": [{"name": "/imu", "schema": "sensor_msgs/msg/Imu", "count": 40064, "hz": 200.038}]}
```

- `duration_ns`：文件首末消息时间差（ns）；拿不到为 `null`（不臆造）。
- `topics[].hz`：由 `count / (duration_ns/1e9)` 估算；`duration_ns` 为 null 时该键省略。
- **stdout 除这一个对象外不得有任何其它内容**：lpp 日志在该路径下被抬到 WARNING、
  转 stderr，确保 JSON 不被污染。调用方直接 `json.loads(stdout.strip())` 即可。
- 实现只读容器索引（`DataSource.time_range_ns()`）：db3 走 SQL `MIN/MAX(timestamp)`、
  mcap 优先 summary Statistics 兜底一遍遍历、ros1 用 CHUNK_INFO，**不解码任何载荷**。

**D-2 — `serve` 就绪行（启动同步）**

`serve` 在 `ctx.start()` 之后、发布循环之前，逐后端向 stdout 打印一行就绪 JSON：

```json
{"event": "ready", "bind": "tcp://*:5555"}
```

- `bind` 为各后端实际绑定地址（`Backend.bind_address`）：ZMQ `tcp://*/ipc://`、
  WS `ws://host:port`、eCAL `ecal://<process_name>`；未启动/绑定失败为 `""`。
- 消费端逐行读 stdout，非 JSON 行（横幅、统计）自然跳过；读到 `ready` 即认为可连接订阅，
  **不必猜端口再探测**。
- 错误路径（bind 失败）在打印前抛异常，不会打出 `ready`。

---

## 10. 测试数据与已知限制

### 10.1 测试数据

| 文件 | 大小 | 内容 | 测试结论 |
|---|---|---|---|
| `/Users/wenbow/ZF0701/ZF0701.mcap` | 969MB | 40,064 IMU + 2,003 PCL | **通过**：全量发布，~1,500 msg/s |
| 合成 MCAP（`test_e2e.py`） | ~5KB | IMU 5帧 + PCL 3帧 | **通过**：ZMQ SUB 验证 8/8 topic 收到 |
| `datatools/tests/test_e2e.py`（子命令 node/cross/ws，v1.12 合并） | — | Node API 同进程/跨进程 + WS 订阅端双模式 | **通过**：node 50/50 IMU + timer、cross 30/30 IMU + 5/5 PCL、ws raw 20/20 + Foxglove 30/30 |
| `datatools/tests/test_rosbag1_source.py`（v1.16） | 合成 bag | **ROS1 bag 读取**（chunk none/bz2、未分块、计数、过滤、通用解析、转换器、CLI） | **通过**：51/51 checks |
| `231224-B3.bag`（v1.16，本地） | 1.45GB | **ROS1 bag 真实数据 + 与同数据 mcap 对照** | **通过**：82557 条（3931 LiDAR + 78626 IMU）与 mcap 逐字节一致（raw + 转换后 proto + 时间戳）；`run_slam_test_v2.py --medium` 300 帧 → 300 位姿（29.90s / 21.16m，mcap 同参数 21.15m） |
| `datatools_cpp/tests/test_ecal_roundtrip.sh` | — | **C++ eCAL 跨进程往返** | **通过**：小载荷 100/100 + 大载荷 20/20（327KB/帧）+ 多 topic 200/200 + 订阅端离线 |
| `datatools_cpp/tests/test_proto_autogen.sh` | — | **CMake proto 自动生成逻辑** | **通过**：兼容 / 不兼容 / 缺失 / 关闭 四种情形 |
| `datatools_cpp/tests/test_ws_roundtrip.sh` | — | **C++ WebSocket (Foxglove v1) 跨进程往返** | **通过**：foxglove 100/100、raw 100/100、多 topic 200/200、多客户端、子协议协商、**advertise schema（Python protobuf 解码 FDS）** |
| `datatools_cpp/tests/test_unit.cpp`（schema 子命令，v1.12 合并） | — | **schema 生成自检** | **通过**：36/36（base64 向量 + FDS 拓扑序 + DescriptorPool/DynamicMessage 解码） |
| `datatools_cpp/tests/test_ws_subscriber.sh` | — | **C++ WsSubscriber 功能测试** | **通过**：foxglove 100/100 与 200/200、订阅过滤 100/100、raw 100/100 与 200/200、rawprefix 100/100、**wss://（自签名）100/100、断线自动重连两种** |
| `datatools_cpp/tests/test_xlang_interop.sh` | — | **跨语言互验（C++ ↔ Python，v1.10）** | **通过**：六个场景各 100/100 —— WS raw/foxglove × 双向 + eCAL × 双向；场景 3 用 advertise 内嵌 FDS 经 `DescriptorPool` 真解码 |
| `run_slam_test_v2.py`（仓库根） | `/home/admins/projects/temp/ZF0701.mcap`（969MB） | **真实数据端到端（v1.11）** | **通过**：流式回放 2003 帧 LiDAR + 40064 帧 IMU → `standalone_odometry` 全量 2003/2003 位姿（TUM）+ 25 个关键帧 PCD，110s 完成，匹配率均值 0.73，轨迹物理合理（59.7m/200s，z ±0.2m）；首轮发散（publish_time 时间戳语义 bug）已修复，见 §4.3/§4.4 |

### 10.2 已知限制

| 限制 | 影响 | 当前状态 |
|---|---|---|
| **C++ 消费端 eCAL 订阅** | Linux/Windows eCAL 消费端需单独实现 | ✅ **v1.4 已完成**：`EcalConsumer` + `EcalPublisher` + `ecal_runtime`，跨进程测试通过 |
| **C++ WS 后端** | ~~C++ 端无法直接订阅 Foxglove WS~~ | ✅ **已完成**：`WsPublisher`（Boost.Beast，v1.5）+ **`WsSubscriber`（v1.7，Foxglove v1 / raw / 1B 前缀流）**，跨进程测试通过 |
| **C++ WS 订阅端默认不自动重连** | 连接断开后需重建实例或显式再 `start()` | 与 ZMQ/eCAL 消费端一致（默认不自动重连）；需自动重连时用 `set_reconnect_options()`（指数退避，重连后自动重新 subscribe） |
| **C++ WS 订阅端 wss:// 需 OpenSSL** | `wss://` 依赖编译期找到 OpenSSL，否则构造时报错 | `ws://` 不受影响；证书校验用 `WsTlsOptions`（自签名测试可关校验） |
| ~~**C++ WS schema 未内嵌**~~ | ~~Foxglove Studio 需 schema 才能解码 protobuf~~ | ✅ **已解决（v1.8）**：`advertise_proto<T>()` 自动填入 `schemaName` + base64 `FileDescriptorSet`，Studio 可直接解码 |
| **Node 订阅端 eCAL/WS** | ~~`Node.create_subscription` 目前仅 ZMQ 可用~~ | ✅ **v1.3 已完成**：`EcalSubBackend` + `WsSubBackend` 已实现，`create_sub_backend` 支持 zmq/ecal/ws 三后端；`Node.create_subscription` 全后端可用 |
| **C++ 消费端 timestamp_ns=0** | 时间戳需从 protobuf `header.stamp`（sec+nanosec）读取 | 已记录，ZMQ 帧格式可升级为 8B 时间戳前缀 |
| **eCAL macOS 支持** | eCAL 后端在 macOS 上无法运行 | 代码已完整，macOS 用户需用 ZMQ 后端 |
| **Seek 实现** | `request_seek` 重置时钟状态，但数据源 seek 需数据源支持随机访问 | MCAP 文件顺序读取，seek 为软 seek（从下条消息开始） |
| **LaserScan CDR 解析** | 时间戳字段可能是 int64（ROS2）而非 sec+ns | 当前按 sec+ns 解析，部分数据可能解析失败 |
| **ZMQ PUB/SUB 消息丢失** | 高 HWM 时慢消费端可能丢消息 | HWM 默认 10000；关键场景建议用 eCAL 共享内存 |
| **foxglove-websocket 包** | 当前 venv 未安装，WS 后端回退到 `websockets` 包 | 生产部署时建议 `pip install foxglove-websocket` |
| **CTest 需先构建** | `ctest` 不会构建单进程自检（`proto_schema`/`json_lite`），未构建时报 Not Run | 先 `cmake --build build` 再 `ctest`；脚本类测试不受影响（自行构建） |

### 10.3 踩坑记录（供后续参考）

1. **mcap 库 `seek(0)` 必须调用**：`make_reader()` 内部 `discover()` 后文件指针不在 0，再次 `iter_messages()` 前必须 `seek(0)`，否则报 `InvalidMagic`
2. **`channel.message_encoding`** 而非 `channel.encoding`：mcap Channel API 字段名
3. **`message.log_time` / `publish_time`**（纳秒）而非 `log_time_ns`：mcap Message API 字段名
4. **ZMQ SUB 需 wait 机制**：SUB 端连接建立后有短暂延迟，测试中需读 50+ 帧等待 topic 发现
5. **`ros2_std` sys.path 注入**：protoc 生成的 `_pb2.py` 内部含跨包 import（如 `from geometry_msgs.msg import Quaternion_pb2`），`datatools/proto/__init__.py` 在导入时自动将 `datatools/proto/` 和 `datatools/proto/ros2_std/` 加入 `sys.path`，确保解析正确
6. **标准 proto 字段号为 hash-based**：`proto/interfaces/proto_from_ros2/` 中的 `.proto` 文件使用 ROS2 `rosidl_adapter` 生成的真实字段号（非顺序编号），与旧 `NavMsgs.proto`（自包含顺序编号）的 wire format 不同，**两套 proto 不能互用**
7. **websockets v17 handler 返回即关闭连接**：`websockets.serve(handler)` 中 handler 协程返回时自动 close 连接。不能在 handler 内 `create_task` 后不 await（旧代码因此导致客户端连接被立即关闭，后续 broadcast 全部发不到已断开的连接）。修复：`async for raw in websocket:` 放在 handler 主体，让 handler 阻塞到客户端断开
8. **websockets v17 `call_soon_threadsafe` 传协程无效**：`publish()`/`advertise()` 中 `loop.call_soon_threadsafe(coro, ...)` 把 coroutine 当 callable 传入，产生 `coroutine was never awaited` 警告且实际不执行。修复：改用 `asyncio.run_coroutine_threadsafe(coro, loop)` 返回 Future
9. **`websockets` 把 `bytes` 按二进制帧发送**：Python `WsBackend` 的 raw 模式用 `json.dumps(...).encode()` 发 `{"op":"binary"}` 头，实际发的是**二进制帧**而非文本帧 —— 订阅端若只在文本帧里认头就会把头当数据帧（protobuf 载荷首字节不可能是 `{`，可据此区分）。C++/Python 订阅端两侧均已兼容
10. **pip ecal5 (≥5.12) 的 Python API 在 `ecal.core.core` 子模块**：`import ecal.core` 下没有 `initialize/publisher/subscriber`，需 `from ecal.core import core`；回调签名是 `f(topic, payload, time)` 三参。`EcalBackend`/`EcalSubBackend` 已做新旧 API 兼容层
11. **`datatools/proto/__init__.py` 导入时把 `datatools/proto/ros2_std` 插到 `sys.path[0]`**：该目录的 pb2 是新 protoc 生成（含 `runtime_version` 导入），系统 protobuf 3.6.1 下不可用 —— 互验脚本必须**先导入 pb2 再导入 datatools**，或用本机 protoc 现场生成 pb2 并置于 `sys.path` 最前（记得给生成目录补 `__init__.py`，否则包名与 ROS Noetic 的 `sensor_msgs` 撞车）
12. **protobuf 3.6.1 的 C++ 扩展 repeated 容器没有 `.append`**：新版 protoc 生成的 pb2 在旧 runtime 下，`msg.fields.append(...)` 抛 `AttributeError`，要用 `add()`（消息）或 `extend()`（标量）。`pointcloud2.py` 转换器已修复；排查这类问题时注意 protobuf 对垃圾字节**宽松解析**，坏数据可能侥幸成功，需要靠 invalid 计数定位（场景 6 的 92 invalid 即靠此发现重复时间戳前缀）
13. **MCAP `publish_time` ≠ 传感器时间**：各传感器上报延迟不同（实测同文件 LiDAR +134ms、IMU +13ms），用 `publish_time` 填 `header.stamp` 静止时无异常、运动后 LIO 发散 —— 转换器必须优先 CDR 内 `header.stamp`（详见 §4.3）
14. **C++/macOS 拷贝的构建目录不可信**：`standalone_odometry/build/` 从 macOS 拷来（CMakeCache 指向 `/Users/wenbow`，二进制为 Mach-O），Linux 上报 `Exec format error` —— 需全新 `build_lnx/`；Ubuntu 20.04 适配要点：glog 无 CMake config（用 `cmake/FindGlog.cmake`，只导出变量避免与 Ceres 自带 FindGlog 冲突 `glog::glog` target）、yaml-cpp 0.6 无 `yaml-cpp::yaml-cpp` target（变量大小写 `YAML_CPP_LIBRARIES`）、boost::filesystem 是 `copy_option` 单数
15. **尾部 IMU 永远排不空**：`syncPackage` 只在消费 LiDAR 时弹出早于 `lidar_end` 的 IMU，流尾 IMU（晚于最后一帧 LiDAR）永远留在队列 —— 排空条件只能等 LiDAR 清空 + 宽限期，不能等 IMU 队列空（否则永久挂起）
16. **websockets v17 `ws.connect(url)` 不要传 `subprotocols=[]`**：传空列表会 HTTP 400，直接用 `await ws_lib.connect(url)` 即可
17. **eCAL service 跨进程排障：两个真根因先查**：① `CServiceClient` 必须在 `eCAL::Initialize` **之后**构造，否则 client 永不注册（同进程单测被进程内捷径掩盖，只有跨进程才暴露）；② eCAL 6.1 client 注册暖机 ~1-2s（双平台一致），窗口内调用必然超时，包装层已内置等待（Python `wait_for_service()` / C++ 构造尾部轮询）。完整症状速查表与已排除假因清单见 `docs/R7_RPC_PLAN.md` §8
18. **Windows 下 eCAL 监控 API 全部失效**：Python `get_monitoring` RuntimeError、C++ `eCAL::Monitoring::GetMonitoring` 失败、`ecal_mon_cli.exe -l` 挂死。跨进程排障用 `netstat -ano | grep <PID>` 看 server `LISTENING 0.0.0.0:<动态端口>` / client `SYN_SENT` 替代（手法见 `docs/R7_RPC_PLAN.md` §8.4）

---

## 11. 文件清单

### 核心框架（Python）

| 文件 | 状态 | 说明 |
|---|---|---|
| `datatools/__init__.py` | ✅ 完成 | 导出 `Context, Config, Node, Publisher, Subscription` |
| `datatools/__main__.py` | ✅ 完成 | CLI 入口 |
| `datatools/cli.py` | ✅ 完成 | `list` / `serve` 命令，含 `--config` / `--monitor` |
| `datatools/context.py` | ✅ 完成 | Context + Config + RunStats + 回放 API |
| `datatools/node.py` | ✅ 完成 | Node / Publisher / Subscription / Timer（ROS 风格） |
| `datatools/source/base.py` | ✅ 完成 | DataSource ABC + RawMessage + TopicInfo |
| `datatools/source/mcap_source.py` | ✅ 完成 | McapSource（含 seek 修复） |
| `datatools/source/rosbag1_source.py` | ✅ 完成 | Ros1BagSource（ROS1 bag v2.0，纯标准库，v1.16） |
| `datatools/source/rosbag_source.py` | ✅ 完成 | RosbagSource（按文件头分派 mcap / rosbag1） |
| `datatools/transform/cdr_parser.py` | ✅ 完成 | 5 个 CDR 解析函数 |
| `datatools/transform/registry.py` | ✅ 完成 | ConverterRegistry（注册 5 个 Converter） |
| `datatools/transform/converters/*.py` | ✅ 完成 | 5 个 Converter 实现 |
| `datatools/backend/base.py` | ✅ 完成 | Backend ABC + BackendConfig + ChannelId |
| `datatools/backend/factory.py` | ✅ 完成 | BackendFactory（zmq/ecal/ws 延迟导入） |
| `datatools/backend/zmq_backend.py` | ✅ 完成 | ZmqBackend（TCP + IPC） |
| `datatools/backend/ecal_backend.py` | ✅ 完成 | EcalBackend（8B 时间戳前缀） |
| `datatools/backend/ws_backend.py` | ✅ 完成 | WsBackend（foxglove + raw websockets） |
| `datatools/control/playback.py` | ✅ 完成 | PlaybackControl（tick 对齐算法） |
| `datatools/subscriber/base.py` | ✅ 完成 | SubBackend ABC + SubConfig |
| `datatools/subscriber/zmq_subscriber.py` | ✅ 完成 | ZmqSubBackend（ZMQ SUB 订阅端） |
| `datatools/subscriber/ecal_subscriber.py` | ✅ 完成 | EcalSubBackend（eCAL 订阅端，macOS 优雅降级） |
| `datatools/subscriber/ws_subscriber.py` | ✅ 完成 | WsSubBackend（Foxglove WS 订阅端，双模式：raw 1B-prefix + 标准 Foxglove v1） |
| `datatools/proto/__init__.py` | ✅ 完成 | sys.path 注入（ros2_std + 根目录） |
| `datatools/proto/ros2_std/` | ✅ 完成 | 标准 ROS2 proto（16 个 .proto + 16 个 _pb2.py，来自 proto/interfaces/proto_from_ros2/） |
| `datatools/proto/standalone_odometry/msg/LidarImuData_pb2.py` | ⚠️ 已废弃 | 项目自定义 ImuData/LidarFrame，当前 Converter 已不再引用 |
| `datatools/proto/datatools/msg/NavMsgs.proto` | ⚠️ 已废弃 | 旧版自包含 Odometry/Path/LaserScan，已被 ros2_std 取代 |
| `datatools/pyproject.toml` | ✅ 完成 | 打包配置（含 optional extras） |
| `datatools/example.yaml` | ✅ 完成 | 示例配置 |
| `datatools/README.md` | ✅ 完成 | 使用文档 |
| `datatools/tests/test_e2e.py` | ✅ 完成 | E2E 测试 |

### C++ 消费端 / 发布端

| 文件 | 状态 | 说明 |
|---|---|---|
| `datatools_cpp/include/datatools_cpp.hpp` | ✅ 完成 | 统一入口（eCAL 头文件受 `DATATOOLS_CPP_HAS_ECAL` 控制） |
| `datatools_cpp/include/datatools_cpp/message_types.hpp` | ✅ 完成 | TopicMessage / MessageCallback（v1.4 新增） |
| `datatools_cpp/include/datatools_cpp/message_consumer.hpp` | ✅ 完成 | MessageConsumer 接口（ZMQ SUB） |
| `datatools_cpp/include/datatools_cpp/message_publisher.hpp` | ✅ 完成 | MessagePublisher 接口（ZMQ PUB，v1.3 新增） |
| `datatools_cpp/include/datatools_cpp/proto_utils.hpp` | ✅ 完成 | Proto 解析工具（v1.3 新增） |
| `datatools_cpp/include/datatools_cpp/ecal_runtime.hpp` | ✅ 完成 | eCAL 生命周期 + topic 映射（v1.4 新增） |
| `datatools_cpp/include/datatools_cpp/ecal_publisher.hpp` | ✅ 完成 | EcalPublisher 接口（eCAL PUB，v1.4 新增） |
| `datatools_cpp/include/datatools_cpp/ecal_consumer.hpp` | ✅ 完成 | EcalConsumer 接口（eCAL SUB，v1.4 新增） |
| `datatools_cpp/src/message_consumer.cpp` | ✅ 完成 | ZMQ SUB 实现 |
| `datatools_cpp/src/message_publisher.cpp` | ✅ 完成 | ZMQ PUB 实现（v1.3 新增） |
| `datatools_cpp/src/ecal_runtime.cpp` | ✅ 完成 | eCAL 引用计数生命周期（v1.4 新增） |
| `datatools_cpp/src/ecal_publisher.cpp` | ✅ 完成 | eCAL PUB 实现（v1.4 新增） |
| `datatools_cpp/src/ecal_consumer.cpp` | ✅ 完成 | eCAL SUB 实现（v1.4 新增） |
| `datatools_cpp/examples/consumer_example.cpp` | ✅ 完成 | ZMQ 消费端示例 |
| `datatools_cpp/examples/producer_example.cpp` | ✅ 完成 | ZMQ 发布端示例（v1.3 新增） |
| `datatools_cpp/examples/ecal_producer_example.cpp` | ✅ 完成 | eCAL 发布端示例（v1.4；多 topic，Imu/Odometry） |
| `datatools_cpp/examples/ecal_consumer_example.cpp` | ✅ 完成 | eCAL 消费端示例 / 自检（v1.4；多 topic + `--exit-after`） |
| `datatools_cpp/include/datatools_cpp/json_lite.hpp` | ✅ 完成 | 极简 JSON 解析/序列化（v1.5 新增） |
| `datatools_cpp/include/datatools_cpp/proto_schema.hpp` | ✅ 完成 | proto → schemaName + base64 FileDescriptorSet（v1.8 新增） |
| `datatools_cpp/include/datatools_cpp/ws_publisher.hpp` | ✅ 完成 | WsPublisher 接口（WebSocket / Foxglove v1，v1.5 新增） |
| `datatools_cpp/include/datatools_cpp/ws_subscriber.hpp` | ✅ 完成 | WsSubscriber 接口（WebSocket 订阅端，Foxglove v1 / raw / 1B 前缀流，v1.7 新增） |
| `datatools_cpp/src/ws_protocol.hpp` | ✅ 完成 | WS 协议编解码（内部；serverInfo / advertise / 帧 / subscribe 解析，v1.6 拆出） |
| `datatools_cpp/src/ws_protocol.cpp` | ✅ 完成 | WS 协议编解码实现（无 Asio 依赖，v1.6 拆出） |
| `datatools_cpp/src/ws_session.hpp` | ✅ 完成 | WsSessionHost 接口 + WsSession 声明（内部，v1.6 拆出） |
| `datatools_cpp/src/ws_session.cpp` | ✅ 完成 | 单连接实现：握手 / 读循环 / 订阅过滤 / 发送队列（v1.6 拆出） |
| `datatools_cpp/src/ws_publisher.cpp` | ✅ 完成 | WebSocket 服务器：accept / channel 表 / 分发 + 公开 API（v1.6 拆分后） |
| `datatools_cpp/src/ws_subscriber_protocol.hpp/cpp` | ✅ 完成 | 订阅端协议解码/编码（内部，无 Asio 依赖，v1.7 新增） |
| `datatools_cpp/src/ws_subscriber_session.hpp/cpp` | ✅ 完成 | WS 客户端连接：解析 / TCP / 握手 / 读循环 / 写队列（内部，v1.7 新增） |
| `datatools_cpp/src/ws_subscriber.cpp` | ✅ 完成 | 订阅端：channel 表 / 订阅时机 / 回调分发 + 公开 API（v1.7 新增） |
| `datatools_cpp/examples/ws_publisher_example.cpp` | ✅ 完成 | WS 发布端示例（foxglove / raw，v1.5 新增；v1.9 打印 STATS/CLIENT 监控指标） |
| `datatools_cpp/examples/flood_example.cpp` | ✅ 完成 | 无间隔灌帧工具（验证慢客户端丢帧路径与监控指标，v1.9 新增） |
| `datatools_cpp/examples/ws_subscriber_example.cpp` | ✅ 完成 | WS 客户端 / 自检（v1.5 新增） |
| `datatools_cpp/examples/ws_consumer_example.cpp` | ✅ 完成 | WsSubscriber 公开 API 示例（v1.7 新增） |
| `datatools_cpp/tests/test_ecal_roundtrip.sh` | ✅ 完成 | eCAL 跨进程往返测试（小/大载荷 + 多 topic + 订阅端离线） |
| `datatools_cpp/tests/test_proto_autogen.sh` | ✅ 完成 | CMake proto 自动生成逻辑测试 |
| `datatools_cpp/tests/test_ws_roundtrip.sh` | ✅ 完成 | WS 跨进程往返测试（foxglove + raw + 多 topic + 多客户端，v1.5 新增） |
| `datatools_cpp/tests/test_unit.cpp` | ✅ 完成 | 单元自检合集（v1.12：json_lite + proto schema 合并，子命令分发） |
| `datatools_cpp/tests/test_ws_subscriber.cpp` | ✅ 完成 | WsSubscriber 功能测试 + 内嵌 1B 前缀流服务端（v1.7 新增） |
| `datatools_cpp/tests/test_ws_subscriber.sh` | ✅ 完成 | WsSubscriber 跨进程测试（foxglove / 订阅过滤 / raw / rawprefix，v1.7 新增） |
| `datatools_cpp/CPP_DESIGN.md` | ✅ 完成 | C++ 数据解析方案 + 发布/消费端设计文档 |
| `datatools_cpp/CMakeLists.txt` | ✅ 完成 | CMake 构建（ZMQ / eCAL / WS 可选后端 + proto 自动生成） |

### 设计文档

| 文件 | 说明 |
|---|---|
| `DATA_BRIDGE_DESIGN.md` | 完整可行性分析 + 4 阶段设计文档 |
| `PROJECT_SUMMARY.md` | 项目总体总结 |

---

## 12. 后续开发建议

按优先级排列：

### P0 — 高优先级

**1. C++ eCAL 消费端** ✅ 已完成（v1.4）
- `datatools_cpp/src/ecal_consumer.cpp`：`EcalConsumer`（eCAL 订阅 + 裸 proto 回调分发，2026-10-14 起无前缀）
- `datatools_cpp/src/ecal_publisher.cpp`：`EcalPublisher`（eCAL 发布，裸 proto 载荷，无时间戳前缀）
- `datatools_cpp/src/ecal_runtime.cpp`：进程级引用计数生命周期
- `datatools_cpp/tests/test_ecal_roundtrip.sh`：跨进程往返测试（小载荷 100/100 + 大载荷 20/20 + 多 topic 200/200 + 订阅端离线/被 kill）
- 遗留：~~C++ ↔ Python 跨语言 eCAL 互验~~ ✅ 已完成（v1.10，`test_xlang_interop.sh` 场景 5/6）

**2. 真实数据 E2E 验证（全链路）**
- 用 `ZF0701.mcap` 启动 datatools serve，用 C++ consumer_example 订阅
- 验证 protobuf 消息字段值正确性（不只是消息数）
- 建议增加 `--validate` 选项，自动用 proto 反射校验消息完整性

**3. eCAL 共享内存消费端测试** ⚠️ C++ 端已完成，Python 端待补
- ✅ 已在 Linux + eCAL 5.12.7 上验证 **C++** `EcalPublisher`/`EcalConsumer` 跨进程数据完整性
- ⬜ Python 端 `EcalBackend`/`EcalSubBackend` 仍需在装有 `ecal5` Python 绑定的环境下补测

**4. ZMQ 帧格式升级（时间戳前缀）**
- 当前 ZMQ 帧为 `[1B_schema][protobuf_payload]`，时间戳藏在 proto `header.stamp` 内
- 建议升级为 `[8B_timestamp_ns][1B_schema][protobuf_payload]`，与 eCAL/WS 保持一致
- 修改位置：`datatools/backend/zmq_backend.py` 的 `publish()` + `datatools_cpp/src/message_consumer.cpp` 的解析逻辑
- 升级后 C++ 端可零解析直接读取时间戳，简化 SLAM 同步逻辑

**5. eCAL/WS 订阅端（Python + C++）** ✅ Python 已完成（v1.3）；✅ C++ eCAL 已完成（v1.4）
- `datatools/subscriber/ecal_subscriber.py`：`EcalSubBackend`，eCAL 订阅端，macOS 无 eCAL 时优雅降级
- `datatools/subscriber/ws_subscriber.py`：`WsSubBackend`，Foxglove WS 订阅端，支持 raw 1B-prefix + 标准 Foxglove v1 双模式
- `create_sub_backend` 现支持 `zmq` / `ecal` / `ws` 三后端，`Node.create_subscription` 全后端可用
- C++ 端：ZMQ 发布/订阅 + **eCAL 发布/订阅** + **WebSocket 发布端**（v1.5）+ **WebSocket 订阅端 `WsSubscriber`**（v1.7：Foxglove v1 / raw / 1B 前缀流，支持按 topic 订阅过滤）均已完成

**5a. Service / RPC 层** ✅ 已完成（R7，2026-09-26，原规划漏项已补）
- 传输选型 eCAL 原生 service（slam_runner 部署环境原生件，免自建超时/序列化层；WS 可视化侧无 service 诉求）
- Python：`datatools/service/slam_service_{client,server}.py`；C++：`datatools_cpp/src/service_{server,client}.cpp`
- 12 服务契约（`proto/slam_common/`）+ 跨语言 e2e（`service` 套件）；规划/契约/排障见 `docs/R7_RPC_PLAN.md`
- 两条红线（client 构造顺序 / eCAL 6.1 注册暖机）见本文件 §10.3 条目 17/18 与 R7 手册 §8

### P1 — 中优先级

**6. C++ 端标准 Proto 支持（对接 SLAM 算法）**
- 将 `datatools/proto/ros2_std/` 下的 16 个 `.proto` 文件复制到 C++ 项目，用 `protoc` 生成 C++ 类：
  ```bash
  protoc \
      --cpp_out=. \
      datatools/proto/ros2_std/builtin_interfaces/msg/*.proto \
      datatools/proto/ros2_std/std_msgs/msg/*.proto \
      datatools/proto/ros2_std/geometry_msgs/msg/*.proto \
      datatools/proto/ros2_std/sensor_msgs/msg/*.proto \
      datatools/proto/ros2_std/nav_msgs/msg/*.proto
  ```
- 生成的头文件目录结构与 Python 端一致（`sensor_msgs/msg/imu.pb.h` 等），与 ROS2 生态完全兼容
- `consumer_example.cpp` 中已有注释示例（`ParseFromString` + `header.stamp`）

**5. 性能优化**
- CDR 解析层是主要瓶颈（Python 单核 ~1500 msg/s）
- 考虑：C 扩展（`mmap` + `numpy` 向量化）或 C++ 解析层
- PCL proto 序列化可用 `SerializeToString(deterministic=True)` 减少变长

**6. 支持更多消息类型**
- `sensor_msgs/CameraInfo`（相机内参）
- `std_msgs/String`（透传/日志消息）
- `tf2_msgs/TFMessage`（TF 树，导航算法常用）
- 扩展方法：在 `datatools/proto/ros2_std/` 下添加对应 `.proto` + `_pb2.py`（`protoc` 生成），新建 `Converter` 类并在 `registry.py` 注册

**7. 监控与指标**
- 将 `RunStats` 暴露为 Prometheus 格式（`/metrics` HTTP 端点）
- 丢包统计（ZMQ PUB/SUB 的 HWM 溢出计数）

**8. Docker 化**
- 编写 `Dockerfile`（基于 `python:3.12-slim` + `zmq` 包）
- 提供 `docker-compose.yml` 示例（datatools + C++ consumer）

### P2 — 低优先级

**9. 实时数据源（LiveSource）**
- 从 ZMQ/eCAL 实时订阅（而非从文件读取）
- 接口与文件源一致，方便切换回放/实时

**10. 分布式多文件回放**
- 支持 `source_path` 为目录，自动发现所有 MCAP 文件
- 按时间戳排序跨文件播放

---

## 13. 环境搭建

### 13.1 Python 环境

```bash
# 创建 venv（推荐 Python 3.10+）
python3 -m venv /path/to/datatools-venv
source /path/to/datatools-venv/bin/activate

# 核心依赖
pip install mcap mcap-ros2-pb3 protobuf pyzmq click pyyaml

# 可选后端
pip install ecal5          # Linux/Windows eCAL
pip install foxglove-websocket  # Foxglove WS 支持
pip install websockets     # 纯 Python WS 回退

# 开发依赖（代码生成）
pip install grpcio-tools   # protoc 生成
```

**项目已有 venv**：`/Users/wenbow/.workbuddy/binaries/python/envs/datatools/`（Python 3.13.12）

### 13.2 Protobuf 代码生成

#### 标准 ROS2 proto（当前使用）

```bash
# 重新生成 ros2_std 下所有 .proto → _pb2.py
# 源文件位于 datatools/proto/ros2_std/，共 16 个 .proto
# 需要在包含所有 .proto 的目录中运行（跨包 import 依赖同目录布局）

cd datatools/proto/ros2_std/
python -m grpc_tools.protoc \
    --python_out=. \
    builtin_interfaces/msg/*.proto \
    std_msgs/msg/*.proto \
    geometry_msgs/msg/*.proto \
    sensor_msgs/msg/*.proto \
    nav_msgs/msg/*.proto

# 生成后需确认各顶层包有 __init__.py（已包含在仓库中）：
#   ros2_std/__init__.py
#   ros2_std/builtin_interfaces/__init__.py
#   ros2_std/builtin_interfaces/msg/__init__.py
#   ros2_std/std_msgs/__init__.py
#   ros2_std/std_msgs/msg/__init__.py
#   ros2_std/geometry_msgs/__init__.py
#   ros2_std/geometry_msgs/msg/__init__.py
#   ros2_std/sensor_msgs/__init__.py
#   ros2_std/sensor_msgs/msg/__init__.py
#   ros2_std/nav_msgs/__init__.py
#   ros2_std/nav_msgs/msg/__init__.py

# 消费端 import 方式（datatools.proto 自动注入 sys.path）：
#   from datatools.proto.ros2_std.sensor_msgs.msg import Imu_pb2
#   from datatools.proto.ros2_std.sensor_msgs.msg import PointCloud2_pb2, LaserScan_pb2
#   from datatools.proto.ros2_std.nav_msgs.msg import Odometry_pb2, Path_pb2
```

> 原始 `.proto` 文件来源：`proto/interfaces/proto_from_ros2/`（ROS2 `rosidl_adapter` 生成），包含 hash-based 真实字段号，与旧 `NavMsgs.proto`（自包含顺序编号）wire format **不兼容**，两套不能互用。

#### 已废弃（旧版，保留供参考）

```bash
# NavMsgs.proto（已废弃，不再被任何 Converter 引用）
cd datatools/proto/datatools/msg/
python -m grpc_tools.protoc --python_out=. NavMsgs.proto
```

### 13.3 C++ 消费端 / 发布端（可选）

```bash
# Linux
sudo apt install libzmq3-dev libprotobuf-dev protobuf-compiler cmake g++

# macOS
brew install zeromq protobuf cmake

# eCAL 后端额外需要 eCAL 5.x（仅 Linux/Windows）

cd datatools_cpp
cmake -B build -DCMAKE_BUILD_TYPE=Release -DDATATOOLS_CPP_ENABLE_ECAL=ON \
      -DCMAKE_PREFIX_PATH=$(brew --prefix zeromq)
cmake --build build -j$(nproc)

# eCAL 跨进程往返测试（自动重新生成 proto + 编译 + 运行）
./tests/test_ecal_roundtrip.sh
```

### 13.4 验证安装

```bash
# 确认包可导入
python -c "from datatools import Context, Config; print('OK')"

# 运行 E2E 测试
python -m pytest datatools/tests/test_e2e.py -v

# 列出测试 MCAP 的 topic
python -m datatools list /Users/wenbow/ZF0701/ZF0701.mcap
```

---

## 附录 A：与现有代码的映射关系

| 现有代码 | 在新框架中的角色 |
|---|---|
| `mcap2ws.py` | CDR 解析逻辑已迁移到 `datatools/transform/cdr_parser.py`，原文件保留作参考 |
| `ros2_proto_bridge/publisher.py` | 被 `ZmqBackend` 取代 |
| `ros2_proto_bridge/converter.py` | 路径 B（ROS 环境）的 `Ros2Converter` 可参考 |
| `ecal-foxglove-bridge/` | `EcalBackend` 和 `WsBackend` 设计参考 |
| `standalone_odometry/ws_interface.cc` | 可接入 C++ `MessageConsumer` 作为消费端示例 |
| `tf2_zmq/` | 证明 ZMQ 在本项目中的可行性，参考 IPC 模式 |

## 附录 B：关键类速查

```python
# 创建完整流水线
from datatools import Context, Config
ctx = Context.from_config(Config(source_path="data.mcap", backend="zmq"))
ctx.start(); stats = ctx.run(); ctx.stop()

# 单独使用 ZMQ 后端
from datatools.backend.zmq_backend import ZmqBackend
from datatools.backend.base import BackendConfig
backend = ZmqBackend(BackendConfig(name="zmq"))
backend.start()
ch = backend.advertise("/imu")
backend.publish(ch, proto_bytes, timestamp_ns)
backend.stop()

# 回放控制
from datatools.control.playback import PlaybackControl
pb = PlaybackControl(speed=2.0)
pb.tick(raw.log_time_ns)   # 主循环中每条消息前调用

# 标准 ROS2 Proto import（datatools.proto 自动注入 sys.path，直接 import 即可）
from datatools.proto.ros2_std.sensor_msgs.msg import Imu_pb2
from datatools.proto.ros2_std.sensor_msgs.msg import PointCloud2_pb2, LaserScan_pb2
from datatools.proto.ros2_std.nav_msgs.msg import Odometry_pb2, Path_pb2

# 反序列化收到的 ZMQ payload（载荷级裸 proto，无前缀）
imu = Imu_pb2.Imu()
imu.ParseFromString(payload)       # 时间戳在 header.stamp 里
ts_ns = imu.header.stamp.sec * 1_000_000_000 + imu.header.stamp.nanosec

# WS 订阅端（标准 Foxglove v1 模式）
from datatools.subscriber.ws_subscriber import WsSubBackend
from datatools.subscriber.base import SubConfig
sub = WsSubBackend(SubConfig(name="ws", ws_url="ws://localhost:8901"))
sub.start()
h = sub.subscribe("/imu")
sub.add_callback(h, lambda topic, payload: print(topic, len(payload)))
# raw 1B-prefix 模式（run_slam_test_v2 风格）
sub_raw = WsSubBackend(SubConfig(name="ws", ws_url="ws://localhost:8899", ws_raw_prefix=True))
sub_raw.start()
sub_raw.subscribe("/imu")
sub_raw.set_type_mapping(0x01, "/imu")
sub_raw.add_callback(sub_raw.subscribe("/imu"), lambda topic, payload: print(topic, len(payload)))

# C++ 发布端（ZMQ PUB）
#include <datatools_cpp/message_publisher.hpp>
datatools::MessagePublisher pub("tcp://*:5555");
pub.publish_proto("/sensor_msgs/Imu", imu_msg);
```
