# 跨平台数据读取发布框架 — 可行性分析与详细设计

> 文档版本: v1.0 | 更新日期: 2026-09-13

---

## 目录

1. [可行性分析](#1-可行性分析)
2. [核心设计决策](#2-核心设计决策)
3. [总体架构](#3-总体架构)
4. [模块详细设计](#4-模块详细设计)
5. [跨平台中间件策略](#5-跨平台中间件策略)
6. [数据流与协议](#6-数据流与协议)
7. [代码目录结构](#7-代码目录结构)
8. [关键接口定义 (Python)](#8-关键接口定义-python)
9. [关键接口定义 (C++)](#9-关键接口定义-c)
10. [依赖与构建](#10-依赖与构建)
11. [渐进式实施计划](#11-渐进式实施计划)
12. [风险与缓解](#12-风险与缓解)

---

## 1. 可行性分析

### 1.1 需求拆解

| 需求项 | 说明 |
|--------|------|
| **数据源** | rosbag2 (ROS2 bag, 通常为 MCAP 容器格式) 和 MCAP 文件 |
| **消息格式** | 读取 ROS2 CDR 序列化数据 → 转换为 Protobuf 二进制 |
| **发布端** | 通过中间件（eCAL / ZMQ / WebSocket）发布 protobuf 消息 |
| **消费端** | SLAM 里程计或导航算法（C++ / Python） |
| **跨平台** | 核心读取/转换逻辑必须跨平台；中间件可按平台切换 |

### 1.2 可行性逐项评估

#### ✅ MCAP / rosbag2 读取

**结论：完全可行，已有成熟方案。**

- `mcap` Python 库 (`make_reader`) 可直接读取 MCAP 容器格式，支持 `iter_messages()` 遍历所有消息。
- rosbag2 文件（ROS2 Humble/Jazzy 默认使用 MCAP 容器）本质就是 MCAP 文件，**无需额外 rosbag2 依赖**——直接用 `mcap` 库读取。
- `mcap_ros2._cdr.CdrReader` 已提供 CDR 反序列化，可解析 `PointCloud2`、`Imu`、`Odometry` 等常见 ROS2 消息类型。
- 跨平台：纯 Python 库，无 C 扩展，Linux/macOS/Windows 均可用。

**现有代码证据：**
- `mcap2ws.py` 第 358-437 行：完整的 MCAP → CDR → Protobuf 流程，已验证可用。
- 项目中有 969MB 的 `ZF0701.mcap` 测试数据，已跑通完整 SLAM 流水线。

#### ✅ ROS2 CDR 解析（无 ROS 依赖）

**结论：可行，有两条路径。**

**路径 A（纯 Python CDR 解析）**：`mcap_ros2._cdr.CdrReader` 逐字段读取 CDR 二进制。
- 优点：零 ROS 依赖，跨平台。
- 缺点：需要为每种消息类型编写 CDR 字段布局（当前已有 PointCloud2 和 Imu 的实现）。

**路径 B（Proto 生成 + 通用 Converter）**：`ros2_proto_bridge` 中已有 `TypeRegistry` + `MsgConverter` 通用转换框架，可自动从 ROS2 Python msg 对象填充 proto 字段。
- 优点：无需手写 CDR 布局，字段映射自动完成。
- 缺点：需要 ROS2 环境（`rclpy` 初始化），不适合无 ROS 的裸机部署。

**推荐：默认走路径 A（纯 Python，无 ROS），路径 B 作为有 ROS 环境时的增强。**

#### ✅ Protobuf 序列化

**结论：完全可行，已有全套工具链。**

- 项目已定义 `LidarFrame` / `ImuData` / `SensorBundle` 等 proto（`standalone_odometry/proto/standalone_odometry/msg/LidarImuData.proto`）。
- `proto/` 目录下已有 1708 个生成文件（522 `.pyc`, 266 `.py`, 198 `.h`, 198 `.cc`, 198 `.proto`），覆盖 sensor_msgs、geometry_msgs、nav_msgs、tf2 等常见 ROS2 消息。
- C++ 端已有 `ws_interface.cc` 完整解析 protobuf 消息（`standalone_odometry/src/ws_interface.cc`）。
- `ros2_proto_bridge/converter.py` 已实现通用 ROS2 msg → Protobuf 自动转换。

**跨平台：Protobuf 本身完全跨平台（Python / C++ / Rust 均有官方实现）。**

#### ✅ eCAL 中间件（高性能本地共享内存）

**结论：可行，已有 Python 桥接先例。**

- eCAL 5 提供官方 Python API（`ecal5` wheel），支持 pub/sub + monitoring。
- `ecal-foxglove-bridge` 已验证 eCAL 5 Python API 的可用性：`ecal_core.initialize()` → `mon_monitoring()` 轮询发现 topic → `subscriber.set_callback()` 接收消息。
- eCAL 支持共享内存传输（本机跨进程零拷贝）和网络传输（跨主机），性能远优于网络传输。
- 跨平台：eCAL 官方支持 Linux / Windows / macOS（macOS 支持有限，主要面向 Linux/Windows）。

**限制：**
- eCAL 的 macOS 支持不完整，建议 macOS 上用 ZMQ 或共享内存自研方案替代。
- 发布端需要预注册 topic 类型（schema 描述），不能像 ZMQ 那样"任意 topic 任意 payload"。

#### ✅ ZMQ 中间件（跨平台首选）

**结论：完全可行，项目已有 ZMQ 使用经验。**

- `tf2_zmq` 是完整的 TF2 库 + ZMQ 传输实现，已验证 ZMQ PUB/SUB 在此项目中的可用性。
- `ros2_proto_bridge/publisher.py` 已实现 `ZmqPublisher`（PUB socket + 多帧消息 [topic, payload]）。
- ZeroMQ 官方支持 Linux / macOS / Windows，无共享内存需求，API 简单。
- 性能：局域网内 PUB/SUB 吞吐量可达 ~10 GB/s，对于 SLAM 数据（LiDAR ~200KB/帧 + IMU ~50B）绰绰有余。

**限制：**
- ZMQ PUB/SUB 是 at-most-once 投递，消息可能被丢弃（高 HWM 时）。
- 无内置 topic 发现/监控（不像 eCAL 有 monitoring 层）。

#### ✅ WebSocket 中间件（可视化/远程）

**结论：完全可行，已有完整实现。**

- `foxglove-sdk` 提供 `WebSocketServer`（Rust）和 `foxglove-websocket`（Python），支持 Foxglove Studio 可视化。
- `mcap2ws.py` 已实现 WebSocket 发布端。
- 跨平台：纯网络协议，任何有 WebSocket 客户端的环境都可消费。

**适用场景**：远程监控、Foxglove 可视化、跨网络传输（非实时 SLAM）。

### 1.3 rosbridge-suite 的角色定位

**结论：不直接复用，但其协议设计有参考价值。**

rosbridge-suite 是 ROS 生态的"外部客户端接口"（JSON/CBOR over WebSocket），面向的是浏览器/Web 客户端，**不是数据源适配器**。它：
- 没有 protobuf 支持
- 绑定 ROS 2 rclpy，不能用于无 ROS 环境
- 设计目标是"让非 ROS 客户端订阅 ROS topic"，与我们的需求（读取 bag 文件 → protobuf → 中间件）方向相反

**但可借鉴：**
- 其 `OutgoingMessage` 缓存机制（惰性 JSON/CBOR 编码）可参考用于 protobuf 序列化缓存
- 其 `MultiPublisher` 多客户端共享单 Publisher 模式可参考用于 ZMQ 多订阅者场景

### 1.4 foxglove-sdk 的角色定位

**结论：选择性复用核心抽象，不整体引入。**

foxglove-sdk 是一个庞大的多语言 SDK（Rust 核心 + Python/C/C++/ROS 绑定），整体引入代价高。但以下部分值得借鉴或复用：

| 组件 | 复用方式 | 说明 |
|------|---------|------|
| `Context → Channel → Sink` 抽象 | **设计参考** | 我们的框架直接采用类似的 `Context → Topic → Backend` 分层 |
| `Encode` 协议（protobuf 默认） | **直接采用** | 消息编码统一走 protobuf |
| `foxglove-websocket` Python 包 | **可选依赖** | 用于 WebSocket 后端和 Foxglove Studio 可视化 |
| `McapWriter` | **可选复用** | 如果需要重新打包 MCAP 文件 |
| ROS 2 bridge | **不引入** | 我们不依赖 ROS 2 环境 |

**核心原则：复用设计思想和部分工具，不引入整个 SDK 依赖链。**

### 1.5 ecal-foxglove-bridge 的角色定位

**结论：直接复用核心模式，扩展为通用网关。**

`ecal-foxglove-bridge` 虽然只有 350 行且功能有限（仅 eCAL→Foxglove WS），但它验证了以下关键模式：

1. **`MonitoringListener` 可插拔数据源接口**（`on_new_topics` / `on_removed_topics`）——可直接抽象为我们的 `TopicDiscovery` 接口
2. **懒订阅模式**——发现 topic 时只广播元信息，用户真正需要时才建立订阅
3. **跨线程投递**（`asyncio.run_coroutine_threadsafe`）——eCAL/ZMQ 的 C 回调 → Python asyncio 的通用范式
4. **有界队列 + 丢包计数**——背压控制
5. **编码映射表**（`proto`↔`protobuf`, `base`↔`json`）——可扩展为多中间件映射

**直接复用：** 将 `ecal-foxglove-bridge` 的 `MonitoringListener` 抽象升级为框架的 `TopicDiscovery` 接口，eCAL 作为其中一个实现。

### 1.6 跨平台可行性总结

| 能力 | 跨平台程度 | 限制 |
|------|-----------|------|
| MCAP 读取 | ✅ 完全 | 纯 Python，无限制 |
| CDR 解析 | ✅ 完全 | 纯 Python，需逐类型实现 |
| Protobuf 序列化 | ✅ 完全 | Python/C++/Rust 均有官方实现 |
| ZMQ 中间件 | ✅ 完全 | Linux/macOS/Windows 官方支持 |
| eCAL 中间件 | ⚠️ 部分 | Linux/Windows 完整，macOS 有限 |
| WebSocket | ✅ 完全 | 纯网络协议 |
| Foxglove 可视化 | ✅ 完全 | 浏览器/客户端 |

**核心跨平台策略：ZMQ 作为默认中间件（全平台），eCAL 作为 Linux/Windows 上的高性能可选方案，WebSocket 作为远程/可视化方案。数据读取和转换层（Python）天然跨平台。**

---

## 2. 核心设计决策

### 2.1 架构原则

1. **数据源与中间件解耦**：读取层（MCAP/roswbag2 → CDR → Protobuf）和发布层（ZMQ/eCAL/WS）完全独立，通过统一消息总线连接。
2. **中间件可插拔**：通过 `Backend` 接口抽象，不同平台/场景选择不同后端，上层代码零改动。
3. **Python 为主，C++ 为辅**：数据读取和转换逻辑用 Python（跨平台、易开发）；高性能发布端（如 ZMQ 多订阅者、eCAL 共享内存）可用 C++ 实现，但核心必须保证纯 Python 可运行。
4. **零 ROS 依赖（核心路径）**：默认路径不依赖 rclpy/ROS 环境，通过纯 CDR 解析实现。ROS 环境下的增强路径（路径 B）作为可选插件。

### 2.2 技术选型

| 组件 | 选择 | 理由 |
|------|------|------|
| 语言 | Python 3.9+ | 跨平台、生态好、团队已有基础 |
| MCAP 读取 | `mcap` + `mcap_ros2` | 纯 Python，支持 CDR 解析 |
| Protobuf | `protobuf` (Python) + `grpcio-tools` (生成) | 标准实现 |
| 默认中间件 | ZMQ (PUB/SUB) | 跨平台、性能足够、无共享内存需求 |
| 高性能中间件 | eCAL 5 | Linux/Windows 共享内存传输 |
| 远程中间件 | WebSocket | Foxglove 可视化、远程监控 |
| 进程管理 | `asyncio` + 线程池 | eCAL/ZMQ 回调线程 → asyncio 统一 |
| 配置 | YAML | 与项目现有 SLAM 配置一致 |

---

## 3. 总体架构

```
┌─────────────────────────────────────────────────────────────────────┐
│                        用户层 (CLI / 库 API)                        │
│  datatools read <bag.mcap> --backend zmq --topics /imu,/lidar     │
└──────────────────────────────┬──────────────────────────────────────┘
                               │
┌──────────────────────────────▼──────────────────────────────────────┐
│                     框架核心 (data_bridge)                           │
│                                                                      │
│  ┌──────────────────┐    ┌──────────────────┐    ┌──────────────┐  │
│  │  DataSource      │───▶│  Transform       │───▶│  Backend     │  │
│  │  (读取层)         │    │  (转换层)         │    │  (发布层)    │  │
│  │                  │    │                  │    │              │  │
│  │ • McapSource     │    │ • CdrParser     │    │ • ZmqBackend │  │
│  │ • RosbagSource   │    │ • ProtoConverter│    │ • EcalBackend│  │
│  │ • LiveSource     │    │ • SchemaResolver│    │ • WsBackend  │  │
│  │                  │    │ • TopicMapper   │    │              │  │
│  └────────┬─────────┘    └────────┬─────────┘    └──────┬───────┘  │
│           │                       │                      │          │
│           ▼                       ▼                      ▼          │
│  ┌─────────────────────────────────────────────────────────────┐    │
│  │              统一消息总线 (内部)                             │    │
│  │  Message {topic, schema, timestamp, payload: bytes}         │    │
│  └─────────────────────────────────────────────────────────────┘    │
│                                                                      │
│  ┌─────────────────────────────────────────────────────────────┐    │
│  │  控制层                                                      │    │
│  │  • Context (生命周期管理)   • TopicDiscovery (topic 发现)  │    │
│  │  • PlaybackControl (倍速/暂停/seek)  • Monitoring (状态)   │    │
│  └─────────────────────────────────────────────────────────────┘    │
└──────────────────────────────────────────────────────────────────────┘
                               │
                    ┌──────────┼──────────┐
                    ▼          ▼          ▼
              ┌────────┐ ┌────────┐ ┌──────────┐
              │  ZMQ   │ │ eCAL   │ │ WebSocket│
              │ PUB/SUB│ │ pub/sh │ │ server   │
              └───┬────┘ └───┬────┘ └────┬─────┘
                  │          │            │
                  ▼          ▼            ▼
             ┌──────────────────────────────────┐
             │  消费端 (SLAM / 导航 / 可视化)     │
             │  • ZMQ SUB socket                │
             │  • eCAL subscriber               │
             │  • WebSocket client / Foxglove   │
             └──────────────────────────────────┘
```

### 3.1 数据流详解

```
MCAP 文件
    │
    ▼
McapSource.iter_messages()
    │  yield (schema, channel, message)
    ▼
CdrParser.parse(channel, message)
    │  按 schema_name 路由到对应的 CDR 解析器
    │  返回 (proto_cls, filled_proto_msg)
    ▼
ProtoConverter.convert(ros2_msg)  [可选，若 CDR 直接产出 proto 则跳过]
    │  SerializeToString()
    ▼
Message {topic, schema_desc, timestamp_ns, payload: bytes}
    │
    ▼
Backend.publish(topic, payload, timestamp_ns)
    │
    ├── ZmqBackend:    send_multipart([topic.encode(), payload])
    ├── EcalBackend:   publisher.send(payload, timestamp_ns)
    └── WsBackend:     server.send_message(channel_id, timestamp_ns, payload)
```

---

## 4. 模块详细设计

### 4.1 DataSource（读取层）

```python
class DataSource(ABC):
    """数据源抽象基类。"""

    @abstractmethod
    def discover(self) -> List[TopicInfo]:
        """发现所有 topic 及其 schema 信息。"""
        ...

    @abstractmethod
    def iter_messages(
        self,
        topic_filter: Optional[Set[str]] = None,
        start_time: Optional[int] = None,
        end_time: Optional[int] = None,
    ) -> Iterator[RawMessage]:
        """
        迭代读取消息。
        
        Args:
            topic_filter: 可选 topic 名称集合，None 表示全部
            start_time:   可选起始时间 (ns)
            end_time:     可选结束时间 (ns)
        Yields:
            RawMessage {topic, schema_name, timestamp_ns, data: bytes}
        """
        ...

    def close(self) -> None:
        """释放资源。"""
        ...
```

**McapSource 实现要点：**
- 使用 `mcap.reader.make_reader` 打开文件
- 第一遍 `iter_messages` 收集 topic→schema 映射（用于 `discover()`）
- 第二遍按 topic 过滤 + 时间窗口读取
- `RawMessage` 是简单 namedtuple，不做任何解析

**RosbagSource 实现要点：**
- 识别 rosbag2 文件的实际容器格式（MCAP / SQLite / 自定义）
- MCAP 容器：直接用 McapSource
- 旧版 SQLite 容器：通过 `rosbag2` Python API 读取（需要 ROS 环境，可选）
- 自动嗅探文件头判断容器类型

**LiveSource（预留）：**
- 从 eCAL / ZMQ 实时订阅（不是从文件读）
- 接口与文件源一致，方便切换回放/实时

### 4.2 Transform（转换层）

```python
class TopicConverter(ABC):
    """
    将 RawMessage (CDR 字节) 转换为 Protobuf 字节。
    每个 ROS2 消息类型实现一个 converter。
    """

    @abstractmethod
    def can_convert(self, schema_name: str) -> bool:
        ...

    @abstractmethod
    def convert(self, raw: RawMessage) -> ConvertedMessage:
        """
        Returns:
            ConvertedMessage {
                topic: str,
                proto_payload: bytes,
                schema_descriptor: str,   # 用于消费端注册 schema
                timestamp_ns: int,
            }
        """
        ...
```

**CDR → Protobuf 的两种路径：**

| 路径 | 适用场景 | 实现 |
|------|---------|------|
| **直接 CDR 解析**（路径 A） | 无 ROS 环境，跨平台 | 为每种消息类型写一个 `CdrParser`，逐字段读取 CDR → 填充 proto |
| **ROS2 msg → Proto**（路径 B） | 有 ROS 环境 | `mcap_ros2.extractor` 生成 ROS2 msg → `MsgConverter`（已有）→ proto |

**已有 CDR 解析器（路径 A）：**
- `parse_cdr_pointcloud2_v2` → `LidarFrame`
- `parse_cdr_imu` → `ImuData`

**需要补充的常见类型（优先级排序）：**

| 消息类型 | proto 目标 | 优先级 | 说明 |
|----------|-----------|--------|-----|
| `sensor_msgs/Imu` | `ImuData` | P0 | 已有 |
| `sensor_msgs/PointCloud2` | `LidarFrame` | P0 | 已有 |
| `nav_msgs/Odometry` | `Odometry` | P1 | 定位/导航必需 |
| `geometry_msgs/PoseWithCovariance` | 同上 | P1 | 定位输出 |
| `geometry_msgs/TwistWithCovariance` | 同上 | P1 | 速度 |
| `nav_msgs/Path` | `Path` | P2 | 导航路径 |
| `sensor_msgs/LaserScan` | `LaserScan` | P2 | 激光雷达 |
| `sensor_msgs/CameraInfo` | `CameraInfo` | P3 | 相机内参 |

每个新类型只需：
1. 在 proto 中定义对应的 message（如果还没有）
2. 写一个 `CdrParser` 类（约 50-100 行，参照 PointCloud2/Imu 的模式）
3. 注册到 `ConverterRegistry`

**ConverterRegistry：**
```python
class ConverterRegistry:
    """根据 schema_name 路由到对应的 TopicConverter。"""

    def __init__(self):
        self._converters: List[TopicConverter] = []

    def register(self, converter: TopicConverter) -> None:
        self._converters.append(converter)

    def convert(self, raw: RawMessage) -> Optional[ConvertedMessage]:
        for c in self._converters:
            if c.can_convert(raw.schema_name):
                return c.convert(raw)
        return None  # 未知类型，透传或丢弃

    def auto_register_standard_types(self, proto_dir: str) -> None:
        """扫描 proto 目录，为已知类型自动注册标准 CDR 解析器。"""
        ...
```

### 4.3 Backend（发布层）

```python
class Backend(ABC):
    """中间件发布端抽象。"""

    @abstractmethod
    def start(self) -> None: ...

    @abstractmethod
    def stop(self) -> None: ...

    @abstractmethod
    def advertise(self, topic: str, schema_desc: str) -> ChannelId:
        """注册一个 topic + schema，返回 channel id。"""
        ...

    @abstractmethod
    def publish(self, channel_id: ChannelId, payload: bytes, timestamp_ns: int) -> None: ...

    @abstractmethod
    def is_healthy(self) -> bool: ...
```

#### 4.3.1 ZmqBackend

```python
class ZmqBackend(Backend):
    """
    ZMQ PUB/SUB 后端。
    
    多帧消息格式：
      Frame 0: topic_name (UTF-8)
      Frame 1: [1 byte schema_version] + [protobuf payload]
    
    订阅端 (SLAM/导航) 用 SUB socket + topic filter。
    """

    def __init__(self, bind_addr="tcp://*:5555", hwm=10000, ipc=False):
        self._ctx = zmq.Context()
        self._pub: Optional[zmq.Socket] = None
        self._bind_addr = bind_addr
        self._hwm = hwm
        self._ipc = ipc  # True 时用 ipc:// 共享内存（Linux/Windows）
        self._channels: Dict[ChannelId, str] = {}  # id → topic
        self._counter = 0

    def start(self):
        self._pub = self._ctx.socket(zmq.PUB)
        self._pub.set_hwm(self._hwm)
        addr = self._bind_addr
        if self._ipc:
            addr = "ipc:///tmp/data_bridge_pub.ipc"
        self._pub.bind(addr)

    def advertise(self, topic, schema_desc):
        self._counter += 1
        self._channels[self._counter] = topic
        return self._counter

    def publish(self, channel_id, payload, timestamp_ns):
        topic = self._channels.get(channel_id, "")
        self._pub.send_multipart([topic.encode('utf-8'), payload])
```

**IPC 共享内存增强（Linux/Windows）：**
- 使用 ZMQ 的 `ipc://` 传输而非 `tcp://`，同机进程间走 Unix Domain Socket / Windows Named Pipe
- 性能比 TCP loopback 好 30-50%，且无端口冲突
- macOS 不支持 `ipc://`，自动 fallback 到 `tcp://`

#### 4.3.2 EcalBackend

```python
class EcalBackend(Backend):
    """
    eCAL 5 后端。
    
    使用 eCAL 的共享内存传输（本机跨进程零拷贝）或网络传输（跨主机）。
    
    Topic 命名约定（与 eCAL 生态一致）：
      类型: "proto:MyMessageType"
      编码: "proto" (protobuf) / "base" (std::string)
    """

    def __init__(self, process_name="data_bridge", ipc=True):
        import ecal.core as ecal
        ecal.initialize(sys.argv, process_name)
        ecal.mon_initialize()
        self._ecal = ecal
        self._publishers: Dict[ChannelId, Any] = {}
        self._counter = 0

    def advertise(self, topic, schema_desc):
        # eCAL 要求 topic 名和类型分开
        # 我们的 topic 已编码了类型信息，这里简化：
        # 用 topic 名作为 eCAL topic 名，类型固定为 "proto:{type_name}"
        ecal_topic = f"proto:{topic.lstrip('/')}"
        pub = self._ecal.publisher(ecal_topic, "proto")
        self._counter += 1
        self._publishers[self._counter] = (pub, ecal_topic)
        return self._counter

    def publish(self, channel_id, payload, timestamp_ns):
        pub, _ = self._publishers[channel_id]
        pub.send(payload)
```

**eCAL 后端限制：**
- macOS 支持有限（eCAL 官方主要面向 Linux/Windows）
- 需要在 `advertise` 时指定 topic 类型，不能像 ZMQ 那样"动态"
- 建议 eCAL 后端只用于已预定义的 topic 集合

#### 4.3.3 WsBackend（Foxglove 可视化）

```python
class WsBackend(Backend):
    """
    WebSocket 后端，兼容 Foxglove Studio。
    
    直接复用 foxglove-websocket 包的 FoxgloveServer。
    """

    def __init__(self, host="0.0.0.0", port=8765):
        from foxglove_websocket.server import FoxgloveServer
        self._server = FoxgloveServer(host, port, supported_encodings=["protobuf"])
        self._channel_ids: Dict[ChannelId, int] = {}
        self._counter = 0

    def advertise(self, topic, schema_desc):
        # Foxglove channel 需要 schema (base64 FileDescriptorSet)
        self._counter += 1
        cid = self._server.add_channel(
            ChannelWithoutId(
                topic=topic,
                schema=schema_desc,  # base64 编码的 FileDescriptorSet
                encoding="protobuf",
            )
        )
        self._channel_ids[self._counter] = cid
        return self._counter

    def publish(self, channel_id, payload, timestamp_ns):
        fid = self._channel_ids[channel_id]
        self._server.send_message(fid, timestamp_ns, payload)
```

### 4.4 控制层

```python
class Context:
    """
    顶层控制器，管理 DataSource + Backend 的生命周期。
    
    类比 foxglove-sdk 的 Context → Channel → Sink 模型：
      Context  ← 我们的 Context
      Channel  ← topic 在 Backend 中注册的句柄
      Sink     ← 我们的 Backend
    """

    def __init__(self, config: Config):
        self._config = config
        self._backend = BackendFactory.create(config.backend)
        self._source: Optional[DataSource] = None
        self._registry = ConverterRegistry()
        self._playback_ctrl = PlaybackControl()

    def run(self, stop_event: Optional[asyncio.Event] = None) -> None:
        """
        主循环：
        1. 打开数据源，discover topics
        2. 对每个 topic，advertise 到 backend
        3. 迭代消息，转换，发布
        4. 支持 pause/resume/seek（通过 PlaybackControl）
        """
        ...

    def stop(self) -> None:
        self._backend.stop()
        if self._source:
            self._source.close()
```

**PlaybackControl（回放控制）：**
```python
class PlaybackControl:
    """
    控制回放速度、暂停/恢复、seek。
    
    实现方式：
    - speed: 消息迭代时按 speed 倍速跳过/延时
    - pause: 事件等待
    - seek_to(timestamp_ns): 重置迭代器到目标时间（需要数据源支持随机访问）
    """
    speed: float = 1.0
    paused: bool = False
    _pause_event: asyncio.Event

    def request_seek(self, timestamp_ns: int) -> None: ...
```

### 4.5 TopicDiscovery（Topic 发现，参考 ecal-foxglove-bridge）

```python
class TopicDiscovery(ABC):
    """
    可插拔的 topic 发现接口（继承自 ecal-foxglove-bridge 的 MonitoringListener）。
    
    不同数据源有不同的发现机制：
    - 文件源：一次性 discover（从 MCAP 索引读取）
    - eCAL 源：轮询 monitoring 层
    - ZMQ 源：无内置发现，需要外部元信息
    """

    @abstractmethod
    async def on_new_topics(self, topics: List[TopicInfo]) -> None: ...

    @abstractmethod
    async def on_removed_topics(self, topics: List[TopicInfo]) -> None: ...
```

**eCAL 实现（从 ecal-foxglove-bridge 直接复用）：**
```python
class EcalTopicDiscovery(TopicDiscovery):
    """eCAL monitoring 轮询实现，直接参考 ecal-foxglove-bridge 的 Monitoring 类。"""
    ...
```

---

## 5. 跨平台中间件策略

### 5.1 平台矩阵

| 平台 | 默认后端 | 可选后端 | 说明 |
|------|---------|---------|------|
| Linux x86_64 | ZMQ (tcp/ipc) | eCAL (SHM+net) | 全功能，eCAL 共享内存最优 |
| Linux ARM (Jetson) | ZMQ (tcp) | eCAL | eCAL 支持 ARM64 |
| macOS | ZMQ (tcp) | WebSocket | eCAL 有限支持，不推荐 |
| Windows x86_64 | ZMQ (tcp+named pipe) | eCAL (SHM+net) | eCAL Windows 版支持共享内存 |

### 5.2 自动选择逻辑

```python
def select_default_backend(platform: str, config: Config) -> str:
    if config.backend != "auto":
        return config.backend
    if platform == "linux" and config.prefer_ipc:
        return "ecal"
    elif platform in ("macos", "windows"):
        return "zmq"
    else:
        return "zmq"
```

### 5.3 中间件对比

| 维度 | ZMQ | eCAL | WebSocket |
|------|-----|------|-----------|
| **延迟 (本机)** | ~50μs (IPC) | ~1μs (SHM) | ~1ms |
| **吞吐量** | ~10 GB/s | ~20 GB/s (SHM) | ~500 MB/s |
| **跨主机** | ✅ TCP | ✅ TCP+UDP | ✅ TCP+TLS |
| **Topic 发现** | ❌ 需外部 | ✅ monitoring | ❌ 需外部 |
| **macOS 支持** | ✅ 完整 | ⚠️ 有限 | ✅ 完整 |
| **SLAM 实时性** | ✅ 满足 | ✅ 最优 | ❌ 不适合实时 |
| **Foxglove 可视化** | ❌ 需额外适配 | ❌ 需额外适配 | ✅ 原生 |
| **共享内存** | ✅ IPC (Uds) | ✅ SHM (零拷贝) | ❌ |
| **多语言支持** | Python/C++/Rust | C++/Python/Java | 所有 Web 语言 |

**结论：ZMQ 作为跨平台默认，eCAL 作为高性能可选，WebSocket 作为可视化/远程补充。三者可以同时启用（多 Backend 实例）。**

---

## 6. 数据流与协议

### 6.1 统一内部消息格式

```python
@dataclass
class Message:
    topic: str                # 如 "/sensor_msgs/Imu"
    schema_desc: str          # base64 编码的 FileDescriptorSet (可选)
    timestamp_ns: int         # 消息原始时间戳 (纳秒)
    payload: bytes            # protobuf 序列化后的二进制
    seq: int                  # 序列号（用于丢包检测）
```

### 6.2 各后端线上格式

**ZMQ 多帧：**
```
Frame 0: topic_name (UTF-8, 如 "/sensor_msgs/Imu")
Frame 1: [1B schema_ver] + [protobuf payload]
```

**eCAL：**
```
topic 名: "proto:Imu" (由 advertise 时指定)
payload: 直接是 protobuf 二进制 (eCAL 自动管理传输)
timestamp: 由 eCAL 记录 (publish 时可指定)
```

**WebSocket (Foxglove 协议 v1)：**
```
首帧: 文本 JSON {"topic": "/Imu", "schema": "<base64>", "encoding": "protobuf"}
后续: 二进制帧 = [8B timestamp_ns] + [protobuf payload]
```

### 6.3 消费端 (SLAM/导航) 接入方式

**ZMQ 消费端（推荐，跨平台）：**
```cpp
// C++ 消费端 (SLAM 算法直接接入)
zmq::context_t ctx;
zmq::socket_t sub(ctx, zmq::socket_type::sub);
sub.connect("tcp://localhost:5555");
sub.set(zmq::sockopt::subscribe, "/sensor_msgs/Imu");
// 或 eCAL 消费端
ecal::subscriber("proto:Imu");
```

```python
# Python 消费端 (导航算法)
sub = ctx.socket(zmq.SUB)
sub.connect("tcp://localhost:5555")
sub.setsockopt_string(zmq.SUBSCRIBE, "nav_msgs")  # 前缀过滤
topic, payload = sub.recv_multipart()
proto_cls = get_proto_class_for_topic(topic)
msg = proto_cls()
msg.ParseFromString(payload)
```

### 6.4 时间戳一致性

```
┌──────────┐    ┌──────────┐    ┌──────────────────┐
│  MCAP    │    │  转换层  │    │  中间件          │
│ timestamp │──▶│ 保留原始 │──▶│  透传 timestamp  │
│ (ns)      │    │  ns 不变 │    │  (不重新打戳)   │
└──────────┘    └──────────┘    └──────────────────┘
     │                                      │
     │  消息原始时间 (录制时)               │  消费端用于同步
     │                                      ▼
     └──────────── 回放倍速只影响发送间隔，不影响消息内时间戳
```

**关键原则：消息内的 timestamp 永远保留录制时的原始值，不随回放倍速变化。消费端 SLAM 算法依赖原始时间戳做传感器同步。**

---

## 7. 代码目录结构

```
data_tools/
│
├── datatools/                          # 主包 (Python)
│   ├── __init__.py
│   ├── cli.py                          # CLI 入口 (argparse/click)
│   ├── config.py                       # YAML 配置加载
│   ├── context.py                      # 顶层 Context 控制器
│   │
│   ├── source/                         # ── 读取层 ──
│   │   ├── __init__.py
│   │   ├── base.py                     #   DataSource ABC, RawMessage
│   │   ├── mcap_source.py              #   McapSource (MCAP 文件)
│   │   ├── rosbag_source.py            #   RosbagSource (自动嗅探容器)
│   │   └── live_source.py              #   LiveSource (eCAL/ZMQ 实时, 预留)
│   │
│   ├── transform/                      # ── 转换层 ──
│   │   ├── __init__.py
│   │   ├── base.py                     #   TopicConverter ABC, ConvertedMessage
│   │   ├── registry.py                 #   ConverterRegistry
│   │   ├── cdr_parser.py              #   通用 CDR 解析器 (PointCloud2, Imu)
│   │   ├── converters/
│   │   │   ├── __init__.py
│   │   │   ├── pointcloud2.py          #   PointCloud2 → LidarFrame
│   │   │   ├── imu.py                  #   Imu → ImuData
│   │   │   ├── odometry.py            #   Odometry → Odometry proto (P1)
│   │   │   ├── path.py                #   Path → Path proto (P2)
│   │   │   └── laser_scan.py          #   LaserScan → LaserScan proto (P2)
│   │   └── ros2_converter.py           #   ROS2 msg → Proto (路径 B, 需 ROS)
│   │
│   ├── backend/                        # ── 发布层 ──
│   │   ├── __init__.py
│   │   ├── base.py                     #   Backend ABC, ChannelId
│   │   ├── factory.py                  #   BackendFactory (根据 config 创建)
│   │   ├── zmq_backend.py              #   ZmqBackend (PUB/SUB, tcp+ipc)
│   │   ├── ecal_backend.py             #   EcalBackend (共享内存)
│   │   ├── ws_backend.py               #   WsBackend (Foxglove WebSocket)
│   │   └── multiplex_backend.py        #   多后端同时发布 (可选)
│   │
│   ├── control/                        # ── 控制层 ──
│   │   ├── __init__.py
│   │   ├── playback.py                 #   PlaybackControl (倍速/暂停/seek)
│   │   ├── discovery.py               #   TopicDiscovery (可插拔 topic 发现)
│   │   └── monitor.py                 #   运行监控 (吞吐/延迟/丢包统计)
│   │
│   ├── proto/                          # ── Protobuf 定义 ──
│   │   ├── CMakeLists.txt
│   │   ├── standalone_odometry/        #   (已有) LidarImuData.proto
│   │   ├── fast_lio/                  #   (已有) Frame.proto, Pose6D.proto
│   │   ├── sensor_msgs/               #   (新增) 补充 proto 定义
│   │   │   ├── Imu.proto
│   │   │   ├── PointCloud2.proto
│   │   │   ├── Odometry.proto
│   │   │   └── LaserScan.proto
│   │   ├── geometry_msgs/             #   (已有) Pose, Twist, Quaternion...
│   │   ├── nav_msgs/                  #   (已有) Odometry, Path...
│   │   └── generate.py               #   批量生成 C++/Python proto 的脚本
│   │
│   └── tests/                          # ── 测试 ──
│       ├── test_cdr_parser.py
│       ├── test_zmq_backend.py
│       ├── test_e2e_mcap_to_zmq.py
│       └── fixtures/                  #   小型 MCAP 测试数据
│
├── ecal-foxglove-bridge/              # (已有, 参考模式)
├── standalone_odometry/                # (已有, C++ SLAM 消费端)
├── tf2_zmq/                           # (已有, ZMQ 传输参考)
├── mcap2ws.py                        # (已有, 将被 datatools 取代)
├── ros2_proto_bridge/                # (已有, 转换参考)
│
└── datatools_cli.py                    # CLI 入口: python -m datatools ...
```

---

## 8. 关键接口定义 (Python)

### 8.1 核心数据类

```python
# datatools/source/base.py
from dataclasses import dataclass
from typing import Iterator, Optional, Set, List, NamedTuple, Dict, Any

class RawMessage(NamedTuple):
    topic: str                # "/sensor_msgs/Imu"
    schema_name: str          # "sensor_msgs/msg/Imu" (MCAP schema)
    timestamp_ns: int         # 消息时间戳 (纳秒)
    data: bytes               # CDR 序列化二进制

class TopicInfo(NamedTuple):
    name: str                 # "/sensor_msgs/Imu"
    schema_name: str          # "sensor_msgs/msg/Imu"
    schema_encoding: str      # "ros2msg" / "protobuf" / "cdr"
    message_count: int

@dataclass
class SourceConfig:
    path: str                  # MCAP/roswbag2 文件路径
    topic_filter: Optional[Set[str]] = None
    start_time_ns: Optional[int] = None
    end_time_ns: Optional[int] = None
    max_frames: int = -1       # 限制帧数 (-1 = 全部)

# datatools/transform/base.py
class ConvertedMessage(NamedTuple):
    topic: str
    payload: bytes            # protobuf 二进制
    timestamp_ns: int
    schema_desc: Optional[str] = None  # base64 FileDescriptorSet

class TopicConverter(ABC):
    @abstractmethod
    def can_convert(self, schema_name: str) -> bool: ...
    
    @abstractmethod
    def convert(self, raw: RawMessage) -> Optional[ConvertedMessage]: ...

# datatools/backend/base.py
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Dict, Optional

@dataclass
class BackendConfig:
    name: str                 # "zmq" / "ecal" / "ws"
    # ZMQ specific
    zmq_bind_addr: str = "tcp://*:5555"
    zmq_hwm: int = 10000
    zmq_ipc: bool = False     # 用 ipc:// 共享内存 (Linux/Windows)
    # eCAL specific
    ecal_process_name: str = "data_bridge"
    ecal_ipc: bool = True
    # WS specific
    ws_host: str = "0.0.0.0"
    ws_port: int = 8765

class Backend(ABC):
    @abstractmethod
    def start(self) -> None: ...
    @abstractmethod
    def stop(self) -> None: ...
    @abstractmethod
    def advertise(self, topic: str, schema_desc: str = "") -> int: ...
    @abstractmethod
    def publish(self, channel_id: int, payload: bytes, timestamp_ns: int) -> None: ...
    @abstractmethod
    def is_healthy(self) -> bool: ...
    @property
    @abstractmethod
    def name(self) -> str: ...
```

### 8.2 Context 控制器（主 API）

```python
# datatools/context.py
import asyncio
from typing import Optional

class Context:
    """
    顶层 API: 一行启动整个流水线。
    
    用法:
        ctx = Context.from_yaml("config.yaml")
        ctx.run()              # 阻塞运行直到数据读完或 Ctrl-C
    """

    @classmethod
    def from_yaml(cls, path: str) -> "Context": ...
    @classmethod
    def from_config(cls, config: Config) -> "Context": ...

    def discover_topics(self) -> List[TopicInfo]: ...
    def run(self, stop_event: Optional[asyncio.Event] = None) -> None: ...
    def stop(self) -> None: ...
    @property
    def backend(self) -> Backend: ...
    @property
    def stats(self) -> RunStats: ...  # 消息计数、吞吐、延迟、丢包
```

### 8.3 CLI 命令

```bash
# 1. 列出 MCAP 文件中的 topic
python -m datatools list /path/to/data.mcap

# 2. 启动 ZMQ 发布 (默认)
python -m datatools serve /path/to/data.mcap --backend zmq --topics /imu,/lidar

# 3. 启动 eCAL 发布 (高性能)
python -m datatools serve /path/to/data.mcap --backend ecal --ipc

# 4. 启动 Foxglove WebSocket 发布 (可视化)
python -m datatools serve /path/to/data.mcap --backend ws --port 8765

# 5. 同时发布到多个后端
python -m datatools serve /path/to/data.mcap --backend zmq,ws

# 6. 倍速回放
python -m datatools serve /path/to/data.mcap --speed 2.0

# 7. 时间窗口回放
python -m datatools serve /path/to/data.mcap --start 100.0 --end 200.0
```

---

## 9. 关键接口定义 (C++)

> C++ 侧主要用于 SLAM/导航算法消费端，以及高性能 eCAL 场景。

```cpp
// datatools/consumer/include/datatools/consumer.h

namespace datatools {

class MessageConsumer {
public:
    struct Config {
        std::string backend = "zmq";        // "zmq" / "ecal"
        std::string connect_addr = "tcp://localhost:5555";
        std::vector<std::string> topics;     // 订阅的 topic 列表
        int hwm = 1000;
    };

    explicit MessageConsumer(const Config& cfg);
    ~MessageConsumer();

    // 非阻塞接收一条消息
    bool tryReceive(std::string& topic, std::vector<uint8_t>& payload,
                    int64_t& timestamp_ns);
    
    // 阻塞接收
    void receive(std::string& topic, std::vector<uint8_t>& payload,
                 int64_t& timestamp_ns, int timeout_ms = -1);
    
    // 注册消息回调 (异步)
    void onMessage(std::function<void(const std::string&,
                                      const std::vector<uint8_t>&,
                                      int64_t)> handler);
    
    void start();
    void stop();
};

// Protobuf 辅助: 按 topic 名查找 proto class
template <typename T>
void parseFromTopic(const std::string& topic, const std::vector<uint8_t>& data, T& msg);

} // namespace datatools
```

**C++ 消费端典型用法（SLAM 算法）：**
```cpp
#include <datatools/consumer.h>

int main() {
    datatools::MessageConsumer::Config cfg;
    cfg.backend = "zmq";
    cfg.connect_addr = "tcp://localhost:5555";
    cfg.topics = {"/sensor_msgs/Imu", "/sensor_msgs/PointCloud2"};
    
    datatools::MessageConsumer consumer(cfg);
    consumer.onMessage([](const std::string& topic,
                          const std::vector<uint8_t>& data,
                          int64_t ts) {
        if (topic == "/sensor_msgs/Imu") {
            ImuData imu;
            imu.ParseFromArray(data.data(), data.size());
            slam->feedImu(imu);
        } else if (topic == "/sensor_msgs/PointCloud2") {
            LidarFrame frame;
            frame.ParseFromArray(data.data(), data.size());
            slam->feedLidar(frame);
        }
    });
    
    consumer.start();
    // SLAM 主循环...
}
```

---

## 10. 依赖与构建

### 10.1 Python 依赖

```toml
# pyproject.toml
[project]
name = "datatools"
requires-python = ">=3.9"
dependencies = [
    "mcap>=0.8",
    "mcap-ros2-support>=0.4",
    "protobuf>=4.0",
    "pyzmq>=25.0",
    "numpy>=1.21",
    "pyyaml>=5.0",
    "click>=8.0",
]

[project.optional-dependencies]
ecal = ["ecal5>=5.0"]
ws = ["foxglove-websocket>=0.1.1"]
all = ["ecal5>=5.0", "foxglove-websocket>=0.1.1"]

[project.scripts]
datatools = "datatools.cli:main"
```

### 10.2 C++ 依赖（消费端库，可选）

| 依赖 | 版本 | 用途 |
|------|------|------|
| Protobuf | ≥ 3.15 | 消息解析 |
| ZeroMQ | ≥ 4.3 | ZMQ 订阅 |
| eCAL | ≥ 5.0 | eCAL 订阅 (可选) |
| CMake | ≥ 3.16 | 构建 |

### 10.3 构建命令

```bash
# Python 包 (开发模式)
pip install -e ".[all]"

# 生成 Protobuf 代码 (Python + C++)
python datatools/proto/generate.py

# C++ 消费端库
cd datatools/cpp
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

---

## 11. 渐进式实施计划

### Phase 1: 核心骨架 (1 周)

- [ ] 搭建 `datatools` Python 包结构
- [ ] 实现 `DataSource` ABC + `McapSource`
- [ ] 实现 `Backend` ABC + `ZmqBackend` (TCP)
- [ ] 实现 `Context` 控制器（主循环）
- [ ] 复用已有 PointCloud2 / Imu CDR 解析器 → 注册到 `ConverterRegistry`
- [ ] CLI 基本命令: `list` / `serve`
- [ ] 端到端测试: MCAP → ZMQ → Python 消费

**交付物**: 可用的 `datatools serve data.mcap --backend zmq` 命令

### Phase 2: 转换层扩展 (1 周)

- [ ] 补充 CDR 解析器: Odometry, PoseWithCovariance, TwistWithCovariance
- [ ] 补充 proto 定义: sensor_msgs/Imu, sensor_msgs/PointCloud2 (独立 proto, 不依赖 ROS 包名)
- [ ] 路径 B 增强: `Ros2Converter`（需要 ROS 环境时，走 mcap_ros2.extractor + MsgConverter）
- [ ] `ConverterRegistry.auto_register()` 自动发现已知类型
- [ ] 单元测试覆盖每种 CDR 解析器

**交付物**: 支持 5+ 常见 ROS2 消息类型，SLAM 导航可用

### Phase 3: 多后端 + 回放控制 (1 周)

- [ ] `EcalBackend`（Linux/Windows，共享内存）
- [ ] `WsBackend`（Foxglove WebSocket）
- [ ] `MultiplexBackend`（同时发布到多个后端）
- [ ] `PlaybackControl`：倍速 (0.5x-100x)、暂停/恢复、seek
- [ ] 自动后端选择 (platform detection)
- [ ] 多后端 C++ 消费端库 (`MessageConsumer`)

**交付物**: 3 种中间件后端 + 回放控制 + C++ 消费端

### Phase 4: 生产化 (1 周)

- [ ] `TopicDiscovery` 可插拔接口（eCAL monitoring 实现）
- [ ] 运行监控 (吞吐/延迟/丢包指标)
- [ ] 性能优化 (asyncio + 线程池、有界队列背压、零拷贝 CDR 解析)
- [ ] Docker 化 (Linux 部署)
- [ ] 文档 + 示例 (SLAM/导航接入指南)
- [ ] 完整端到端测试 (ZF0701.mcap → eCAL → C++ SLAM)

**交付物**: 生产级跨平台数据桥接框架

---

## 12. 风险与缓解

| 风险 | 影响 | 缓解措施 |
|------|------|---------|
| **CDR 解析器覆盖不全** | 部分消息类型无法转换 | 路径 B (ROS 环境) 兜底；通用 CDR 解析器按优先级逐步补充 |
| **eCAL macOS 支持不完善** | macOS 无法用 eCAL | macOS 默认 fallback 到 ZMQ IPC (Unix Domain Socket) |
| **ZMQ PUB/SUB 丢消息** | 实时 SLAM 丢帧 | 提高 HWM + 有界队列背压 + 消费端 seq 检测丢包；关键场景用 eCAL |
| **Protobuf schema 版本不一致** | 消费端解析失败 | 消息内带 1 字节 schema_version 前缀；消费端按版本分发解析 |
| **MCAP 文件过大 (GB 级)** | 内存占用高 | 流式迭代（`iter_messages` 按需加载 chunk，不全量读入内存） |
| **跨平台构建复杂性** | 开发/部署困难 | Python 核心 + C++ 可选消费端；Python 侧无 C 扩展 |
| **eCAL 共享内存安全** | 进程间数据竞争 | eCAL 官方有成熟的共享内存管理；ZMQ IPC 作为备选 |

### 12.1 性能估算

基于已有测试数据（969MB MCAP, 2003 帧 LiDAR + 40064 IMU）：

| 阶段 | 耗时 (估算) | 瓶颈 |
|------|------------|------|
| MCAP 读取 (流式) | ~30s | I/O |
| CDR 解析 + Proto 转换 | ~20s | CPU (Python) |
| ZMQ PUB 发布 | ~5s | 网络 (TCP loopback) |
| eCAL 发布 | ~2s | 共享内存 |
| **总计 (ZMQ)** | **~55s / 2000 帧** | Python 解析 |

> 对于 10Hz LiDAR + 100Hz IMU 的实时 SLAM 场景，Python 端在 4 核机器上可以处理 ~10Hz 全消息流（IMU 降采样到 20Hz 也够用）。如需更高性能，可将 CDR 解析层用 C++ 实现（`datatools-cpp` 库）。

---

## 附录 A: 与现有代码的映射

| 现有代码 | 在新框架中的角色 |
|---------|----------------|
| `mcap2ws.py` | **被取代**，其 CDR 解析逻辑迁移到 `datatools/transform/cdr_parser.py` |
| `ros2_proto_bridge/converter.py` | **被复用**，路径 B 的 `Ros2Converter` 直接引用 `MsgConverter` |
| `ros2_proto_bridge/publisher.py` | **被取代**，`ZmqBackend` 是其增强版（支持多 topic、schema、timestamp） |
| `ecal-foxglove-bridge/` | **参考模式**，`EcalTopicDiscovery` 和 `WsBackend` 借鉴其设计 |
| `standalone_odometry/ws_interface.cc` | **成为消费端示例**，接入 C++ `MessageConsumer` |
| `tf2_zmq/` | **参考**，证明 ZMQ 在此项目中的可行性 |
| `proto/` (1708 文件) | **被复用**，`datatools/proto/generate.py` 管理这些 proto 定义 |

---

## 附录 B: 消费端快速接入指南

### B.1 C++ SLAM 算法接入 (ZMQ)

```cpp
#include <datatools/consumer.h>
#include "proto/ImuData.pb.h"
#include "proto/LidarFrame.pb.h"

int main(int argc, char** argv) {
    datatools::MessageConsumer::Config cfg;
    cfg.backend = "zmq";
    cfg.connect_addr = "tcp://localhost:5555";
    cfg.topics = {"/sensor_msgs/Imu", "/sensor_msgs/PointCloud2"};
    cfg.hwm = 5000;
    
    datatools::MessageConsumer consumer(cfg);
    
    consumer.onMessage([](const std::string& topic,
                          const std::vector<uint8_t>& data,
                          int64_t ts) {
        if (topic == "/sensor_msgs/Imu") {
            datatools::ImuData imu;
            imu.ParseFromArray(data.data(), data.size());
            // slam->feedImu(imu);
        }
        if (topic == "/sensor_msgs/PointCloud2") {
            datatools::LidarFrame frame;
            frame.ParseFromArray(data.data(), data.size());
            // slam->feedLidar(frame);
        }
    });
    
    consumer.start();
    // ... SLAM 主循环
}
```

### B.2 Python 导航算法接入 (ZMQ)

```python
import zmq
from datatools.proto import ImuData_pb2, Odometry_pb2

ctx = zmq.Context()
sub = ctx.socket(zmq.SUB)
sub.connect("tcp://localhost:5555")
sub.setsockopt_string(zmq.SUBSCRIBE, "sensor_msgs")
sub.setsockopt_string(zmq.SUBSCRIBE, "nav_msgs")

while True:
    topic_b, payload = sub.recv_multipart()
    topic = topic_b.decode('utf-8')
    
    if topic == "/sensor_msgs/Imu":
        imu = ImuData_pb2.ImuData()
        imu.ParseFromString(payload)
        nav->onImu(imu)
    elif topic == "/nav_msgs/Odometry":
        odom = Odometry_pb2.Odometry()
        odom.ParseFromString(payload)
        nav->onOdometry(odom)
```

---

> **下一步**：确认框架设计后，可从 Phase 1 开始实施。先搭建 `datatools` 包骨架，迁移已有 CDR 解析器，实现 ZMQ 后端，跑通 MCAP → ZMQ → Python 消费的端到端测试。
