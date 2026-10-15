# datatools — 跨平台数据桥接框架

从 MCAP / rosbag2 / **ROS1 bag** 读取数据，以**标准 ROS2 Protobuf** 格式发布到中间件（ZMQ / eCAL / WebSocket），
供 SLAM / 导航算法跨平台使用。

容器按文件头自动识别：`.mcap`、ROS2 rosbag2，以及 **ROS1 rosbag v2.0（`.bag`）**；
ROS1 数据的解析是**编码感知**的（`message_encoding="ros1"`）——常见类型走专用转换器，
任意类型可用 ros1msg 定义驱动的通用解析器（`datatools decode`）。

## 架构

```
  MCAP / rosbag2 / ROS1 bag(.bag)
         │
         ▼
   DataSource (rosbag_source 按文件头分派 → mcap_source / rosbag1_source)
         │
         ▼
  ConverterRegistry (CDR → 标准 ROS2 Proto)
   │  ImuConverter        → sensor_msgs.msg.pb.Imu
   │  PointCloud2Converter → sensor_msgs.msg.pb.PointCloud2
   │  OdometryConverter   → nav_msgs.msg.pb.Odometry
   │  PathConverter       → nav_msgs.msg.pb.Path
   └  LaserScanConverter  → sensor_msgs.msg.pb.LaserScan
         │
         ▼
  Backend ABC
   ├── ZmqBackend      (默认，跨平台 TCP/IPC)
   ├── EcalBackend     (Linux/Windows 共享内存)
   └── WsBackend       (Foxglove WebSocket / raw WebSocket)
```

**数据格式**：直接使用 `proto/interfaces/proto_from_ros2/` 中的标准 ROS2 proto 定义
（`builtin_interfaces`, `std_msgs`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`），
不再使用自定义消息格式。生成代码位于 `datatools/proto/ros2_std/`。

**反向链路**（订阅侧 proto → 原始 ROS2 格式）：上述链路是 `bag → proto → 中间件
发布`；反向把订阅到的 proto 字节还原成 ROS2 msg（Python 用
`ros2_proto_bridge.ProtoToRos2Bridge`，多后端 ZMQ/eCAL/WS；C++ 用
`datatools_cpp/transform/generic/proto_to_cdr` 编码为 ROS2 CDR 线格式，供写
rosbag2 / 直接喂 ROS2 消费端），详见 `ros2_proto_bridge/README.md` 与
`datatools_cpp/CPP_DESIGN.md`（v0.17）。

## 快速开始

```bash
# 1. 安装依赖
pip install mcap mcap-ros2-pb3 protobuf pyzmq click pyyaml

# 2. 列出文件中的所有 topic（.mcap 与 ROS1 .bag 同样适用）
python -m datatools list /path/to/data.mcap
python -m datatools list /path/to/data.bag

# 2b. 机器可读输出（供 slam_runner 子进程消费，字段名锁定，见文末「对外接口契约」）
python -m datatools list /path/to/data.mcap --json

# 3. 启动 ZMQ 发布端（默认 5555 端口）
python -m datatools serve /path/to/data.mcap --backend zmq

# 4. 多后端 + 倍速
python -m datatools serve /path/to/data.mcap --backend zmq,ws --speed 2.0

# 5. 从 YAML 配置文件启动
python -m datatools serve --config example.yaml
```

> 也可以不依赖 Python，直接用 C++ 播放器 `datatools_cpp_play` 做实时回放，
> 见下方「C++ 端：发布与消费」。

## C++ 端：发布与消费

### 编译（xmake）

```bash
cd datatools_cpp
# 配置：开 ZMQ + eCAL 后端，并指向 196 个标准 ROS2 proto 源
xmake f -m release --zmq=y --ecal=y \
    --proto_src_dir=../proto/interfaces/proto_from_ros2
xmake build datatools_cpp_play            # 播放器（实时回放 MCAP / rosbag2）
xmake build datatools_consumer_example    # 消费端示例
```

> 产物路径：`build/<plat>/<arch>/<mode>/datatools_cpp_play[.exe]`。
> 只编译库与单测用 `xmake`；`xmake build <target>` 编指定 target。

### 播放数据（`datatools_cpp_play`）

零 Python 依赖、零手写类型代码：读 MCAP / rosbag2 → 通用转换（fast path + 兜底）→
标准 ROS2 proto → 经 ZMQ / eCAL 回放。默认**按录制频率实时回放**：

```bash
# 默认实时回放（speed=1.0），ZMQ 默认绑定 tcp://*:5556
./datatools_cpp_play data.db3

# 指定后端 / 倍速 / 过滤 topic
./datatools_cpp_play data.mcap --backend zmq --speed 2.0 --topic /imu --topic /lidar
./datatools_cpp_play data.db3  --backend ecal          # eCAL 后端（先等订阅端连上再发）
./datatools_cpp_play data.mcap --speed 0 --limit 1000  # 全速只发 1000 条
```

完整参数与实时回放算法见 ARCHITECTURE.md §6.5 / CPP_DESIGN.md §3.6。

### 消费端示例

```bash
# 需先启动上面的播放器（或 Python serve）
./datatools_cpp_consumer_example tcp://localhost:5556
```

```cpp
#include <datatools_cpp.hpp>

datatools::MessageConsumer consumer("tcp://localhost:5556");
consumer.subscribe({"/imu", "/odometry"});
consumer.on_message([](const datatools::TopicMessage& msg) {
    // msg.topic           topic 名称
    // msg.payload         标准 ROS2 protobuf 二进制（已去掉后端私有前缀）
    // msg.timestamp_ns    消息时间戳（ns）；C++ 发布端 / datatools_cpp_play 会写入，
    //                     Python 后端发布时则为 0，需从 proto header.stamp 读取
    // 反序列化示例：
    // sensor_msgs::msg::Imu imu;
    // imu.ParseFromString(std::string(msg.payload.begin(), msg.payload.end()));
    // int64_t ts_ns = imu.header.stamp.sec * 1000000000 + imu.header.stamp.nanosec;
});
consumer.start();
```

## 线上消息格式

eCAL / ZMQ 走**载荷级裸 proto**（2026-10-14 起）：线上只有 proto 序列化字节，
没有帧头、没有 EOF 控制帧；时间戳取消息自己的 `header.stamp`，流结束由消费端
空闲超时判定（理由见 `datatools/backend/frame_format.py` 模块 docstring）。
原 R3 帧头 `[8B 大端 timestamp_ns][1B schema_ver]` **只剩 WS raw 通道在用**
（打包见 `frame_format.py::pack_frame()`，其 docstring 已标注“仅 WS”）。

### ZMQ（默认）
多帧消息，`send_multipart([topic, payload])`：
- Frame 0：topic 名称（UTF-8）—— 寻址，不是信封
- Frame 1：**裸 protobuf payload**

C++ 消费端的 `TopicMessage.payload` 即整段 proto；`timestamp_ns` 恒为 0。

### eCAL
单帧消息：**裸 protobuf payload**（topic 名 `proto:{topic}`）。

### WebSocket
- **raw 协议**：binary frame，仍带 R3 帧头 `[8B BE ts][1B ver][payload]`（仅此通道）
- **Foxglove v1 协议**：走 Foxglove 原生字段（`send_message(fid, timestamp_ns, payload)`），
  时间戳由协议字段承载，不是自定义前缀

## 支持的消息类型

所有 Converter 输出标准 ROS2 消息定义（`proto/interfaces/proto_from_ros2/`），
与 ROS2 生态完全兼容，可直接被 ROS2 节点或标准 proto 解析库识别。

| ROS2 类型 | Proto 消息 | 说明 |
|---|---|---|
| `sensor_msgs/msg/Imu` | `sensor_msgs.msg.pb.Imu` | 角速度 + 线加速度 |
| `sensor_msgs/msg/PointCloud2` | `sensor_msgs.msg.pb.PointCloud2` | XYZI + time 点云（PointField + 二进制 blob） |
| `nav_msgs/msg/Odometry` | `nav_msgs.msg.pb.Odometry` | 位姿 + 速度 + 协方差 |
| `nav_msgs/msg/Path` | `nav_msgs.msg.pb.Path` | 路径点序列 |
| `sensor_msgs/msg/LaserScan` | `sensor_msgs.msg.pb.LaserScan` | 2D 激光扫描 |

## 回放控制（实时回放）

两个播放器都**默认按录制频率实时回放**（`serve` 默认 `speed=1.0`、`datatools_cpp_play` 默认 `--speed 1.0`）：
所有 topic 共享同一条录制时间轴，录制时 10Hz 雷达 + 200Hz IMU 交替写入，
回放时 1 秒内就均匀发出 10 帧雷达 + 200 条 IMU，各 topic 频率与录制频率一致。

| speed | 行为 | 典型用途 |
|---|---|---|
| `1.0`（默认） | 按录制频率实时回放 | 接 SLAM / 在线算法，需真实时序 |
| `0` / `0.0` | 全速、不 sleep，尽快发完 | 快速校验 / 离线导出 |
| `>1`（如 `2.0`） | 快进，按比例加速 | 长数据快速过 |
| `<1`（如 `0.5`） | 慢放，按比例减速 | 慢速观察 |

实现要点：每条消息 `sleep_until(t0 + (log_time − base)/speed)`，**绝对时间对齐，单条误差不累计**；
前提消息流按 `log_time` 全局有序（MCAP 录制器保证；rosbag2 有 `ORDER BY timestamp`）。
`log_time` 早于基准的乱序脏数据会被立即补发并计数告警（1 秒窗口内的均匀性对这些条目不保证）。

### Python（`python -m datatools serve`）

```bash
python -m datatools serve data.mcap --backend zmq            # 默认实时
python -m datatools serve data.mcap --speed 2.0              # 2x 快进
python -m datatools serve data.mcap --speed 0                # 全速
```

运行期还可通过 `Context` 控制：

| 操作 | API | 说明 |
|---|---|---|
| 倍速 | `ctx.set_speed(2.0)` | 0 = 全速；0.1x ~ 100x |
| 暂停 | `ctx.pause()` | 阻塞直到 resume |
| 恢复 | `ctx.resume()` | 继续播放 |
| seek | `ctx.seek(target_ns)` | 跳转到目标时间戳 |

### C++（`datatools_cpp_play`）

```bash
./datatools_cpp_play data.db3 --backend zmq --speed 1.0      # 默认实时
./datatools_cpp_play data.mcap --backend zmq --speed 0       # 全速
./datatools_cpp_play data.mcap --backend ecal               # eCAL 后端
```

> C++ 播放器目前是"启动即跑到底"的命令行工具，不支持运行期暂停/seek（Python `serve` 支持）。
> 详见 ARCHITECTURE.md §6.5。

## 目录结构

```
datatools/
├── __init__.py, __main__.py, cli.py, context.py
├── source/          # 数据源（McapSource / RosbagSource）
├── transform/       # CDR 解析 + 5 个标准 proto Converter
├── backend/         # ZMQ / eCAL / WebSocket 后端
├── control/         # PlaybackControl（倍速/暂停/seek）
├── proto/
│   ├── __init__.py  # sys.path 自动注入
│   ├── ros2_std/    # ✅ 标准 ROS2 proto（16 个 .proto + 16 个 _pb2.py）
│   ├── standalone_odometry/  # ⚠️ 已废弃
│   └── datatools/msg/        # ⚠️ 已废弃（旧 NavMsgs.proto）
└── tests/

## 对外接口契约（子进程对接）

datatools 作为 slam_common `slam_runner` 的数据源子进程，有两个锁定契约（详见
slam_common `docs/WEB_DATASET_WORKFLOW_DESIGN.md` §5.3），字段名改动会直接破坏对接：

### D-1：`list --json`（机器可读数据集清单）

向 stdout 打印**单个** JSON 对象，供调用方程序化读取：

```json
{"file": "/path/to/data.mcap",
 "duration_ns": 200281791372,
 "topics": [{"name": "/imu", "schema": "sensor_msgs/msg/Imu", "count": 40064, "hz": 200.038}]}
```

- `duration_ns`：文件首末消息时间差（ns）；拿不到为 `null`（不臆造）。
- `topics[].hz`：由 `count / (duration_ns/1e9)` 估算；`duration_ns` 为 null 时该键省略。
- **stdout 除这一个对象外不得有任何其它内容**：lpp 日志在该路径下被抬到 WARNING、转 stderr，
  确保 JSON 不被污染。调用方直接 `json.loads(stdout.strip())` 即可。
- 只读容器索引（db3 的 SQL `MIN/MAX(timestamp)`、mcap 的 summary Statistics、ros1 的
  CHUNK_INFO），**不解码任何消息载荷**。

### D-2：`serve` 就绪行（启动同步）

`serve` 在 `ctx.start()` 之后、发布循环之前，逐后端向 stdout 打印一行就绪 JSON：

```json
{"event": "ready", "bind": "tcp://*:5555"}
```

- `bind` 为各后端实际绑定地址：ZMQ `tcp://*/ipc://`、WS `ws://host:port`、
  eCAL `ecal://<process_name>`；未启动/绑定失败时为 `""`。
- 消费端逐行读 stdout，非 JSON 行（横幅、统计）自然跳过；读到 `ready` 即认为已可连接订阅，
  **不必猜端口再探测**。
- 错误路径（bind 失败）在打印前抛异常，不会打出 `ready`。
```
