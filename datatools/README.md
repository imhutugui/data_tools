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

## 快速开始

```bash
# 1. 安装依赖
pip install mcap mcap-ros2-pb3 protobuf pyzmq click pyyaml

# 2. 列出文件中的所有 topic（.mcap 与 ROS1 .bag 同样适用）
python -m datatools list /path/to/data.mcap
python -m datatools list /path/to/data.bag

# 3. 启动 ZMQ 发布端（默认 5555 端口）
python -m datatools serve /path/to/data.mcap --backend zmq

# 4. 多后端 + 倍速
python -m datatools serve /path/to/data.mcap --backend zmq,ws --speed 2.0

# 5. 从 YAML 配置文件启动
python -m datatools serve --config example.yaml
```

## C++ 消费端

```bash
# 编译 C++ 库
cd datatools_cpp
cmake -B build -DCMAKE_PREFIX_PATH=$(brew --prefix zeromq)
cmake --build build

# 运行示例（需先启动 Python 端）
./build/examples/daatools_consumer_example tcp://localhost:5555
```

```cpp
#include <datatools_cpp.hpp>

datatools::MessageConsumer consumer("tcp://localhost:5555");
consumer.subscribe({"/imu", "/odometry"});
consumer.on_message([](const datatools::TopicMessage& msg) {
    // msg.topic, msg.payload (标准 ROS2 protobuf), msg.timestamp_ns (当前为 0，需从 proto header.stamp 读取)
    // 反序列化示例：
    // sensor_msgs::msg::Imu imu;
    // imu.ParseFromString(std::string(msg.payload.begin(), msg.payload.end()));
    // int64_t ts_ns = imu.header.stamp.sec * 1000000000 + imu.header.stamp.nanosec;
});
consumer.start();
```

## 线上消息格式

### ZMQ（默认）
多帧消息，`send_multipart([topic, payload])`：
- Frame 0：topic 名称（UTF-8）
- Frame 1：`[1B schema_version] + [标准 ROS2 protobuf payload]`

> 时间戳：ZMQ 帧未附加独立时间戳前缀，原始时间戳在 protobuf 的 `header.stamp`（`sec` + `nanosec`）字段内。

### eCAL
单帧消息：`[8B 大端时间戳 (ns)] + [protobuf payload]`

### Foxglove WebSocket
Binary frame：`[8B 大端时间戳 (ns)] + [protobuf payload]`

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

## 回放控制

| 操作 | API | 说明 |
|---|---|---|
| 倍速 | `ctx.set_speed(2.0)` | 0.1x ~ 100x |
| 暂停 | `ctx.pause()` | 阻塞直到 resume |
| 恢复 | `ctx.resume()` | 继续播放 |
| seek | `ctx.seek(target_ns)` | 跳转到目标时间戳 |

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
```
