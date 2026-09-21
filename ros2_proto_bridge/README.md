# ros2_proto_bridge

运行时 ROS2 消息类型自动检测 → Protobuf 转换 → ZMQ 发布 的 Python 桥接库。

## 架构

```
ROS2 Node (rclpy)                    Remote Consumer
     │                                     │
     ├─ callback(msg)                      │
     │     │                               │
     │     ▼                               │
     │  BridgeNode.send(msg)               │
     │     │                               │
     │     ├─ TypeRegistry: 识别 msg 类型  │
     │     ├─ MsgConverter:  msg → proto   │
     │     └─ ZmqPublisher:  序列化 + PUB  │
     │              │                      │
     │         ZMQ PUB ◄─── tcp ───► ZMQ SUB
     │                                     │
     ▼                                     ▼
```

### 核心模块

| 模块 | 作用 |
|------|------|
| `TypeRegistry` | 自动扫描 `python_ros2/` 下所有 `_pb2.py`，建立 ROS2 类型名 → Proto class 映射 |
| `MsgConverter` | 通用字段递归映射：通过字段名匹配，将 ROS2 msg 对象的字段值逐层填入 proto 消息 |
| `ZmqPublisher` | 序列化 proto → ZMQ PUB multi-part 发送 (topic + binary) |
| `ZmqSubscriber` | ZMQ SUB 接收 → topic 反推 ROS2 类型 → proto 反序列化 |
| `BridgeNode` | 三合一：Registry + Converter + Publisher，一行 `bridge.send(msg)` 搞定 |

## 安装

```bash
cd ros2_proto_bridge
pip install -e .
# 如果 ROS2 环境可用：
pip install -e ".[ros2]"
```

依赖：`protobuf>=4`, `pyzmq>=25`。

## 快速开始

### 在 ROS2 节点中使用

```python
import rclpy
from sensor_msgs.msg import Imu
from ros2_proto_bridge import BridgeNode

class MyNode(rclpy.node.Node):
    def __init__(self):
        super().__init__('imu_bridge')
        self.sub = self.create_subscription(Imu, '/imu', self.callback, 10)

        self.bridge = BridgeNode(
            proto_python_dir="/path/to/proto/python_ros2",
            zmq_bind_addr="tcp://*:5555",
        )
        self.bridge.start()

    def callback(self, msg):
        self.bridge.send(msg)  # 自动识别类型 → 转换 → 发布到 /sensor_msgs/Imu
        # 也可以指定自定义 topic：
        # self.bridge.send(msg, topic="/custom/imu")

def main():
    rclpy.init()
    node = MyNode()
    try:
        rclpy.spin(node)
    finally:
        node.bridge.stop()
        node.destroy_node()
        rclpy.shutdown()
```

### 接收端

```python
from ros2_proto_bridge import ZmqSubscriber, TypeRegistry

reg = TypeRegistry("/path/to/proto/python_ros2")
sub = ZmqSubscriber(reg, "tcp://192.168.1.100:5555")
sub.subscribe("/sensor_msgs/Imu")

for topic, imu in sub:
    print(f"ax={imu.linear_acceleration.x:.2f}, "
          f"av={imu.angular_velocity.z:.2f}")
```

### 不使用 ROS2 的纯 Python 场景

```python
from ros2_proto_bridge import TypeRegistry, MsgConverter, ZmqPublisher

reg = TypeRegistry("/path/to/proto/python_ros2")
conv = MsgConverter(reg)
pub = ZmqPublisher(reg, "tcp://*:5555")
pub.start()

# 手动构造一个类 ROS2 消息的对象
class FakeImu:
    pass

fake = FakeImu()
fake.__class__.__name__ = "Imu"
fake.__class__.__module__ = "sensor_msgs.msg._imu"
fake.header = ...  # 结构需匹配 proto 字段

proto = conv.convert(fake, "sensor_msgs.msg.Imu")
pub.publish_raw(b"/sensor_msgs/Imu", proto.SerializeToString())
```

## ZMQ 消息格式

每帧消息由两个 ZMQ frame 组成：

| Frame | 内容 |
|-------|------|
| 0 | Topic 字符串 (UTF-8)，如 `/sensor_msgs/Imu` |
| 1 | Protobuf 二进制序列化数据 |

Topic 映射规则：`sensor_msgs.msg.Imu` → `/sensor_msgs/Imu`

## 支持的消息类型

自动发现 `proto/python_ros2/` 下所有已生成的 `_pb2` 模块，当前覆盖：

- `std_msgs` (Header, String, Float32, Int32, ...)
- `geometry_msgs` (Pose, Twist, Quaternion, Transform, ...)
- `sensor_msgs` (Imu, PointCloud2, LaserScan, NavSatFix, Image, CameraInfo, ...)
- `nav_msgs` (Odometry, Path, OccupancyGrid, ...)
- `tf2_msgs` (TFMessage)
- `visualization_msgs` (Marker, MarkerArray, ...)
- `diagnostic_msgs`, `actionlib_msgs`, `trajectory_msgs`, ...
- `livox_ros_driver2` (CustomMsg, CustomPoint)
- `fast_lio` (Pose6D, Frame)

共 **246** 个 protobuf 消息类型。

## 运行测试

```bash
python3 test_bridge.py      # 转换逻辑 + 序列化测试
python3 test_zmq.py         # ZMQ 收发集成测试
```
