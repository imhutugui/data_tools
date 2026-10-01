# 通用 ROS→Protobuf 转换（R8）：设计与落地记录

日期：2026-09-30
作者：老A
状态：**已落地并验证**

---

## 1. 需求原点

> "目前如果需要播放的数据中所有在 msg 文件中有定义的都能自动转换为 protobuf 格式播放吗？"

改造前的答案是 **不能**：仓库里只有 6 个手写 converter
（Imu / LaserScan / Odometry / Path / PointCloud2 / Livox CustomMsg），
其余一切类型的 topic **静默丢弃**——不报错、不告警，播放端看起来像"数据本来就少"。

这个改造的目标就是让它变成"能"：**凡是有 msg 定义、且能找到对应 proto 的类型，
无需再写一行转换代码即可播放。**

---

## 2. 为什么不能直接用 proto 反射反推 CDR 布局

这是整个方案的关键约束，先讲清楚：

`rosidl_adapter_proto` 的 ROS→proto 映射是**有损**的：

| ROS msg 类型 | proto 映射 | 损失的信息 |
|---|---|---|
| `uint8` | `uint32` | 线宽 1B→4B，无法反推 |
| `uint32` | `fixed32` | 仍然是 4B，但 varint/fixed 编码有别 |
| `uint8[]` | `bytes` | 数组 vs 单值 |

**结论：CDR / ROS1 的字节布局必须从 msg 定义文本推导，proto descriptor 只提供目标结构。**
整个设计围绕这一条展开。

---

## 3. 架构

```
                    ┌──────────────────────────────┐
   MCAP(ROS2)  ───▶ │  schema_definition (ros2msg)  │
   ROS1 bag    ───▶ │  bag 内嵌 msg 定义文本         │
   .db3        ───▶ │  SQLite topics 表              │
                    └───────────────┬──────────────┘
                                    ▼
                    ┌──────────────────────────────┐
                    │ rosmsg_defs.py                │
                    │  · MsgFileIndex  本地 .msg 索引│
                    │  · TypeTree      类型依赖树    │
                    │  · _BUILTIN_DEFS Time/Duration │
                    └───────────────┬──────────────┘
                                    ▼
        ┌───────────────────────────┴───────────────────────────┐
        ▼                                                       ▼
┌───────────────────┐                            ┌──────────────────────┐
│ _from_cdr()       │  CdrReader 按定义逐字段读   │ _from_ros1()         │
│ （含 4B 对齐）     │                            │ （紧凑、无对齐）      │
└─────────┬─────────┘                            └──────────┬───────────┘
          └──────────────────────┬──────────────────────────┘
                                 ▼
                    ┌──────────────────────────────┐
                    │ 填充 proto Message            │
                    │  proto_class_for() 查目标类型 │
                    └───────────────┬──────────────┘
                                    ▼
                    ┌──────────────────────────────┐
                    │ proto_fds.py                 │
                    │  FileDescriptorSet → base64  │
                    └───────────────┬──────────────┘
                                    ▼
                            advertise(schema_desc)
                            → Foxglove Studio 可解码
```

### 3.1 定义来源优先级

1. **MCAP schema record** —— ROS2 最可靠，bag 自带完整 ros2msg 文本
2. **ROS1 bag 内嵌定义** —— ROS1 bag 头部存了 msg 原文
3. **本地 `.msg` 文件索引** —— `msg_from_ros2/**/msg/*.msg`，141 个类型
4. **`.db3` SQLite topics 表** —— ROS2 rosbag2 兜底

### 3.2 `_BUILTIN_DEFS` 为什么必须有

本地 `.msg` 仓库里**没有** `builtin_interfaces/msg/Time` 和 `/Duration`，
但这俩被几乎所有类型通过 `Header.stamp` 间接依赖。缺了它们整个递归解析会在第一步就断。
所以硬编码了这两个内置定义：`sec` int32 + `nanosec` uint32。

---

## 4. 改动清单

### 新增

| 文件 | 职责 |
|---|---|
| `datatools/transform/rosmsg_defs.py` | 定义解析器 + 本地 msg 索引 + 类型树 |
| `datatools/transform/proto_fds.py` | FileDescriptorSet 生成 / 缓存 / base64 |
| `datatools/transform/converters/generic.py` | 通用转换器主体 |
| `datatools/tests/test_generic_converter.py` | 25 条用例 |
| `datatools/proto/ros2_std/**` | 新增 180 个 `_pb2.py`（共 196） |

### 修改

| 文件 | 改动 |
|---|---|
| `transform/base.py` | `convert()` 增加 `schema_definition` / `schema_name` |
| `transform/registry.py` | 注册兜底 + **命中失败继续找** + 告警去重 |
| `transform/converters/*.py` ×6 | 签名同步（两套 kwargs） |
| `transform/cdr_parser.py` | **修 bug**：Odometry covariance 9→36 |
| `transform/ros1_parser.py` | **修 bug**：默认值列、`[<=N]` 误判为常量 |
| `context.py` | **修 bug**：advertise 传 FDS 而非 schema_name |
| `backend/ws_backend.py` | **修 bug**：从 FDS 反解真实 schema name |

---

## 5. 顺手修掉的 4 个生产 bug

这些都是改造过程中被数据打出来的，没有它们的話新的通用路径也跑不对。

### 5.1 Odometry covariance 长度错误（`cdr_parser.py`）

`nav_msgs/msg/Odometry` 的 `covariance` 是 `float64[36]`（6×6），
手写解析器只读了 **9** 个。后果：每条消息游标偏移 `(36-9)×8 = 216` 字节，
**后面所有字段（twist）全部读到垃圾**，且不报错。

### 5.2 `advertise` 传错了参数（`context.py`）

第二参要 base64(FileDescriptorSet)，历史上直接把 `"sensor_msgs/msg/Imu"` 传了过去。
Foxglove Studio 拿不到任何 .proto，**所有 topic 都无法解码**。
更阴的是：这个字符串长得像合法 base64，解码一路静默产出垃圾，没人报错。

### 5.3 ROS1 定义解析吞掉了两个正常字段（`ros1_parser.py`）

- `float64 x 0` —— 第三列是默认值，被当成字段名的一部分 → `orientation.w` 恒为 0
- `uint8[<=3] bounded_nums` —— 含 `=`，被 `"=" in line` 误判成常量丢弃 → 后续字段全部错位

两者都用 `_CONST_RE` 正则 + `line.split()` 修正。

### 5.4 registry 命中即 return（`registry.py`）

手写 `PointCloud2Converter` 只认 CDR，遇到 ROS1 bag 里同名类型返回 `None`，
而旧的 `convert()` 一旦命中就 `return`（哪怕值是 None）→ **兜底 converter 永远没机会**。
改成"命中且成功才返回"。

**连带修复**：这个过程发现失败告警是逐条打的，一个 10Hz 坏 topic 跑 10 分钟 = 6000 行日志。
已改为按 topic 去重（`_warn_once` + `clear_warned()`）。

---

## 6. 验证结果

### 6.1 单元测试

```
66 passed, 7 errors in 9.04s
```

7 个 error 是**记录在案的既有问题**：`test_converters.py` / `test_ros1_parser.py`
是脚本式测试，依赖一个叫 `check` 的 fixture，从来不是 pytest 原生用例。非回归。

### 6.2 真实数据端到端

**ROS1 bag** `E:/dataset/F1/un_lidar.bag`（50 条/topic）

| topic | schema | 改造前 | 改造后 | FDS |
|---|---|---|---|---|
| `/camera/left/jpeg` | `sensor_msgs/CompressedImage` | 0/50 | **50/50** | yes |
| `/camera/right/jpeg` | `sensor_msgs/CompressedImage` | 0/50 | **50/50** | yes |
| `/cloud_registered_lidar` | `sensor_msgs/PointCloud2` | 0/50 | **50/50** | yes |
| **合计** | | **0/150** | **150/150** | |

**ROS2 mcap** `E:/dataset/wuqiong_EDU/231224-B3_slice30_lz4.mcap`

| topic | schema | 改造前 | 改造后 | FDS |
|---|---|---|---|---|
| `/livox/imu` | `sensor_msgs/Imu` | 50/50 | 50/50 | yes |
| `/livox/lidar` | `livox_ros_driver2/CustomMsg` | 30/30 | 30/30 | yes |
| **合计** | | **80/80** | **80/80** | |

CDR 路径本来就能通，改造后**没有退化**——这是兜底转换器最重要的验收指标之一。

### 6.3 语义正确性抽查

- **PointCloud2**：8 个 PointField，`162528 == point_step(48) × width(3386) × height(1) == row_step × height`，首点 `(0.337, -37.678, -1.587)` 量级合理
- **CompressedImage**：JPEG magic `ffd8ff` 正确，format=`jpeg`，2589021 字节

### 6.4 gencode 兼容性（对 slam_common 零影响）

仓库原有的 16 个手写 `_pb2.py` 与官方 rosidl 输出**逐字节一致**（字段名和 field number
都是官方哈希），新增 180 个走同一套生成器：

```
grpcio-tools==1.68.1   # protoc 28.1 → gencode 5.28.1
python -m grpc_tools.protoc -I. --python_out=. $(find . -name "*.proto")
```

`-I.` 不能省。原则是**生成器 ≤ 运行时**（protobuf 只保证 runtime ≥ gencode），
本机默认 protoc 33.5 产出的 gencode 太新，会直接 VersionError。**不要顺手用最新 protoc 重生成。**

### 6.5 rosbag2 SQLite（`.db3`）路径 —— 唯一无法被 bag 自证的定义来源

数据集：`E:/dataset/ZF0701/ZF0701_0.db3`（1 GB，42067 条）

```
/vanjee_lidar_imu_packets   sensor_msgs/msg/Imu          40064 条
/vanjee_points722f          sensor_msgs/msg/PointCloud2   2003 条
```

**db3 与 MCAP 的关键差异：它只存 type 名，不存 msg 定义文本**（实测
`schema_definition` 长度恒为 0）。所以这条链路 100% 依赖 `rosmsg_defs` 的
本地 `.msg` 索引兜底 —— 是四条定义来源里唯一无法靠 bag 自证的一条。

```
[0] 本地 .msg 索引大小: 141 类型
    ✅ sensor_msgs/msg/Imu          索引命中=True 字段数=7  定义文本=0B
    ✅ sensor_msgs/msg/PointCloud2  索引命中=True 字段数=9  定义文本=0B
```

**全量 42067 条：42067/42067 成功，零失败，46.5s。**

语义抽查（走的是本地索引 → 内置 `builtin_interfaces/Time` 的完整递归链）：

| 项 | 值 | 判断 |
|---|---|---|
| `header.frame_id` | `vanjee_lidar` | ✅ |
| `header.stamp` | `1782914666.991628032` | ✅ 与 metadata.yaml 起始时间吻合 |
| `orientation` | `(0.0564, 0.0054, 0.9866, -0.1531)` | ✅ 模长 ≈ 1（单位四元数） |
| `linear_acceleration.z` | `9.4843` | ✅ ≈ 重力 |
| 三个 covariance 总长 | `27`（9+9+9） | ✅ 符合 ROS2 规范 |
| PointCloud2 `height×width` | `1200×16`，`point_step=26` | ✅ |
| `data` 字节数 | `499200 = row_step(416) × height(1200) = point_step×w×h` | ✅ 三者完全一致 |
| `fields` | `x, y, z, intensity, ring, timestamp` | ✅ 典型 LiDAR |

回归测试已补：`test_db3_without_definition_text_still_converts` /
`test_db3_full_registry_path`（合成 db3 + 真实 CDR payload）。

---

## 7. 已知边界 已知边界

1. **结构不兼容会返回 None 而不是半填充的实例。** ROS1 的扁平 Header vs ROS2 的嵌套
   `builtin_interfaces/msg/Time` 这类 mismatch，`_structure_compatible()` 会拦掉——
   半填充的消息比丢一条更难查。

2. **仍然需要 `.proto` 存在。** 通用路径解决的是"不用写转换代码"，不是"不用 IDL"。
   一个新 msg 类型要走通，仍然需要先 `rosidl_adapter_proto` 一把。

3. **`builtin_interfaces` 只有 Time/Duration 两个内置兜底。** 若将来还有别的缺 &
   又被广泛依赖，得继续往 `_BUILTIN_DEFS` 加。

4. **新的 msg/protocol gencode 需要重新生成并签入。** 不要把生成步骤做成运行时行为。

---

## 8. 性能实测（ZF0701 db3，1 GB）

### 8.1 数据

| 阶段 | 200 条耗时 | 吞吐 |
|---|---|---|
| A 纯 SQLite 读取（不转换） | 0.08 s | 1275 MB/s |
| B 读取 + **手写** `PointCloud2Converter` | 4.46 s | 45 msg/s |
| C 读取 + **Generic** `GenericRosConverter` | 0.19 s | 1043 msg/s |

**I/O 占 2%，转换占 98%。** 瓶颈不在磁盘。

### 8.2 瓶颈定位（cProfile，40 条）

```
   ncalls  tottime  cumtime  filename:lineno(function)
       40    0.865    2.284  cdr_parser.py:122(parse_cdr_pointcloud2)
  4608000    0.941    1.418  cdr_parser.py:175(_read_value)
  4608000    0.476    0.476  {built-in method _struct.unpack_from}
```

**`_read_value` 被调用 460 万次**（40 条 × 19200 点 × 6 字段），每次一次
`struct.unpack_from`。R6.2 的 `time_offsets_for_frame` 在 profile 里**根本没出现**
—— 逐点时刻外推不是瓶颈，纯 CDR 解包才是。

### 8.3 已验证的优化方案（未落地）

`PointCloud2.data` 是**定步长结构化数组**（`point_step` 恒定），逐点 Python 循环
是纯浪费。`np.frombuffer` + 结构化 dtype 可一次性读出：

```python
_DT = {2: "u1", 3: "<i2", 4: "<u2", 5: "<i4",
       6: "<u4", 7: "<f4", 8: "<f8"}          # PointField datatype → numpy dtype

rec = np.frombuffer(
    point_data,
    dtype={"names": names, "formats": formats,
           "offsets": offsets, "itemsize": point_step},   # offsets/formats 直接来自 PointField
    count=num_points,
)
```

**实测：0.761 s → 0.006 s，提速 135 倍，逐点数值偏差 0.000e+00。**

⚠️ 落地前必须保住 R6.2 的三条语义（见 MEMORY.md）：
`has_time_field` 判定、外推丢点后的 `keep_mask` 同步裁剪、`time_mode=hw` 缺字段抛错。
改的是解析不是外推，但回归必须覆盖 `test_time_extrap.py` 全套。

---

## 9. 后续可选（未做）

- **PointCloud2 解析向量化**：8.3 已验证 135x，改 `cdr_parser.py:175`（收益最大）
- CLI `list` 增加"可播放"列，让覆盖率一眼可见（`cli.py:232` 附近）
- C++ 侧对应实现：`datatools_cpp` 目前只有 `proto_schema.hpp` 有 FDS 能力，
  缺通用转换路径 —— 若 slam_common 走 C++ 消费需要注意
- **R5 背压测试是 flaky 的**：`test_backpressure.py` 在负载下会随机失败
  （实测同一文件单独跑，一次 43.5 s 失败、一次 13.4 s 全过，且两次失败的用例不同）。
  与本次改动无关（背压代码未被触碰），但会污染全量结果，建议加 `pytest.mark.flaky`
  或把超时阈值与墙钟解耦。
