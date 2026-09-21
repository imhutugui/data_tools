# 🗺️ Data Tools — SLAM 数据处理与可视化项目

> **项目交接文档**
> 更新日期: 2026-07-20

---

## 目录

1. [项目概述](#1-项目概述)
2. [系统架构](#2-系统架构)
3. [数据流水线](#3-数据流水线)
4. [核心组件](#4-核心组件)
5. [配置详解](#5-配置详解)
6. [构建与部署](#6-构建与部署)
7. [可视化工具](#7-可视化工具)
8. [测试与结果](#8-测试与结果)
9. [项目文件结构](#9-项目文件结构)
10. [常见问题](#10-常见问题)

---

## 1. 项目概述

### 1.1 目标

将 **ROS2 bag (MCAP 格式)** 中的 LiDAR 点云和 IMU 数据，通过 **WebSocket + Protobuf** 协议以 **零 ROS 依赖** 的方式喂给 SLAM 里程计算法，实时估计机器人位姿并构建三维点云地图。

### 1.2 核心技术栈

| 层级 | 技术 | 用途 |
|------|------|------|
| **数据源** | MCAP (ROS2 bag) | 存储 LiDAR PointCloud2 + IMU 消息 |
| **协议桥** | CDR → Protobuf | 将 ROS2 CDR 序列化转换为自定义 protobuf |
| **传输** | WebSocket (Boost.Beast) | 零 ROS 依赖的双向二进制通信 |
| **SLAM 前端** | KILO (small_gicp) | 逐帧点云配准 (Point-to-Plane NDT) + ESKF |
| **SLAM 后端** | Factor Graph + Loop Closure | 子地图因子图优化 + 回环检测 |
| **可视化** | Matplotlib / PyVista | 2D 静态分析图 / 3D 交互式可视化 |
| **构建** | xmake + C++17 | 跨平台编译（原 CMake，已迁移；依赖统一走 xrepo） |

### 1.3 传感器

- **LiDAR**: Vanjee 722 (机械旋转式, 如 Velodyne 类型)
- **IMU**: Vanjee 内置 (加速度计 + 陀螺仪)
- **数据格式**: MCAP (ROS2 CyberDDS/FastDDS 序列化)

---

## 2. 系统架构

### 2.1 整体架构图

```mermaid
flowchart TD
    subgraph 数据源["📁 数据源 (ZF0701.mcap 969 MB)"]
        MCAP["MCAP 文件"]
        LIDAR_TOPIC["/vanjee_points722f<br/>PointCloud2 · 2,003 帧"]
        IMU_TOPIC["/vanjee_lidar_imu_packets<br/>Imu · 40,064 条"]
    end

    subgraph PYTHON["🐍 Python WebSocket 发布端<br/>mcap2ws.py / run_slam_test.py"]
        direction TB
        READ_MCAP["1. 读取 MCAP (mcap 库)"]
        CDR_PARSE["2. CDR 反序列化 → Protobuf<br/>CdrReader 逐字段解析"]
        WS_PUB["3. WebSocket 发布<br/>[type_byte] + protobuf"]
    end

    subgraph CPP["🏗️ standalone_odometry (C++)"]
        direction TB
        WS_CLIENT["Boost.Beast WebSocket Client<br/>ws://localhost:8765"]
        HANDLE_WS["消息分发<br/>handleLidarFrameProto / handleImuDataProto"]
        LIDAR_PROC["LidarProcessing<br/>NaN过滤 · 范围裁剪 · 降采样 · 畸变校正"]
        KILO_FRONTEND["KILO Frontend<br/>点云配准 (Point-to-Plane / NDT)<br/>ESKF 状态估计"]
        BACKEND["Backend<br/>关键帧选取 · 子地图管理<br/>回环检测 · Ceres 因子图优化"]
        SAVE["结果保存<br/>traj/*.tum · PCD/*/ · temp/"]
    end

    subgraph VIZ["📊 可视化工具"]
        V1["visualize_slam_results.py<br/>静态分析图 (Matplotlib)"]
        V2["visualize_slam_interactive.py<br/>3D 交互式 (PyVista)"]
        V3["visualize_traj_comparison.py<br/>多轨迹对比"]
    end

    MCAP --> LIDAR_TOPIC & IMU_TOPIC
    LIDAR_TOPIC & IMU_TOPIC --> READ_MCAP
    READ_MCAP --> CDR_PARSE
    CDR_PARSE --> WS_PUB
    WS_PUB -->|"ws://localhost:8765"| WS_CLIENT
    WS_CLIENT --> HANDLE_WS
    HANDLE_WS --> LIDAR_PROC
    LIDAR_PROC --> KILO_FRONTEND
    KILO_FRONTEND --> BACKEND
    BACKEND --> SAVE
    SAVE -.-> V1 & V2 & V3
```

### 2.2 三种运行模式

| 模式 | 配置参数 | 传感器 | 描述 |
|------|---------|--------|------|
| **LO** | `sensor_type: "LO"` | LiDAR only | 仅使用 LiDAR 点云配准 + 恒速运动模型 |
| **LIO** | `sensor_type: "LIO"` | LiDAR + IMU | LiDAR 点云配准 + IMU 预积分 + ESKF 紧耦合 |
| **KILO** | `sensor_type: "KILO"` | LiDAR + IMU + Kinematics | LIO + 腿足运动学 (四足机器人) |

### 2.3 数据目录结构

```
standalone_odometry/result/
├── traj/                     # TUM 格式轨迹文件
│   └── traj_20260720_111639.tum  (2,002 个位姿)
├── PCD/                      # 点云地图输出
│   └── 20260720_111639/      # 按运行时间戳分目录
│       ├── cloud_000000.pcd  (binary_compressed)
│       ├── cloud_000001.pcd
│       └── ...               (21 个文件, 651,016 点)
├── temp/                     # 中间结果
│   ├── config.yaml            (运行时的完整配置)
│   ├── frontend_frames.csv    (前端的帧信息)
│   ├── submaps.csv            (子地图列表)
│   ├── loop_edges.csv         (回环检测结果)
│   └── submap_*.pcd          (子地图点云)
└── visualization/            # 可视化输出
    ├── trajectory_analysis.png
    ├── pointcloud_map.png
    ├── combined_overlay.png
    └── interactive_screenshot.png
```

---

## 3. 数据流水线

### 3.1 数据格式

#### WebSocket 二进制协议

每条 WebSocket 消息格式:

```
[1 byte type] + [protobuf payload]

类型:
0x01 = LidarFrame  (LiDAR 点云帧)
0x02 = ImuData     (IMU 测量值)
0x03 = SensorBundle (LiDAR + IMU 捆绑消息, 预留)
```

#### Protobuf 定义

```protobuf
// standalone_odometry/proto/standalone_odometry/msg/LidarImuData.proto

message LidarFrame {
  double begin_time = 1;       // 扫描开始时间 (秒)
  double end_time = 2;         // 扫描结束时间 (秒)
  int32 lidar_type = 3;        // 1=VEL, 2=OUSTER, 3=HESAI, 4=KITTI, 5=LIVOX
  repeated float x = 4;        // X 坐标 (m)
  repeated float y = 5;        // Y 坐标 (m)
  repeated float z = 6;        // Z 坐标 (m)
  repeated float intensity = 7; // 反射强度
  repeated float time_offset = 8; // 时间偏移 (相对 begin_time)
}

message ImuData {
  double timestamp = 1;        // IMU 时间戳 (秒)
  float ax = 2;                // 线加速度 X (m/s²)
  float ay = 3;
  float az = 4;
  float wx = 5;                // 角速度 X (rad/s)
  float wy = 6;
  float wz = 7;
}
```

#### TUM 轨迹格式

```
timestamp[s] tx[m] ty[m] tz[m] qx qy qz qw
```

每行 8 个数值: 时间戳 (浮点秒), 位置 x/y/z, 姿态四元数 qx/qy/qz/qw。

### 3.2 MCAP → WebSocket 流程

Python 端 (`mcap2ws.py` / `run_slam_test.py`):

1. 使用 `mcap` 库读取 MCAP 文件
2. 使用 `mcap_ros2._cdr.CdrReader` 直接解析 ROS2 CDR 序列化数据（**无 ROS 依赖**）
3. 将 PointCloud2 CDR 中的点字段 (x, y, z, intensity) 提取并填入 protobuf `LidarFrame`
4. 将 Imu CDR 中的加速度和角速度填入 protobuf `ImuData`
5. 通过 WebSocket 以 `[type_byte] + [protobuf_bytes]` 二进制格式发送

#### ROS2 CDR 解析要点

- **CDR 头**: PL_CDR_LE = `0x00 0x01 0x00 0x00` (4 字节)
- **对齐规则**: 每种基本类型按其字节大小对齐 (int32 4 字节对齐, float64 8 字节对齐)
- **字符串**: uint32 长度前缀 + UTF-8 数据 (长度可能包含或排除 null 终止符)
- **序列**: uint32 元素数量前缀 + 各元素连续排列

### 3.3 WebSocket → SLAM 流程

C++ 端 (`ws_interface.cc`):

1. **Boost.Beast WebSocket Client** 连接 ws://localhost:8765
2. 接收到二进制消息后, 按首字节类型分发:
   - `0x01` → `handleLidarFrameProto()` 解析 protobuf, 生成 `CloudPtr`
   - `0x02` → `handleImuDataProto()` 解析 protobuf, 调用 `feedImuData()`
3. **LidarProcessing** 对原始点云进行:
   - 去除无效点 (NaN/Inf)
   - 距离范围滤波 (min_range ~ max_range)
   - 体素降采样 (filter_num 间隔采样)
   - 时间戳赋值 (将 time_offset 存入 `pt.curvature`)
4. 预处理后的点云送入 **KILO** 前端

### 3.4 断线重连机制

`ws_interface.cc` 中的 `connectAndLoop()`:

- 支持指数退避重连 (base delay 3s, max delay 30s)
- 最多重试 10 次 (可配置)
- 在重连等待期间检查 `FLAG_EXIT` 以支持优雅退出
- URL 解析: 支持 `ws://host:port` 和 `host:port` 格式

---

## 4. 核心组件

### 4.1 C++ SLAM

#### main.cc

主入口。启动 WebSocket 客户端线程, 主循环以 100Hz 运行 `ws_interface->run()`。

```
用法: standalone_odometry --config_file=config.yaml [--ws_url=ws://localhost:8765]
```

#### WsInterface (`ws_interface.h/cc`)

核心桥接层, 负责:

| 功能 | 方法 | 描述 |
|------|------|------|
| 初始化 | `init(config_file)` | 加载配置, 创建 KILO / Backend / LidarProcessing |
| WebSocket | `connectAndLoop(url)` | 断线重连循环 |
| 处理消息 | `handleWebSocketMessage()` | 按类型分发 protobuf 消息 |
| LiDAR 数据 | `handleLidarFrameProto()` | 解析 LidarFrame → 预处理 → feedLidarData |
| IMU 数据 | `handleImuDataProto()` | 解析 ImuData → feedImuData |
| 主运行 | `run()` | 同步 LiDAR+IMU 数据, 送入 KILO 前端, 触发 Backend |
| 结果保存 | `writeTrajectory()`, `savePointCloud()` | 保存 TUM 轨迹和 PCD 点云 |

#### LidarProcessing (`lidar_processing.h/cc`)

点云预处理:
- **NaN/Inf 过滤**: 确保所有点坐标有限
- **范围裁剪**: `min_range` ~ `max_range`
- **体素降采样**: `voxel_grid_resolution` + `voxel_grid_target_num`
- **畸变校正**: 使用 IMU 数据对运动畸变进行补偿

#### KILO 前端 (`core/slam/frontend/KILO.h/cc`)

LiDAR / LiDAR+IMU / LiDAR+IMU+Kinematics 配准前端:
- 基于 small_gicp 库的高斯体素地图 (Gaussian Voxel Map)
- Point-to-Plane / NDT 配准
- **ESKF** (Error State Kalman Filter) 状态估计
- 两步式 LiDAR ESKF: 逐点更新 + 反向传播 + 完整 IESKF

#### Backend (`core/slam/backend/backend.h/cc`)

因子图后端:
- **关键帧选取**: 基于平移/旋转阈值
- **子地图管理**: 多子地图维护
- **回环检测**: ICP + KISS-Matcher 双重验证
- **Ceres 因子图优化**: 全局位姿图优化

#### Viewer (Stub)

`viewer_slam_interface.cc` 是一个空桩实现 (no-op), 当 `viewer` 选项关闭 (默认) 时编译。
如果需要 OpenGL 可视化界面, 配置时开启 xmake 选项: `xmake f --viewer=y`。

### 4.2 Python 数据发布

#### run_slam_test.py — 一体化测试运行器

```
用法:
  python3 run_slam_test.py                    # 完整运行 (2,003 帧)
  python3 run_slam_test.py --medium           # 中间模式 (300 帧)
  python3 run_slam_test.py --quick            # 快速模式 (50 帧)
  python3 run_slam_test.py --timeout=600      # 自定义超时
```

流水线步骤:
1. **加载 MCAP**: `load_data()` 扫描文件, 自动发现 PointCloud2 和 Imu topic, CDR 解析
2. **WebSocket 服务**: 在 `ws://0.0.0.0:8765` 启动, 以 protobuf 二进制格式发送数据
3. **启动 SLAM**: `subprocess.Popen()` 启动 `standalone_odometry` 二进制
4. **监控进度**: 5 秒轮询日志, 跟踪处理帧数
5. **清理和报告**: 终止进程, 统计轨迹/PCD/临时文件

#### mcap2ws.py — 独立 MCAP WebSocket 发布器

```
用法:
  python3 mcap2ws.py /path/to/data.mcap                   # 自动检测 topic
  python3 mcap2ws.py /path/to/data.mcap --list-topics     # 列出 topic 并退出
  python3 mcap2ws.py /path/to/data.mcap --max-frames 100  # 限制帧数
```

独立版本的 WebSocket 发布器, 与 run_slam_test.py 共享相同的 CDR 解析逻辑, 但可以独立运行。

#### mcap2pcd.py — MCAP 转 PCD 工具

```
用法:
  python3 mcap2pcd.py /path/to/data.mcap -o ./pcd_output
  python3 mcap2pcd.py /path/to/data.mcap --list-topics
  python3 mcap2pcd.py /path/to/data.mcap --drop-nan --format binary
```

通用工具, 将 PointCloud2 MCAP 消息直接转换为 PCD 文件, 支持 ASCII 和 binary 格式。

---

## 5. 配置详解

### 5.1 主配置文件 (`config_vanjee.yaml`)

| 参数 | 默认值 | 说明 |
|------|--------|------|
| **传感器模式** | | |
| `sensor_type` | `"LIO"` | LO / LIO / KILO |
| `lidar_type` | `1` | 1=VEL, 2=OUSTER, 3=HESAI, 4=KITTI, 5=LIVOX |
| **LiDAR 处理** | | |
| `min_range` | `0.5` | 最小有效距离 (m) |
| `max_range` | `100.0` | 最大有效距离 (m) |
| `filter_num` | `1` | 采样间隔 (1=全部) |
| `time_scale` | `1.0` | 时间戳缩放系数 |
| **体素地图** | | |
| `voxel_size` | `0.5` | 高斯体素地图分辨率 (m) |
| `voxel_grid_resolution` | `0.3` | 体素降采样分辨率 (m) |
| `voxel_grid_target_num` | `2000` | 降采样目标点数 |
| **ESKF 噪声** | | |
| `imu_acc_meas_noise` | `0.01` | 加速度计测量噪声 |
| `imu_gyr_meas_noise` | `0.001` | 陀螺仪测量噪声 |
| `vel_process_cov` | `20.0` | 速度随机游走 (LO 模式) |
| **关键帧** | | |
| `kf_trans_threshold` | `0.3` | 关键帧平移阈值 (m) |
| `kf_degree_threshold` | `5.0` | 关键帧旋转阈值 (度) |
| **回环检测** | | |
| `loop_closure_enable` | `true` | 启用回环检测 |
| `loop_search_radius` | `5.0` | 回环搜索半径 (m) |
| `loop_icp_fitness_threshold` | `0.7` | ICP 验证阈值 |

### 5.2 对比测试配置 (`config_vanjee_comparison.yaml`)

| 参数 | 原始值 | 对比值 | 效果 |
|------|--------|--------|------|
| `voxel_size` | `0.5` | `1.0` | 地图更粗 |
| `voxel_grid_target_num` | `2000` | `500` | 点云更稀疏 |
| `kf_trans_threshold` | `0.3` | `0.5` | 关键帧更少 |
| `kf_degree_threshold` | `5.0` | `10.0` | 关键帧更少 |

---

## 6. 构建与部署

### 6.1 编译依赖

| 依赖 | 版本 | 用途 |
|------|------|------|
| xmake | ≥ 3.0 | 构建系统（依赖由 xrepo 自动获取） |
| C++17 | 编译器支持 | C++ 标准 |
| Eigen3 | ≥ 3.3 | 线性代数 |
| PCL | ≥ 1.11 | 点云处理 (common, io, filters) |
| yaml-cpp | ≥ 0.6 | YAML 配置解析 |
| glog | ≥ 0.5 | 日志 |
| Ceres Solver | ≥ 2.0 | 因子图优化 |
| Protobuf | ≥ 3.0 | 序列化 |
| Boost | ≥ 1.70 | filesystem, Beast (WebSocket) |
| TBB | 2020+ | 并行计算 |
| OpenMP (可选) | - | 小 GICP 加速 |

**"不碰 vcpkg"是显式强制的**：每个 `add_requires` 都带 `{system = false}`，候选包管理器
只剩 xrepo —— 拿不到就**明确报错**，不会静默改用 vcpkg/系统库。

> ⚠️ 这一条必须靠 `{system = false}`，**不能只靠"机器上没配 vcpkg"**。
> 只要环境里有 `VCPKG_ROOT`（装了 vcpkg 的 Windows 机器基本都有），xmake 就会把
> vcpkg 当成可用后端（`detect/sdks/find_vcpkgdir.lua:45` 读的就是这个环境变量），
> 在 xrepo 没接住时悄悄换源。实测踩到过：`tbb` 因为本机已装的 xmake 变体是
> `shared=true` 而本项目要 `shared=false`，哈希不匹配 → 回退到 vcpkg 的 tbb →
> 编译命令行混进 `E:\vcpkg\installed\x64-windows\include` → 那套 Boost 版本不同，
> 报出 `error C2039: "copy_option": 不是 "boost::filesystem" 的成员`
> 这种"本机不该出现"的错误。

### 6.2 编译命令

```bash
# standalone_odometry（依赖最重，含 PCL / Ceres / TBB）
cd standalone_odometry
xmake f -m release                                   # Linux / macOS
xmake f -m release -p windows --host=windows --toolchain=msvc -y   # Windows (Git Bash)
xmake

# datatools_cpp / tf2_zmq 同理，在各自目录下执行
```

依赖（Eigen / PCL / yaml-cpp / glog / Ceres / Boost / TBB / protobuf 等）全部由 xrepo
自动下载并构建，**首次配置是一次性成本**（PCL + Ceres + TBB 合计约半小时量级），
之后走 `~/.xmake` 缓存；不需要 apt/brew/vcpkg。

### 6.3 Python 依赖

```bash
pip install mcap mcap-ros2-support protobuf websockets numpy matplotlib pypcd4 pyvista scipy
```

### 6.4 完整运行流程

```bash
# 1. (可选) 清理上次结果
rm -rf standalone_odometry/result/traj/* standalone_odometry/result/PCD/*
rm -f standalone_odometry/result/temp/*

# 2. 运行 SLAM 测试 (自动启动 WebSocket + 启动 odometry)
python3 run_slam_test.py

# 3. 可视化结果
python3 visualize_slam_results.py \
    --traj standalone_odometry/result/traj/traj_*.tum \
    --pcd-dir standalone_odometry/result/PCD/*/

# 4. 交互式 3D 可视化
python3 visualize_slam_interactive.py \
    --traj standalone_odometry/result/traj/traj_*.tum \
    --pcd-dir standalone_odometry/result/PCD/*/
```

### 6.5 参数对比测试

```bash
# 1. 备份配置
cp config/config_vanjee.yaml config/config_vanjee.yaml.bak

# 2. 创建对比配置
python3 -c "
import yaml
with open('config/config_vanjee.yaml') as f:
    cfg = yaml.safe_load(f)
cfg['voxel_size'] = 1.0
cfg['voxel_grid_target_num'] = 500
cfg['kf_trans_threshold'] = 0.5
cfg['kf_degree_threshold'] = 10.0
with open('config/config_vanjee_comparison.yaml', 'w') as f:
    yaml.dump(cfg, f)
"

# 3. 运行原始配置
cp config/config_vanjee.yaml.bak config/config_vanjee.yaml
python3 run_slam_test.py --medium

# 4. 运行对比配置 (注意: 结果会覆盖)
cp config/config_vanjee_comparison.yaml config/config_vanjee.yaml
python3 run_slam_test.py --medium

# 5. 对比分析
python3 visualize_traj_comparison.py \
    --files result/traj/traj_*.tum \
    --labels "原始配置" "对比配置"
```

---

## 7. 可视化工具

### 7.1 visualize_slam_results.py — 静态分析图

生成 3 张高分辨率 PNG 图像:

| 图像 | 内容 | 大小 (典型) |
|------|------|-------------|
| `trajectory_analysis.png` | 2×2 面板: 3D 轨迹, XY 俯视图, 高度变化, 累计距离 | ~735 KB |
| `pointcloud_map.png` | 2×2 面板: XY 俯视图, 3D 视图, XZ 侧视图, Z 直方图 | ~5 MB |
| `combined_overlay.png` | 轨迹 + 点云叠加: 3D 视图 + 俯视图 | ~3 MB |

**特性**:
- 支持 `--traj`, `--pcd-dir`, `--output-dir` 参数
- 自动检测中文字体 (PingFang SC 等)
- 自动子采样至 30 万点 (map) / 15 万点 (overlay)
- 按高度着色 (viridis), 按强度着色 (hot)
- 起点/终点标记

**用法**:
```bash
python3 visualize_slam_results.py \
    --traj result/traj/traj_xxx.tum \
    --pcd-dir result/PCD/xxxx/
```

### 7.2 visualize_slam_interactive.py — 3D 交互式可视化

基于 **PyVista** (VTK Python 绑定) 的交互式 3D 可视化工具。
> ⚠ 因 Python 3.14 下 Open3D 尚未发布兼容版本, 改用 PyVista。

**三种模式**:

| 模式 | 命令 | 说明 |
|------|------|------|
| 🖥️ 交互窗口 | `python3 visualize_slam_interactive.py` | 鼠标拖拽旋转/缩放/平移 |
| 📸 截图 | `python3 visualize_slam_interactive.py --screenshot` | 2560×1440 高分辨率 PNG |
| 🎬 动画 | `python3 visualize_slam_interactive.py --animate` | 轨迹回放 MP4 |

**支持参数**:
```
--traj PATH       指定轨迹 TUM 文件
--pcd-dir PATH    指定 PCD 点云目录
--screenshot      截图模式
--animate         动画模式
--max-points N    最大点数 (默认 1,000,000)
```

**特性**:
- 点云按高度着色 (viridis colormap)
- 轨迹路径 (红色粗线)
- 起点 (绿色) / 终点 (红色) / 每 100 帧采样 (橙色) 标记
- 坐标轴, 网格, 图例, 统计信息 HUD
- 快捷键: `Q` 退出, `R` 重置视角, `S` 截图, `W` 线框
- macOS 兼容: 自动检测, 截图使用 temp window fallback
- 无轨迹文件时自动降级为仅显示点云

**快捷键**:
```
[Q] 退出程序
[R] 重置视角
[S] 截图保存
[W] 切换线框模式
```

### 7.3 visualize_traj_comparison.py — 多轨迹对比

将多条 SLAM 运行轨迹画在同一张图上进行定量对比分析。

**生成两张对比图**:

| 图像 | 内容 |
|------|------|
| `trajectory_comparison_3d.png` | 3D + XY 俯视图多条轨迹叠加 |
| `trajectory_comparison_detail.png` | 6 面板: XY 对比, Z 高度对比, 累计距离对比, 速度对比, 误差条形图, 统计汇总表 |

**误差指标** (相对于参考轨迹):
- 均值误差 (Mean)
- RMSE
- 最大误差 (Max)
- 标准差 (Std)
- 终点偏差

**用法**:
```bash
python3 visualize_traj_comparison.py \
    --files traj_A.tum traj_B.tum \
    --labels "配置A" "配置B"
```

### 7.4 其他工具

#### mcap2pcd.py — MCAP 转 PCD

```
python3 mcap2pcd.py /path/to/bag.mcap -o ./pcd_output \
    --topic /vanjee_points722f --format ascii --max-frames 5
```

#### visualize_pcd.py — PCD 点云质量分析

生成 8 面板分析图和 JSON 统计报告: 俯/侧/前视图, 强度分布, 剖面图, 扫描线着色等。

```
python3 visualize_pcd.py
```

#### tools/validate_conversion.py — 转换精度验证（已移到 tools/，2026-09-19 整理）

逐点对比原始 MCAP CDR 二进制数据与 PCD ASCII 输出, 检查是否存在精度损失。

```
python3 tools/validate_conversion.py
```

---

## 8. 测试与结果

### 8.1 全量数据集测试

| 指标 | 值 |
|------|-----|
| **数据文件** | ZF0701.mcap (969 MB) |
| **LiDAR 帧数** | 2,003 |
| **IMU 消息数** | 40,064 |
| **数据处理时间** | 33.7s (MCAP → Protobuf) |
| **SLAM 处理时长** | ~8 分钟 |
| **轨迹位姿** | 2,002 个 |
| **行驶距离** | 65.42 m |
| **运动时长** | 200.1 s (3.3 min) |
| **点云地图** | 21 个 PCD, 651,016 点 |
| **子地图** | 9 个 (submap 0~8) |

### 8.2 参数对比测试 (300 帧)

| 指标 | 原始配置 | 对比配置 |
|------|---------|---------|
| **voxel_size** | 0.5 m | 1.0 m |
| **voxel_grid_target_num** | 2,000 | 500 |
| **位姿数** | ~1,969 | 264 |
| **点云点数** | 72,829 | 49,219 |
| **轨迹形态** | 完整 L 形路径 | 较短 L 形路径 |

### 8.3 输出文件概览

```
standalone_odometry/result/
├── traj/
│   └── traj_20260720_111639.tum   (2,002 poses, 28 KB)
├── PCD/
│   └── 20260720_111639/           (21 files, 651K points)
├── temp/
│   ├── config.yaml                (运行配置快照)
│   ├── frontend_frames.csv        (前端帧信息)
│   ├── submaps.csv                (子地图列表)
│   ├── loop_edges.csv             (回环检测边)
│   └── submap_0.pcd → submap_8.pcd (子地图点云)
└── visualization/
    ├── trajectory_analysis.png    (735 KB)
    ├── pointcloud_map.png         (5.0 MB)
    ├── combined_overlay.png       (3.0 MB)
    └── interactive_screenshot.png (720 KB)
```

---

## 9. 项目文件结构

```
data_tools/
│
├── run_slam_test.py                # 🔧 一体化 SLAM 测试运行器
├── mcap2ws.py                      # 🔧 MCAP → WebSocket 发布器
├── mcap2pcd.py                     # 🔧 MCAP → PCD 转换工具
│
├── visualize_slam_results.py       # 📊 静态分析图 (Matplotlib)
├── visualize_slam_interactive.py   # 🎮 3D 交互式可视化 (PyVista)
├── visualize_traj_comparison.py    # 📈 多轨迹对比分析
├── visualize_pcd.py                # 🔍 PCD 点云质量分析
├── validate_conversion.py          # ✅ 转换精度验证（已移至 tools/）
│
├── test_conversion.py              # 🧪 数据转换测试 (MCAP → PCD + Protobuf，已移至 tools/)
│
├── standalone_odometry/            # 🏗️ C++ SLAM 核心
│   ├── CMakeLists.txt              #   构建配置
│   ├── config/                     #   YAML 配置文件
│   │   ├── config_vanjee.yaml      #   主配置 (LIO)
│   │   ├── config_vanjee_lo.yaml   #   LO 模式配置
│   │   └── config_vanjee_comparison.yaml  # 对比测试配置
│   ├── src/                        #   源代码
│   │   ├── main.cc                 #   主入口
│   │   ├── ws_interface.cc/h       #   WebSocket 接口 (Boost.Beast)
│   │   ├── interface/              #   通用接口
│   │   ├── preprocess/             #   预处理
│   │   │   ├── lidar_processing.cc/h  # LiDAR 滤波降采样
│   │   │   ├── kinematics.cc/h     #   腿足运动学
│   │   │   └── state_initial.hpp   #   状态初始化 (IMU/重力对齐)
│   │   ├── core/slam/              #   SLAM 核心
│   │   │   ├── frontend/           #   前端: KILO, ESKF, Gaussian Voxel Map
│   │   │   ├── backend/            #   后端: 因子图, 子地图, 回环检测
│   │   │   └── tool/               #   工具: 结果记录/保存
│   │   ├── viewer/                 #   可视化 (桩)
│   │   └── common/                 #   通用: 传感器类型, 轨迹/PCD 保存
│   ├── thirdparty/                 #   第三方依赖
│   │   ├── small_gicp/             #   点云配准
│   │   ├── kiss_matcher/           #   回环匹配
│   │   ├── pmc/                    #   最大团搜索 (回环验证)
│   │   ├── robin/                  #   ROBIN 匹配
│   │   ├── iridescence/            #   可视化渲染 (ImGui)
│   │   ├── nanoflann/              #   KD-Tree
│   │   └── xenium/                 #   无锁数据结构
│   ├── proto/                      #   Protobuf 定义
│   │   └── standalone_odometry/msg/LidarImuData.proto
│   ├── proto_gen/                  #   生成的 C++/Python Protobuf
│   ├── build/                      #   编译输出
│   └── result/                     #   运行结果
│       ├── traj/                   #   TUM 轨迹文件
│       ├── PCD/                    #   点云地图
│       ├── temp/                   #   中间数据
│       └── visualization/          #   可视化输出
│
├── tf2_zmq/                        # 🏗️ tf2 库 (ZMQ 传输)
├── ros2_proto_bridge/              # 🐍 ROS2 → Protobuf 桥
├── ecal-foxglove-bridge-main/      # 🌉 eCAL Foxglove 桥 (预留)
├── proto/                          # 📜 Protobuf 生成脚本
│   ├── CMakeLists.txt
│   ├── fast_lio/msg/              #   FAST-LIO 兼容 protobuf
│   ├── python_ros2/               #   Python protobuf 类 (ROS2 消息)
│   └── interfaces/                #   ROS2 接口定义
│
└── PROJECT_SUMMARY.md              # 📝 本文档
```

---

## 10. 常见问题

### 10.1 编译问题

**问题**: `fatal error: 'omp.h' file not found`
**解决**: `brew install libomp`, 或设置 `OpenMP_CXX_INCLUDE_DIR=/opt/homebrew/opt/libomp/include`

**问题**: Protobuf 相关编译错误
**解决**: 需要先生成 protobuf C++ 代码:
```bash
cd standalone_odometry
mkdir -p proto_gen/cpp/standalone_odometry/msg
protoc --cpp_out=proto_gen/cpp proto/standalone_odometry/msg/LidarImuData.proto
```

### 10.2 运行问题

**问题**: WebSocket 连接拒绝
**解决**: 确保先启动 `run_slam_test.py` 或 `mcap2ws.py`, 再启动 `standalone_odometry`

**问题**: macOS 下 PyVista 截图/动画失败
**解决**: `brew install xvfb && xvfb-run python3 visualize_slam_interactive.py --screenshot`

### 10.3 Python 兼容性

**注意**: Python 3.14 下 Open3D 尚未发布兼容版本。
解决方案: 使用 PyVista 替代 Open3D 进行 3D 可视化。

### 10.4 运行注意事项

1. **轨迹覆盖**: 每次运行会覆盖 `result/temp/` 中的文件并创建新的轨迹和 PCD 目录。如需保留历史结果, 请在运行前备份。
2. **进程清理**: 测试运行器会自动清理旧的 `standalone_odometry` 进程, 但异常退出时可能需要手动 `pkill standalone_odometry`。
3. **日志文件**: glog 日志输出到 `standalone_odometry/logs/`, 测试运行器同时捕获到 `odometry_test.log`。

---

## 附录 A: 关键 Class 关系

```mermaid
classDiagram
    class Main {
        +main()
        -WsInterface ws_interface
    }
    class WsInterface {
        -LidarProcessing lidar_processing_
        -KILO kilo_
        -Backend backend_
        -TrajectorySaver traj_saver_
        -PcdSaver pcd_saver_
        +init(config_file)
        +run()
        +connectAndLoop(url)
        +stop()
        -handleLidarFrameProto()
        -handleImuDataProto()
        -syncPackage()
    }
    class LidarProcessing {
        -Config config
        +processRaw(cloud, time, scan)
    }
    class KILO {
        -GaussianVoxelMap voxel_map
        -ESKF eskf
        +process(measure) ProcessResult
    }
    class GaussianVoxelMap {
        -double voxel_size
        +addPoints(cloud)
        +matchPoints(cloud)
    }
    class ESKF {
        +predict(imu)
        +update(meas)
    }
    class Backend {
        -SubmapManager submap_mgr
        -FactorGraph factor_graph
        -LoopClosure loop_closure
        +addFrame(cloud, pose, time)
        +stop()
    }
    class Submap {
        -int64 id
        -CloudVecPtr cloud
        +addFrame(pose)
    }
    class FactorGraph {
        -CeresProblem problem
        +addOdometryFactor()
        +addLoopClosureFactor()
        +optimize()
    }
    class LoopClosure {
        -double search_radius
        +detect(submaps)
        +verify(icp)
    }
    class TrajectorySaver {
        -ofstream ofs_
        +write(timestamp, rot, pos)
        +flush()
    }
    class PcdSaver {
        -int frames_per_file
        +save(cloud)
    }

    Main --> WsInterface : creates
    WsInterface --> LidarProcessing : processes
    WsInterface --> KILO : processes
    WsInterface --> Backend : triggers
    WsInterface --> TrajectorySaver : writes
    WsInterface --> PcdSaver : saves
    KILO --> GaussianVoxelMap : uses
    KILO --> ESKF : uses
    Backend --> Submap : manages
    Backend --> FactorGraph : optimizes
    Backend --> LoopClosure : detects
```

---

## 附录 B: 网络协议对照

```mermaid
sequenceDiagram
    participant PY as 🐍 Python (mcap2ws.py)
    participant WS as 🌐 WebSocket
    participant CPP as 🏗️ C++ (standalone_odometry)

    PY->>PY: 1. 读取 MCAP 文件
    PY->>PY: 2. CdrReader 解析 PointCloud2 / Imu CDR
    PY->>PY: 3. 填入 protobuf LidarFrame / ImuData

    Note over PY,WS: 建立连接 ws://localhost:8765

    CPP->>WS: connect()
    WS-->>CPP: connected

    loop 每帧 LiDAR 数据
        PY->>WS: [0x01] + LidarFrame protobuf
        WS->>CPP: handleLidarFrameProto()
        CPP->>CPP: lidar_processing_.processRaw()
        CPP->>CPP: feedLidarData()
    end

    loop 每批 IMU 数据
        PY->>WS: [0x02] + ImuData protobuf
        WS->>CPP: handleImuDataProto()
        CPP->>CPP: feedImuData()
    end

    Note over CPP: run() 主循环
    CPP->>CPP: syncPackage() → meas
    CPP->>CPP: KILO.process(meas)
    CPP->>CPP: Backend.addFrame()
    CPP->>CPP: TrajectorySaver.write()
    CPP->>CPP: PcdSaver.save()
```

---

> **文档维护**: 如有疑问请联系项目负责人
> **最后更新**: 2026-07-20
