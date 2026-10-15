# R7 Service / RPC 实现规划

> 日期：2026-09-26
> 依据：`slam_common/docs/DATATOOLS_REQUIREMENTS.md` §R7（Q1 已拍板：**传输直接做 eCAL service**，与 L1 选型一致；ZMQ 版不实现，留作单机兜底的设计余量）
> 本文档只做规划；实现按「期 1 → 期 2 → 期 3」推进（见 §6）。

---

## 0. 已验证的技术事实（实现时不必再调研）

| 事实 | 证据 |
|---|---|
| eCAL 原生 service 双端可用，双平台都在 | Linux eCAL 6.1.1 deb：`/usr/include/ecal/service/{server,client,types}.h`；Windows pip ecal：`ecal.nanobind_core` 同样导出 `ServiceServer/ServiceClient` |
| C++ server 注册方法 | `CServiceServer::SetMethodCallback(const SServiceMethodInformation&, const ServiceMethodCallbackT&)`；回调签名 `(const SServiceMethodInformation&, const std::string& request, std::string& response) -> int`（返回值进 `SServiceResponse.ret_state`） |
| C++ client 同步调用 | `CServiceClient::CallWithResponse(method, request, ServiceResponseVecT& responses, timeout_ms)`；`DEFAULT_TIME_ARGUMENT = -1`（无限等）——**必须传有限超时**（R7 硬要求：异步 + 超时 + 失败也回包） |
| Python 绑定 | `ecal.nanobind_core.ServiceServer`（`set_method_callback`）+ `ServiceClient`（`call_with_response`，同样有 `DEFAULT_TIME_ARGUMENT`）；注意 `import ecal` 后 `dir(ecal)` 为空列表，必须显式 `import ecal.nanobind_core` |
| 双平台 eCAL 版本 | Windows 与 Linux 均为 eCAL 6.x（service API 一致）；Linux 6.1.1 deb + 系统 protobuf 3.12.4 已随 R9 打通 |
| GetCostmap 分片威胁 | eCAL service 单次 response 是 `std::string`，20 MB 栅格虽能塞进去，但默认 UDP 组播/共享内存配置下大包易丢；**分片是硬要求**（R7 验收第三条） |
| **CServiceClient 必须在 `eCAL::Initialize` 之后构造** | 构造顺序早于 Initialize 时 client 永不注册（跨进程不可见、`IsConnected()` 恒 false、调用全部超时）；同进程单测被进程内捷径掩盖（期 2 曾漏过，期 3 跨进程对拍才暴露）。`service_client.cpp` 已改为先 `ecal_acquire` 再构造 Impl |
| **eCAL 6.1 client 注册暖机 ~1-2s（双平台一致）** | client 构造后其自身注册需约一个 registration_refresh 周期才传播到 server，期间调用必然超时；`is_connected()`/`IsConnected()` 在 t≈1.0s 翻转 true，此后调用 100% 成功。两侧包装层已内置等待（Python `wait_for_service()`；C++ 构造尾部轮询 2s） |
| Windows 下 eCAL 监控 API 全部失效 | Python `get_monitoring` RuntimeError、C++ `eCAL::Monitoring::GetMonitoring` 失败、`ecal_mon_cli.exe -l` 挂死。跨进程排障改用 `netstat -ano | grep <PID>` 看 server 的 `LISTENING 0.0.0.0:<动态端口>` |

> ⚠️ 数据帧曾统一为 `[8B BE ts][1B ver][payload]`（R3；2026-10-14 起 eCAL/ZMQ 已改载荷级
> 裸 proto，帧头仅 WS 保留）——**service 请求/响应从不复用该格式**。
> RPC 是独立语义（无 topic、无时间戳归并需求），request/response 直接裸 proto 序列化。
> 服务名/方法名走 eCAL 的 `service_name + method_name` 二级命名，不占 topic 命名空间（契约 §5 的 topic 命名约定不受影响）。

---

## 1. 服务清单（照抄 slam_common 命令集，不另发明）

来自需求文档 R7 表格。每个服务一对 `Request`/`Response`（顺序字段号，见 §2）。

| # | 服务（method 名） | Request 字段 | Response 字段 | 对应 slam_common 接口 |
|---|---|---|---|---|
| 1 | `SetInitialPose` | `Pose3D pose` + `double[36] covariance` | `Status status` | `ILocalizer::setInitialPose(Pose3D, Cov6D)` |
| 2 | `Relocalize` | `bytes? scan`（可空）+ `uint32 max_hypotheses` | `Status status` + `repeated Hypothesis` | `globalRelocalize` / `globalLocalize` |
| 3 | `GetPose` | 空 | `Status status` + `Pose3D pose` + `double[36] covariance` + `uint64 stamp_ns` | `ILocalizer::getLatestResult()` |
| 4 | `SetNavGoal` | `NavigationGoal goal` | `Status status` + `uint32 goal_id` | `INavigationManager::setGoal(NavigationGoal)` |
| 5 | `SetWaypoints` | `repeated Pose3D waypoints` | `Status status` + `uint32 goal_id` | `INavigationManager::setWaypoints` |
| 6 | `CancelNav` | 空 | `Status status` | `INavigationManager::cancelGoal()` |
| 7 | `GetCostmap` | `uint32 offset`（分片偏移）+ `uint32 max_chunk_bytes`（客户端期望分片大小） | `Status status` + `uint32 total_bytes` + `uint32 chunk_seq` + `uint32 chunk_count` + `bytes data` + `uint64 grid_stamp_ns` | `INavigationManager::getCostmap()`（分片协议见 §4） |
| 8 | `SetParam` | `string key` + `ParamValue value`（oneof: int64/double/bool/string） | `Status status` | `set_param` 命令（SLAM_WEB_PROTOCOL.md:283） |
| 9 | `GetParam` | `string key` | `Status status` + `ParamValue value` | 同上 |
| 10 | `SaveMap` | `string path`（可空 = 默认） | `Status status` + `string saved_path` | `save_map` 命令 |
| 11 | `Optimize` | 空 | `Status status` | `optimize` 命令（online PGO，T20） |
| 12 | `GetStatus` | 空 | `Status status` + `string mode`（六态）+ `uint32 goal_state` + `uint64 last_pose_ns` | `stats.mode` 六态（SLAM_WEB_PROTOCOL.md:274） |

**Status（所有 Response 复用）**：
`int32 code`（0=OK）+ `string message` + `string error_name`（机器可读，如 `NAV_NOT_STARTED`）。
需求验收明确要求：`SetNavGoal` 在导航未启动时回**明确错误码**而非挂起 → error_name 枚举先冻结：
`OK` / `NOT_INITIALIZED` / `NAV_NOT_STARTED` / `INVALID_GOAL` / `RELOC_FAILED` / `PARAM_NOT_FOUND` / `SAVE_FAILED` / `CHUNK_OUT_OF_RANGE` / `INTERNAL_ERROR`。

**Pose3D / Hypothesis / NavigationGoal 子消息**：从 slam_common 侧 `Pose3D`（position+orientation+cov）、`RelocalizationHypothesis`（pose+score）、`NavigationGoal`（target pose + params）的现有 C++ 结构平移字段，不新增语义。

## 2. proto 组织（R7 第 1 条：顺序字段号）

```
proto/slam_common/
  common/v0/Status.proto          # Status + ParamValue + 错误码枚举
  common/v0/Geometry.proto        # Pose3D / Covariance6D（自定义，顺序号；勿与 ros2_std 镜像混淆）
  slam/v0/LocalizationService.proto   # SetInitialPose/Relocalize/GetPose
  slam/v0/NavigationService.proto     # SetNavGoal/SetWaypoints/CancelNav/GetCostmap
  slam/v0/AdminService.proto          # SetParam/GetParam/SaveMap/Optimize/GetStatus
  slam/v0/Hypothesis.proto            # RelocalizationHypothesis
  slam/v0/NavigationGoal.proto
```

- **全部顺序字段号（1,2,3…）**——这些是自定义消息，不是 ROS2 上游镜像（先例：`proto/interfaces/proto_from_ros2/fast_lio/msg/Frame.proto`）。
- `proto/slam_common/` 与 `proto/ros2_std/`（ROS2 镜像，hash 字段号一个不许动）物理隔离，满足契约 §5。
- 版本目录 `v0`：将来破坏性演进开 `v1` 目录并存，避免重命名老字段。
- Python gencode：用现有 `grpcio-tools==1.68.1` 流程（与 ros2_std 的 `_pb2.py` 生成方式一致，把 runtime 下限压到最低）；C++ gencode 由 xmake protobuf rule 按 `--proto_src_dir` 指过来。
- **契约落点**：这份 proto 是接口契约 v0 的载体，改字段前两边点头（需求 §5）。

## 3. 传输与 API 形态

### 3.1 服务命名约定

```
service_name = "slam"                     （单一服务，12 个 method 挂同一个 server）
method_name  = 上表 #1~#12 的名字           （如 "GetPose"、"GetCostmap"）
```
理由：一个进程一个 server；按 method 分服务名会把 eCAL 监控界面刷成 12 个条目，排查困难。

### 3.2 C++ 侧（datatools_cpp 扩展，供 slam_runner 或任何提供方实现）

```
datatools_cpp/
  include/datatools_cpp/service_server.hpp    # SlamServiceServer 抽象 + SimpleSlamServiceServer（分发器）
  include/datatools_cpp/service_client.hpp    # SlamServiceClient（封装 CallWithResponse + 超时 + 失败回包）
  include/datatools_cpp/service_types.hpp     # 与 proto 生成的 Status/错误码一一对应的 C++ enum/struct 转换助手
  src/service_server.cpp
  src/service_client.cpp
  examples/slam_service_server_example.cpp    # 期 3：mock provider（契约单一事实来源，见头注释）
  examples/slam_service_client_example.cpp    # 期 3：--selfcheck 24 断言 + 单发命令
```

**server 分发器模式**（解耦：datatools_cpp 不 include slam_common 头）：

```cpp
// 提供方把业务实现注册进来，datatools_cpp 只做 eCAL 回调 ↔ proto 序列化 ↔ 分发
class SlamServiceServer {
 public:
  using GetPoseHandler  = std::function<slam::v0::GetPoseResponse(const slam::v0::GetPoseRequest&)>;
  // ... 12 个 handler；未注册的 method 返回 Status{NOT_INITIALIZED}（失败也回包）
  explicit SlamServiceServer(const std::string& process_name);
  bool RegisterGetPoseHandler(GetPoseHandler h);
  // ...
 private:
  eCAL::CServiceServer server_;
  // 统一包装: ParseRequest → handler → SerializeResponse；Parse 失败也回 Status{INTERNAL_ERROR}
};
```

**client 硬性约定**（R7 第 3 条）：
- `CallWithResponse(..., timeout_ms)` 超时必须显式传（默认 500ms，GetCostmap 传 5000ms）。
- `call_state != executed` / 空响应向量 / Parse 失败 → 返回 `Status{code=-1, error_name=...}` 的 Response，**绝不抛异常穿透**、**绝不静默丢弃**。
- API 返回 `(bool ok, Response)` 或 `std::optional<Response>`，让调用方区分"服务不在"与"服务在但业务失败"（ret_state）。

### 3.3 Python 侧（datatools 扩展，测试/工具/上层编排用）

```
datatools/service/__init__.py
datatools/service/slam_service_client.py    # ecal.nanobind_core.ServiceClient 封装
datatools/service/slam_service_server.py    # 测试桩服务器（mock 实现，供跨语言测试）
datatools/proto_gen/slam_common/            # Python gencode（同 ros2_std 的布局）
```

- Python client 与 C++ client 行为对齐：超时必填、失败返回 `Status` 而非抛异常。
- Python server 只做**测试桩**（期 3 的跨语言 e2e：Python 桩 server ↔ C++ client、C++ server ↔ Python client 双向）。

## 4. GetCostmap 分片协议（R7 第 4 条，不照抄 rosbridge 到达序拼接）

- 服务端持有完整栅格 + `grid_stamp_ns`（栅格内容版本戳）。
- Request: `offset` + `max_chunk_bytes`（默认 1 MiB，上限 4 MiB）。
- Response: `chunk_seq`（从 0 递增）+ `chunk_count` + `total_bytes` + `data`。
- **客户端校验**（严格序号，拒绝乱序静默拼接）：
  1. 首块必须 `chunk_seq == 0`；
  2. 每块 `chunk_seq == 上一块 + 1`，否则丢弃全部已收数据、返回 `CHUNK_OUT_OF_RANGE`；
  3. 全部块 `grid_stamp_ns` 一致（中途栅格更新 → 重取）；
  4. 收满 `chunk_count` 且累计 `len(data) == total_bytes` 才成功。
- 分片大小与超时：`max_chunk_bytes` 由 client 请求参数决定，服务端尊重之；每片独立 `CallWithResponse(timeout=5000ms)`，单片失败整次调用失败（不部分成功）。

## 5. 测试与验收（对应 R7 验收三条）

| 验收条目 | 落点 |
|---|---|
| 两进程 demo：slam_runner 起 service，Python client 调 GetPose 拿到位姿 | 期 3 e2e：`slam_service_server_example`（内置 mock provider）+ `datatools/service/slam_service_client.py`，跨语言 |
| SetNavGoal 导航未启动 → 明确错误码不挂起 | 单测：server 未注册 handler / handler 返回 NAV_NOT_STARTED 两条路径；client 断言拿到错误码且调用立即返回 |
| GetCostmap 分片收全 | 单测：mock 栅格 2.5 MB / max_chunk 1 MiB → 3 片；构造乱序/栅格中途更新/尾片缺失三种故障注入，断言客户端报 CHUNK_OUT_OF_RANGE 或重取 |
| 超时/失败也回包 | 单测：client 对不存在的 server 调用 → 500ms 超时返回 Status{NOT_INITIALIZED}，不抛异常 |
| 双平台 | Windows（MSVC 2026 + `/Zc:preprocessor`）与 WSL（eCAL 6.1.1 deb）各跑一遍 e2e，纳入 run_tests.py 套件矩阵（`service` 套件） |

## 6. 实施排期（三期）

**期 1 — proto + Python client/server（1~2 天）** ✅ 2026-09-26 完成（commit 0dc2f72，`tools/_r7_verify.py` 双平台 20/20 PASS）
1. `proto/slam_common/**` 6 个 .proto + Python gencode 进 `datatools/proto_gen/slam_common/`。
2. `datatools/service/` Python client（真实现）+ server 桩。
3. 纯 Python 单测（桩 server ↔ client，含分片/超时/错误码注入）。
4. 验收：`python tools/_r7_verify.py` 全绿。

**期 2 — C++ server/client（2~3 天）** ✅ 2026-09-26 完成（SlamServiceServer/SlamServiceClient + `datatools_cpp_service_test` 31 断言，Windows MSVC + WSL eCAL 6.1.1 双平台全绿；构造期预注册 12 method + NOT_INITIALIZED 兜底，对齐 Python 桩语义）
1. `datatools_cpp` 的 service 两文件 + 构建接线（xmake.lua：service 源独立 target 文件组，跟随 `--ecal=y`；不引 slam_common 头，handler 注册模式解耦）。
2. C++ 单测（server 分发/未注册 method 回错误码/Parse 失败回包；client 超时/错误码透传）。
3. Windows + WSL 双平台构建与单测。
4. 验收：`datatools_cpp_unit_test` 扩展 + C++ 侧 e2e（example 进程对拍）。

**期 3 — 跨语言 e2e + slam_runner 接线（1~2 天）** ✅ 2026-09-26 完成（data_tools 侧交付；slam_runner 接线属 slam_common 侧另做）
1. Python client ↔ C++ example server（mock provider）跨进程互验；C++ client ↔ Python 桩 server 反向互验：`tests/service_e2e.py` 场景 A/B 双 PASS（Windows + WSL 双平台）；C++ selfcheck 24 断言 ↔ C++ mock provider 也已验证。跨语言对拍契约单一事实来源：`slam_service_server_example.cpp` 头注释 + Python 桩 `mock_full_contract()`（两侧逐值一致）。
2. `run_tests.py` 加 `service` 套件（`xmake e2e` 的 ecal 分支自动带上）。
3. slam_common 侧接线属**那边的工作**：给 slam_runner 暴露 `SlamServiceServer` + 12 个 handler 映射（接口都在 `ILocalizer`/`INavigationManager` 上，纯适配代码）。data_tools 侧交付 SDK + example + 契约文档即为完成。

## 7. 风险与预案

| 风险 | 预案 |
|---|---|
| eCAL service 大 response（单片 1~4 MiB）在部分平台/配置下不可靠 | 分片上限默认压到 1 MiB；期 2 双平台实测后再定上限；必要时降 `max_chunk_bytes` |
| Windows pip ecal 与 Linux deb 的 nanobind 绑定行为差异（API 存在但签名细节） | 期 1 起步先在双平台各跑一个最小 roundtrip 冒烟，再写正式代码 |
| `SetMethodCallback` 的 `SServiceMethodInformation` 要求 request/response 类型名匹配 | 双方统一用 `req_type_name/resp_type_name = "proto:<MessageFQN>"`；期 1 冒烟即验证 |
| proto 目录变更影响现有 `--proto_src_dir` 用户 | `proto/slam_common/` 是新增目录，不动 `proto/ros2_std/`；`tf2_zmq` 的 proto_src_dir 指向 interfaces，也不受影响 |
| slam_runner 侧 handler 需要访问 ILocalizer 内部状态 | 属 slam_common 侧适配工作，data_tools 侧只交付 SDK/example/契约文档，避免跨项目改代码（契约 §5 的"两边点头"） |

## 8. 跨进程排障手册（R7 期 3 实测经验）

> 期 3 跨进程对拍时排查「client 调用全部超时」花了半天，最后发现是两个真根因
> + 一堆假因。此节沉淀有效手段与已排除项，后续踩到同类问题先对照这里。

### 8.1 症状速查

| 症状 | 最可能原因 | 对应小节 |
|---|---|---|
| client `IsConnected()`/`is_connected()` 恒 false，调用全超时 | ① client 构造早于 `eCAL::Initialize`；② 还在暖机窗口内 | §8.2 / §8.3 |
| 同进程单测全过，跨进程就挂 | 构造顺序 bug 被进程内捷径掩盖（§8.2 场景） | §8.2 |
| 偶发首调用超时、之后全好 | eCAL 6.1 注册暖机 ~1-2s | §8.3 |
| 排障时行为诡异、时好时坏 | 残留僵尸 server 进程抢了服务名 | §8.5 |
| `xmake e2e` 只跑 logging，其它套件静默消失 | task on_run 域读配置不可信，套件被错误过滤 | §8.7 |
| 套件在 `xmake e2e` 下莫名崩溃，单独跑却正常 | 管道环境 GBK 编码崩在 `↔` 等字符 | §8.7 |

### 8.2 真根因一：client 构造必须在 `eCAL::Initialize` 之后

`CServiceClient` 在 `eCAL::Initialize` **之前**构造时：client 永不注册到
registration 层 —— 跨进程不可见、`IsConnected()` 恒 false、一切调用超时。
**同进程单测完全测不出来**（eCAL 对进程内调用有捷径，不经过注册传播），
只有跨进程对拍才暴露。我们的 `service_client.cpp` 曾踩此坑（Impl 先建、
`ecal_acquire` 后行），已改为构造函数内先 `ecal_acquire` 再建 Impl。

修法（所有 client 包装层通用）：**构造顺序 = 先保证 eCAL 已初始化，再构造
任何 CServiceClient/ServiceClient**。Python 侧 `ecal.nanobind_core` 同理。

### 8.3 真根因二：eCAL 6.1 client 注册暖机 ~1-2s（双平台一致）

client 构造成功 ≠ 立即可调：client 自身的注册需约一个 registration_refresh
周期（实测 1~2s）才传播到 server，**窗口内调用必然超时**。实测时序：
构造后 `IsConnected()` 在 t≈1.03s 翻转 true，此后调用 100% 成功。

两侧包装层已内置处理，新代码不要绕过：

- Python：`SlamServiceClient.wait_for_service(timeout_ms=5000)`（构造后先调它）；
- C++：`SlamServiceClient` 构造尾部同步轮询 `IsConnected()` 最多 2s（调用方无感）。

编排/测试脚本注意：**server 进程也要等注册**（起进程后 sleep ≥2s 或等 ready
信号），否则第一个 client 调用可能落在 server 注册传播前。

### 8.4 有效手段：netstat 替代监控 API

**Windows 下 eCAL 监控 API 全部失效**（实测：Python `get_monitoring`
RuntimeError、C++ `eCAL::Monitoring::GetMonitoring` 失败、`ecal_mon_cli.exe -l`
挂死），不能靠它们看注册状态。替代手法：

```bash
# 1. 找进程 PID
#    Windows:                       WSL/Linux:
tasklist | grep -i slam_service    # pgrep -af datatools_slam_service

# 2. 看 server 是否已监听（注册成功的标志）
#    Windows（Git Bash）:
netstat -ano | grep <PID>          # 应有  TCP  0.0.0.0:<动态端口>  LISTENING

# 3. 看 client 是否在尝试连接
netstat -ano | grep <PID>          # SYN_SENT 指向 server 端口 = 注册已传播；
                                   # 一条到 server 端口的条目都没有 = 未传播（回 §8.2/§8.3）
```

配套排查法（定位是库行为还是自己代码）：**对照矩阵** —— 裸 nanobind/C API
vs 本仓库包装层 × C++ server vs Python 桩 × C++ client vs Python client，
哪个组合挂哪组合通，一眼圈定问题层。

### 8.5 已排除的假因（别再浪费时间）

| 假因 | 结论 |
|---|---|
| Windows 防火墙 | 普通 TCP 本机回环 + LAN 全通，非肇因 |
| 组播 join 报 10049（127/8 段） | 确实存在，但 pub/service 走 TCP/SHM 不受影响 |
| SHM vs network 模式切换 | 两模式下症状一致，非肇因 |
| 双端 eCAL 版本不匹配 | 实测双端均 6.1.1 |
| client 需预声明 method_information_set | 裸 client 空集合也能通 |

### 8.6 进程干净检查（编排前必做）

残留的僵尸 server 会抢服务名，让新起的服务对拍行为诡异。排障时先清场：

```bash
# Windows（Git Bash）:                          # WSL/Linux:
taskkill //F //IM datatools_slam_service_server_example.exe
pkill -f "datatools_slam_service_[sei]"   # ⚠️ 模式加字符类避自匹配，
                                          #    否则 pkill 匹配到自己命令行把 shell 杀掉
```

另：Windows 默认代码页 GBK，Python subprocess 读子进程输出一律显式
`encoding="utf-8", errors="replace"`，并设 `PYTHONIOENCODING=utf-8`。

### 8.7 编排侧：xmake task 与 Python 驱动的三个坑（R7 期 3 实测）

跑全链路 `xmake e2e` 验证时揪出，均已修（commit 5720304）。凡是「task/脚本
里按配置挑套件」的写法都适用：

**① xmake 3.0.9 task `on_run` 域读配置不可信。** 三条路实测全部与持久化
配置不一致：`has_config`、全局 `get_config`、甚至
`import("core.project.config") + config.load() + config.get`——持久化
zmq/ws/ecal 全 true 时，on_run 里只有 zmq 可见；而同一份 config.load
代码在 `xmake l <脚本>` 域却能读全。临时 lua 探针
（`xmake l _probe.lua` 打印 `config.get(...)`）是验证此类问题的有效手段。
**修法**：别在 on_run 里按配置过滤，改为跑全部套件、缺依赖由
run_tests.py 自行 SKIP（SKIP 不判 FAIL）。

**② `xmake f -o <独立目录>` 会改写全局持久化配置。** run_tests.py 各套件
用独立构建目录（`.xmake_tests/<套件>`），但每次 `xmake f` 都在重写全局
配置——e2e 跑完后持久化配置 = 最后一个套件的选项（如 zmq-only）。
**推论**：不要依赖 e2e 之前的 `xmake f` 状态；e2e 跑完需重新配置日常
开发环境。

**③ GBK 管道下 `↔`(U+2194) 编码崩溃。** `xmake e2e` 的管道环境里 Python
stdout 默认走本地编码（Windows GBK）：中文能过，`↔` 直接
`UnicodeEncodeError` 崩掉整个套件——单跑正常、进 task 就挂，极具迷惑性。
**修法**（两层都上）：Python 驱动入口对 stdout/stderr
`reconfigure(encoding="utf-8", errors="replace")`；调用方
（xmake task）`os.setenv("PYTHONIOENCODING", "utf-8")` 兜底子进程。

**排障手法附注**：`cmd //c "... | tail"` 里管道会吞退出码（需
`set -o pipefail`），且 xmake 失败时输出常被 tail 截掉。验证 exit code
一律落文件再 `echo $?`：`xmake ... > /tmp/x.log 2>&1; echo $?`。

