# data_tools 项目长期约定

## 背压（R5）与逐点时刻（R6.2）硬约定

1. 背压语义=阻塞发布端不是丢弃。ZMQ/eCAL 共用 `datatools/backend/backpressure.py::AckBackpressure`，语义必须一致。
2. 消费端必须发 hello ack：connect ack 通道后先 `ff.pack_ack(0)` 再逐条回 ack（否则晚连上的消费端死锁——在途满后发布端停止发帧）。`ack_timeout`(默认10s) 兜底 ERROR+fail-open。
3. ack 是计数令牌不是序号确认：R3 帧 `[8B ts][1B ver][payload]` 无 seq 位，发布端按条数递减。
4. eCAL 链路必须显式开背压 `--ecal-max-inflight`（v6.1.1 实测：发3000条只活2条，发布端0.008s跑完不阻塞）。Python 绑定无 QOS 接口。
5. R6.2 外推会丢点（越界 layer + line 锚点），返回数组比输入短，调用方必须用 `keep_mask` 同步裁剪其它列。
   **`max(t_off)` 必须在 0.1s 量级；落在 1.0 附近=又写成归一化值（历史错误形态）。**
6. 不要静默返回全0时刻：缺 line/ring 或 `time_mode=hw` 缺 time 字段→抛 `TimeExtrapError`。
7. 判断有没有 time 字段用 `parsed["has_time_field"]`，不要用 `len(time_offset)>0`（无字段时返回全0列表，判据恒真）。
8. 配置必须在建后端之前写进 `backend_config`（后端 `__init__` 已读 `max_inflight`，构造后赋值无效）。

### ⚠️ R5 背压测试 flaky（别当回归信号）
`test_backpressure.py` 负载下随机失败且失败用例不固定。根因：慢消费端用例依赖真实墙钟，`ack_timeout` 被拖到降级。**判回归先 `--ignore=datatools/tests/test_backpressure.py`。**

## R3 统一帧格式（硬性，文档曾写错）

三个后端（ZMQ / eCAL / WS-raw）**统一** `[8B 大端 timestamp_ns][1B schema_ver][protobuf payload]`，
打包入口 `datatools/backend/frame_format.py::pack_frame()`（`struct.pack(">qB", ts, ver)`），
与 C++ `TS_PREFIX_SIZE`（8）对齐；C++ `TopicMessage.timestamp_ns` 取这 8B 前缀。
例外：Foxglove v1 协议走 `send_message(fid, ts, payload)` 原生字段，不是自定义前缀。

⚠️ R3 之前 ZMQ 只有 1B 前缀、时间戳靠 proto `header.stamp`；README/ARCHITECTURE
都还留着旧描述（"ZMQ 未附加时间戳前缀"），2026-10-01 已按代码改正。改线上格式时
**两份文档都要同步**，别只改一处。

⚠️ 教训：用 bash `python -c "..."` 写含反引号的中文 md 会被**命令替换静默吞掉内联代码**，
`\ufffd` 自检查不出来（不是坏字符，是内容消失）。写 md 一律用 Edit/Write 工具，别走 bash。

## 通用 ROS→Protobuf 转换（R8，硬性）

详见 `docs/GENERIC_ROS_CONVERTER.md`。核心：
1. CDR/ROS1 字节布局必须从 msg 定义推导，不能从 proto descriptor 反推（`rosidl_adapter_proto` 映射有损：uint8→uint32、uint8[]→bytes，不可逆）。
2. `rosmsg_defs._BUILTIN_DEFS` 的 `builtin_interfaces/msg/Time`/`Duration` 不能删（经 Header.stamp 依赖）。
3. msg 定义两陷阱：`float64 x 0` 第三列是默认值；`uint8[<=3] x` 含 `=` 但不是常量（用 `_CONST_RE` 判，`split()` 取前两列）。两个解析器要一致。
4. `TopicConverter.convert()` 加参数时 6 个手写 converter 必须同步签名（registry 显式传 kwargs）。
5. protobuf 7.x upb 没有 `FieldDescriptor.label`，判 repeated 用 `fd.is_repeated`。
6. 失败告警按 topic 去重（`registry._warn_once`）。
7. db3（rosbag2 SQLite）不带 msg 定义文本（`schema_definition` 恒 `b""`），只存 type 名，100% 依赖本地 `.msg` 索引（141类型）。最易悄悄退化。
   已用 `E:/dataset/ZF0701/ZF0701_0.db3`（1GB,42067条）验证：全量成功。

### ⚠️ C++ proto_fill / mcap_reader 已踩坑（勿回退，2026-10-09）
- `proto_fill.cpp` 的 `set_leaf`/`fill_one`：proto 中无对应字段（`fd==nullptr`）时
  **`return true` 跳过**，不得 `return false` 让整条消息失败——与 Python 端
  `generic.py` 的 `if fd is None: continue` 对齐。典型：ROS1 `Header.seq`、
  ROS2 `std_msgs/msg/Header` 已无 seq。曾因 `return false` 导致
  LaserScan/Odometry **整条 topic 一帧都出不来**，症状与"数据集没有这个 topic"同形。
- `mcap_reader.cpp` 的 `emit`：`RawMessage.schema_name/schema_definition` 必须是
  `std::string_view` 直指 `schemas_` 稳定存储，**不能**写 `sc ? sc->name : std::string()`——
  条件运算符统一类型是临时 `std::string`（纯右值），赋给 `string_view` 后语句结束即悬空
  （实测 schema_name 变随机二进制、转换器全失败）。

### ⚠️ C++ 侧 proto 覆盖只有 16 个（前置阻塞）
`proto/ros2_std`=16（C++现用）/ `proto/interfaces/proto_from_ros2`=196（Python现用）/ `proto/interfaces/msg_from_ros2`=139（msg定义，C++没有）。
两侧 `.proto` 同源，解法 `xmake f --proto_src_dir=.../proto/interfaces/proto_from_ros2`（xmake.lua:60）。代价：196组.pb.cc 编译变慢，建议可选开关。

### C++ 通用 msg→proto：gencode Reflection（✅ 2026-10-01 本机验证通过）
C++ 侧"按字符串名字找类"，等价 Python `proto_class_for()`：
```cpp
const Descriptor* d = DescriptorPool::generated_pool()->FindMessageTypeByName("sensor_msgs.msg.pb.Imu");
const Message* p = MessageFactory::generated_factory()->GetPrototype(d);
std::unique_ptr<Message> m(p->New());   // Reflection::SetXXX 填字段
```
gencode 静态初始化自动注册进全局表，零新依赖，自动规避 DynamicMessage 的 `BuildFile` 重名冲突。
其余候选（rosx_introspection 许可证未核实 MPL-2.0 vs MIT；rosidl_typesupport_introspection_cpp 需 ROS2 全套）均不采用。
详见 `docs/CPP_GENERIC_CONVERTER_SURVEY.md` §8 本机验证记录。

**第 1 步（proto 覆盖扩到 196）已 xmake 验证落地**（2026-10-01 收尾）：`xmake f --ecal=y --proto_src_dir=.../proto/interfaces/proto_from_ros2` 必须在**原生 PowerShell** 下跑（Git Bash 会把 host 判成 mingw、mingw SDK 为 nil → build 报 `cannot get program for cxx`，加 `--toolchain=msvc` 也因 host=mingw 报 `not found`）。`xmake build` 全量（196 gencode 编译 + 库链接 + tests）= **50.3s**，产物 `datatools_cpp.lib` = **48.20 MB**；gencode 由 eCAL protoc 3.11.4 现场生成、按子目录隔离 `.obj`，5 组同名 basename（GoalStatus 等）零冲突（无 LNK4042，链接 `build ok` 即铁证）。xmake.lua 的 `on_load` 已修：eCAL 模式把 protoc 指向 `ECAL_DIR/bin/protoc.exe`（按 `is_host("windows")` 选后缀、逐后缀尝试；protoc 是 host 工具不能用 `is_plat`）。完整设计见 `docs/CPP_DESIGN.md`。

### protobuf 版本分裂（三套并存，已咬过）
- Linux 系统 **3.12.4**，Windows/macOS xrepo **36.0**，eCAL 捆绑 **3.11.4**（见下）。
- `file->name()`/`full_name()`：protobuf ≥5.x 返回 `absl::string_view`（≤4.x 是 `const std::string&`），传给 `std::set<std::string>` 或 return 给 `std::string` 前必须 `std::string(...)` 包一层（MSVC 报错）。`proto_schema.hpp:94-99` 有实例。
- **eCAL 3.11.4 不含 `google/protobuf/runtime_version.h`**（3.12+ 才有）。现有 `proto/cpp_ros2/`（198 gencode，3.12+ protoc 生成）在 eCAL 下编译不过 → **必须用 eCAL 自带 protoc 3.11.4 重新生成**，不要复用 cpp_ros2。

### PointCloud2 解析向量化 ✅ 已落地（a08a80e，2026-10-01）
`cdr_parser.parse_cdr_pointcloud2` 加 numpy 结构化 dtype 快路径（按 PointField 的
offset/datatype 建 dtype + `np.frombuffer`），异常/无 numpy 时回退原逐点循环；
`converters/pointcloud2.py::_pack_point_blob` 也从逐点 `struct.pack_into` 改为
整列转 `<f4` + `tobytes()`。numpy 是**可选**依赖。

实测（ZF0701_0.db3 `/vanjee_points722f`，8 帧 153600 点 @19200 点/帧）：
parse 0.1587→0.0106s（15x）、pack 0.0208→0.0106s（2x）、合计 0.1777→0.0212s（**8.4x**）。
blob 与旧实现**逐字节一致**（`datatools/tests/bench_pcl_snapshot.py`：
`save` 存基准 / `cmp` 逐值+逐字节对拍 / `bench` 计时）。

⚠️ **旧记录里"135x"是错的量级**：那只测了 `frombuffer`（0.0005s/8帧），没算
`tolist()`。保留 list 契约就必须造 153600×6 个 Python float，**实测上限就是 15x（解析）
/ 8.4x（端到端）**。想再快只能让 parse 返回 ndarray（破坏性契约变更，未做）。

### ⚠️ 快路径曾静默失效整整一轮（改同类代码务必先看）
初版把快路径代码插在 `has_time`/`time_key`/`has_line`/`line_key` **定义之前**，
触发 `NameError` 被 `except Exception` 吞掉 → 静默回退慢路径，计时纹丝不动、
对拍却仍 PASS（因为结果本就一致）。**快/慢路径结果一致时，`cmp` 查不出回退，
只有计时能暴露。** 改完必须同时看 `cmp` 和 `bench`。

### gencode 生成器（Python 侧，对 slam_common 零影响）
锁 `grpcio-tools==1.68.1`（protoc 28.1→gencode 5.28.1）。生成器≤运行时，别用最新 protoc。
```bash
cd datatools/proto/ros2_std
python -m grpc_tools.protoc -I. --python_out=. $(find . -name "*.proto" | sed 's|^\./||')
```

## 跨平台与 eCAL（硬性）
1. macOS 不用 eCAL（无官方构建，共享内存 IPC 不可用），必须显式拒绝并指向 zmq/ws。
2. Windows/Linux eCAL 版本常不一致，代码区分平台+版本（v5↔v6 API 位置与回调签名都变过）。
3. **eCAL 与 protobuf 版本强绑定**：eCAL 安装树自带 protobuf 运行时，开启 eCAL 必须用自带那份，混链 xrepo/system 会 LNK2019/undefined symbol。C++ 侧 `--ecal=y` 不引入 xrepo protobuf-cpp。
   - **本机 eCAL 在 `D:\Programs\eCAL`，捆绑 protobuf 3.11.4（protoc/libprotobuf/headers 一致）。** 这是本机唯一的 C++ protobuf 开发工具链——纠正了之前"本机无 protobuf 开发库"的误判。
4. 不确定能否跨平台的代码一律条件编译（C++）/平台判定（Python），不靠运行时碰巧报错。

### 落地位置
- Python：`datatools/platform_compat.py` 提供 `IS_MACOS/IS_WINDOWS/IS_LINUX`、`require_platform()`、`ecal_version()`。
- C++：`datatools_cpp.hpp` 用 `DATATOOLS_CPP_HAS_ECAL`/`HAS_WS` 宏；xmake.lua 定义 `DATATOOLS_CPP_PLATFORM_*` 与 `--ecal_version` 触发的 `DATATOOLS_CPP_ECAL_VERSION_*`。**不要裸写 `__linux__`/`_WIN32`/`__APPLE__`。**

## 对外 CLI 契约（D-1/D-2，硬接口，勿擅改字段名）

datatools 作为 slam_common `slam_runner` 子进程的数据源，有两个锁定契约
（见 slam_common `docs/WEB_DATASET_WORKFLOW_DESIGN.md` §5.3），字段名改动会
直接破坏对接：

- **D-1 `list --json`**：向 stdout 打印**单个** JSON 对象
  `{"file":str, "duration_ns":int|null, "topics":[{"name":str,"schema":str,"count":int,"hz":float 可省}]}`。
  硬约束：① stdout 除这个对象外不得有任何其它内容（lpp 日志转 WARNING→stderr，
  必须在 `_cmd_list_json` 开头 `root.setLevel(WARNING)` 才能拦住 INFO 污染）；
  ② duration_ns/hz 拿不到给 null/省略键，**不臆造**；③ 只读容器索引
  （db3 的 SQL `MIN/MAX(timestamp)`、mcap 的 summary Statistics、ros1 的
  CHUNK_INFO），不解码载荷。各 Source 实现 `time_range_ns()→(首ns,末ns)|None`。
  **C++ 等价物已落地（2026-10-09）**：`datatools_cpp` 三 reader 均有
  `time_range_ns()`；统一入口 `source/inspect.hpp::inspect_file()`；
  CLI `datatools_inspect <file> [--filter STR]`（stdout 单 JSON，旁白 stderr）。
  slam_common 只需把 `datatools_argv_` 换成该 exe + 去掉 `list --json` 前缀。
  ⚠️ 话题顺序不是 D-1 契约：Python 三容器顺序本就不一致（db3 按 name /
  ros1 按 conn / mcap 按首现），C++ 按 conn/channel id——消费端必须按 name 索引。
- **D-2 serve 就绪行**：`ctx.start()` 之后、发布循环之前，逐后端打印
  `{"event":"ready","bind":"<实际绑定地址>"}`（每后端一行）。消费端逐行读做
  子进程启动同步，不必猜端口再探测。各 Backend 实现 `bind_address`（zmq
  `tcp://*/ipc://`、ws `ws://host:port`、ecal `ecal://process_name`；未启动返回""）。
  错误路径（bind 失败）在打印前抛异常，不打 ready。

⚠️ 改 `--json` 输出或 ready 行 JSON 结构前，先去 slam_common 侧对拍消费端。

## 统一日志 lpp（硬性）
与 slam_common 同一份，格式逐字符对齐。
- C++：`#include "datatools_logging.hpp"` → `LOG(I,...)`（流式）/`LOGF(I,"fmt",...)`（printf，**std::string 必须 .c_str()**）。头在 `thirdparty/lpp/`。
- Python：`from datatools.lpp_log import get_logger`；**不要用 logging.getLogger()**。
- 级别 D/I/W/E/F；ERROR/FATAL→stderr，其余→stdout。CLI 表格/列表用 print()。
- `standalone_odometry` 不接入（glog 与 lpp 宏打架，保留 glog）。
- 落文件：`LPP_LOG_FILE` 环境变量或 `openLogFile`/`install(log_file=)`；C++ 侧关键节点手动 `flushLogFile()`（热路径不逐条 flush）。查并发以文件为准（终端跨线程不保证整行原子）。

## 环境事实（本机 Windows）
- 跑测试/CLI 用 `C:\Python314\python.exe`（zmq/numpy/pytest/mcap_ros2 齐全）；默认 python 是裸3.13 缺包。
- 本机装 eCAL v6.1.1（Python 包）+ **eCAL C++ 工具链 `D:\Programs\eCAL`（protoc/libprotobuf 3.11.4）**。
- eCAL v6 `initialize(unit_name)` 与 v5 不同；`mon_*` 在 v6 是 no-op。`ecal_backend.py` 已做版本探测。
- `datatools/tests/` 7 个 error 是既有（test_converters/test_ros1_parser 是脚本式，依赖 `check` fixture，非 pytest 原生）。
- bash 有 `timeout` 命令：`timeout 90 python -m pytest <用例>` 定位挂死。
- **xmake 3.1 `-P` 模式下 build 目录跟随 cwd**：在仓库根跑 `xmake -P datatools_cpp` 产物落在 `E:\work\data_tools\build\` 而非 datatools_cpp/build（日志说 linking 但旧路径 exe 时间戳不变，极具迷惑性）。
- **xmake 构建必须原生 PowerShell**；构建指定 target 的正确语法 `xmake build <target>`（`xmake <target>` 报 `invalid task`，即使 target 已注册）。会话工具 stdout 被吞时用 `xmake ... *> log` 落盘（UTF-16，iconv 转）再读。
- **MSVC：行注释行尾 `\` 是行继续符**（`// ... \（反斜杠）` 吞下一行，C4010+C2065）。注释别以反斜杠结尾。
- **D-1 的 C++ inspect（2026-10-09 落地）**：`datatools_inspect` CLI + `inspect_file()` 库入口；真实数据 db3/bag/mcap 三方对拍 hz 逐值一致。详见 memory/2026-10-09.md 与 CPP_DESIGN.md v0.16。
- **回放节流（play.cpp）**：默认 speed=1.0 实时，sleep_until 绝对对齐共享一条录制时间轴，Windows 已加 timeBeginPeriod(1)（15.6ms 默认粒度扛不住 200Hz）。验证脚本 `datatools/tests/verify_replay_rate.py`。
- 资料库网页有登录墙，**不要用 WebFetch**，用 library skill。

## 环境事实（本机 macOS）
- xmake `/Users/wenbow/.local/bin/xmake`(v3.0.9) 不在 PATH；Python 用 venv（Homebrew 是 PEP668 externally-managed）。
- 数据集 `/Users/wenbow/ZF0701/ZF0701.mcap`+`ZF0701_0.db3`。github.com 不可达，codeload.github.com/pypi 可达。
- 本机有 protobuf-cpp 28.1/abseil/boost 1.86/lz4 + protoc-28.1.0 生成的 gencode（仓库预生成 .pb.h 版本太旧报 "gencode is built with an incompatible version"）。
- Python gencode 用 `grpcio-tools==1.68.1`(gencode 5.28.1)；本机 protoc 36.2 产物会 VersionError，**别顺手重生成**。
- 系统代理在 127.0.0.1:7897，websockets≥14 默认 proxy=True 会把 `ws://localhost` 送 SOCKS 报 ImportError；已在 `ws_subscriber.py::_ws_connect()` 对环回传 `proxy=None`。新写 WS 客户端走此包装。
- bash 的 grep 对 `\|` 转义失效（疑似 rg 伪装），正则检索一律用 Grep 工具。
