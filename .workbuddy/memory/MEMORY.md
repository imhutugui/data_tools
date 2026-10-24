# data_tools 项目长期约定

## C++ 库动态库化（2026-10-24，`--shared` 默认开；当日下午闭环）

1. `datatools_cpp` / `datatools_protos` / `tf2_zmq` 默认 `set_kind("shared")`。
   **`datatools_cpp` 本体** Windows 导出用 `add_rules("utils.symbols.export_all", {export_classes = true})`
   （扫 .obj 生成 .def），源码里不写 `__declspec(dllexport)`。
   **`datatools_protos`（gencode）是例外，不走 .def**，见第 6 条。
2. **protobuf 必须共享**：`add_requires("protobuf-cpp", {configs={shared=true}})`；
   描述符池是 libprotobuf 的进程级单例，静态 = 每个模块一份池。
   **abseil 保持静态**（共享 abseil 会让 protoc.exe 起不来，0xC0000135）。
3. **gencode 进程内只能一份**（protos 也 shared），池唯一后重复注册直接中止进程；
   whole-archive 全部取消，`--shared=n` 才需要。
4. `export.hpp` / `visibility_control.h` 三态里**只有静态那一支有内容**：
   dllexport 与 .def 重复导出 → LNK4197；dllimport 会让"库内从未实例化的类"
   （隐式 ctor/dtor，如 ConverterRegistry）LNK2019。
5. shared target 加链接标志用 **`add_shflags`**（`add_ldflags` 被静默丢弃）。
   库的**私有**包（lz4/sqlite3/openssl）不再传播给 exe，exe 自己要用得显式声明。
6. **gencode 跨 DLL 边界（AV/LNK2019 已解）**：protos 用 protoc
   `--cpp_out=dllexport_decl=DATATOOLS_PROTOS_API:`（自写 rule
   `datatools.proto_cpp` 复刻内置 rule 才能注入；内置把 `--cpp_out` 写死），
   protos 宏 = dllexport、消费方 = dllimport（public 传播）。
   .def 方案对 protobuf 36.x 的 inline setter 无解（.pb.cc 不调用就不生成符号，
   .def 扫不到；dllimport 强制 `__imp_set_height` → LNK2019 ×22）。
   dllexport 让 MSVC 无条件生成全部 inline 成员，导出表 1610 符号。
   protos 上**不能再挂 export_all**（LNK4197）。
7. **Windows 运行时 DLL 不自动搬**：`datatools_protos` 挂 `after_build` 从
   protobuf-cpp 包 bin/ 拷 libprotobuf.dll / libutf8_range.dll / libutf8_validity.dll
   到 targetdir（shared+Windows），否则全部 exe 0xC0000135。
8. 改包配置后必须 `xmake f -c`（**但它不清 .objs/.gens** —— 改宏/换 rule 后必须
   `rm -rf build/.objs build/.gens`，否则 depcache 命中拿旧 .obj 链"新"DLL，
   导出表全空极具迷惑性）。
9. **build 目录跟随 cwd**：`-P` 模式仓库根构建落 `E:\work\data_tools\build\`
   （陈旧旧战场），`datatools_cpp/` 下构建才落 `datatools_cpp/build/`。
10. Git Bash 的 `MSYSTEM=MINGW64` 泄漏进 cmd.exe → xmake 误判 mingw →
    "cannot get program for cc"；必须 `-p windows --host=windows`。
11. 测试终态：`--shared=y` 默认 9 套 C++ 全绿（unit json/schema、logging、source、
    generic、crosscheck、registry、proto_to_cdr、ack）+ Python test_ack_client 16 过；
    C++ producer(DLL) → Python 裸 SUB 跨语言线格式字节级验证通过。
12. **ros2_std 的 proto 字段号是 rosidl_adapter 生成的百万级大数**（如
    Imu.header=242399333），不是 1-7；wire dump 解出奇怪字段号别当损坏。

## 背压（R5）与逐点时刻（R6.2）硬约定

1. 背压语义 = 阻塞发布端不是丢弃。ZMQ/eCAL 共用 `datatools/backend/backpressure.py::AckBackpressure`，语义必须一致。
2. 消费端 connect ack 通道后**先 `ff.pack_ack(0)` hello 再逐条回**（否则晚连上的消费端死锁）。`ack_timeout`(默认10s) 兜底 ERROR + fail-open。
3. ack 是计数令牌不是序号确认，发布端按条数递减。**每一条帧各回一条**
   （2026-10-14 载荷级格式起无 EOF 特例：EOF 控制帧随帧头一起被去掉；少回一条
   会让在途额度永久少一格，未订阅 topic 的帧也占额度、也要回）。
4. eCAL 必须显式开背压 `--ecal-max-inflight`（v6.1.1 实测发 3000 条只活 2 条，发布端 0.008s 跑完不阻塞）；Python 绑定无 QOS 接口。
5. R6.2 外推会丢点（越界 layer + line 锚点），返回数组比输入短，调用方必须用 `keep_mask` 同步裁剪其它列。**`max(t_off)` 必须 0.1s 量级；落在 1.0 附近 = 又写成归一化值。**
6. 缺 line/ring 或 `time_mode=hw` 缺 time 字段 → 抛 `TimeExtrapError`，别静默返回全 0。判断有无 time 字段用 `parsed["has_time_field"]`（`len(time_offset)>0` 恒真，无字段时返回全 0 列表）。
7. 配置必须在**建后端之前**写进 `backend_config`（后端 `__init__` 已读 `max_inflight`，构造后赋值无效）。

⚠️ `test_backpressure.py` 负载下 flaky（慢消费端用例依赖真实墙钟，`ack_timeout` 被拖到降级）。**判回归先 `--ignore=datatools/tests/test_backpressure.py`。**

## 线格式（2026-10-14 d1aa4ef 起分两套，硬性）

- **ZMQ / eCAL：载荷级裸 proto** —— `[topic frame][裸 proto payload]`，**无
  `[8B ts][1B ver]` 帧头、无 EOF 控制帧**（时间戳在 proto 的 header.stamp 里；
  流结束靠消费端空闲超时判定）。外部工具（eCAL Monitor / PlotJuggler）可直接按
  schema 解。C++ 入口 `message_publisher.cpp::publish()`（frame[0]=topic、
  frame[1]=裸字节），`publish_proto` **不得**再过 `pack_proto`（会叠加帧头）。
- **WS-raw：仍保留 `[8B 大端 timestamp_ns][1B schema_ver][protobuf payload]`**
  （Foxglove v1 走 `send_message(fid, ts, payload)` 原生字段，是第三种）。
  入口 `datatools/backend/frame_format.py::pack_frame()`（`struct.pack(">qB", ts, ver)`）。
- ⚠️ ros2_std 的 proto 字段号是 rosidl_adapter 生成的**百万级大数**，不是 1-7。
- 改线上格式时 **README 与 ARCHITECTURE 两份文档都要同步**（旧描述曾错留"ZMQ 未附加时间戳前缀"）。

## 通用 ROS→Protobuf 转换（R8）详见 docs/GENERIC_ROS_CONVERTER.md

1. CDR/ROS1 字节布局必须从 msg 定义推导，不能从 proto descriptor 反推（`rosidl_adapter_proto` 有损：uint8→uint32、uint8[]→bytes，不可逆）。
2. `rosmsg_defs._BUILTIN_DEFS` 里 `builtin_interfaces/msg/Time`/`Duration` 不能删（经 Header.stamp 依赖）。
3. msg 解析两陷阱：`float64 x 0` 第三列是默认值；`uint8[<=3] x` 含 `=` 但不是常量。两个解析器要一致。
4. `TopicConverter.convert()` 加参数时 6 个手写 converter 必须同步签名（registry 显式传 kwargs）。
5. protobuf 7.x upb 无 `FieldDescriptor.label`，判 repeated 用 `fd.is_repeated`。
6. 失败告警按 topic 去重（`registry._warn_once`）。
7. db3 的 `schema_definition` 恒 `b""`，只存 type 名，100% 依赖本地 `.msg` 索引（141 类型）——最易悄悄退化。已用 `E:/dataset/ZF0701/ZF0701_0.db3`（1GB/42067条）验证全量成功。

### C++ 侧已踩坑（勿回退）
- `proto_fill.cpp`：proto 中无对应字段时**跳过**（kSkip），不得让整条消息失败——对齐 Python `generic.py` 的 `if fd is None: continue`。典型 ROS1 `Header.seq`。曾因 return false 使 LaserScan/Odometry 整条 topic 一帧不出，症状与"数据集没这个 topic"同形。**全字段被跳过仍算失败**（否则调用方拿到纯默认值消息）。
- `mcap_reader.cpp` 的 `emit`：`schema_name/schema_definition` 须是直指 `schemas_` 的 `string_view`，不能写 `sc ? sc->name : std::string()`（条件运算符产出临时 string，语句结束即悬空 → schema_name 变随机二进制）。
- C++ proto 覆盖只有 16 个（`proto/ros2_std`）vs Python 196（`proto/interfaces/proto_from_ros2`）。解法 `xmake f --proto_src_dir=.../proto/interfaces/proto_from_ros2`（xmake.lua:60），代价是 196 组 .pb.cc 编译变慢。
- C++ "按名字找类"等价 `proto_class_for()`：`DescriptorPool::generated_pool()->FindMessageTypeByName("sensor_msgs.msg.pb.Imu")` + `MessageFactory::generated_factory()->GetPrototype(d)->New()`。零新依赖，规避 DynamicMessage 的 `BuildFile` 重名冲突。
- protobuf 版本三套并存：Linux 3.12.4 / xrepo 36.0 / eCAL 捆绑 3.11.4。≥5.x 的 `file->name()` 返回 `absl::string_view`，传 `std::set<std::string>` 或返回 `std::string` 前须 `std::string(...)` 包一层。eCAL 3.11.4 无 `runtime_version.h`，`proto/cpp_ros2/`（3.12+ 产物）在 eCAL 下编译不过，须用 eCAL 自带 protoc 重生成。

### PointCloud2 向量化（已落地）
`cdr_parser.parse_cdr_pointcloud2` 有 numpy 结构化 dtype 快路径，`_pack_point_blob` 整列转 `<f4`。numpy 可选，异常回退慢路径。
实测（8 帧 153600 点）：端到端 **8.4x**（0.1777→0.0212s），blob 逐字节一致（`datatools/tests/bench_pcl_snapshot.py`）。
⚠️ 旧记录"135x"是错的量级（只测了 frombuffer）。保留 list 契约上限就是 8.4x；再快需让 parse 返回 ndarray（破坏性，未做）。
⚠️ **快路径曾静默失效一轮**：代码插在 `has_time`/`line_key` 等定义之前，`NameError` 被 `except Exception` 吞 → 回退慢路径，对拍仍 PASS。改完必须**同时看 cmp 和 bench**。

## proto→ROS2 反向链路（3489bdb，2026-10-16）

`ros2_proto_bridge/` + C++ `transform/generic/proto_to_cdr.{hpp,cpp}`。
- `TypeRegistry._discover` **不得往 `sys.path` 插 proto 目录**：会遮蔽系统真 ROS2 包（`sensor_msgs.msg` 只有 `Imu_pb2` 没有 `Imu`，`load_ros2_class` 恒 None），反过来先 import 真包则真包无 `*_pb2` 全 skip——两种顺序必坏一边。现在由 `_ensure_package` 在**真包 `__path__` 末尾追加** proto 目录；父包**预先一次性就位**（生成码跨包依赖，逐个就位报 "cannot import name"）。没装 ROS2 时合成带 proto `__path__` 的空包。
- 定长容器补齐：rclpy 的 fixed-size 数组（`double[36] covariance`）不允许空/短序列，proto3 repeated 可缺省 → 缺位按目标默认值尾部补齐。
- eCAL 真链路 e2e 已补（`test_proto_to_ros2.py::test_ecal_end_to_end`）；此前 ZMQ/WS 两条都不经过参与者注册与 SHM 投递。

## 跨平台与 eCAL（硬性）

1. macOS 不用 eCAL（无官方构建，SHM IPC 不可用），必须显式拒绝并指向 zmq/ws。
2. Windows/Linux eCAL 版本常不一致（v5↔v6 的 API 位置与回调签名都变过）：`initialize` v6 是 `(unit_name)`、v5 是 `(argv, name)`；`mon_*` 在 v6 废弃为 no-op。**发布端 `ecal_backend._initialize_ecal()` 是唯一分派实现，订阅端/桥也必须复用它，别另抄一份。**
3. eCAL 与 protobuf 强绑定：开启 eCAL 必须用其自带 protobuf，混链 xrepo/system 会 LNK2019。本机 eCAL C++ 在 `D:\Programs\eCAL`（protoc/libprotobuf 3.11.4）——本机唯一的 C++ protobuf 工具链。
4. 不确定的跨平台代码一律条件编译（C++）/平台判定（Python），不靠运行时碰巧报错。
   落地：Python `datatools/platform_compat.py`（`IS_WINDOWS` 等 + `ecal_version()`）；C++ 用 `DATATOOLS_CPP_HAS_ECAL`/`DATATOOLS_CPP_PLATFORM_*` 宏，**不要裸写 `_WIN32`/`__linux__`**。

## 对外 CLI 契约（D-1/D-2，硬接口，勿擅改字段名）

- **D-1**：stdout 只打**单个** JSON `{"file":str,"duration_ns":int|null,"topics":[{"name","schema","count","hz"可省}]}`。① 不得有其它 stdout 内容（`_cmd_list_json` 开头 `root.setLevel(WARNING)` 拦 lpp INFO）；② 拿不到给 null/省略，不臆造；③ 只读容器索引，不解码载荷。各 Source 实现 `time_range_ns()→(首ns,末ns)|None`。
  **C++ 等价物**：`datatools_inspect <file> [--filter STR]` + `source/inspect.hpp::inspect_file()`，三 reader 均有 `time_range_ns()`；db3 走 SQL MIN/MAX、mcap 走 summary Statistics、ros1 走 CHUNK_INFO header。slam_common 把 `datatools_argv_` 换成该 exe + 去掉 `list --json` 即可，解析不动。
  ⚠️ **话题顺序不是契约**（db3 按 name / ros1 按 conn / mcap 按首现 / C++ 按 channel id），消费端必须按 name 索引。
- **D-2 serve 就绪行**：`ctx.start()` 后、发布循环前逐后端打印 `{"event":"ready","bind":"<实际绑定地址>"}`。各 Backend 实现 `bind_address`（zmq `tcp://*`/`ipc://`、ws `ws://host:port`、ecal `ecal://process_name`）。bind 失败在打印前抛异常。

改 `--json` 输出或 ready 行结构前，先去 slam_common 对拍消费端（`src/comm/playback_manager.cpp`）。

## 统一日志 lpp（硬性）

- C++：`#include "datatools_logging.hpp"` → `LOG(I,...)` / `LOGF(I,"fmt",...)`（std::string 必须 `.c_str()`）。
- Python：`from datatools.lpp_log import get_logger`，**不要 `logging.getLogger()`**。
- 级别 D/I/W/E/F；ERROR/FATAL→stderr。CLI 表格/列表用 print()。
- `standalone_odometry` 不接入（glog 与 lpp 宏打架）。
- 落文件 `LPP_LOG_FILE`；C++ 热路径不逐条 flush。查并发以文件为准。

## 环境事实（本机 Windows）

- 跑测试/CLI 用 `C:\Python314\python.exe`（zmq/numpy/pytest/mcap_ros2 齐全）；默认 python 是裸 3.13。
- eCAL v6.1.1（Python 包）+ C++ 工具链 `D:\Programs\eCAL`。
- `datatools/tests/` 7 个 error 是既有（test_converters/test_ros1_parser 脚本式，依赖 `check` fixture）。
- bash 有 `timeout`：`timeout 90 python -m pytest <用例>` 定位挂死。
- **xmake 必须原生 PowerShell**（Git Bash 会把 host 判成 mingw → `cannot get program for cxx`）。语法用 `xmake build <target>`（写 `xmake <target>` 报 `invalid task`）。会话工具 stdout 被吞时 `xmake ... *> log` 落盘（UTF-16，iconv 转）再读。
- **xmake 3.1 `-P` 模式下 build 目录跟随 cwd**（仓库根跑会落到 `E:\work\data_tools\build\`，旧路径 exe 时间戳不变，极具迷惑性）。
- **MSVC：行注释行尾 `\` 是行继续符**，会吞掉下一行（C4010 + C2065）。注释别以反斜杠结尾。
- 本机装 ROS2 Humble 时 pytest 会加载 launch_testing 插件 → `LaunchLogger` 对新建 logger 强制 `propagate=False`，caplog 收不到记录；用例需临时打开 propagate 再还原。
- 回放节流（play.cpp）默认 speed=1.0 实时，Windows 已加 `timeBeginPeriod(1)`。验证 `datatools/tests/verify_replay_rate.py`。
- 资料库网页有登录墙，**不要用 WebFetch**，用 library skill。
- **出网走 Clash 代理 `http://127.0.0.1:7890`**（不是 7897）：git push 时环境自带
  的 `http_proxy=127.0.0.1:65208` 对 github CONNECT 返回 502，必须显式
  `git -c http.proxy=http://127.0.0.1:7890 -c https.proxy=http://127.0.0.1:7890 push`；
  不加就是 `schannel: server closed abruptly`。
- 写 md 一律用 Edit/Write：**bash `python -c` 写含反引号的中文 md 会被命令替换静默吞掉内联代码**，且 `\ufffd` 自检查不出。

## 环境事实（本机 macOS）

- xmake 在 `/Users/wenbow/.local/bin/xmake`(v3.0.9) 不在 PATH；Python 用 venv（Homebrew PEP668）。
- 数据集 `/Users/wenbow/ZF0701/ZF0701.mcap` + `ZF0701_0.db3`。github.com 不可达，codeload/pypi 可达。
- 有 protobuf-cpp 28.1/abseil/boost 1.86/lz4 + protoc-28.1 gencode；Python gencode 锁 `grpcio-tools==1.68.1`(5.28.1)，本机 protoc 36.2 产物会 VersionError，**别顺手重生成**。
- 系统代理 127.0.0.1:7897：websockets≥14 默认 `proxy=True` 会把 `ws://localhost` 送 SOCKS 报 ImportError；新写 WS 客户端走 `ws_subscriber.py::_ws_connect()`（对环回归 `proxy=None`）。
- bash 的 grep 对 `\|` 转义失效，正则检索一律用 Grep 工具。
