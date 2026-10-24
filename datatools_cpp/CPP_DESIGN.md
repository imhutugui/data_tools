# datatools_cpp — C++ 数据解析方案 + C++ 发布/消费端设计

> **状态**: v0.14 — 构建系统由 CMake 迁移至 **xmake**（三平台统一），并针对 Windows 兼容做了源码级加固
> **日期**: 2026-09-20
> **前置条件**: Python 端（datatools）已支持 ZMQ/eCAL/WS 三后端发布 + ZMQ/eCAL/WS 三后端订阅
>
> ### v0.17 变更（proto → ROS2 CDR 编码器：反向链路补齐 + 对齐规则修正）
>
> 正向链路是 `ROS2 CDR → FieldValues → proto`（decode_to_fields +
> fill_message）；本次补齐反向 **proto → ROS2 CDR**，让订阅到的 proto
> 消息能还原成原始 ROS2 线格式（写 rosbag2 / 呂 ROS2 消费端）：
>
> - **新模块 `transform/generic/proto_to_cdr.{hpp,cpp}`**：
>   `encode_to_cdr(msg, tree, out, err)`（显式类型树）+
>   `proto_to_cdr(msg, out, inline_def, err)`（由 proto full name 反推
>   canonical → resolve_type 的一条龙）。失败语义对齐 fill_message：
>   任一字段对不上 → false 且 out 不写，不产出半截字节。
> - **对齐规则修正（影响既有 cdr_reader）**：真值夹具（rosbags/Fast-CDR
>   兼容）证实是**逐标量对齐**（model B）：嵌套消息入口**不做**结构级对齐，
>   padding 相对流起点算。判别用例 NavSatFix（frame_id 2 字符 →
>   NavSatStatus.int8 落在 body 偏移 15）按旧规则会多垫 1 字节读错。
>   `cdr_reader.cpp` 已改；`rosmsg_defs` 补 `struct_align/scalar_layout`
>   辅助（含 uint8 族 = 1 的特例）。
> - **uint8[] bytes 形态**：rosidl → proto 惯例里变长 `uint8[] data` 可能映射
>   成非 repeated 的 `bytes`（如 PointCloud2），编码器按 blob.size() 补 u32
>   count，与 repeated uint8[] 等价。
> - **测试 `tests/test_proto_to_cdr.cpp`**（xmake target
>   `datatools_cpp_proto_to_cdr_test`，tests+source 开关下）：rosbags 真值
>   夹具 9 类消息（Header/NavSatFix/Imu/Odometry/PointCloud2/LaserScan/
>   Path/TFMessage/JointState）encode 逐字节 + decode 回归 + CDR→proto→CDR
>   闭环 + 失败路径，共 137 checks 全 PASS；夹具由
>   `tests/gen_proto_to_cdr_refs.py` 从 rosbags ROS2_Humble 语料生成（勿手改），
>   内嵌 .msg 定义兜底，缺本地语料的机器也能跑。
> - **踩坑1：MsgFileIndex 向上查找 bug**：`is_directory(cand, ec)` 对不存在的
>   候选会置 ec → 循环条件 `!ec` 第一次落空就 break，从子目录运行时永远走不到
>   仓库根（test_generic/registry 的解析失败都是它）。已改每层独立 error_code。
> - **踩坑2：测试用例 proto full name 包名写错**（Odometry/Path 是 nav_msgs、
>   TFMessage 是 tf2_msgs），new_message_by_name 按名查 gencode 直接 nullptr。
> - 新增 gencode：`proto/ros2_std` 补 NavSatFix/NavSatStatus/JointState 三个 proto。
>
> ### v0.16 变更（D-1 inspect：C++ 容器话题探查，slam_common 脱离 Python 依赖）
>
> slam_common 的 `playback_manager` 目前 spawn Python `datatools list --json`
> 做数据集探查（D-1）；本次把这条链路补齐为 C++ 实现：
>
> - **三个 reader 补 `time_range_ns()`**（D-1 的 duration 来源，语义逐字对齐
>   Python 端三个 source）：
>   - db3：SQL `MIN/MAX(timestamp)`，不回读 data BLOB；
>   - mcap：summary Statistics 的 start/end（此前 `parse_statistics` 已读到
>     但被 `(void)` 丢弃）；
>   - ros1：CHUNK_INFO header 的 start_time/end_time（secs+nsecs 组合）+
>     未分块 MSG_DATA 的时间，取 min(starts)/max(ends)。
> - **统一入口 `source/inspect.hpp`**：`detect_bag_kind`（16 字节嗅探，对齐
>   Python `_detect_container_format`，Unknown 回退按 mcap 处理）→
>   `inspect_file(path, filter)` → `inspect_to_d1_json()`（手写序列化，
>   字段顺序与 Python json.dumps 一致；json_lite 的 object 是 std::map，
>   dump 时 key 按字母序，故不用它）。hz = round3(count·1e9/duration)。
> - **CLI `datatools_inspect <file> [--filter STR]`**（xmake target 在
>   examples 开关下）：stdout 只打一个 D-1 JSON 对象，旁白一律 stderr；
>   不接 lpp（避免日志污染 stdout）。slam_common 把 spawn 目标换成
>   `datatools_inspect <abs>`（去掉 `list --json` 前缀）即可脱 Python。
> - **话题顺序不是 D-1 契约**：Python 端三种容器 discover() 顺序本就不一致
>   （db3 按 name、ros1 按 conn、mcap 按首现），C++ mcap/ros1 按 channel id /
>   conn id——消费端必须按 name 索引（slam_common 的 classifyTopicRole 就是）。
> - 验证：合成 bag/db3 单测 15 项 + 真实数据三方对拍——ZF0701_0.db3、
>   F1/un_lidar.bag、由 db3 转制的 mcap 样例，duration_ns / count / hz
>   与 Python `list --json` 逐值一致（hz 精确到第三位小数）。
> - 踩坑：`// 注释行尾写反斜杠续行` 会被 MSVC 当行继续符吞掉下一行
>   （C4010 warning + 后续 C2065）。

> ### v0.15 变更（Windows 真机构建验证通过 + 由此暴露的 6 处真实缺陷）
>
> 在 Windows / MSVC 14.51（VS 2026）+ xrepo 依赖下，`datatools_cpp` 已从零完成
> 配置 → 构建 → 运行自检，全部通过（详见 §5「Windows 构建验证结果」）。过程中
> 暴露并修掉了 6 个**真实缺陷**——它们都不是构建系统本身的问题：
>
> - 🐛 **proto 跨项目共用导致内置 rule 路径错配**：`.proto` 根在项目之外
>   （`../standalone_odometry/proto_gen/cpp/ros2_std`），而 xmake 的
>   `protobuf.cpp` rule 用两套互不相干的机制决定路径——期望路径来自「源文件目录」
>   并按 `core/project/target.lua:1684` 把 `..` 消毒成 `__`，而 `--cpp_out`
>   用 `path.join(rootdir, proto_rootdir)` 纯字符串拼接。三者（消毒形式、
>   生成路径、`-I` 形式）必须同时对齐，见 §5「proto 代码生成」。
> - 🐛 **公开宏泄漏了未公开的依赖**：`DATATOOLS_CPP_HAS_ZMQ=1` 是 public，
>   而 `proto_utils.hpp` 在该宏下 `#include <zmq.hpp>`，但 `zeromq`/`cppzmq`
>   是按 private 引入的 → 下游 target 报 `C1083: 无法打开包括文件 "zmq.hpp"`。
>   已改为 `add_packages("zeromq", "cppzmq", {public = true})`。
> - 🐛 **`protobuf-cpp` 同理**：公开头 `proto_utils.hpp` / `proto_schema.hpp`
>   直接 include `<google/protobuf/...>`，该包必须 public。
> - 🐛 **`proto_public` 未设**：rule 里生成目录的 include 是否传播由
>   `fileconfig.proto_public` 决定（`rules/protobuf/proto.lua:79,92`），
>   不设则 examples/tests 找不到 `.pb.h`。
> - 🐛 **protobuf ≥ 5.x 访问器返回 `string_view`**：`proto_schema.hpp` 两处
>   （`file->name()`、`d->full_name()`）直接 `insert` / `return` 会被 MSVC 拒绝
>   （`std::string` 的 string_view 构造函数是 explicit，报 C2440）。旧版 protobuf
>   返回 `const std::string&`，所以 Linux 上从未暴露。已改为显式 `std::string(...)`。
> - 🐛 **target 名拼写**：`daatools_consumer_example` / `daatools_producer_example`
>   少一个 `t`，已修正为 `datatools_*`。
>
> 另有一处**结构性问题**：examples/tests 的源码自己 include 后端头文件
> （如 `tests/test_ws_subscriber.cpp` 用 `<boost/asio.hpp>`），而库的 boost 是
> 实现细节不公开传播。已在 `datatools_add_target()` 辅助函数里按开关声明后端依赖。
>
> ### v0.14 变更（构建系统 CMake → xmake + Windows 兼容加固）
>
> 背景：项目在 Ubuntu / macOS 下开发，但目标需要兼容 Windows。原 CMake 方案在
> Windows 上有三处结构性障碍：CMake 4.x 移除了 `FindBoost`；DLL 符号默认不导出；
> 依赖获取依赖 apt/brew（Windows 无对应物）。
>
> - 🔨 **构建系统迁移到 xmake**：`CMakeLists.txt` → `xmake.lua`，三平台统一
>   `xmake f -m release && xmake`；依赖全部交给 xrepo，不依赖系统包管理器。
> - 🪟 **符号导出**：新增 `include/datatools_cpp/export.hpp`，定义 `DATATOOLS_CPP_API`。
>   Windows 的 DLL **默认不导出任何符号**，共享库必须显式 `__declspec(dllexport/dllimport)`。
>   已为 6 个公开类（`MessagePublisher` / `MessageConsumer` / `EcalPublisher` /
>   `EcalConsumer` / `WsPublisher` / `WsSubscriber`）与 `ecal_runtime` 的 4 个自由函数加宏。
>   静态库模式定义 `DATATOOLS_CPP_STATIC` 使宏展开为空，行为与迁移前一致。
>
>   > **2026-10-24 更新（库默认改为动态库）**：`datatools_cpp` 本体的导出改由
>   > xmake 规则 `add_rules("utils.symbols.export_all", {export_classes = true})`
>   > 负责 —— 链接前扫本库全部 `.obj` 自动生成 `export_all.def`，链接器据此产出
>   > `.dll` + 导入库，源码里不再需要 `__declspec(dllexport)`。
>   > 因此 `export.hpp` 的三态里**只剩静态库那一支有内容**：构建 DLL 与消费方
>   > 两支都展开为空（写 dllexport 会与 .def 重复导出刷 LNK4197；写 dllimport
>   > 会让"库内部从未实例化过的类"取不到 `__imp_` 而 LNK2019）。
>   > 详见 `export.hpp` 文件头注释。
>   > ⚠️ **例外：`datatools_protos`（gencode）不走 .def**，改用 protoc 的
>   > `dllexport_decl` 注入 + 独立宏 `DATATOOLS_PROTOS_API`（protobuf 36.x 的
>   > inline setter .def 扫不到，详见下方「动态库化」小节）。
> - 🪟 **平台宏与系统库**：`WIN32_LEAN_AND_MEAN`（避免 `winsock.h` 与 `winsock2.h` 冲突）、
>   `NOMINMAX`（避免 `windows.h` 的 min/max 宏破坏 `std::min/max`）、`_WIN32_WINNT=0x0601`；
>   链接 `ws2_32` `mswsock`（Boost.Asio 需要）；MSVC 追加 `/utf-8`（源码含中文）
>   与 `/bigobj`（protobuf 生成代码段数易超限）。
> - 🧪 **测试脚本 bash → Python**：原 5 个脚本共约 1290 行，依赖 `mktemp` / `/dev/null` /
>   `nproc` / `find /usr` / `pkill` 等 Unix 专有设施，Windows 上无法运行。合并为
>   `tests/run_tests.py`（仅用 Python 标准库，exit 77 表示跳过），经 `xmake e2e` 调用。
> - 🗑️ **移除 CMake 专有的 proto 兼容性探测**：原方案的 `try_compile` 探测
>   「仓库预生成代码能否被本机 protobuf 编译」是为了绕过 gencode 版本耦合
>   （预生成代码由 protoc 7.35.1 产出，带 `runtime_version.h` 硬校验，本机 runtime
>   3.6.1 编译失败）。xmake 的 `protobuf.cpp` rule 直接从 `.proto` 生成，该问题不再存在。
> - 🪟 **Windows 命令修正**：从 Git Bash / MSYS2 调用时 xmake 会把 host 探测成 `msys`，
>   导致 `[host]` 包解析崩溃（`error: <no error object>`），必须加 `--host=windows`；
>   PowerShell / cmd 下不需要。完整命令见 §5「Windows 构建须知」。
> - 📦 **Boost 走 b2 路径**（`configs = {cmake = false}`）：xmake-repo 的 CMake 路径会把
>   未显式启用的库写进 `BOOST_EXCLUDE_LIBRARIES`，而被排除的库**头文件不安装**，
>   `asio` 因此缺失；且用配置项打开 `asio` 会生成不存在的 `libboost_asio` 链接项。
>   b2 路径先执行 `b2 headers`，装齐全部头文件。同时移除 `add_links("boost_system")`。
>
> ### v0.13 变更（CTest 收编 Python 套件 + 工具路径修复）
> - ✅ **CTest 新增 `datatools_py`**：`datatools/tests/run_ctest.sh` 逐套件跑
>   `test_e2e.py` 的 e2e/node/cross/ws；缺 Python 依赖退出 77 → Skipped，
>   websockets 缺失时自动剔除 ws 套件；一条 `ctest` 跑全部 8 个测试
> - 🔧 **工具硬编码路径修复**：`tools/validate_conversion.py`（`--mcap/--pcd-dir/--pcd-index/--topic/--output-dir`）、
>   `tools/test_conversion.py`（`--mcap-path` 必填）去掉写死的 macOS 路径；
>   `visualize_pcd.py` 参数化 + 自动取最新 PCD 子目录 + binary 格式明确报错
> - 🧹 **清理**：向后兼容垫片与 `attic/` 归档目录已删除（核实无外部引用）
>
> ### v0.12 变更（测试文件整合）
> - ♻️ **C++ 单元自检合并**：`test_json_lite.cpp` + `test_proto_schema.cpp` →
>   **`tests/test_unit.cpp`**（无参=全部，子命令 `json` / `schema` 选择）；
>   CTest 名称 `json_lite` / `proto_schema` 保持不变，覆盖能力不变
>
> ### v0.11 变更（时间戳语义约定 + 流式回放模式）
> - 📌 **时间戳语义约定成文（§3.4）**：`header.stamp` = CDR 载荷内的**传感器时间戳**，
>   禁止用 MCAP `publish_time` 填充（LiDAR/IMU 上报延迟差 ~120ms，静止回放无异常、
>   运动后 deskew 时序失配 → IESKF 匹配崩塌 → 轨迹发散，实测"200s 走 124km"）；
>   转换器已修复为优先传感器时间戳、publish_time 兜底
> - 📌 **流式回放模式成文（§3.5）**：`RawPrefix` 通道（`[1B msg_type][protobuf]`）+
>   流式转换（边读边转边发，内存有界）；**流结束 = 服务端干净关闭** → 客户端排空
>   接收队列 → flush 轨迹落盘 → 退出（异常断开才重连；重连计数成功后归零）
> - ✅ **真实数据端到端验证**：ZF0701.mcap（2003 帧 LiDAR + 40064 帧 IMU）流式回放 →
>   `standalone_odometry` 全量 2003/2003 位姿、110s、匹配率均值 0.73
>
> ### v0.10 变更（跨语言互验）
> - ✅ **六个跨语言互验场景全部实机通过**（`tests/test_xlang_interop.sh`，已入 CTest）：
>   C++ `WsPublisher`(raw/foxglove) ↔ Python、Python `WsBackend`(raw) ↔ C++ `WsSubscriber`、
>   C++ eCAL ↔ Python `EcalSubBackend`、Python `EcalBackend` ↔ C++ eCAL
> - ✅ **修复 Python `WsSubBackend` 真 bug**：Python `WsBackend` 把 `{"op":"binary"}` JSON 头经
>   `json.dumps().encode()` 以**二进制帧**发出，Python 订阅端把它当数据帧解析（自家 pub↔sub 不自洽）。
>   C++ 订阅端（Raw 模式）已兼容这种「二进制 JSON 头」，Python 订阅端也补了跳过逻辑
> - ✅ Python `EcalBackend`/`EcalSubBackend` 增加**新旧 ecal Python API 兼容层**
>   （新版 pip ecal5 把 `initialize/publisher/subscriber` 放在 `ecal.core.core` 子模块；
>   回调签名兼容 `f(topic, payload)` 与 `f(topic, payload, time)` 两种）
>
> ### v0.9 变更
> - ✅ **`WsPublisher` 客户端监控指标**：`stats()`（服务器级：accepted/closed/drops_total/
>   最慢客户端定位）+ `client_stats()`（每连接：远端地址、已发帧/字节、队列水位、
>   **丢帧数**、收到的控制帧、是否已订阅）；`WsSession` 在队列满时回调服务器累计
> - ✅ 新增 `examples/flood_example.cpp`（无间隔灌帧工具，实测把慢客户端推到
>   队列上限：4096 帧、丢 25872 帧）
> - ✅ **CTest 集成**：`DATATOOLS_CPP_ENABLE_TESTS=ON`（默认）注册全部测试 →
>   `cmake --build build && ctest --test-dir build --output-on-failure` 一键全跑；
>   缺依赖时脚本退出码 77 → CTest 自动 Skipped；RUN_SERIAL + 标签过滤（fast/ecal/ws/cmake）
>
> ### v0.8 变更
> - ✅ **`WsPublisher` advertise 内嵌真实 schema**：新增 `proto_schema.hpp`，用 protobuf 反射生成
>   `schemaName`（消息 full name）+ **base64 `FileDescriptorSet`**（含递归依赖、拓扑序）；
>   `advertise_proto<T>()` 自动填入 → **Foxglove Studio 直连即可解码 protobuf**
> - ✅ 新增 `tests/test_proto_schema.cpp`；`tests/test_ws_roundtrip.sh` 新增场景用 Python protobuf
>   独立解码 advertise 里的 FDS
> - ✅ `WsSubscriber` 新增 **`wss://`（TLS）** 支持：编译期探测 OpenSSL，运行时用
>   `set_tls_options()` 配置证书校验 / 自定义 CA（`WsTlsOptions`）
> - ✅ `WsSubscriber` 新增**断线自动重连**：`set_reconnect_options()`（`WsReconnectOptions`，
>   默认关闭），指数退避，重连成功后自动重新 advertise/subscribe
> - ✅ 新增 `is_reconnecting()` / `connect_count()`，可确认重连确实发生
> - ✅ `tests/test_ws_subscriber.sh` 新增场景：**wss:// 自签名证书**、**断线自动重连**（1B 前缀流 + Foxglove 两种）、
>   **TLS 关闭时优雅 SKIP 首个 TLS 场景**
>
> ### v0.7 变更
> - ✅ 新增 `ws_subscriber.hpp`：`WsSubscriber`（Boost.Beast WebSocket **客户端**，对齐 Python `WsSubBackend`）
> - ✅ 支持三种线上协议：**标准 Foxglove v1**、**Python WsBackend/WsSubBackend raw**、**1B msg_type 前缀流**（`ws_raw_prefix=True`）
> - ✅ 实现分层：`ws_subscriber_protocol`（解码/编码，无 Asio）+ `ws_subscriber_session`（连接）+ `ws_subscriber.cpp`（订阅端状态）
> - ✅ 新增示例 `examples/ws_consumer_example.cpp`、测试 `tests/test_ws_subscriber.{cpp,sh}`
>   （测试程序兼作 `rawprefix` 的内嵌 1B 前缀流服务端）
> - 至此 **C++ 端 ZMQ/eCAL/WS 三后端的发布与订阅均与 Python 端对齐**
>
> ### v0.6 变更
> - ♻️ 拆分原 686 行的 `ws_publisher.cpp` 为**协议层 / 连接层 / 服务器层**：
>   - `src/ws_protocol.{hpp,cpp}` — 协议编解码（serverInfo / advertise / 消息帧 / subscribe 解析），纯函数、无 Asio 依赖
>   - `src/ws_session.{hpp,cpp}` — **单个连接**（握手、读循环、订阅过滤、发送队列）
>   - `src/ws_publisher.cpp` — 服务器生命周期与公开 API（仅剩 accept / channel 表 / 分发）
> - ♻️ 连接层改经由 `WsSessionHost` 接口访问服务器，**移除 `friend class WsSession`**（不再需要触碰发布端私有类型）
> - 线上行为与线上格式完全不变（eCAL / WS / proto autogen 全部回归通过）
>
> ### v0.5 变更
> - ✅ 新增 `ws_publisher.hpp/.cpp`：`WsPublisher`（Boost.Beast WebSocket 服务器，对齐 Python `WsBackend`）
> - ✅ 支持两种协议：**标准 Foxglove v1**（默认，Foxglove Studio 可直连）与 **Python WsBackend raw 兼容格式**（可与 `WsSubBackend` 互通）
> - ✅ 新增 `json_lite.hpp`：无第三方依赖的极简 JSON 解析/序列化（解析不可信网络输入）
> - ✅ CMake 新增 `DATATOOLS_CPP_ENABLE_WS`（Boost.Beast，config 模式，兼容 CMake 4.x）
> - ✅ 新增示例 `examples/ws_{publisher,subscriber}_example.cpp`（后者兼作测试客户端）
> - ✅ 新增测试 `tests/test_ws_roundtrip.sh`（foxglove/raw × 单/多 topic × 多客户端 + 子协议协商）与 `tests/test_json_lite.cpp`
> - 至此 C++ 端三后端（ZMQ / eCAL / WS）与 Python 端能力对齐
>
> ### v0.4 变更
> - ✅ 示例支持**多 topic**：发布端 `topics` 参数逗号分隔（Imu / Odometry 按名分发），按帧轮转交错发布
> - ✅ 消费端支持多 topic 订阅、**按 topic 分别统计**（各自序号连续 / 时间戳单调 / 帧大小），并校验 `frame_id` 防串流
> - ✅ 消费端新增 `--exit-after N`（收到 N 帧后优雅退出，用于订阅端中途离线场景）
> - ✅ `tests/test_ecal_roundtrip.sh` 新增场景：**多 topic 同时收发**、**订阅端中途离线**（优雅退出 + SIGKILL 两种）
> - ✅ 验证发布端在订阅端离线后不受影响，且新订阅端可重新接入
>
> ### v0.3 变更
> - ✅ CMake 自动探测预生成 proto 与本机 protobuf runtime 的兼容性
> - ✅ 不兼容 / 缺失时自动用本机 `protoc` 生成到 `build/proto_gen`（`DATATOOLS_CPP_PROTO_AUTOGEN`，默认 ON）
> - ✅ 新增 `tests/test_proto_autogen.sh`（覆盖 兼容 / 不兼容 / 缺失 / 关闭 四种情形）
> - ✅ `tests/test_ecal_roundtrip.sh` 不再手动重新生成 proto，改由 CMake 处理
>
> ### v0.2 变更
> - ✅ 新增 `ecal_runtime.hpp/.cpp`：进程级 eCAL 生命周期（引用计数 Initialize/Finalize）+ topic 映射
> - ✅ 新增 `ecal_publisher.hpp/.cpp`：`EcalPublisher`（对齐 Python `EcalBackend`）
> - ✅ 新增 `ecal_consumer.hpp/.cpp`：`EcalConsumer`（对齐 Python `EcalSubBackend`）
> - ✅ 新增共享 `message_types.hpp`：`TopicMessage` / `MessageCallback`（ZMQ 与 eCAL 消费端共用）
> - ✅ CMake 新增 `DATATOOLS_CPP_ENABLE_ECAL`，并支持无 `ZMQConfig.cmake` 的发行版
> - ✅ 新增示例 `examples/ecal_{producer,consumer}_example.cpp`
> - ✅ 新增测试 `tests/test_ecal_roundtrip.sh`（小载荷 100 帧 + 大载荷 320KB/帧，均 PASS）
> - 未实现：C++ WS 后端（P2）——已由 v0.5 补齐（见下）

---

## 1. 目标

在 C++ 端实现与 Python `datatools` 对称的能力：

| 能力 | Python 端 | C++ 端（本设计） |
|---|---|---|
| 发布（Publisher） | `Backend.publish(topic, payload, ts_ns)` | `datatools::Publisher` |
| 订阅（Consumer） | `SubBackend`（ZMQ/eCAL/WS） | `datatools::MessageConsumer`（已有） |
| Proto 解析 | `google.protobuf` Python API | `google/protobuf` C++ API |
| 协议 | ZMQ 多帧 / eCAL 单帧 / WS（Foxglove v1 + binary） | 同左（ZMQ / eCAL / **WS** 均已实现） |

**C++ 发布端核心需求**：
1. **ZMQ 发布端**：`zmq_pub` socket + 多帧 `[topic_utf8, 1B_schema + payload]`
2. **eCAL 发布端**（Linux/Windows）：`ecal::publisher` 单帧 `[8B_ts + payload]`
3. **WS 发布端**：Boost.Beast WebSocket 服务器，实现 Foxglove 协议 v1（`serverInfo`/`advertise`/`subscribe`/binary）
4. **Proto 序列化**：`google::protobuf::Message::SerializeToString` 转 bytes
5. **Node API 对齐**（可选）：ROS 风格 `Node.create_publisher()` 等

**C++ 数据解析核心需求**：
1. 从 wire bytes 解析 protobuf 消息为强类型 C++ 对象
2. 支持 ZMQ 多帧格式（frame[0]=topic, frame[1]=`[1B_schema + payload]`）
3. 支持 eCAL 单帧格式（`[8B_ts + payload]`）
4. 支持 WS 二进制帧（`[8B_ts + payload]`）

---

## 2. 现有 C++ 基础设施（v0.5）

```
datatools_cpp/
├── xmake.lua                            # 开关：zmq / ecal / ws / tls / shared / proto_autogen
├── include/datatools_cpp/
│   ├── export.hpp              # 跨平台符号导出宏 DATATOOLS_CPP_API（v0.14，Windows DLL 必需）
│   ├── message_types.hpp       # TopicMessage + MessageCallback（后端共享）
│   ├── message_consumer.hpp    # ZMQ 消费端
│   ├── message_publisher.hpp   # ZMQ 发布端
│   ├── proto_utils.hpp         # proto 解析 / 打包
│   ├── proto_schema.hpp        # proto → schemaName + base64 FileDescriptorSet（v0.8）
│   ├── json_lite.hpp           # 极简 JSON（v0.5，无第三方依赖）
│   ├── ecal_runtime.hpp        # eCAL 进程级生命周期（v0.2）
│   ├── ecal_publisher.hpp      # eCAL 发布端（v0.2）
│   ├── ecal_consumer.hpp       # eCAL 消费端（v0.2）
│   ├── ws_publisher.hpp        # WebSocket / Foxglove v1 发布端（v0.5）
│   └── ws_subscriber.hpp       # WebSocket 订阅端（v0.7）
├── src/
│   ├── message_consumer.cpp    # ZMQ SUB 轮询实现
│   ├── message_publisher.cpp   # ZMQ PUB 实现
│   ├── ecal_runtime.cpp        # eCAL 引用计数生命周期（v0.2）
│   ├── ecal_publisher.cpp      # eCAL PUB 实现（v0.2）
│   ├── ecal_consumer.cpp       # eCAL SUB 实现（v0.2）
│   ├── ws_protocol.hpp         # WS 协议编解码（内部，v0.6）
│   ├── ws_protocol.cpp         # serverInfo / advertise / 帧 / subscribe 解析（v0.6）
│   ├── ws_session.hpp          # WS 单连接 + WsSessionHost 接口（内部，v0.6）
│   ├── ws_session.cpp          # 握手 / 读循环 / 发送队列（v0.6）
│   ├── ws_publisher.cpp        # WebSocket 服务器（accept + channel 表 + 分发，v0.6）
│   ├── ws_subscriber_protocol.hpp/cpp  # WS 订阅端协议解码/编码（内部，v0.7）
│   ├── ws_subscriber_session.hpp/cpp   # WS 客户端连接（内部，v0.7）
│   └── ws_subscriber.cpp       # 订阅端状态 + 回调分发（v0.7）
├── examples/
│   ├── consumer_example.cpp
│   ├── producer_example.cpp
│   ├── ecal_producer_example.cpp   # v0.4（多 topic / Imu+Odometry）
│   ├── ecal_consumer_example.cpp   # v0.4（多 topic + --exit-after）
│   ├── ws_publisher_example.cpp    # v0.5（foxglove / raw）
│   ├── ws_subscriber_example.cpp   # v0.5（WS 客户端 / 自检，独立于库）
│   └── ws_consumer_example.cpp     # v0.7（WsSubscriber 公开 API 示例）
└── tests/
    ├── test_ecal_roundtrip.sh      # v0.2
    ├── test_proto_autogen.sh       # v0.3
    ├── test_unit.cpp               # v0.12（单元自检合集：json/schema 子命令；合并原 json_lite + proto_schema）
    ├── test_ws_roundtrip.sh        # v0.5
    ├── test_ws_subscriber.cpp      # v0.7（订阅端功能测试 + 内嵌 1B 前缀流服务端）
    └── test_ws_subscriber.sh       # v0.7
```

**已生成 proto C++ 头文件**（`standalone_odometry/proto_gen/cpp/ros2_std/`）：
```
ros2_std/
├── std_msgs/msg/Header.pb.h
├── sensor_msgs/msg/Imu.pb.h
├── nav_msgs/msg/Odometry.pb.h
├── geometry_msgs/msg/...
├── builtin_interfaces/msg/Time.pb.h
└── ...
```

---

## 3. Wire 协议规范（C++ 端实现）

### 3.1 ZMQ 多帧格式（Python ZmqBackend 兼容；载荷级裸 proto，2026-10-14 起）

```
Frame 0: [topic_utf8]            e.g. b"/sensor_msgs/Imu"（寻址，不是信封）
Frame 1: [payload]                = SerializeToString()，无任何前缀
```

**Python 端发布**（`ZmqBackend.publish`）：
```python
frame1 = b"/sensor_msgs/Imu"
frame2 = msg.SerializeToString()
zmq_pub.send_multipart([frame1, frame2])
```

**C++ 端解析**：
```cpp
std::vector<zmq::message_t> frames = zmq_poller.recv_multipart();
// frames[0] = topic, frames[1] = 裸 proto（无帧头）
std::string topic = std::string(frames[0].data(), frames[0].size());
const auto* payload = reinterpret_cast<const char*>(frames[1].data());
auto payload_size = frames[1].size();

Imu msg;
msg.ParseFromArray(payload, payload_size);
// 时间戳取 msg.header.stamp()（数据时刻）；TopicMessage.timestamp_ns 恒为 0
```

### 3.2 eCAL 单帧格式（Python EcalBackend 兼容）

```
单帧: [payload]（裸 proto，无 8B 时间戳前缀；时间戳在 header.stamp）
topic 由 eCAL 订阅 topic 名指定，如 "proto:/sensor_msgs/Imu"
```

**Python 端发布**（`EcalBackend.publish`）：
```python
ts_ns = int(msg.header.stamp.sec * 1e9 + msg.header.stamp.nanosec)
frame = struct.pack(">q", ts_ns) + msg.SerializeToString()
ecal_pub.publish(frame)
```

**C++ 端解析**：
```cpp
ecal::publisher_subscriber<T> sub("proto:/sensor_msgs/Imu", "proto");
auto raw = sub.recv();  // 返回 bytes
// raw = [8B_ts + payload]
int64_t ts_ns;
std::memcpy(&ts_ns, raw.data(), 8);
// 需手动转 big-endian
Imu msg;
msg.ParseFromArray(raw.data() + 8, raw.size() - 8);
```

### 3.3 WS 帧格式（两种协议）

C++ `WsPublisher` 支持两种线上协议，由 `WsProtocol` 选择：

#### 3.3.1 标准 Foxglove 协议 v1（`WsProtocol::Foxglove`，默认）

```
serverInfo : {"op":"serverInfo","name":"datatools","capabilities":[],
              "supportedEncodings":["protobuf"],"metadata":{},"sessionId":"1"}
advertise  : {"op":"advertise","channels":[{"id":1,"topic":"/imu",
              "encoding":"protobuf","schemaName":"sensor_msgs.msg.pb.Imu",
              "schemaEncoding":"protobuf","schema":"<base64 FileDescriptorSet>"}]}
subscribe  : {"op":"subscribe","subscriptions":[{"id":1,"channelId":1}]}
message    : 单个二进制帧 [0x01][u32 LE channel_id][u64 LE ts_ns][payload]
```

- 子协议：客户端请求 `Sec-WebSocket-Protocol: foxglove.websocket.v1` 时服务器必须回选，
  否则浏览器（Foxglove Studio）会拒绝连接。`WsPublisher` 已按需回选。
- 消息只发给已订阅该 channel 的客户端。
- 注意时间戳是 **小端**（与 raw 模式相反）。
- **schema 内嵌（v0.8）**：`advertise_proto<T>()` 自动填入 `schemaName`（消息 full name，
  如 `sensor_msgs.msg.pb.Imu`）与 `schema`（**base64 编码的 `FileDescriptorSet`**，含全部
  递归依赖、按拓扑序排列）。Foxglove Studio 拿到即可直接解码 protobuf，无需外部 schema。

#### 3.3.2 Python WsBackend raw 兼容格式（`WsProtocol::Raw`）

```
serverInfo : {"type":"serverInfo","name":"datatools","time":<ns>}
advertise  : {"op":"advertise","id":"1","channel":{"topic":"/imu","encoding":"protobuf",
              "schema":null,"schemaEncoding":"protobuf","schemaName":"..."}}
subscribe  : {"op":"subscribe","channels":["1"]}
message    : 先发文本 {"op":"binary","channel":"1"}，再发二进制帧
             [8B ts_ns (大端 signed)][payload]
```

与 Python `WsBackend` raw 模式逐字节一致，可与 `WsSubBackend` 互通；
消息**广播**给所有客户端（与 Python 实现一致）。

**C++ 端解析（raw 模式）**：
```cpp
// 8B 大端 timestamp
int64_t ts_ns = static_cast<int64_t>(
    (static_cast<uint64_t>(static_cast<uint8_t>(raw[0])) << 56) |
    (static_cast<uint64_t>(static_cast<uint8_t>(raw[1])) << 48) |
    (static_cast<uint64_t>(static_cast<uint8_t>(raw[2])) << 40) |
    (static_cast<uint64_t>(static_cast<uint8_t>(raw[3])) << 32) |
    (static_cast<uint64_t>(static_cast<uint8_t>(raw[4])) << 24) |
    (static_cast<uint64_t>(static_cast<uint8_t>(raw[5])) << 16) |
    (static_cast<uint64_t>(static_cast<uint8_t>(raw[6])) << 8)  |
    (static_cast<uint64_t>(static_cast<uint8_t>(raw[7]))));
Imu msg;
msg.ParseFromArray(raw.data() + 8, static_cast<int>(raw.size() - 8));
```

### 3.4 时间戳语义约定（2026-09-19 实测教训）

**`header.stamp` 必须是数据载荷内的传感器时间戳，禁止用 MCAP `publish_time` 填充。**

```
MCAP 容器:   log_time / publish_time  ← 录制系统收到消息的时间（含上报/驱动延迟，各传感器不同）
CDR 载荷内:  header.stamp             ← 传感器产生数据的时间（权威时间）
转换后 proto: header.stamp = CDR 内传感器时间戳；publish_time 仅作解析失败时的回退
```

为什么严格：LiDAR 与 IMU 的 publish 延迟不同（实测本数据集 LiDAR +134ms、IMU +13ms，
系统性偏差 ~120ms）。用 `publish_time` 填 `header.stamp` 时**静止回放完全无异常**，
但传感器一旦运动，deskew 时序失配随速度放大（14 m/s × 120ms ≈ 1.7m），IESKF 点面
匹配率从 ~0.8 崩到 0，轨迹呈自由落体式发散（实测首跑"200s 走了 124km"）。修复后
全量 2003 帧匹配率稳定在 0.73±0.1。任何依赖 `header.stamp` 做多传感器融合的消费端
都受此约束。

各通道时间戳来源（转换层 `datatools/transform/converters/`）：

| 通道 | header.stamp 来源 | 回退 |
|---|---|---|
| Imu / PointCloud2 / Odometry / Path / LaserScan | CDR `header.stamp`（sec+nanosec） | MCAP publish_time |

### 3.5 流式回放模式（RawPrefix 通道）

`run_slam_test_v2.py`（MCAP → `standalone_odometry` 回放驱动）不使用本库后端，而是
**RawPrefix 通道**：`[1B msg_type][protobuf]`，无握手、无 advertise。两个消费端约定：

- C++ 库 `WsSubscriber`（`WsSubProtocol::RawPrefix` + `set_type_mapping()`）
- `standalone_odometry/src/ws_interface.cc`（里程计内置客户端，同类协议）

**流式转换**：服务端不攒队列（2003 帧 PointCloud2 proto 全量入队 ~1.6GB，必然 OOM），
而是生成器边读 MCAP、边 CDR 解码转换、边发帧，全程只持有单条消息，内存有界。

**流结束语义（server_closed）**：数据发完 → 服务端正常关闭连接。这是**正常结束信号**，
不是连接故障：

```
服务端 close → 客户端置 server_closed_ → 停止重连 → 排空接收队列
  → （LiDAR 队列空 + 0.5s 宽限；尾部 IMU 无配对 LiDAR 属预期残留，不等待）
  → 停止 SLAM → flush 轨迹（TUM）+ 关键帧 PCD 落盘 → 进程退出
```

区分两种断开：**干净关闭**（WebSocket close 帧）= 数据流结束，走上面的完成路径；
**异常断开**（读错误/超时）= 故障，按 `max_retries` 指数退避重连，重连成功后计数归零
（修复点：原实现计数从不重置，一次断线烧光全部重试预算）。

> 另见 §3.6 的 C++ 自包含播放器 `datatools_cpp_play`——不依赖 Python、零手写类型代码，
> 直接把 MCAP / rosbag2 转标准 ROS2 proto 并实时回放，等价于本节的 Python 驱动链路。

---

### 3.6 C++ 播放器 `datatools_cpp_play`（实时回放主循环）

源码 `examples/play.cpp`，是 Python `context.run()` 的 C++ 等价物：读 MCAP / rosbag2
→ `ConverterRegistry::convert`（fast path 优先 + 通用兜底，§3.4）→ 纯 proto bytes + ts →
`MessagePublisher` / `EcalPublisher`（发**裸 proto 载荷**，无帧头；时间戳在 `header.stamp`）。
**整条链路零手写类型代码**——任何有 gencode + `.msg` 定义的数据类型都能自动转换发布。

#### 命令行参数

```
datatools_cpp_play <file.mcap | file.db3> [options]
  --backend <b>      zmq / ecal / auto（默认 auto：构建期有 ZMQ 则优先 zmq）
  --endpoint <addr>  ZMQ PUB 绑定地址（默认 tcp://*:5556；仅 zmq 后端）
  --topic <name>    只回放指定 topic（可重复）
  --limit N          最多发布 N 条后退出（0 = 不限）
  --speed X          回放倍速：默认 1.0（按录制频率实时）；
                     0 = 全速不 sleep；>1 快进；<1 慢放
  --hwm N            ZMQ high-water mark（默认 10000）
```

#### 实时回放算法（speed=1.0）

所有 topic **共享同一条录制时间轴**：以首条消息 `log_time` 为基准 `base`，逐条计算
`target_wall = t0 + (raw.log_time_ns − base)/1e9/speed`，`sleep_until(target_wall)`。
**绝对时间对齐，单条误差不累计**——录制时 5ms 一条的 IMU 回放就是 5ms 一条、100ms
一帧的雷达就是 100ms 一帧。录制值 10Hz 雷达 + 200Hz IMU 的 ZF0701 数据，回放时
1 秒内均匀发出 10 帧雷达 + 200 条 IMU，各 topic 频率与录制频率一致。

前提：消息流按 `log_time` 全局有序（MCAP 录制器写入即有序；rosbag2 `ORDER BY timestamp,id`）。
`log_time` 早于 `base` 的乱序脏数据**立即补发**并计数告警（这些条目不保证窗口内均匀）。
`speed=0` 跳过所有 sleep 全速发完；`speed>1` 压缩间隔（快进），`speed<1` 拉长间隔（慢放）。

#### 平台 / 后端细节

- **Windows 定时器精度**：默认 sleep 粒度 ~15.6ms 扛不住 200Hz（5ms 间隔），播放器
  动态 `LoadLibraryA("winmm.dll")` 调 `timeBeginPeriod(1)` 提到 ~1–2ms（RAII，进程退出前保持）。
- **eCAL 后端**：本地发现走 UDP 多播且无确认，必须提前 `advertise` 全部待发 topic 并
  轮询 `subscriber_count(t)>0`（10s 超时）再发，否则注册前的帧静默丢失
  （eCAL 本地发现无确认的既有约束，producer_example 已验证）。
- **链接契约**：binary 按字符串名查任意 proto 类型，xmake 必须走
  `datatools_add_target(..., whole_archive_protos=true)`（见 §5）。

#### 实测验证（ZF0701_0.db3，ZMQ，15s 窗口，`tests/verify_replay_rate.py`）

| 模式 | IMU | 雷达 | 帧间隔 p50 |
|---|---|---|---|
| 默认 `speed=1.0` | **200.05 Hz**（录制 200.04） | **10.00 Hz**（录制 10.01） | 5.0ms / 100.0ms |
| `--speed 2.0` | 400.06 Hz | 20.00 Hz | 2.4ms / 49.9ms |
| `--speed 0` | ~3789 msg/s 全速 | — | 0.2ms |

录制频率与回放频率误差 < 0.1%；`--speed 0` 全量 42067 条零跳过，~12.2s 跑完。

---

## 4. C++ 模块设计

### 4.1 目录结构（当前实际）

```
datatools_cpp/
├── xmake.lua                           # 开关：zmq / ecal / ws / tls / shared / proto_autogen
├── include/datatools_cpp/
│   ├── export.hpp                      # 跨平台符号导出宏 DATATOOLS_CPP_API（v0.14，Windows DLL 必需）
│   ├── message_types.hpp               # TopicMessage / MessageCallback（后端共享）
│   ├── message_consumer.hpp            # ZMQ 消费端
│   ├── message_publisher.hpp           # ZMQ 发布端
│   ├── proto_utils.hpp                 # proto 解析 / 打包工具
│   ├── proto_schema.hpp                # proto → schemaName + base64 FileDescriptorSet
│   ├── json_lite.hpp                   # 极简 JSON 解析/序列化（WS 用，无第三方依赖）
│   ├── ecal_runtime.hpp                # eCAL 进程级生命周期 + to_ecal_topic()
│   ├── ecal_publisher.hpp              # eCAL 发布端（需 DATATOOLS_CPP_HAS_ECAL）
│   ├── ecal_consumer.hpp               # eCAL 消费端（需 DATATOOLS_CPP_HAS_ECAL）
│   ├── ws_publisher.hpp                # WebSocket / Foxglove v1 发布端（需 DATATOOLS_CPP_HAS_WS）
│   └── ws_subscriber.hpp               # WebSocket 订阅端（需 DATATOOLS_CPP_HAS_WS）
├── src/
│   ├── message_consumer.cpp
│   ├── message_publisher.cpp
│   ├── ecal_runtime.cpp
│   ├── ecal_publisher.cpp
│   ├── ecal_consumer.cpp
│   ├── ws_protocol.hpp                 # [内部] WS 协议编解码（无 Asio 依赖）
│   ├── ws_protocol.cpp                 # serverInfo / advertise / 消息帧 / subscribe 解析
│   ├── ws_session.hpp                  # [内部] WsSessionHost 接口 + WsSession 声明
│   ├── ws_session.cpp                  # 服务端单连接：握手 / 读循环 / 订阅过滤 / 发送队列
│   ├── ws_publisher.cpp                # 服务器：accept / channel 表 / 分发 + 公开 API
│   ├── ws_subscriber_protocol.hpp      # [内部] 订阅端协议解码/编码声明
│   ├── ws_subscriber_protocol.cpp      # advertise / 帧解码 + subscribe 编码（无 Asio 依赖）
│   ├── ws_subscriber_session.hpp       # [内部] WsClientHost 接口 + WsClientSession 声明
│   ├── ws_subscriber_session.cpp       # 客户端连接：解析 / TCP / 握手 / 读循环 / 写队列
│   └── ws_subscriber.cpp               # 订阅端：channel 表 / 订阅时机 / 回调分发 + 公开 API
├── examples/
│   ├── consumer_example.cpp
│   ├── producer_example.cpp
│   ├── play.cpp                         # C++ 播放器：MCAP / rosbag2 → 通用转换 → ZMQ/eCAL 实时回放（§3.6）
│   ├── ecal_producer_example.cpp       # 发布 N 帧/topic；topics 逗号分隔，可 pad 构造大载荷
│   ├── ecal_consumer_example.cpp       # 多 topic 订阅 + 按 topic 校验 + 退出码（--exit-after）
│   ├── ws_publisher_example.cpp        # WS 发布端（foxglove / raw）
│   ├── ws_subscriber_example.cpp       # WS 客户端 / 自检（兼作测试客户端，独立实现线上格式）
│   └── ws_consumer_example.cpp         # WsSubscriber 公开 API 示例
└── tests/
    ├── test_ecal_roundtrip.sh          # eCAL 跨进程 round-trip 测试
    ├── test_proto_autogen.sh           # proto 自动生成决策逻辑测试（无需 eCAL）
    ├── test_ws_roundtrip.sh            # WS 跨进程 round-trip（foxglove + raw + 子协议 + schema）
    ├── test_unit.cpp                   # 单元自检合集（json/schema 子命令，v0.12 合并）
    ├── test_ws_subscriber.cpp          # WsSubscriber 功能测试 + 内嵌 1B 前缀流服务端
    └── test_ws_subscriber.sh           # WsSubscriber 跨进程测试（foxglove/过滤/raw/rawprefix/TLS/重连）

examples/
    └── flood_example.cpp               # 无间隔灌帧工具（验证慢客户端丢帧与监控指标，v0.9）
```

### 4.2 `proto_utils.hpp` — Proto 解析工具

```cpp
namespace datatools {

/// 从 wire bytes 解析 protobuf 消息。
/// @tparam T  继承自 google::protobuf::Message 的类型（如 Imu）
/// @param data  指向 payload bytes 的指针（不含 schema 前缀）
/// @param size  bytes 长度
/// @return 成功返回 true，失败（格式错误）返回 false
template <typename T>
bool parse_proto(const uint8_t* data, size_t size, T& out);

/// 从 ZMQ 多帧消息解析 topic + payload + schema_version。
/// @param frames  ZMQ 多帧数据（frames[0]=topic, frames[1]=载荷）。帧头时代兼容
///               解析；现役 eCAL/ZMQ 路径 frame[1] 即裸 proto，勿用本函数砍头
/// @return 解析结果
struct ZmqMessage {
    std::string topic;
    uint8_t schema_version;
    std::vector<uint8_t> payload;
};
static bool parse_zmq_frames(const std::vector<zmq::message_t>& frames, ZmqMessage& out);

/// 从带帧头单帧 [8B_ts + 1B_ver + payload] 提取时间戳和 payload（仅 WS raw）。
struct PackedMessage {
    int64_t timestamp_ns;
    std::vector<uint8_t> payload;
};
static bool parse_packed_frame(const uint8_t* data, size_t size, PackedMessage& out);

/// 将 proto 消息序列化为带帧头 wire bytes（[8B_ts + 1B_ver + payload]；
/// 仅 WS 用，eCAL/ZMQ 路径调它会把 9 字节帧头塞进载荷）
template <typename T>
std::vector<uint8_t> pack_proto(const T& msg, uint8_t schema_version = 0x01);

}  // namespace datatools
```

### 4.3 `message_publisher.hpp` — ZMQ 发布端

```cpp
namespace datatools {

class MessagePublisher {
public:
    /// @param endpoint  ZMQ PUB 绑定地址，如 "tcp://*:5555"
    /// @param hwm       socket high-water mark，默认 10000
    explicit MessagePublisher(std::string endpoint = "tcp://*:5555",
                              int hwm = 10000);
    ~MessagePublisher();

    /// 发布单条消息（ZMQ 多帧，载荷级裸 proto）
    /// @param topic    topic 名，如 "/sensor_msgs/Imu"
    /// @param payload  protobuf 序列化 bytes（直接上线，无任何前缀）
    /// @param schema_version  保留签名，已不产生线上字节
    void publish(const std::string& topic,
                 const uint8_t* payload, size_t payload_size,
                 uint8_t schema_version = 0x01);

    /// 便捷：发布 proto 消息（裸序列化字节；勿走 pack_proto —— 它会加 9B 帧头）
    template <typename T>
    void publish_proto(const std::string& topic, const T& msg) {
        const std::string bytes = msg.SerializeAsString();
        publish(topic, reinterpret_cast<const uint8_t*>(bytes.data()), bytes.size());
    }

    /// 是否已启动
    bool is_running() const;
    void stop();

private:
    struct Impl;
    Impl* _impl;
};

}  // namespace datatools
```

### 4.4 `ecal_runtime.hpp` — eCAL 生命周期（已实现）

eCAL 的 `Initialize/Finalize` 是**进程级**的；一个进程里可能同时有发布端和消费端，
因此用引用计数统一管理，并在最后一次 release 时才 `Finalize`。
若宿主程序已初始化 eCAL，则不接管其生命周期（不 Finalize）。

```cpp
namespace datatools {

/// eCAL topic 类型名，固定为 "proto"（与 Python 端一致）
extern const char* const ECAL_TOPIC_TYPE;

/// "/sensor_msgs/Imu" → "proto:sensor_msgs/Imu"
std::string to_ecal_topic(const std::string& topic);

bool ecal_acquire(const std::string& process_name = "");  // 引用计数 ++（首次 Initialize）
void ecal_release();                                       // 引用计数 --（归零时 Finalize）
bool ecal_is_running();

}  // namespace datatools
```

### 4.5 `ecal_publisher.hpp` — eCAL 发布端（已实现）

一个实例可发布多个 topic（按 topic 名自动创建 `eCAL::CPublisher`）。
`publish()` 直接把 `payload` 发上线，**不附加任何前缀**（载荷级格式，2026-10-14；
`ts_ns` 入参不再上线，时间戳在消息自己的 `header.stamp` 里）。

```cpp
namespace datatools {

class EcalPublisher {
public:
    explicit EcalPublisher(std::string process_name = "datatools_pub");
    ~EcalPublisher();

    int  advertise(const std::string& topic, const std::string& schema_desc = "");

    void publish(int channel_id, const uint8_t* payload, size_t size, int64_t ts_ns);
    void publish(const std::string& topic,
                 const uint8_t* payload, size_t size, int64_t ts_ns);

    /// 自动 SerializeAsString + 裸发布（无帧头；ts_ns 不上线）
    template <typename T>
    void publish_proto(const std::string& topic, const T& msg, int64_t ts_ns);
    template <typename T>
    void publish_proto(int channel_id, const T& msg, int64_t ts_ns);

    /// 当前订阅者数量（用于发布前等待订阅端连接，避免 eCAL 发现延迟丢帧）
    size_t subscriber_count(const std::string& topic) const;

    bool   is_running() const;
    size_t published_count() const;
    size_t topic_count() const;
    void   stop();
};

}  // namespace datatools
```

### 4.6 `ecal_consumer.hpp` — eCAL 消费端（已实现）

回调由 eCAL 内部接收线程驱动，无需 Python 侧那种轮询线程。
`TopicMessage.payload` 即整段裸 proto（载荷级格式，2026-10-14）；`timestamp_ns` 恒为 0 ——
时间戳在消息自己的 `header.stamp` 里（数据时刻）。

```cpp
namespace datatools {

class EcalConsumer {
public:
    explicit EcalConsumer(std::string process_name = "datatools_sub");
    ~EcalConsumer();

    void subscribe(const std::vector<std::string>& topics);
    void on_message(MessageCallback cb);
    void start();          // 非阻塞：创建 CSubscriber + AddReceiveCallback
    void run();            // 阻塞，直到 stop()
    void stop();           // 线程安全、幂等
    bool   is_running() const;
    size_t received_count() const;
};

}  // namespace datatools
```

> 注意：回调在 eCAL 接收线程中执行，需保证线程安全且不要做重活。

### 4.7 `ws_publisher.hpp` — WebSocket / Foxglove 发布端（v0.5 实现，schema 于 v0.8 补齐）

基于 Boost.Beast 实现 WebSocket **服务器**，一个实例可在后台线程上服务多个客户端。
对齐 Python `WsBackend`：`advertise()` 返回 channel id（从 1 开始），`publish()` 按 id 发送。

```cpp
namespace datatools {

enum class WsProtocol {
    Foxglove,  // 标准 Foxglove 协议 v1（Foxglove Studio 可直连）
    Raw,       // 兼容 Python WsBackend raw 模式（可与 WsSubBackend 互通）
};

struct WsChannelInfo {
    std::string topic;
    std::string encoding;         // 默认 "protobuf"
    std::string schema_name;      // 如 "sensor_msgs.msg.pb.Imu"
    std::string schema_encoding;  // 空则跟随 encoding
    std::string schema;           // schema 内容（如 FileDescriptorSet）
};

class WsPublisher {
public:
    explicit WsPublisher(std::string host = "0.0.0.0", uint16_t port = 8765,
                         WsProtocol protocol = WsProtocol::Foxglove,
                         std::string server_name = "datatools");
    ~WsPublisher();

    void start();   // 绑定端口 + 启动后台 IO 线程（非阻塞）
    void stop();    // 关闭服务器与所有连接（幂等）
    bool is_running() const;

    int  advertise(const std::string& topic, const std::string& schema_desc = "");
    int  advertise(const WsChannelInfo& info);

    // v0.8：自动填入 schemaName + base64 FileDescriptorSet（推荐）
    template <typename T> int advertise_proto(const std::string& topic);

    void publish(int channel_id, const uint8_t* payload, size_t size, int64_t ts_ns);
    void publish(const std::string& topic, const uint8_t* payload, size_t size, int64_t ts_ns);

    template <typename T> void publish_proto(int channel_id, const T& msg, int64_t ts_ns);
    template <typename T> void publish_proto(const std::string& topic, const T& msg, int64_t ts_ns);

    size_t client_count() const;
    size_t published_count() const;
    size_t channel_count() const;
    uint16_t port() const;              // 实际绑定端口（port=0 时由系统分配）
    WsProtocol protocol() const;
};

}  // namespace datatools
```

**线程模型**：单个 `io_context` 在后台线程运行；每条连接绑定独立 strand，
`publish()` 从任意线程调用时通过 `net::post` 投递到该 strand 串行写，调用方无需加锁。
每连接发送队列有上限（4096 帧），超限丢最旧的帧（与 eCAL 单缓冲丢帧同理）。

**监控指标（v0.9）**：

```cpp
// 服务器级累计
WsServerStats s = pub.stats();
// s.clients / s.published / s.accepted_clients / s.closed_clients
// s.drops_total             ← 全部连接累计丢帧（慢客户端总量）
// s.slowest_client_id / s.slowest_client_drops   ← 丢帧最多的客户端

// 每连接明细
std::vector<WsClientStats> list = pub.client_stats();      // 全部在线客户端
WsClientStats cs;
if (pub.client_stats(client_id, &cs)) { ... }              // 按 id 查单个
// cs.remote / cs.sent_frames / cs.sent_bytes / cs.dropped_frames
// cs.queued_frames / cs.max_queued_frames / cs.received_text / cs.subscribed
```

计数在连接自己的 strand 上维护（无锁），`dropped_frames > 0` 即表示该客户端
消费速度跟不上发布速度（发送队列打满 4096 帧后被丢最旧帧）。
验证工具：`datatools_cpp_flood_example`（帧间无 sleep 灌帧，实测 30 000 帧
~64KB/帧 → 慢客户端 `maxq=4096 dropped=25872`，全速读的客户端 `dropped=0`）。

**协议细节**：见 §3.3。Foxglove 模式按订阅过滤（只发已订阅的 channel）；
raw 模式广播给所有客户端（与 Python `WsBackend` 一致）。
子协议 `foxglove.websocket.v1` 按客户端请求回选（Foxglove Studio 必需）。

**JSON**：`json_lite.hpp` 提供极简 JSON 解析/序列化，避免引入 nlohmann/json 或 jsoncpp。

**schema 内嵌（v0.8）**：`proto_schema.hpp` 用 protobuf 反射从消息类型生成
`schema_name<T>()`（full name）与 `schema_bytes<T>()` / `schema_base64<T>()`
（`FileDescriptorSet` 序列化 + base64）。`advertise_proto<T>()` = `advertise()` +
自动填入两者。依赖关系按**拓扑序**（被依赖文件在前）放入 `file` 列表，
与官方 Foxglove SDK 的做法一致（`schemaName = descriptor->full_name()`、schema 内容即 FDS）。
无新增第三方依赖（复用已有的 protobuf）。

**实现分层（v0.6）**：公开头文件只有 `ws_publisher.hpp`（`WsPublisher` / `WsProtocol` / `WsChannelInfo`）。
实现拆成三层，互不重复：

| 文件 | 职责 | 依赖 |
|---|---|---|
| `src/ws_protocol.{hpp,cpp}` | 线上格式：serverInfo / advertise 文本、消息帧编码、subscribe/unsubscribe 解析 | 仅 `json_lite`（**无 Asio/Beast**，纯函数便于单测） |
| `src/ws_session.{hpp,cpp}` | 单条连接：握手 + 子协议回选、读循环、订阅集合、发送队列 | Beast/Asio + `ws_protocol` |
| `src/ws_publisher.cpp` | 服务器：acceptor、channel 表、`publish()` 扇出、公开 API | 上述两者 |
| `include/datatools_cpp/proto_schema.hpp` | schema 生成：`schema_name<T>()` / `schema_bytes<T>()` / `schema_base64<T>()`（反射 + 拓扑序 FDS） | protobuf（已有） |

连接层不直接依赖发布端内部结构，而是通过 `WsSessionHost` 接口
（`protocol()` / `on_session_open()` / `on_session_closed()` / `server_info_text()` / `advertise_texts()`），
由 `WsPublisher::Impl` 实现；因此头文件中不再需要 `friend class WsSession`。

### 4.8 `ws_subscriber.hpp` — WebSocket 订阅端（v0.7 / v0.8 增强）

作为 WebSocket **客户端**连接服务端，对齐 Python `datatools.subscriber.ws_subscriber.WsSubBackend`。

```cpp
namespace datatools {

enum class WsSubProtocol {
    Foxglove,   // 标准 Foxglove v1（Foxglove Studio / 本库 WsPublisher Foxglove 模式）
    Raw,        // Python WsBackend / WsSubBackend 兼容格式
    RawPrefix,  // 1B msg_type 前缀流，无握手（Python ws_raw_prefix=True）
};

// wss://（TLS）参数（需在 start() 之前设置）
struct WsTlsOptions {
    bool verify_peer = true;    // 自签名测试服务器可置 false
    std::string ca_file;        // 自定义 CA bundle；空 = 系统默认
};

// 断线自动重连策略（需在 start() 之前设置）
struct WsReconnectOptions {
    bool enabled = false;       // 默认关闭（与 ZMQ/eCAL 消费端一致）
    double initial_delay_s = 0.5;
    double max_delay_s = 10.0;  // 指数退避上限
    int max_attempts = 0;       // 0 = 不限制
};

class WsSubscriber {
public:
    explicit WsSubscriber(std::string url,
                          WsSubProtocol protocol = WsSubProtocol::Foxglove);
    ~WsSubscriber();

    void subscribe(const std::vector<std::string>& topics);
    void on_message(MessageCallback cb);
    void set_tls_options(const WsTlsOptions& options);            // wss://
    void set_reconnect_options(const WsReconnectOptions& options); // 断线重连
    void set_type_mapping(int msg_type, const std::string& topic);  // RawPrefix

    void start();   // 连接 + 后台接收线程（10s 内未建立连接则抛 std::runtime_error）
    void run();     // 阻塞：直到 stop() 或（未开重连时）连接断开
    void stop();

    bool is_running() const;
    bool is_healthy() const;      // 对齐 Python is_healthy()（重连等待期为 false）
    bool is_reconnecting() const;
    size_t connect_count() const; // 已建立连接次数（含重连）
    size_t received_count() const;
    size_t malformed_count() const;
    size_t unknown_channel_count() const;
    size_t channel_count() const;

    const std::string& url() const;
    WsSubProtocol protocol() const;
};

}  // namespace datatools
```

**三种协议与对端的对应关系**（最容易混淆的一点）：

| `WsSubProtocol` | 对端 | 握手 | 消息帧 |
|---|---|---|---|
| `Foxglove` | Foxglove Studio / `WsPublisher`（Foxglove） | 请求子协议 `foxglove.websocket.v1`；`subscriptions[{id,channelId}]` | `[0x01][u32 LE ch][u64 LE ts][payload]` |
| `Raw` | Python `WsBackend` / `WsSubBackend` | `{"op":"subscribe","channels":["1"]}` | 文本 `{"op":"binary"}` + `[8B **大端** ts][payload]` |
| `RawPrefix` | `run_slam_test_v2.py` 简易 WS server | 无 | `[1B msg_type][payload]`（无时间戳） |

> Python `WsSubBackend` 的 `ws_raw_prefix=False` 对应本库的 **`Raw`**，并非标准 Foxglove v1；
> 标准 Foxglove v1 由本库的 `Foxglove` 模式实现。

**实现分层**（与发布端对称，三层各一个关注点）：

| 文件 | 职责 | 依赖 |
|---|---|---|
| `src/ws_subscriber_protocol.{hpp,cpp}` | 客户端侧协议：advertise / 帧解码、subscribe 编码 | 仅 `json_lite`（无 Asio） |
| `src/ws_subscriber_session.{hpp,cpp}` | 单条客户端连接：DNS → TCP → 握手 → 读循环 → 写队列 | Beast/Asio + 协议层 |
| `src/ws_subscriber.cpp` | 订阅端状态：channel/type → topic 表、订阅时机、回调分发、计数 | 上述两者 |

连接层通过 `WsClientHost` 接口回调订阅端（`on_advertise` / `on_frame` / `on_malformed` /
`on_connected` / `on_disconnected`），不依赖 `WsSubscriber` 具体实现。

**行为约定**：
- `subscribe()` 可在 `start()` 前或后调用；只订阅 topic 命中列表的 channel（空列表 = 全部 advertise 的 channel）。
  advertise 晚到时会在收到后补发 subscribe。
- **默认不自动重连**（与 ZMQ/eCAL 消费端一致）：连接断开后 `is_healthy()==false`、`run()` 返回；
  要重连请显式再调 `start()`，或先用 `set_reconnect_options()` 开启自动重连。
- **自动重连**（`WsReconnectOptions::enabled = true`）：断线后仍在 `is_running()`，后台按
  指数退避（`initial_delay_s` → `max_delay_s`，上限 `max_attempts` 次）重连；重连成功后
  服务端的 `serverInfo`/`advertise` 重新到达，订阅端会**重新订阅**。重连等待期
  `is_healthy()==false`、`is_reconnecting()==true`；`connect_count()` 记录成功连接次数。
  **首次连接**仍由 `start()` 负责，失败直接抛 `std::runtime_error`（不进入重试）。
- `ws://` 与 **`wss://`（TLS）** 均支持；`wss://` 需编译期找到 OpenSSL（否则构造时抛
  `std::runtime_error`，提示重新配置）。证书校验用 `WsTlsOptions`：`verify_peer=false` 可接
  自签名测试服务器，或用 `ca_file` 指定 CA bundle。
- `RawPrefix` 模式 topic 由 `set_type_mapping()` 提供；未映射的 msg_type 计入
  `unknown_channel_count()` 并丢弃（Python 会兜底成 `raw:<n>` 并分发）。
- 回调在接收线程执行；可从回调里调 `stop()`（会跳过接收线程 join，由析构完成），
  但**不要在回调里析构 `WsSubscriber`**。

---

## 5. 依赖管理

| 依赖 | 必需？ | 安装方式 | 说明 |
|---|---|---|---|
| **zeromq** | ZMQ 模式必需 | `apt install libzmq3-dev` / `brew install zeromq` | C++ ZMQ PUB/SUB |
| **protobuf** | proto 解析必需 | `apt install libprotobuf-dev protobuf-compiler` | C++ 生成代码 |
| **ecal** | eCAL 模式（Linux/Windows） | eCAL 5.x 官方安装（本机 5.12.7） | 共享内存传输 |
| **Boost (Beast/Asio/System)** | WS 模式必需 | `apt install libboost-dev libboost-system-dev`（>= 1.70） | WebSocket 发布/订阅；Beast 为 header-only，需链 Boost.System |
| **OpenSSL** | 可选（WS 模式） | `apt install libssl-dev` | `WsSubscriber` 的 `wss://`（TLS）；找不到则自动降级为仅 `ws://` |
| **JSON 库** | WS 模式（Foxglove JSON） | 无须安装 | 内置 `json_lite.hpp`（避免引入 nlohmann/json / jsoncpp） |
| **protobuf**（复用） | schema 内嵌（`proto_schema.hpp`） | 已随 proto 解析安装 | 无新增依赖；反射生成 FileDescriptorSet + base64 |

**xmake 策略**（v0.14 起，替代 CMake；源文件 `xmake.lua`）：

```lua
set_project("datatools_cpp")
set_languages("c++17")

-- 后端开关（对应原 DATATOOLS_CPP_ENABLE_*）
option("zmq",  {default = true,  description = "Enable ZMQ backend"})
option("ecal", {default = false, description = "Enable eCAL backend (Linux/Windows)"})
option("ws",   {default = false, description = "Enable WebSocket (Foxglove v1) backend"})
option("tls",  {default = true,  description = "OpenSSL -> wss:// TLS support"})

-- xrepo 包管理：不依赖 apt/brew/vcpkg，三平台同一份清单
add_requires("protobuf-cpp", "protoc")
if has_config("zmq") then
    add_requires("zeromq", "cppzmq")
end
if has_config("ws") then
    -- Boost.Beast / Asio 全部 header-only，不需要链接任何 Boost 库。
    -- 必须 cmake = false（走 b2）：CMake 路径会把未启用的库写进
    -- BOOST_EXCLUDE_LIBRARIES，而被排除的库头文件不安装，asio 首当其冲。
    -- b2 路径先跑 `b2 headers`，把全部头文件装进 install 树。
    add_requires("boost >=1.70", {configs = {cmake = false}})
    if has_config("tls") then add_requires("openssl") end
end

target("datatools_cpp")
    set_kind(get_config("shared") and "shared" or "static")
    add_files("src/*.cpp")
    add_includedirs("include", {public = true})
    -- public: 公开头 proto_utils.hpp / proto_schema.hpp 直接 include
    -- <google/protobuf/...>，下游必须能拿到这些头文件路径。
    add_packages("protobuf-cpp", {public = true})
    add_packages("protoc")

    if has_config("zmq") then
        add_files("src/message_*.cpp")
        -- public: DATATOOLS_CPP_HAS_ZMQ 是公开宏，它启用 proto_utils.hpp 里的
        -- #include <zmq.hpp>；宏 public 了，对应的包就必须 public，
        -- 否则下游会 C1083 找不到 zmq.hpp（v0.15 修）。
        add_packages("zeromq", "cppzmq", {public = true})
        add_defines("DATATOOLS_CPP_HAS_ZMQ=1", {public = true})
    end
    if has_config("ecal") then
        add_files("src/ecal_*.cpp")
        add_defines("DATATOOLS_CPP_HAS_ECAL=1", {public = true})
        -- eCAL 官方安装（Linux 有 apt 源；Windows 有官方 installer），非 xrepo 包
        add_includedirs("/usr/include", {public = true})
        add_links("ecal")
    end
    if has_config("ws") then
        add_files("src/ws_*.cpp")
        -- boost 是 ws_*.cpp 的实现细节，公开头不暴露 → 保持 private。
        -- 项目内 examples/tests 若自己 include <boost/asio.hpp>，
        -- 在那个 target 上单独声明（见 datatools_add_target）。
        add_packages("boost")
        -- 不要 add_links("boost_system")：Boost.System 自 1.69 起是 header-only，
        -- 链接它反而因找不到 libboost_system 而失败（xmake 会给每个"已启用"的库
        -- 自动生成 libboost_<name> 链接项）。
        add_defines("DATATOOLS_CPP_HAS_WS=1", {public = true})
        if has_config("tls") then
            add_packages("openssl")          -- 缺失则自动退化为仅 ws://
            add_defines("DATATOOLS_CPP_HAS_TLS=1", {public = true})
        end
    end
```

关键差异（相对 CMake）：

| 问题 | CMake 方案 | xmake 方案 |
|---|---|---|
| Boost 查找 | CMake 4.x 移除 `FindBoost`，只能靠 Boost 自带 `BoostConfig.cmake` | `add_requires("boost")`，xrepo 保证版本与 config 可用 |
| 依赖获取 | `apt` / `brew`，Windows 无对应物 | xrepo 三平台统一，Windows 走本地源码/预编译包 |
| ZMQ 找不到 Config | Ubuntu 20.04 无 `ZMQConfig.cmake`，需手写 `find_path`/`find_library` | 不存在该问题，`zeromq` 包自带 `xmake.lua` |
| 符号导出 | 无（Windows 上共享库链接必失败） | v0.14：`export.hpp` + `DATATOOLS_CPP_API`；**2026-10-24 起本体改为 `utils.symbols.export_all`（`export_classes = true`）自动生成 .def；gencode（`datatools_protos`）为例外，走 protoc `dllexport_decl` + `DATATOOLS_PROTOS_API`**，见 v0.14 变更说明与「动态库化」小节 |
| 平台宏 | 无 | Windows 分支统一 `add_defines("WIN32_LEAN_AND_MEAN","NOMINMAX","_WIN32_WINNT=0x0601")` + `add_syslinks("ws2_32","mswsock")` |

**Windows 构建验证结果**（2026-09-20 本机实测，MSVC 14.51 / VS 2026，依赖全部走 xrepo）：

```
xmake f -m release -p windows --host=windows --toolchain=msvc --zmq=y --ws=y --tls=n -y
xmake build
```

| 项目 | 结果 |
|---|---|
| `datatools_cpp` 静态库 | ✅ `build/windows/x64/release/datatools_cpp.lib`（约 109 MB，protobuf 36.0 生成代码体量大） |
| examples（6 个 exe） | ✅ consumer / producer / ws_publisher / ws_subscriber / ws_consumer / flood |
| tests（2 个 exe） | ✅ `datatools_cpp_unit_test` / `datatools_cpp_ws_subscriber_test` |
| 运行时自检 | ✅ `[json-selftest] PASS (32 checks)`、`[proto-schema] 36/36 checks passed` |
| 构建耗时 | 全量约 9 s（依赖已缓存）；冷构建含 proto 生成约 7 s |

### 动态库化（2026-10-24，`--shared` 默认开；当日闭环，全测试转绿）

库 target 全部改成 `set_kind("shared")`。符号导出按 target 分两路，**不能
一刀切**（详见 xmake.lua 注释）：

1. **`datatools_cpp` 本体：`add_rules("utils.symbols.export_all",
   {export_classes = true})`** —— 链接前扫本库全部 `.obj` 自动生成
   `export_all.def`，产出 `.dll` + 导入库，源码里不需要任何
   `__declspec(dllexport)`。本库代码都是普通函数/类，.def 方案够用。
2. **`datatools_protos`（gencode）：不能用 .def，改用 protoc 的
   `dllexport_decl` 注入** —— protobuf 36.x 的简单字段 setter / `mutable_*`
   生成在 `.pb.h` 里（inline），`.pb.cc` 自己不调用就不生成符号，.def 扫不到；
   而消费方带 dllimport 会强制引用 `__imp_set_height` → **LNK2019 ×22**
   （2026-10-24 实测）。dllexport 类则让 MSVC **无条件生成全部 inline 成员**
   （含从未调用的），导出链路完整（实测 `?set_height@PointCloud2`、
   `??_7` vtable、`_class_data_` 全部在导出表，共 1610 符号）。
   - protoc 侧：自写 rule `datatools.proto_cpp`（复刻内置 `protobuf.cpp`
     三段逻辑），唯一区别是拼 `--cpp_out=dllexport_decl=DATATOOLS_PROTOS_API:`。
     内置 rule 把 `--cpp_out=<dir>` 写死，proto_flags 只能追加，追加第二条
     同目录会报 "Tried to write the same file twice"。
   - protos target 宏 = `__declspec(dllexport)`，消费方（`datatools_cpp`
     以 public define 传播）= `__declspec(dllimport)`。
   - ⚠️ protos 上**不能再挂 export_all**：dllexport 与 .def 重复导出 → LNK4197。
   - ⚠️ 只在 shared + Windows 注入 dllexport_decl；静态形态所有代码同模块，
     生成的类不带宏，此时定义宏反而编不过。

连带硬约束：

1. **protobuf 必须也是动态库**（`add_requires("protobuf-cpp", {configs={shared=true}})`）。
   描述符池是 libprotobuf 的进程级单例，静态 protobuf 下每个 DLL/exe 各一份池；
   且池唯一之后 gencode 若在多个模块里各链一份，重复注册会直接中止进程。
   abseil **保持静态**：共享 abseil 会让 `protoc.exe` 找不到另一个包 bin 里的
   `abseil_dll.dll`（xmake 调 protoc 时不带那个目录）。
2. **`datatools_protos` 也改成动态库**，gencode 在进程里只有一份，
   所有 `whole-archive` 全部取消（`--shared=n` 时才需要，靠
   `_protos_is_shared()` 判据切换）。
3. **`export.hpp` 的三态只剩静态那一支有内容**（见下）。
4. **Windows 运行时 DLL 要自动搬**：`libprotobuf.dll` / `libutf8_range.dll` /
   `libutf8_validity.dll` 链接器不复制，缺了全部 exe 一律
   0xC0000135 STATUS_DLL_NOT_FOUND。`datatools_protos` 上挂 `after_build`
   从 protobuf-cpp 包 `bin/` 拷到 targetdir（所有 target 共用一个输出目录，
   拷一次全链路可跑）；非 Windows 靠 rpathdirs(`$ORIGIN`)。

**2026-10-24 实测结论**：dynamic_cast / typeid 的 RTTI 数据导入坑（曾判"已知
限制、回退 --shared=n"）已由上述 dllexport_decl 方案解决 ——
`datatools_cpp_unit_test schema`（36/36）、`datatools_cpp_registry_test`（22
checks，含 dynamic_cast）均转绿；9 套 C++ 测试（unit json/schema、logging、
source、generic、crosscheck、registry、proto_to_cdr、ack）全过，C++ producer
→ Python 裸 SUB 跨语言线格式字节级验证通过。

**踩坑记录（构建期，极具迷惑性）**：

- **`xmake f -c` 不清构建产物**：.objs/.gens 原样保留。自写 rule 复用了内置
  rule 的同一 object 路径，depcache 命中 → 后加的 `add_defines` 不触发重编，
  拿 10-01 的旧 .obj 链出新 DLL，导出表全空还以为"改动没生效"。
  必须 `rm -rf build/.objs build/.gens` 再构建。
- **`-P` 模式 build 目录跟随 cwd**：仓库根跑构建落在 `E:\work\data_tools\build\`
  （陈旧旧战场），`datatools_cpp/` 下跑才落在 `datatools_cpp/build/`。
- **Git Bash 的 `MSYSTEM=MINGW64` 泄漏进 cmd.exe** → xmake 误判
  `mingw (x86_64)` → 包安装 "cannot get program for cc"；必须显式
  `-p windows --host=windows`。
- 陈旧导入库症状：新 `.dll`（08:17）配旧 `.lib`（06:46）→ 消费方 22 个
  LNK2019，报错却指向"无法打开 .lib 以写入 .exp"。看到 DLL/.lib 时间戳不一致
  先当构建产物不同步，别急着改代码。

> ⚠️ 改 protobuf / abseil 的包配置后必须 `xmake f -c`（清配置重解析），
> 否则 xmake 会继续用旧的包实例（实测 protoc 会拿到已删/不可用的那份）。

**proto 代码生成**（v0.15 修正；跨项目共用 `.proto` 的标准写法）：

`.proto` 根源自 `standalone_odometry`（单一事实来源），在项目之外。内置
`protobuf.cpp` rule 用**两套互不相干的机制**决定路径，必须同时对齐：

| 机制 | 代码位置 | 决定什么 |
|---|---|---|
| `relativedir = path.directory(sourcefile)` 后 `gsub("%.%.", "__")` | `core/project/target.lua:1646-1689` | xmake 期望 `.pb.cc` **出现在哪** |
| `sourcefile_dir = path.join(rootdir, proto_rootdir)` | `rules/protobuf/proto.lua:115` | protoc 的 `--cpp_out` **写到哪** |
| `-I` 默认 = `.proto` 文件自己的目录 | `rules/protobuf/proto.lua:139` | 包路径式 `import` 能否解析 |

三者不一致的三种典型报错：`cannot create directory ...\E:\work\...`（`path.join` 是纯
字符串拼接，不做绝对路径重置）；`C1083: 无法打开源文件 xxx.pb.cc`（消毒形式 `__` 与
protoc 的规范化不一致）；`File not found` / `File does not reside within any path
specified using --proto_path`（`-I` 是叶子目录，解析不了
`import "builtin_interfaces/msg/Time.proto"`）。

最终写法：

```lua
local PROTO_SRC_DIR   = path.join(os.projectdir(), "../standalone_odometry/proto_gen/cpp/ros2_std")
local PROTO_SRC_REL   = path.relative(PROTO_SRC_DIR, os.projectdir()) or PROTO_SRC_DIR
local PROTO_ROOT_FOR_RULE = PROTO_SRC_REL:gsub("%.%.", "__")   -- 与 target.lua:1684 同款消毒

add_rules("protobuf.cpp")
add_files(path.join(PROTO_SRC_DIR, "**.proto"), {
    proto_rootdir = PROTO_ROOT_FOR_RULE,        -- 让 --cpp_out 与期望路径一致
    proto_flags   = {"-I" .. PROTO_SRC_REL},    -- 真正的包根；protoc 要求它是
                                                -- 输入路径的「精确字符串前缀」，
                                                -- 且不做绝对/相对等价判断，
                                                -- 所以必须用 xmake 渲染的同形式相对路径
    proto_public  = true                        -- 生成目录的 include 传播给下游
})
```

**不要**改回 `proto_rootdir = PROTO_SRC_DIR` 或 `path.filename(PROTO_SRC_DIR)`——两者
都试过，分别报 `cannot create directory` 和 `C1083`。

**Windows 构建须知**（本机实测）：

1. **从 Git Bash 调用必须加 `--host=windows`**。否则 xmake 把 host 探测成 `msys/x64`，
   解析 `[host]` 包（`git` 是 xrepo 拉仓库的 host 依赖）时报
   ```
   note: the following packages are unsupported on msys/x64,
     -> git 2.10.0 [host]
   error: <no error object>
   ```
   在 PowerShell / cmd 里执行则不需要这个参数。

2. **MSVC 探测本身是通的**（实测 `checking for Microsoft C/C++ Compiler (x64) ... ok`，
   VS 2026 / MSVC 14.51）。只有 `reg.exe` 被安全策略禁用的受限环境才需要先备好
   `INCLUDE`/`LIB`/`PATH`。所以遇到工具链问题，**先看这行探测输出**再怀疑别的。

3. **首次配置要现场编译全部依赖**。xrepo 的包缓存
   （`%LOCALAPPDATA%\.xmake\packages`）初始为空时，protobuf / protoc / zeromq /
   cppzmq / boost / openssl 都要从源码构建，是**一次性**成本，之后走缓存。
   想缩短首次配置可先 `--tls=n` 跳过 OpenSSL。

4. **受限环境（禁用 `reg.exe`）下无法编译通过**。xmake 生成的 vcvars 包装脚本
   （`_genvcvars.bat`）执行 `vcvarsall.bat x64`，该脚本内部要用 `reg.exe` 定位
   Windows SDK；`reg.exe` 被拦后生成的环境里 **INCLUDE 缺 UCRT**，于是编译任何
   含标准库头文件的源文件都报
   ```
   ...\include\yvals.h(22): fatal error C1083: 无法打开包括文件: "crtdbg.h"
   ```
   注意 `yvals.h:22` 是**无条件** `#include <crtdbg.h>`，与 debug/release 无关，
   所以躲不开。**这不是项目或 xmake.lua 的问题**，在普通终端（PowerShell）里
   `reg.exe` 可用，不受影响。

> **依赖必须是"纯 xrepo"**：全局配置 `xmake g` 里的 `pkg_searchdirs` / `vcpkg`
> 会让 xmake **优先**去那棵树里找同名库，从而绕过 xrepo。要保证依赖全部来自 xrepo，
> 需确保 `xmake g --pkg_searchdirs=` 与 `xmake g --vcpkg=` 为空。
> 本机曾残留 `pkg_searchdirs = E:/vcpkg/installed/x64-windows`，已清除
> （备份在 `%LOCALAPPDATA%\.xmake\xmake.conf.bak-vcpkg`）。
>
> ⚠️ **但清 `xmake g` 是不够的（2026-09-20 修正）**：xmake 还会读环境变量
> `VCPKG_ROOT` / `VCPKG_INSTALLATION_ROOT` 来判定 vcpkg 是否可用
> （`modules/detect/sdks/find_vcpkgdir.lua:45`），本机 `VCPKG_ROOT=E:\vcpkg`
> 且 PATH 含 `/e/vcpkg`。包查找顺序是
> `xmake(xrepo) → vcpkg → conan → …`（`modules/package/manager/find_package.lua:44-82`），
> 只有 `opt.system == false` 时才会把 vcpkg/conan 从候选里去掉。
> 因此在 `standalone_odometry` 上实测踩到过 **xrepo 没接住 → 静默改用 vcpkg 的库**
> （tbb：本机已装变体 `shared=true` 与项目要求的 `shared=false` 哈希不匹配），
> 结果编译命令行混进 `E:\vcpkg\installed\x64-windows\include`，报出
> `error C2039: "copy_option": 不是 "boost::filesystem" 的成员` 这种
> "文件在项目里、根因在依赖来源"的错。
>
> **正确做法**：每个 `add_requires` 显式加 `{system = false}`，把候选管理器砍到
> 只剩 xrepo —— 拿不到就明确报错，绝不静默换源。本项目已全部加上（当前并未被
> vcpkg 接管，加它是为了**锁死**）。

> **`task()` 作用域只有三个 API**：xmake 3.0.9 的 `task()` 只暴露
> `set_category` / `set_menu` / `on_run`（权威来源 `core/base/task.lua` 的
> `task.apis()`），**没有 `set_description`**。写成 `set_description(...)` 会让整个
> `xmake.lua` 加载失败，并连带报出误导性的 `Invalid option: --zmq=y`
> （option 还没注册就开始解析命令行）。描述文字要写进 `set_menu{ description = ... }`。

> **`option` 校验的位置陷阱**：xmake 的 `xmake.lua` 顶层是**描述域**，只有
> `set_*` / `add_*` / `target` 等描述 API；`raise` / `error` / `assert` 仅在
> `on_load(function(target) ...)` 这类**脚本域**内可用。因此「至少启用一个后端」
> 的校验必须写在 `on_load` 里，写成顶层会直接报 `attempt to call a nil value`。

> **校验判据用 `get_config`，不要用 `has_config`**（实测，xmake 3.0.9）：
> `xmake show` 这类**纯内省命令不加载项目配置**，此时 `has_config()` 对所有选项一律
> 返回 `false`，于是
> `if not has_config("zmq") and not has_config("ws") then raise(...) end`
> 会让 `xmake show -l targets` 被误判成「一个后端都没开」而报错，
> 但 `xmake f` / `xmake` 却完全正常 —— 只在只读命令下炸，极难排查。
>
> | 命令 | `has_config("zmq")`（default=true） | `get_config("zmq")` |
> |---|---|---|
> | `xmake f`（取默认） | `true` | `true` |
> | `xmake f --zmq=n` | `false` | `false` |
> | `xmake show -l targets` | **`false`** ❌ | **`nil`** |
>
> 正解：判据写成「是否被**显式**关闭」，`nil`（未加载）一律放行 ——
> `if get_config("zmq") == false and ... then raise(...) end`。

> **`set_pic` 不存在**。`"pic"` 只是**包**的 config
> （`add_requires(pkg, {configs = {pic = false}})`），不是目标属性。
> 目标级 PIC 只能加编译选项：`if not is_plat("windows") then add_cxflags("-fPIC") end`
> （MSVC 无对应选项；GCC/Clang 上仍需，因为现代发行版默认 `-fPIE`）。
> 该错误出现在 `standalone_odometry/xmake.lua` 的 `pmc` / `robin` /
> `kiss_matcher` / `small_gicp` / `iridescence` 五个 vendored 静态库上。
>
> **通用排查手段**：不确定某个 API 是否存在时，直接查 xmake 安装目录：
> `grep -rn "set_pic" /d/Programs/xmake/`（搜不到即不存在）；
> 作用域白名单看 `core/project/<scope>.lua` 的 `<scope>.apis()`。


未定义 `DATATOOLS_CPP_HAS_ECAL` 时，包含 `ecal_*.hpp` 会得到明确的 `#error` 提示
（提示语已改写为 xmake 口径：`Reconfigure with: xmake f --ecal=y`）；WS 同理。

**测试集成**（v0.9 引入 CTest，v0.12 合并单元自检，v0.13 接入 Python 套件，
v0.14 **bash 脚本 → `tests/run_tests.py`，经 `xmake e2e` 调用**）：

```bash
# 配置（三平台一致；Windows 需显式指定 msvc 工具链）
xmake f -m release --zmq=y --ws=y --ecal=n
xmake f -m release --ws=y --toolchain=msvc -p windows   # Windows
xmake                                                    # 构建（含单进程自检可执行文件）
xmake e2e                                                # 一键全跑（等价于原 ctest）
xmake e2e -s ws                                          # 只跑 WS 相关套件
xmake e2e -s xlang                                       # 只跑 C++ ↔ Python 互验
python tests/run_tests.py --list                         # 查看套件
```

> `xmake test` 是 xmake 内建任务，因此自定义任务命名为 **`e2e`** 以避免覆盖。

| 套件 | 前置条件 | 内容 |
|---|---|---|
| `unit` | 恒注册 | 单进程自检（`test_unit.cpp` 的 `json` / `schema` 子命令） |
| `ecal` | `--ecal=y` | 跨进程收发（环境变量缩帧数、跳过大载荷/离线场景） |
| `proto` | `--ws=y` | A/B/C/D 四情形（自建构建目录） |
| `ws` / `ws_sub` | `--ws=y` | 跨进程收发（自建构建目录） |
| `xlang` | `--ws=y` | C++ ↔ Python 六场景（缺 Python 依赖自动跳过对应场景） |

要点：`run_tests.py` 仅依赖 **Python 标准库**（`subprocess` / `tempfile` /
`socket` / `pathlib`），不依赖 `mktemp` / `/dev/null` / `nproc` / `pkill` 等 Unix
专有设施，Windows 下可直接运行；缺依赖时返回退出码 **77 → 标记为 Skipped**；
跨进程套件用**独立构建目录**（`build_ws/`、`build_ws_sub/` 等）自配置自编译，
与当前 build 互不干扰；全部串行执行（共用端口基址与 eCAL 全局名）。

**proto 代码自动生成**（v0.3 引入，v0.14 改用 xmake 原生 rule）：

```lua
option("proto_autogen", {default = true})
option("proto_src_dir", {default = "../../standalone_odometry/proto_gen/cpp/ros2_std"})

if has_config("proto_autogen") then
    add_rules("protobuf.cpp")        -- 从 .proto 自动生成 .pb.cc/.pb.h
    add_files(PROTO_SRC_DIR .. "/*.proto")
    -- 生成代码的 include 目录由 rule 自动传播给依赖 target，无需手写
end
```

与 CMake 方案的差别是**探测逻辑整体消失**：

| 情形 | CMake（需 `try_compile` 探测） | xmake |
|---|---|---|
| 预生成代码兼容 | 直接用 `PROTO_GEN_DIR` | 不适用——不再消费预生成代码 |
| 预生成代码不兼容（gencode 版本耦合） | 回退本机 protoc 生成到 `build/proto_gen` | 不适用——`protobuf.cpp` rule 始终从 `.proto` 生成 |
| `PROTO_AUTOGEN=OFF` | 保持原样，编译可能失败 | 不生成，由 `proto_prebuilt_dir` 提供预生成目录 |
| 找不到本机 protoc | warning + 回退预生成代码 | `add_requires("protoc")` 保证存在 |

原 CMake 方案需要探测，根因是**仓库里的预生成代码由 protoc 7.35.1 产出，带
`runtime_version.h` 硬校验，本机 runtime 3.6.1 编译失败**。xmake 的 `protobuf.cpp`
rule 直接调本机 protoc 生成，gencode 与 runtime 天然同版本，该问题不再存在。

增量构建由 xmake 的 **build-time rule** 保证：`.proto` 未变则不重新生成，改动后
自动重新生成，生成产物先于库与各示例编译。从仓库直接
`xmake f -m release && xmake` 即可，无需手工预处理 proto；
`xmake e2e -s proto` 覆盖上述情形。

---

## 6. 实现路线（优先级）

| 优先级 | 模块 | 内容 | 状态 |
|---|---|---|---|
| **P0** | `proto_utils.hpp` | ZMQ 多帧解析 + pack/unpack proto | ✅ 完成 |
| **P0** | `message_publisher.hpp` | ZMQ PUB 端 + `publish_proto` | ✅ 完成 |
| **P1** | `ecal_consumer.hpp` | eCAL 消费端（独立类，对齐 Python EcalSubBackend） | ✅ 完成（v0.2） |
| **P1** | `examples/producer_example.cpp` | 发布 100 帧 IMU（ZMQ） | ✅ 完成 |
| **P1** | `examples/play.cpp` | C++ 播放器：MCAP/rosbag2 → 通用转换 → ZMQ/eCAL 实时回放（§3.6） | ✅ 完成 |
| **P2** | `ecal_publisher.hpp` | eCAL 发布端（对齐 Python EcalBackend） | ✅ 完成（v0.2） |
| **P2** | `tests/test_ecal_roundtrip.sh` | eCAL 跨进程往返测试（小/大载荷 + 多 topic + 订阅端离线） | ✅ 完成（v0.4） |
| **P2** | WS 发布端 | Boost.Beast 服务器实现 Foxglove v1（+ Python raw 兼容） | ✅ 完成（v0.5） |
| **P3** | `ws_subscriber.hpp` | WS 订阅端（Foxglove v1 / raw / 1B 前缀流，对齐 Python WsSubBackend） | ✅ 完成（v0.7） |
| **P3** | ROS-like Node API | `Node` + `Publisher` + `Subscription` | ⬜ 未实现 |

---

## 7. 与 Python 端的互验

**已执行的测试**（`tests/test_ecal_roundtrip.sh`，2026-09-18）：

```
场景 1  小载荷：100 帧 IMU（102B/帧）      → received=100/100 invalid=0 discontinuity=0 ts_monotonic=1  ✅
场景 2  大载荷：20 帧 IMU（327,790B/帧）   → received=20/20   invalid=0 discontinuity=0 ts_monotonic=1  ✅
场景 3  多 topic：Imu + Odometry 各 100 帧 → received=200/200 invalid=0 wrong_topic=0 topics=2  ✅
         └─ 每 topic n=100、disc=0、ts_mono=1（各自独立校验，无串流）
场景 4  订阅端中途离线（优雅）：A 收 30 帧后 stop() 退出 → 发布端仍存活，B 重新接入 100/100  ✅
场景 5  订阅端中途离线（SIGKILL）：A 收到 ≥20 帧后 kill -9 → 发布端仍存活，B 重新接入 100/100 ✅
```

**关键校验点**：
- eCAL topic 名一致：`/sensor_msgs/Imu` → `proto:sensor_msgs/Imu`，`/nav_msgs/Odometry` → `proto:nav_msgs/Odometry`
- payload 是合法 protobuf bytes（`parse_proto` / `ParseFromArray` 成功）
- 8B 时间戳 big-endian 正确（与 Python `timestamp_ns.to_bytes(8, "big")` 一致）
- 序号连续（无丢帧）、时间戳单调递增
- 多 topic：按 topic 分别校验序号/时间戳，并以 `frame_id`（Imu=`imu`、Odometry=`base_link`）确认无串流
- 订阅端离线：发布端不因订阅者消失而退出/卡死，新订阅端仍可从正在发布的发布端接入

**WebSocket 测试**（`tests/test_ws_roundtrip.sh`，2026-09-18 实测通过）：

```
json_lite 自检                PASS (32 checks)                                        ✅
场景 A foxglove 单 topic      received=100/100 invalid=0 wrong_topic=0 disc=0            ✅
场景 B foxglove 多 topic      received=200/200 topics=2（每 topic n=100 disc=0）          ✅
场景 C raw 单 topic           received=100/100（对齐 Python WsBackend）                  ✅
场景 D raw 多 topic           received=200/200 topics=2                                  ✅
场景 E 多客户端扇出           2 个订阅端各自 50/50                                     ✅
场景 F 子协议协商             回选 foxglove.websocket.v1；未请求时不回选               ✅
```

子协议协商用独立实现（python3 裸 socket 握手，不复用 C++ 客户端代码）交叉验证。

**WsSubscriber 测试**（`tests/test_ws_subscriber.sh`，2026-09-18 实测通过）：

```
foxglove 单 topic      received=100/100 malformed=0 unknown_channel=0 channels=1 topics=1   ✅
foxglove 多 topic      received=200/200 topics=2（每 topic n=100 disc=0 ts_mono=1）         ✅
foxglove 订阅过滤      发布端 advertise 2 个 topic、客户端只订阅 Imu → received=100 topics=1 ✅
raw 单 / 多 topic      received=100/100、200/200                                          ✅
rawprefix（1B 前缀）   received=100/100 topics=1（内嵌服务端模拟 run_slam_test_v2.py）       ✅
advertise schema      base64 FileDescriptorSet → Python protobuf 独立解析回 sensor_msgs.msg.pb.Imu ✅
wss://（TLS）         received=100/100 topics=1 connects=1（内嵌自签名 TLS 服务端）           ✅
断线自动重连(前缀流)   服务端重启后 connects=2，收满 N/N（`WsReconnectOptions`）              ✅
断线自动重连(Foxglove) 服务端重启后 connects=2，收满 N/N 且重新 subscribe                   ✅
```

TLS 场景用 `openssl` CLI 现场生成自签名证书，`WsTlsOptions.verify_peer=false` 关闭校验。
TLS 场景在**未启用 OpenSSL 的构建**上会打印 `SKIP [tls]`（ws:// 场景照常运行）。

订阅过滤场景同时验证了「只订阅关心的 topic」语义：发布端 2 个 topic 共 200 帧，客户端只收到 100 帧。
rawprefix 场景的 1B 前缀流服务端由测试程序自身实现（`--serve-prefix`），因为 C++ 侧没有该协议的发布端。

**跨语言互验**（原 `tests/test_xlang_interop.sh`，v0.14 起并入 `tests/run_tests.py -s xlang`；
2026-09-18 实机全部通过）：

```
场景 1  C++ WsPublisher(raw)      → Python WsSubBackend         100/100 连续 ts_mono  ✅
场景 2  Python WsBackend(raw)     → C++ WsSubscriber(Raw)       100/100 unknown=0    ✅
场景 3  C++ WsPublisher(foxglove) → Python websockets 客户端    100/100 FDS 解码验证  ✅
场景 4  Python Foxglove 服务端     → C++ WsSubscriber(Foxglove)  100/100              ✅
场景 5  C++ eCAL producer        → Python EcalSubBackend       100/100 连续 ts_mono  ✅
场景 6  Python EcalBackend       → C++ eCAL consumer           100/100 PASS          ✅
```

要点：
- Python 客户端在场景 3 里用 advertise 内嵌的 base64 `FileDescriptorSet` 经 `DescriptorPool`
  构建消息类后真解码（与 Foxglove Studio 同路径），并校验帧时间戳 == `header.stamp`
- 场景 5/6 依赖 Python ecal 绑定 + C++ eCAL；脚本内部探测，缺失时自动跳过这两个场景
- Python pb2 由本机 protoc 现场生成到临时目录（`proto/python_ros2` 的新版 protoc 产物与
  系统 protobuf 3.6.1 不兼容），并补 `__init__.py` 防止包名与 ROS 撞车

**互验中发现并修复的两个真 bug**：
1. Python `WsBackend` 把 `{"op":"binary"}` JSON 头经 `json.dumps().encode()` 以**二进制帧**发出
   （而非文本帧），C++ 订阅端只认文本头 → `unknown_channel` 计数。已在 C++ `WsSubscriber`
   （Raw 模式接受二进制 JSON 头）和 Python `WsSubBackend`（跳过 JSON 头）两侧修复。
   Python 自家的 pub↔sub 互验（50/50）也随之通过。
2. Python ecal 绑定（pip ecal5 ≥ 5.12）的 API 在 `ecal.core.core` 子模块下，与
   `datatools` 原代码假设的旧式 `ecal.core.initialize` 工厂不同 → `EcalBackend`/
   `EcalSubBackend` 已加兼容层（导入路径 + 回调 arity `f(topic, payload, time)`）。

**尚未执行**：Foxglove Studio 浏览器端连接（无浏览器环境）；ZMQ 跨语言互验
（两侧格式简单且已各自验证，暂无发现风险）。

**补充（v0.11）**：`RawPrefix` 通道（§3.5）已用真实数据端到端验证——`run_slam_test_v2.py`
流式回放 ZF0701.mcap（968MB，2003 帧 LiDAR + 40064 帧 IMU）驱动 `standalone_odometry`
全量 2003/2003 位姿、110s 完成、匹配率均值 0.73、轨迹物理合理（59.7m/200s，z ±0.2m）。
过程中发现并修复时间戳语义 bug（`header.stamp` 误用 `publish_time`，见 §3.4）与
干净关闭/重连语义问题。

---

## 8. 已知限制（与 Python 端对齐）

| 限制 | 说明 |
|---|---|
| ZMQ PUB/SUB 慢启动 | SUB 连接建立前的消息丢失，发布端需等订阅端就绪 |
| `timestamp_ns` 在 ZMQ/eCAL 帧中恒为 0 | 载荷级格式无帧头（2026-10-14）——必须从 `header.stamp`（sec+ns）读取；仅 WS 帧仍带 8B 前缀 |
| eCAL 无连接语义 | 发布端必须在订阅端注册完成后才能发第一批数据，否则会丢帧。用 `EcalPublisher::subscriber_count()` 轮询等待解决 |
| eCAL 单缓冲丢帧 | 默认 SHM 单缓冲，订阅端处理不过来时旧帧会被覆盖（eCAL 设计如此，面向周期传感器数据） |
| eCAL macOS 不支持 | eCAL 仅 Linux/Windows |
| WS 需要 Boost.Beast | WS 模式显式开启（`xmake f --ws=y`），依赖 Boost ≥ 1.70（Beast/Asio + Boost.System），由 xrepo 提供 |
| WS raw 模式无订阅过滤 | 对齐 Python `WsBackend`：raw 模式广播给所有客户端；标准 Foxglove 模式才按 subscribe 过滤 |
| WS 单连接发送队列有限 | 超限（4096 帧）丢弃最旧帧，避免慢客户端拖垮发布端（与 eCAL 单缓冲同理） |
| WS 订阅端默认不自动重连 | `WsSubscriber` 默认断线即停止（与 ZMQ/eCAL 消费端一致）；需要时用 `set_reconnect_options()` 开启指数退避自动重连 |
| WS 订阅端 wss:// 需 OpenSSL | `wss://` 依赖编译期找到 OpenSSL；找不到时该 URL 在构造时抛异常（`ws://` 不受影响） |
| WS 订阅端单回调 | 与 ZMQ/eCAL 消费端一致：`on_message` 收到所有已订阅 topic，由调用方按 `msg.topic` 分发 |
| WS schema 内嵌需生成代码 | `advertise_proto<T>()` 依赖消息类型的静态描述符（`T::descriptor()`），因此只对有生成 C++ 代码的消息类型生效；手写 `WsChannelInfo` 时 schema 仍由调用方提供 |
| proto 生成代码版本耦合 | 仓库预生成代码的 protobuf gencode 版本可能与本机 runtime 不匹配；v0.3 起 CMake 自动探测并用本机 `protoc` 重新生成，无需手工干预 |
