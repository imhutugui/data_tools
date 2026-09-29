# data_tools 项目长期约定

## 背压（R5）与逐点时刻（R6.2）的硬约定（2026-09-29 落地）

1. **背压语义 = 阻塞发布端，不是丢弃**。两个后端（ZMQ / eCAL）共用
   `datatools/backend/backpressure.py::AckBackpressure`，语义必须逐字一致，
   否则 slam_common 要写两套消费逻辑。
2. **消费端必须发 hello ack**：connect ack 通道后先发 `ff.pack_ack(0)` 再逐条回 ack。
   原因：在途满后发布端会**停止发帧**，晚连上的消费端若不发 hello 就永远没东西可 ack
   → 死锁。`ack_timeout`（默认 10s）兜底会 ERROR + fail-open，不永久挂死。
3. **ack 是计数令牌不是序号确认**：R3 帧格式 `[8B ts][1B ver][payload]` 没地方塞 seq，
   发布端按条数递减，不校验 seq 值。
4. **eCAL 链路必须显式开背压**（`--ecal-max-inflight`）。实测 v6.1.1：发 3000 条只活
   2 条，发布端 0.008s 跑完全不阻塞。Python 绑定**没有 QOS 接口**（publisher 只有
   `send`/`destroy`），设 history depth 这条路在 Python 侧不存在。
5. **R6.2 外推会丢点**（越界 layer + 每条 line 锚点），返回数组比输入短，
   调用方必须用 `keep_mask` 同步裁剪其它列，否则整帧逐点对齐错位。
   **`max(t_off)` 必须在 0.1 s 量级；落在 1.0 附近 = 又写成归一化值（历史错误形态）。**
6. **不要静默返回全 0 时刻**：缺 line/ring、或 `time_mode=hw` 缺 time 字段 →
   抛 `TimeExtrapError`。静默全 0 会让 SLAM 拿到"所有点同一时刻"的输入，不报错、极难定位。
7. **判断"有没有 time 字段"要用 `parsed["has_time_field"]`**，不要用
   `len(time_offset) > 0` —— 解析器无字段时也返回长度 N 的全 0 列表，判据恒为真。
8. **配置必须在建后端之前写进 `backend_config`**：后端 `__init__` 就把 `max_inflight`
   读进 AckBackpressure 了，构造后赋值无效（这个 bug 让 `--max-inflight` 一直是死参数）。

## 跨平台与 eCAL（硬性，务必遵守）

开发主战场是 **Windows**，但项目定位 Ubuntu/macOS 优先。跨平台时：

1. **macOS 不使用 eCAL**。eCAL 在 Windows / Linux 支持较好，但无官方 macOS 构建
   （共享内存 IPC 不可用）。因此 macOS 上 eCAL 后端必须**显式拒绝**，
   不能退化成 "pip install ecal5" 这类在 macOS 上无解的提示。
2. **Windows 与 Linux 的 eCAL 版本常不一致**。代码要能**区分平台 + 区分 eCAL 版本**，
   不能写死某个版本的 API（eCAL Python 在 5.12 前后 API 位置与回调签名都变过：
   `ecal.core` → `ecal.core.core`，回调 2 参 → 3 参）。
3. **eCAL 与 protobuf 版本强绑定**。eCAL 安装树自带一份 protobuf 运行时；
   开启 eCAL 时必须用它自带的那份，与 xrepo/系统的 protobuf 混链会出
   `LNK2019` / undefined symbol。C++ 侧 `--ecal=y` 时**不引入** xrepo 的 protobuf-cpp。
4. **凡是不确定能否跨平台的代码，一律用条件编译（C++）或平台判定（Python）显式限定平台**，
   不要靠"运行时碰巧报错"。

### 落地位置
- Python：`datatools/platform_compat.py` 提供 `IS_MACOS/IS_WINDOWS/IS_LINUX`、
  `require_platform(feature, blocked=..., hint=...)`、`ecal_version()`。
  eCAL 发布端/订阅端与两个工厂入口均已接入，macOS 上抛 `PlatformUnsupported` 并指向 zmq/ws。
- C++：`datatools_cpp.hpp` 用 `DATATOOLS_CPP_HAS_ECAL` / `HAS_WS` 宏隔离；
  xmake.lua 定义了 `DATATOOLS_CPP_PLATFORM_{WINDOWS,LINUX,MACOS}` 平台宏，
  以及 `--ecal_version=5.12.7` 触发的 `DATATOOLS_CPP_ECAL_VERSION_{MAJOR,MINOR,PATCH}`。
  **不要在 .cpp/.hpp 里裸写 `__linux__` / `_WIN32` / `__APPLE__`，用这些宏。**
  xmake.lua 已有 macOS 硬拦截：`--ecal=y` + macosx 直接 raise。

## 统一日志：lpp（2026-09-26 引入，硬性）

与兄弟项目 `~/projects/slam_common`（链路另一端的 SLAM 侧）用**同一份** lpp，
**输出格式逐字符对齐**，两侧日志要能混排按时间排序：

```text
2026-09-26 01:03:11.007 INFO  [source] 打开 mcap
2026-09-26 01:03:11.008 ERROR 绑定失败
```

- C++：`#include "datatools_logging.hpp"` → `LOG(I, ...)`（流式）/ `LOGF(I, "fmt", ...)`
  （printf 风格，**std::string 必须 `.c_str()`**）。封装头在 `thirdparty/lpp/`。
- Python：`from datatools.lpp_log import get_logger` → `log = get_logger("zmq")`。
  **不要用 `logging.getLogger()`**，那拿不到统一格式。
- 级别：`D/I/W/E/F` ↔ `DEBUG/INFO /WARN /ERROR/FATAL`（`INFO ` `WARN ` 带尾空格做宽度对齐）。
- **ERROR/FATAL → stderr**，其余 → stdout（`2>err.log` 可单捞错误）。
- `LPP_LOG_LEVEL`（也认单字母 D/I/W/E/F）：C++ 未设置=不过滤，**Python 未设置=INFO**（有意差异）。
- 消息里写 `[模块]` 前缀（如 `[zmq]`、`[source]`），格式串不打 logger 名。
- **CLI 的表格/列表输出不是日志**，继续用 `print()`。
- **`standalone_odometry` 不接入**：它用 glog 的 `LOG(INFO)` 流式语法，与 lpp 的 `LOG`
  宏（按参数个数重载）会打架。保留 glog，不要在那边混用两套。
- 新依赖接入时别再引入第三套日志格式。

### 日志落文件（2026-09-27 加）
- 环境变量 **`LPP_LOG_FILE`**，C++ 与 Python 读同一个；也可
  `openLogFile(path, append=true)` / `install(log_file=...)` 显式开。终端照旧、文件多写
  **同一行**（格式不会两边漂移），`LPP_LOG_LEVEL` 对两处同时生效。
- **lpp 上游没有文件输出能力**：`Logging::setLoggingFunction()` 是**覆盖式**单 callback
  （不是 add），无 tee / 多 sink / 滚动；`MODE_SYSD` 走 journald（仅 Linux）也不是文件。
  文件输出是本项目在 install() 回调里旁路实现的（`FileSink`），别指望上游。
- C++ 侧**不逐条 flush**（热路径代价大），崩溃时会丢尾部几条；关键节点手动
  `flushLogFile()`。
- **查并发问题以文件为准**：终端输出是多个 `<<`，跨线程不保证整行原子（屏幕上会看到
  两行粘在一起）；`FileSink::write()` 内部加锁，文件里每行完整。
- Python 侧 `install()` 会 `close()` 掉旧 handler（否则 FileHandler 泄漏句柄撞 ulimit -n）。

## 环境事实（本机 Windows，2026-09-29）
- **跑测试/CLI 用 `C:\Python314\python.exe`**（zmq 27.2.0 / numpy / pytest 9.0.3 /
  psutil / mcap_ros2 齐全）。默认 `python` 是裸 3.13，什么都装了没有。
- 本机**装了 eCAL v6.1.1**（`%APPDATA%\Python\Python314\site-packages\ecal`）。
  之前判断"装不上"是 PyPI 不可达导致的误判 —— 真实 eCAL 测试已写进
  `datatools/tests/test_backpressure.py`（`test_ecal_real_*`）。
- eCAL v6 的 `initialize(unit_name)` 签名与 v5 `initialize(argv, name)` 不同；
  `mon_initialize/mon_finalize` 在 v6 是 no-op。`ecal_backend.py` 已做版本探测。
- `datatools/tests/` 里 7 个 error 是**既有**的：test_converters.py / test_ros1_parser.py
  是脚本式测试（依赖 `check` fixture），从来不是 pytest 原生。不是回归。
- bash 里有 `timeout` 命令，定位挂死很好用：`timeout 90 python -m pytest <用例>`。
- 资料库（workbuddy.cn/space/d/...）网页有登录墙，**不要用 WebFetch**；
  用 library skill：`space_api.py space.workspace.node-info --node-id <id>` 确认 kind，
  再 `doc/get_doc_reviews.py --page-id <id>` 取正文。

## 环境事实（本机 macOS）
- xmake 在 `/Users/wenbow/.local/bin/xmake`（v3.0.9），**不在 PATH**。
- Python 用 `/Users/wenbow/.workbuddy/binaries/python/envs/datatools/bin/python`。
  Homebrew python 是 PEP 668 externally-managed，装包会被拒。
- 数据集 `/Users/wenbow/ZF0701/ZF0701.mcap` + `ZF0701_0.db3`。
- **github.com 不可达**（curl 000），`xmake f` 拉包做不了；`codeload.github.com` 与 pypi 可达。
- **但 C++ 语法校验在本机可行**：不需要 xmake。本机有 `/opt/homebrew/include/zmq.hpp`，
  xmake 缓存里有 protobuf-cpp 28.1 / abseil / boost 1.86 / lz4，另加**现场用
  protoc-28.1.0 生成的 gencode**（仓库预生成的 `.pb.h` 版本太旧，会报
  "gencode is built with an incompatible version"）。见 2026-09-26.md 里的完整命令行。
- **Python gencode 用旧生成器，别用本机最新 protoc**。`datatools/proto/ros2_std/**/*_pb2.py`
  必须是 protobuf ≥4 能加载的产物（旧的 protoc 3.8 产物会让**整个 datatools 包 import 失败**，
  提示 `Descriptors cannot be created directly`）。现役版本 **gencode 5.28.1**，由
  `grpcio-tools==1.68.1` 生成：
  ```bash
  cd datatools/proto/ros2_std
  python -m grpc_tools.protoc -I. --python_out=. $(find . -name "*.proto" | sed 's|^\./||')
  ```
  `-I.` 不能省（否则 "does not reside within any path"）。protobuf 只保证 **runtime ≥ gencode**，
  所以生成器越旧兼容性越好；本机 `/opt/homebrew/bin/protoc` 是 36.2，产出 gencode 7.36.2
  比 venv runtime 7.36.1 还新，会直接 VersionError。**不要顺手用最新 protoc 重生成。**
- **本机 macOS 开了系统代理**（HTTP + SOCKS 都在 `127.0.0.1:7897`，`scutil --proxy` 可见）。
  websockets ≥14 的 `connect()` 默认 `proxy=True`（trust environment）会读它，连
  `ws://localhost:8765` 也被送去 SOCKS，报 `ImportError: connecting through a SOCKS
  proxy requires python-socks` —— 这条信息与"连不上本机服务"毫无关联，极易查错方向。
  它**不读系统 ExceptionsList**，所以系统设置里给 localhost 配了例外也没用。
  已在 `datatools/subscriber/ws_subscriber.py::_ws_connect()` 对环回地址传 `proxy=None`
  直连。语义反直觉：`proxy=None`=直连，`proxy=True`=读环境，`proxy=False`=非法值
  （抛 InvalidProxy）。**新写任何 WS 客户端都要走这个包装。**
  注：`127.0.0.1` 直连没问题，只有 `localhost`（解析到 ::1）会踩坑。
- **bash 的 grep 对 `\|` 转义失效**（疑似 rg 伪装成 grep），正则检索一律用 Grep 工具。
