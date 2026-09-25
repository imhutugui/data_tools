# data_tools 项目长期约定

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
- **bash 的 grep 对 `\|` 转义失效**（疑似 rg 伪装成 grep），正则检索一律用 Grep 工具。
