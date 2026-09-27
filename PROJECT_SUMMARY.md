# 🗺️ Data Tools — SLAM 数据处理与可视化项目

> **项目交接文档**
> 更新日期: 2026-09-23（原 2026-07-20，本轮重写第 6/8/9/10 章以反映 CMake→xmake 迁移后的现状）

---

## 0. 当前状态快照（2026-09-23）

> 这一节是接手时**先读这里**。下面的正文按模块展开，本节只给结论和红线。

### 0.1 构建系统：xmake，CMake 已全部移除

三份 `xmake.lua`（`datatools_cpp` / `tf2_zmq` / `standalone_odometry`）是唯一有效构建入口。
2026-09-22 删除了 3 个 `CMakeLists.txt`（713 行）和 5 个 CMake 时代的 bash 测试脚本（1290 行）,
所有测试改由 Python 驱动（`tests/run_tests.py` / `run_ctest.sh`）。

依赖策略是**纯 xrepo**：每个 `add_requires` 都带 `{system = false}`，禁止回退 vcpkg/conan/系统包。
理由与踩过的坑见 [6.1](#61-编译依赖)。

### 0.2 自动化测试状态

**R1–R8 需求实现状态（2026-09-26，全部实测）**：R1 proto 迁移 ✅ /
R2 slam_runner e2e ✅ / R3 帧格式统一 ✅ / R4 EOF ✅ / R5 背压 ✅ /
R6 逐点时刻保真 ✅ / **R7 service/RPC ✅** / R8 真 seek + step ✅。
R7 交付 eCAL service 双侧 SDK（`proto/slam_common` 12 服务 + Python/C++ client/server）
+ 跨语言 e2e，规划/契约/排障见 `docs/R7_RPC_PLAN.md`。需求清单见
`slam_common/docs/DATATOOLS_REQUIREMENTS.md`。

| 侧 | 套件 | 状态 |
|---|---|---|
| **Python**（`datatools`） | e2e / node / cross / ws / converters / ros1_parser / source_ros1 / rosbag1 / rosbag2 / platform_compat / lpp_log | **11/11 PASS**（2026-09-26 在 macOS/arm64 重跑亦 11/11；R8 后含 seek 套件） |
| **C++**（`datatools_cpp`） | unit / proto / **logging** / source / ws / ws_sub / ecal / xlang / **service** | **9/9 PASS**（Windows + Linux 双平台；logging 见 [0.6](#06-统一日志规范-lpp)；service 为 R7 新增，见 [0.7](#07-service--rpc-层-r7)；source 含 db3 用例，见 [0.8](#08-数据源层-rosbag2-db3-补齐)） |
| **`tf2_zmq`** | 5 个 `*_test` 二进制（`xmake e2e`） | **5/5 PASS**（Linux 连跑 3 轮全绿；Windows 全过 + subprocess 按 77 约定 SKIP） |
| **`standalone_odometry`** | 无自动化测试 | ⚠️ 见 0.4 |

跑法见 [6.6](#66-自动化测试)。

### 0.3 ⚠️ 平台验证：Windows 全通过，macOS 只验了 Python 侧

**2026-09-26 Linux（WSL Ubuntu-22.04）验证已补齐，最大风险敞口已消除：**

| 阶段 | 结果 |
|---|---|
| Python（`datatools`） | ✅ **11 套件 PASS**（`verify_linux.sh` stage 1） |
| `datatools_cpp` 构建 + 套件 | ✅ **build PASS + 9/9 PASS**（stage 2，`--ecal=y` 也单独验过：Linux eCAL 6.1.1 ↔ Python 新帧格式互验通过；R7 后含 service 套件，WSL 单独验证过） |
| `tf2_zmq` 构建 | ✅ PASS（stage 4）；5 个测试二进制连跑 3 轮全绿（zmq_integration 11/11、subprocess 8/8） |
| `standalone_odometry` | SKIP（`--skip-odometry`，脚手架待 R1 删除流程处理） |

官方验收：`bash tools/verify_linux.sh --skip-odometry` → **RESULT: PASS**（FAILED none）。

**同日 R8 收尾（真 seek + step）**：MCAP 用 mcap 库 `iter_messages(start_time=)`
summary 二分定位（1GB 数据集定位 300s 处 13ms、首条误差 1ms）；ROS1 bag 用
CHUNK_INFO 时间索引 bisect 定位；`Context.run()` 对 `--start` 前置 seek；
`step(n)` 单步。验证：`tools/_r8_verify.py` 7/7 + rosbag1 seek 套件，Python 全量 rc=0。

**关键方案变更：Linux 上弃用 xrepo protobuf-cpp，改用系统 protobuf。**
背景：xrepo protobuf-cpp 22+ 拖带 abseil（60+ 相互引用的静态库），GNU ld 单向扫描
链不过（此前实测 19 个 undefined reference，§8 缺陷 A）；曾验证 `-Wl,--start-group`
重链可绕，但更好的解法是釜底抽新——Ubuntu 22.04 的系统 protobuf 3.12.4
（`libprotobuf-dev` + `protobuf-compiler`，.so 无静态库序问题，且正是 eCAL deb
构建所用版本）。落地：两份 `xmake.lua` 在 Linux 分支用 `/usr/bin/protoc` 生成 +
`add_syslinks("protobuf")` 链接，Windows/macOS 仍走 xrepo。**注意：protobuf 版本
切换后必须 `rm -rf build/.gens`（或整个 build/），不同 protoc 的 gencode 混编会报
`runtime_version.h` 不存在或 gencode #error。**

**附带修复（新 MSVC 2026 工具链暴露）：**
- `tf2_zmq/include/tf2_zmq/impl/convert.hpp`：补 `toMsg`/`fromMsg` 前置声明，
  修 GCC 两阶段名字查找（§8 缺陷 B，此前 Linux 编译不过的唯一阻塞）。
- `thirdparty/lpp/log++.h` + `datatools_logging.hpp`：文件级 `push_macro` 防护
  `ERROR/DEBUG/WARNING`（wingdi.h 宏经 windows.h 链入后污染枚举常量名）。
- `datatools_logging.hpp` 的 `LOGF` 改为直接路由 `LOG_2`（MSVC 2026 传统预处理器
  对变参套变参计数错误）；两份 `xmake.lua` Windows 分支全局加 `/Zc:preprocessor`。
- `zmq_integration_test` / `subprocess_integration_test`：修 slow-joiner 竞态
  （静态/更新变换改 1s 重发窗口）与 CMake 时代硬编码路径（改 `/proc/self/exe` 定位）。
- `tests/run_tests.py` 的 `find_binary`：Windows 上优先 `.exe`（避免撞上另一平台
  同名 ELF 报 WinError 193）。

macOS 侧遗留问题（网络不可达导致 C++ 包拉不下来）见下，仍未变：

**C++ 侧的 macOS 验证仍是空白。**
项目定位是 Ubuntu/macOS 优先，但三份 `xmake.lua` 与全部 C++ 测试已在 Windows/MSVC 与
Linux/GCC 上实测通过，唯 macOS 未验（github 不可达，boost/protobuf-cpp/cppzmq 拉不到源码）。

**2026-09-26 macOS（arm64）实况**：

| 侧 | 结果 |
|---|---|
| Python（`datatools`） | ✅ **11/11 通过**（首次在非 Windows 平台验证） |
| C++（`datatools_cpp` / `tf2_zmq` / `standalone_odometry`） | ❌ **未能构建**：见下 |

C++ 侧卡在网络 —— `github.com` 在本机完全不可达（`curl` 返回 000，代理 `127.0.0.1:49812`），
而 boost / protobuf-cpp / cppzmq 都从 github 拉。`codeload.github.com` 可达，
但 boost 发布包在 `github.com/.../releases/download/...`，取不到。
已试：把 `add_requires` 锁到本机缓存里的 boost 1.86.0 / protobuf-cpp 28.1 ——
xmake 仍因配置 hash 不匹配要求重新下载源码（abseil 也缺 20250127.0），无解。
**→ 必须在能访问 github 的环境里做 C++ 侧验证。**

> macOS 机器上 xmake **已装但不在 PATH**：`/Users/wenbow/.local/bin/xmake`（v3.0.9），
> `~/.xmake/profile` 里导出 PATH 的那行被注释掉了。
> Python 用 `/Users/wenbow/.workbuddy/binaries/python/envs/datatools/bin/python`。
> 数据集在本机：`/Users/wenbow/ZF0701/ZF0701.mcap`（1.0 GB）+ `ZF0701_0.db3`。

已固化的验证脚本：`tools/verify_linux.sh`（5 个阶段 + vcpkg 污染回潮检查）。
拿到 Linux 机器后：

```bash
bash tools/verify_linux.sh                  # 常规
bash tools/verify_linux.sh --with-zstd      # 额外验证 --zstd=y（需联网）
bash tools/verify_linux.sh --skip-odometry  # 跳过最重的 standalone_odometry
```

本机（Windows 开发机）**有 WSL**：Ubuntu-22.04，磁盘在 `E:\WSL\Ubuntu-2204`，
`.wslconfig` 已按开发环境配置（24GB 内存 / mirrored 网络）。~~`wsl.exe` 曾被安全策略
列入程序黑名单~~ → **2026-09-26 已解除**，上表的 Linux 验证即在 WSL 内完成。
注意 WSL 内额外装了 eCAL 6.1.1 deb + `libprotobuf-dev`/`protobuf-compiler`
（`--ecal=y` 与系统 protobuf 路线的依赖）。

### 0.4 ⚠️ 已知限制（动手前先读）

| 项 | 状态 | 说明 |
|---|---|---|
| **本机沙箱无外网** | 硬约束 | `curl github` 返回 000。xmake 拉不到新包时**会静默卡死**（不是报错）：实测 `xmake f --zstd=y` 与 `tf2_zmq` 的 `xmake f` 都卡住 300s+ 无输出。别误判成 xmake 挂了 |
| **C++ MCAP zstd** | ⚠️ **代码写了但从未编译过** | `--zstd` 选项默认关闭。无网机器上装不了 zstd；有网机器上 `xmake f --zstd=y` 后需实跑一次确认 |
| **rosbag2 `.db3`** | 已支持，有硬限制 | db3 里**没有消息定义文本**，只有 type 名 → `schema_definition` 恒为 `b""`。要真解码得自己按 type 名拿 `.msg` 定义，与 MCAP 内嵌定义是完全不同的用法 |
| **`standalone_odometry`** | 无自动化测试 | 依赖极重（PCL/Ceres/TBB），且完整 SLAM 端到端需要数据集（如 `E:\dataset` 下的 .mcap），目前没有无人值守的自动化验证 |
| **本机 Python** | Windows 用 `C:/Python314/python.exe`；macOS 用 `/Users/wenbow/.workbuddy/binaries/python/envs/datatools/bin/python` | PATH 上的 `python`（workbuddy 3.13.12）**没装 zmq/websockets/mcap 等依赖**，跑测试会 ModuleNotFoundError。macOS 的 Homebrew python 是 PEP 668 externally-managed，装包会被拒 |
| **protobuf gencode** | 已重新生成（2026-09-26） | `datatools/proto/ros2_std/**/*_pb2.py` 原来是 protoc 3.8 产物，在 protobuf ≥4 下报 `Descriptors cannot be created directly`，**9 个套件全挂**。已重新生成，**现为 gencode 5.28.1**（runtime 要求 ≥5.28）。**刻意选旧生成器**：本机 protoc 36.2 产的是 7.36.2，会要求 runtime ≥7.36.2，在 Windows 旧环境跑不起来；用 `grpcio-tools==1.68.1` 生成可把下限压到最低。**重生成时必须带 `-I.`**，否则报 "does not reside within any path" |
| **`.sh` 行尾** | 已修 | 仓库 `core.autocrlf=true`，`.sh` 在 Linux 检出会变 CRLF → `bash: $'\r': command not found`。已加 `.gitattributes` 锁 `*.sh text eol=lf` |
| **文档时效性** | 部分过时 | 第 3/4/5/7/8 章仍是 2026-07 的内容。最明显的一处：文中多处写 `run_slam_test.py`，而顶层实际只有 **`run_slam_test_v2.py`**。8.x 的指标来自当时的 ZF0701.mcap 全量跑，本轮未重新验证 |

### 0.5 近期提交脉络

```
0dc2f72  feat(service): R7 期1——slam_common proto + Python client/server 桩
00f2a59  feat(service): R7 期2——C++ service server/client + 双平台单测
7eb7e6f  feat(service): R7 期3——跨语言 e2e + service 套件
5720304  fix(e2e): xmake e2e 全链路跑通（套件过滤失效 + GBK 管道崩溃）
6890a53/902b7f3  docs(r7): 跨进程排障手册（netstat 法 + 暖机时序）
0133a7c  fix(datatools): 打通 Python 侧 WS 链路（发布端线程化 + 订阅端协议修正）
b52c233  chore: 清理 CMake 迁移遗留与构建垃圾
54602b1  feat(datatools_cpp): 实现 --selftest 内嵌服务端自检，修 xlang 套件配置
e662491  feat: rosbag2 SQLite(.db3) 容器；C++ MCAP zstd 走可选编译
b55f75e  feat(tools): 新增 Linux/WSL 侧全量验证脚本
f9e0d1e  chore: 加 .gitattributes，锁死 .sh 用 LF
```

### 0.6 统一日志规范（lpp）

**2026-09-26 引入。** 此前各模块各写各的：`datatools_cpp` 库本体**一行日志都不打**，
examples/tests 用 `printf`；`tf2_zmq` 在库代码里直接 `std::cerr`；Python 侧 13 个
`logging.getLogger()` **完全没有配置**（INFO/DEBUG 被静默丢弃，WARNING+ 只有裸消息），
CLI 又用 `basicConfig` 自建了另一套格式。结果是日志无法过滤、无法按时间定位。

现在统一走 **lpp**（Log++，ETHZ ASL，BSD-3，header-only），来源与兄弟项目
`~/projects/slam_common` 同一份（那边是 SLAM 侧），**格式逐字符对齐**：

```text
2026-09-26 01:03:11.007 INFO  [source] 打开 mcap: /data/a.mcap
2026-09-26 01:03:11.008 ERROR 绑定失败: Address already in use
```

三件事：**时间戳**（到毫秒）、**级别名宽度对齐**（`INFO ` / `WARN ` 带尾空格）、
**ERROR/FATAL 走 stderr**（其余 stdout，可 `2>err.log` 单独捞）。

| 文件 | 作用 |
|---|---|
| `thirdparty/lpp/log++.h` | 上游副本（含一处去 `static` 改动，见该目录 README） |
| `thirdparty/lpp/datatools_logging.hpp` | C++ 封装：`#include` 后用 `LOG(I, ...)` / `LOGF(I, "fmt", ...)` |
| `datatools/lpp_log.py` | Python 侧同格式实现（标准库 logging + Formatter） |

环境变量 **`LPP_LOG_LEVEL`**（`DEBUG|INFO|WARN|ERROR|FATAL`，也认单字母
`D/I/W/E/F`，大小写不敏感）两侧都读；**未设置时 C++ 不过滤、Python 默认 INFO**
（差异原因写在各自文件头）。

| 子项目 | 状态 | 说明 |
|---|---|---|
| `datatools`（Python） | ✅ 已接入 | 12 个模块改用 `get_logger()`；CLI 的 `basicConfig` 换成 `install()` |
| `datatools_cpp` | ✅ 已接入 | 113 处 `printf` → `LOGF`；库里 3 处被静默吞掉的异常补了日志 |
| `tf2_zmq` | ✅ 已接入 | 库内 11 处 `std::cerr` → `LOG(E/W)`，examples 154 处一并改 |
| `standalone_odometry` | ❌ **不接入** | 深度使用 glog 的 `LOG(INFO)` 流式语法，与 lpp 的 `LOG` 宏按参数个数重载**会打架**；且该子项目在本机（依赖拉不到）无法编译验证。保留 glog。 |

自检：`xmake e2e` 默认先跑 `logging` 套件（`datatools_cpp/tests/test_logging.cpp`，
26 项）；Python 侧 `datatools/tests/test_lpp_log.py` 已进 `run_ctest.sh`。
两边都有测试钉住"级别名不漂移"与"`%.1f` 精度不退化"。

新代码怎么写：

```cpp
#include "datatools_logging.hpp"
LOG(I, "[ws] 客户端已连接");          // 流式，等同 std::cout 习惯
LOGF(E, "绑定失败: %s", what.c_str()); // printf 风格（注意 std::string 要 .c_str()）
```

```python
from datatools.lpp_log import get_logger
log = get_logger("zmq")
log.info("[zmq] 已发布 %d 帧", n)
```

**CLI 的表格/列表输出不是日志**，继续用 `print()`。判断标准：这条信息是"程序的结果"
（用户要的数据）还是"程序的状态"（排障用的旁白）。

#### 日志同时写文件

**注意：lpp 上游没有文件输出能力，也没有 tee / 多 sink 概念** —— 它唯一的扩展点
`Logging::setLoggingFunction()` 是**覆盖式**赋值（不是 add），默认只往 stdout 打。
`MODE_SYSD` 那条路走 systemd journald（仅 Linux），不是"写到指定文件"。
所以文件输出是本项目自己在 install() 的回调里旁路做的：终端照旧，另外把**同一行**
写进文件，格式不可能两边漂移。

环境变量 **`LPP_LOG_FILE`**（C++ 与 Python 读同一个）：

```bash
LPP_LOG_FILE=/tmp/run.log ./your_program          # 环境变量，最省事
```

```cpp
datatools::logging::openLogFile("/tmp/run.log");        // 追加
datatools::logging::openLogFile("/tmp/run.log", false); // 覆盖
datatools::logging::flushLogFile();                     // 默认不逐条 flush
```

```python
install(log_file="/tmp/run.log")     # 追加；不可写时不抛异常，只在 stderr 提示
```

追加模式（默认）；`LPP_LOG_LEVEL` 过滤对终端与文件**同时**生效，不会出现"终端没有
但文件里有"的对不上。文件不区分 stdout/stderr —— 终端分流是为了 `2>err.log` 现场
单捞，落盘时合并一处更便于按时间排序回看。

**查并发问题以文件为准**：终端输出是多个 `<<`，跨线程不保证整行原子（屏幕上会看到
两行粘在一起）；`FileSink::write()` 内部加锁，文件里每行都是完整的。

### 0.7 Service / RPC 层（R7）

**2026-09-26 三期全部落地**（`NEXT_STEPS.md` §3.1 曾列为本项目唯一真需求缺口，已消除）。
请求-应答语义补齐：导航查位姿/下指令、在线调参、保存地图等不再是 pub/sub hack。

- **契约**：`proto/slam_common/` 12 个服务（Localization 3 + Navigation 4 + Admin 5），
  顺序字段号；规划/契约/排障手册见 `docs/R7_RPC_PLAN.md`。
- **Python**：`datatools/service/slam_service_client.py`（`wait_for_service()` 内置暖机等待）
  + `slam_service_server.py` 测试桩（`mock_full_contract()` 与 C++ mock 逐值对齐，故障注入可编程）。
- **C++**：`SlamServiceServer`（构造期预注册 12 method，未注册 handler 也回
  `NOT_INITIALIZED`——失败也回包）/ `SlamServiceClient`（有限超时强制）+ mock provider
  与 selfcheck client 两个 example。
- **分片**：GetCostmap 走确定性分片协议（默认 1 MiB/片，严格序号，栅格 stamp 中途变化
  即丢弃重拉），2.5MB 实测双平台逐字节一致。
- **e2e**：`tests/service_e2e.py` 双场景（C++ server↔Python client、Python 桩↔C++
  selfcheck 24 断言），Windows + WSL 双平台 PASS；`run_tests.py` 加 `service` 套件进矩阵。
- **红线两条**（跨进程对拍才暴露，详见排障手册 §8.2/§8.3）：`CServiceClient`
  必须在 `eCAL::Initialize` **之后**构造；eCAL 6.1 client 注册暖机 ~1-2s（双平台一致），
  包装层已内置等待，新代码不要绕过。

### 0.8 数据源层：rosbag2 (.db3) 补齐

**2026-09-26 引入**（P1-1 对称性修复，最后的功能缺口）。C++ 侧由此补齐第三种容器：

| 容器 | C++ 读取器 | 备注 |
|---|---|---|
| MCAP | `McapReader` | 含 zstd 可选（`--zstd=y`） |
| ROS1 bag | `Ros1BagReader` | lz4 chunk；bz2 未启用（明确报错） |
| **rosbag2 .db3** | `Ros2BagReader`（新增） | sqlite3 只读；两种年代 schema 兼容 |

- **实现**：`src/source/rosbag2_reader.cpp`，与 Python 端 `rosbag2_source.py` 同构；
  只读打开（`SQLITE_OPEN_READONLY`）永不写录制数据；encoding 优先级（列值 >
  `serialization_format` > "cdr"）与 Python 端一致；迭代 `ORDER BY timestamp, id`
  时间序。db3 无消息定义文本，`schema_definition` 恒空（下游按 type 名解析）。
- **依赖**：sqlite3。Linux 走系统包（`system = is_plat("linux")`，与 protobuf
  3.12.4 同理避 xrepo abseil 链）；Windows xrepo 预编译。
- **测试**：`test_source.cpp` 内置合成 db3 双 schema 13 项 + 真实数据（RESPLE
  HelmDyn01 49248 条，与 Python 逐 topic 计数对拍一致）；source 套件加 `db3`
  用例（`DATATOOLS_DB3_DIR` 显式指定数据集，缺省自动探测、无数据跳过）。

---

## 目录

0. [当前状态快照](#0-当前状态快照2026-09-23)（**接手时先读这里**）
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

> ⚠️ **Git Bash 下必须显式传 `-p windows`**：不传的话 xmake 会把平台探测成 `mingw`，
> 随后包安装失败报 `cannot get program for cc`（即使 MSVC 明明装着）。

#### 各子项目的常用开关

```bash
# datatools_cpp：后端按选项开关（默认 zmq=y / source=y，ws / ecal / zstd 默认 n）
cd datatools_cpp
xmake f -m release --zmq=y --ws=y --source=y --tests=y --examples=y -y
xmake build -y
```

| 选项 | 默认 | 说明 |
|---|---|---|
| `--zmq` / `--ws` / `--ecal` | y / n / n | 三种后端 |
| `--source` | y | 数据源层（ROS1 bag / MCAP / rosbag2 db3 读取 + 转换器） |
| `--tls` | y | `wss://`（需 OpenSSL），仅在 `--ws=y` 时生效 |
| `--zstd` | **n** | zstd 压缩的 MCAP chunk。默认关：本机无网装不了包 |
| `--tests` / `--examples` | y / y | 测试与示例 target |

> ⚠️ **改了编译标志后必须 `xmake build -y -r` 强制全量重编。** 实测 xmake 不会因
> 标志变更自动判定目标失效，增量构建会静默沿用旧产物。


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

### 6.6 自动化测试

所有测试都是 **Python 驱动**的（CMake 时代的 bash 脚本已全部删除）。

#### Python 侧（`datatools`）

```bash
# 单个套件
C:/Python314/python.exe datatools/tests/test_e2e.py <e2e|node|cross|ws>
C:/Python314/python.exe datatools/tests/test_rosbag2_source.py

# 全量（CTest 入口，缺依赖时会以 77 跳过而不是失败）
bash datatools/tests/run_ctest.sh
```

| 套件 | 覆盖内容 |
|---|---|
| `e2e` / `node` / `cross` | 节点链路、跨语言（C++↔Python）互操作 |
| `ws` | WebSocket 发布/订阅端到端（foxglove 协议 + raw 回退两条路径） |
| `converters` / `ros1_parser` / `source_ros1` | 转换器与 ROS1 bag 解析 |
| `rosbag1` / `rosbag2` | 两种 bag 容器（rosbag1 含 R8 seek 套件） |

R8 专项（`--start` 计时 + step 单步）：`C:/Python314/python.exe tools/_r8_verify.py`。

> ⚠️ **必须用 `C:/Python314/python.exe`**，PATH 上的 `python` 没装 zmq/websockets/mcap 等依赖。
> 回退路径（无 `foxglove_websocket` 时的 raw 模式）有独立探针：
> `C:/Python314/python.exe tools/ws_raw_fallback_probe.py`（20/20）。

#### C++ 侧（`datatools_cpp`）

```bash
cd datatools_cpp
C:/Python314/python.exe tests/run_tests.py            # 全量 9 套件（约 5~10 分钟）
C:/Python314/python.exe tests/run_tests.py ws_sub     # 单个套件
```

跑单个套件不够 —— **只跑全量才能发现跨套件的配置错误**：xlang 套件曾经配了
`--examples=n` 却要 build 定义在 `has_config("examples")` 分支里的 target，
一直 FAIL，只跑单套件时没人发现。

也可以走 `xmake e2e`（跑全部套件，缺依赖自动 SKIP。不做配置过滤——xmake 3.0.9
task on_run 域读配置不可信，实测三条路全失真，见 `docs/R7_RPC_PLAN.md` §8.7）。

#### `tf2_zmq`

```bash
cd tf2_zmq && xmake e2e
```

跑 5 个 `examples/*_test` 二进制。⚠️ **该 task 于 2026-09-23 新增，完整 e2e 尚未跑通**：
本机沙箱无外网，`xmake f` 静默卡在下载包（实测进程存在但 15 分钟零文件活动），
见 [0.4](#04-已知限制动手前先读)。

不过**用到的 API 已用最小项目逐个验证过**，不是"写完没碰过"：

| API | 结论 |
|---|---|
| `try { } catch { }` | task 域可用（返回值会丢，需用闭包变量接） |
| `os.iorunv` | 可用；子进程非零退出**会 raise**，能被 catch 捕获 |
| `process.openv():wait()` | 能拿到真实退出码（实测 0 / 3 / 77 均正确） |
| `cprint` | 颜色可用 |

`subprocess_integration_test` 用 fork/exec，Windows 上按约定返回 **77 = SKIP**
（与 `run_tests.py` 的 skip 约定一致）。这也是 e2e 里必须用
`process.openv + wait()` 而不能图省事用 `os.runv` 的原因 —— `os.runv` 遇到
非零退出直接 raise，77 同样非零，会被误判成失败。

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

> 2026-09-23 重写。旧版本还写着 `standalone_odometry/CMakeLists.txt`（已删除）
> 且完全没提 `datatools/`（现在是 Python 侧主力）。

```
data_tools/
|
|-- xmake.lua 系列（唯一构建入口，CMake 已全部移除）
|   |-- datatools_cpp/xmake.lua
|   |-- tf2_zmq/xmake.lua
|   `-- standalone_odometry/xmake.lua
|
|-- datatools/                      # Python 包（数据源 → 变换 → 后端/订阅）
|   |-- cli.py / context.py         #   CLI 入口与运行时上下文
|   |-- source/                     #   数据源容器
|   |   |-- mcap_source.py          #     MCAP
|   |   |-- rosbag1_source.py       #     ROS1 bag (.bag)
|   |   |-- rosbag2_source.py       #     rosbag2 SQLite (.db3)
|   |   `-- rosbag_source.py        #     容器嗅探 + 分派
|   |-- transform/                  #   CDR 解析、ROS1 解析、转换器注册表
|   |-- backend/                    #   发布端：zmq / ws / ecal
|   |-- subscriber/                 #   订阅端：zmq / ws / ecal
|   |-- tests/                      #   9 个套件 + run_ctest.sh
|   `-- ARCHITECTURE.md             #   包内架构说明
|
|-- datatools_cpp/                  # C++ 库（与 datatools 协议对齐）
|   |-- src/{backend,source,transform}/
|   |-- tests/run_tests.py          #   9 个套件的 Python 驱动
|   `-- examples/
|
|-- tf2_zmq/                        # tf2 库（ZMQ 传输 TF）
|   |-- src/ include/
|   `-- examples/                   #   含 5 个 *_test 二进制（xmake e2e）
|
|-- standalone_odometry/            # C++ SLAM 核心（依赖最重）
|   |-- config/                     #   YAML 配置
|   |-- src/                        #   main.cc + core/slam/{frontend,backend}
|   |-- thirdparty/                 #   small_gicp / kiss_matcher / pmc / robin ...
|   |-- tools/                      #   pe_imports.py（PE 导入表）、scan_omp.py
|   |-- build/ result/ logs/
|
|-- proto/                          # Protobuf 定义与生成脚本
|-- ros2_proto_bridge/              # ROS2 → Protobuf 桥
|-- ecal-foxglove-bridge/           # eCAL ↔ Foxglove 桥
|-- tools/                          # 跨项目工具
|   |-- verify_linux.sh             #   Linux/WSL 全量验证脚本（5 阶段）
|   |-- ws_raw_fallback_probe.py    #   WS raw 回退路径端到端探针
|   |-- mcap_recompress.py          #   mcap 压缩格式转换（zstd → lz4）
|   `-- validate_conversion.py / test_conversion.py
|
|-- 顶层 Python 工具
|   |-- mcap2ws.py / mcap2pcd.py    #   MCAP → WebSocket / PCD
|   |-- run_slam_test_v2.py         #   SLAM 测试运行器
|   |-- visualize_slam_results.py   #   静态分析图
|   |-- visualize_slam_interactive.py / visualize_traj_comparison.py / visualize_pcd.py
|   `-- slam_quality_report.py
|
`-- PROJECT_SUMMARY.md              # 本文档（交接文档）
```

> 📌 **构建产物不入 Git**：`build/` 全在 `.gitignore` 里，删了不可回滚，
> 但可重建（xmake 重编，依赖包在 `~/.xmake` 缓存中）。

---

## 10. 常见问题

### 10.1 编译问题

**问题**: `fatal error: 'omp.h' file not found`
**解决**: `brew install libomp`, 或设置 `OpenMP_CXX_INCLUDE_DIR=/opt/homebrew/opt/libomp/include`

**问题**: Protobuf 相关编译错误
**解决**: **不要手跑 protoc** —— xmake 会用内置 `protobuf.cpp` rule 在构建时自动生成
（`--proto_autogen=y`，默认开）。手跑反而容易踩版本错配：

- 仓库里预生成的 `.pb.h` 带 gencode 版本硬校验，与本机 protobuf runtime 不匹配时
  直接编译失败（MSVC 报 `C1189`）。所以默认走"重新生成"，不去碰预生成代码。
- 换 protobuf 版本后，**必须清 `build/.gens/.../rules/protobuf`**，否则旧的 `.pb.h`
  还在，一样报 C1189。
- 换版本后若出现大量 `LNK2019`（旧 .obj 配新 .lib），`xmake build -y -r` 全量重编。

**问题**: MSVC 下 `C3016`（OpenMP 循环索引）
**原因**: OpenMP 循环索引必须是**有符号**类型，`size_t` 不行。
**解决**: 改 `std::ptrdiff_t` / `long` / `Eigen::Index`。vendored 第三方代码里已全部改过
（`thirdparty/robin`、`kiss_matcher`），新增代码要遵守。

**问题**: MSVC 编译 vendored 第三方代码报语法错
**原因**: GCC-only 构造。已修的几类：`__attribute__((aligned))` → `alignas`；
`__sync_fetch_and_*` → `Interlocked*` / `std::atomic`；VLA → `std::vector`；
`<unistd.h>` / `<dirent.h>` / `<sys/time.h>` → `#if !defined(_MSC_VER)` 隔离。

**问题**: `omp atomic read/write acquire/release` 不被 MSVC 接受
**原因**: 那是 OpenMP 3.1，MSVC 只支持到 2.0。
**解决**: 改用 `std::atomic<T>`。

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
4. **测试运行器脚本名**: 顶层是 `run_slam_test_v2.py`（不是 `run_slam_test.py`）。

### 10.5 环境与工具链（2026-09-23 新增，本机实测）

**问题**: Git Bash 下 `xmake f` 报 `cannot get program for cc`
**原因**: 没传 `-p windows`，xmake 把平台探测成了 `mingw`。
**解决**: `xmake f -m release -p windows --toolchain=msvc -y`。

**问题**: `xmake f` 或包安装**卡住不动，几百秒零输出**
**原因**: 本机沙箱**无外网**，xmake 拉不到包时是静默等待，不是报错。
**解决**: 只能避开需要新包的选项（如 `--zstd=y`），或在有网环境跑。
别误判成 xmake 挂了 —— 先看是不是要下新包。

**问题**: 改了编译标志但构建 0.3s 就 "build ok"，产物没变
**原因**: xmake 不会因标志变更自动判定目标失效。
**解决**: `xmake build -y -r`；必要时删 obj/exe。验证方式：
`grep -a -c "<新标志相关字符串>" <exe>`。

**问题**: 跑 Python 测试报 `ModuleNotFoundError: zmq / websockets / mcap`
**原因**: PATH 上的 `python`（workbuddy 3.13.12）没装这些依赖。
**解决**: 用 `C:/Python314/python.exe`。

**问题**: 想跑 Linux 侧验证但调不起 WSL
**原因**: 当前会话环境把 `wsl.exe` 列入程序黑名单
（安全中心 → 命令安全 → 程序黑名单）。发行版本身是好的：Ubuntu-22.04，
磁盘在 `E:\\WSL\\Ubuntu-2204`。
**解决**: 移除黑名单后即可；或直接在别的 Linux 机器上跑 `tools/verify_linux.sh`。

**问题**: 在 Linux 上跑 `.sh` 报 `bash: $'\\r': command not found`
**原因**: 仓库 `core.autocrlf=true`，`.sh` 检出时被转成 CRLF。
**解决**: 已加 `.gitattributes`（`*.sh text eol=lf`）。**新增 .sh 无需再管**；
若遇到，确认 `.gitattributes` 没被绕开。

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
> **最后更新**: 2026-09-23
>
> 本轮（2026-09-23）改动：新增第 0 章状态快照；6.2 补各子项目开关与 Git Bash 坑；
> 新增 6.6 自动化测试；第 9 章文件结构重写（去掉已删的 CMakeLists，补 datatools/）；
> 10.1 编译问题改为 xmake 版；新增 10.5 环境与工具链。
> ⚠️ 第 3、4、5、7、8 章仍是 2026-07 的内容，其中 8.x 的指标来自当时的 ZF0701.mcap
> 全量跑，未在本轮重新验证。
