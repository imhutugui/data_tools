# lpp（Log++）内联副本

本目录给 data_tools 提供统一的 C++ 日志输出。**只有 `log++.h` 与
`LICENSE.md` 来自上游**，其余文件是本项目自己的。

| 文件 | 归属 |
|---|---|
| `log++.h` | 上游（`ethz-asl/lpp`，含本项目/兄弟项目的一处改动，见下） |
| `LICENSE.md` | 上游 BSD-3-Clause 原文 |
| `datatools_logging.hpp` | **本项目**封装头（namespace `datatools::logging`） |
| 本 README | 本项目 |

## 来源

| 项 | 值 |
|---|---|
| 上游仓库 | `ethz-asl/lpp`（Autonomous Systems Lab, ETH Zurich） |
| 上游文件 | `include/log++.h` |
| 取得方式 | 从 `~/projects/slam_common/thirdparty/lpp/` 复制（该处于 2026-09-24 取自上游） |
| 许可 | **BSD 3-Clause**（见 `LICENSE.md`） |

只取 `log++.h` 一个头 —— lpp 的 C++ 部分是 header-only，本项目不需要它的
ROS/glog 适配，也不需要它的 Python 绑定（Python 侧改用 `datatools/lpp_log.py`
复刻格式，见下）。

## 上游改动（一处，已在 `log++.h` 里注释标记）

```cpp
// 原: inline static Logging logging;
inline Logging logging;      // 去掉 static
```

**原因**：在命名空间作用域里 `static` 胜出，`inline static` 是**内部链接**，
每个翻译单元各有一份 `logging` 副本。于是

- 在某一个 `.cpp` 里调用 `setLoggingFunction()` 只改到它自己；
- 其它 `.cpp` 照旧输出 lpp 默认的 `INFO  msg` 格式；

结果是**同一个进程里两种日志格式并存**——定制的时间戳只在一部分日志上出现。

去掉 `static` 后，C++17 的 `inline` 变量是跨 TU 的单一实体，一次 `install()`
全局生效。

核验方式：

```bash
diff ~/projects/slam_common/thirdparty/lpp/log++.h thirdparty/lpp/log++.h
# 预期无差异（两边同步）
```

## 构建配置

各子项目的 `xmake.lua`（`datatools_cpp`、`tf2_zmq`）里：

```lua
add_includedirs("$(projectdir)/../../thirdparty/lpp")   -- 按实际相对路径调整
add_defines("MODE_LPP")      -- 走 lpp 自己的输出路径, 不依赖 ROS/glog
```

代码里不要直接 include `log++.h`，而是用项目封装：

```cpp
#include "datatools_logging.hpp"
LOG(I, "[source] 打开 mcap: " << path);
LOG(E, "绑定失败: " << what);
```

## 输出格式（与 slam_common 逐字符对齐）

```text
2026-09-26 01:03:11.007 INFO  [ws] 客户端已连接
2026-09-26 01:03:11.008 ERROR 绑定失败: Address already in use
```

`datatools_logging.hpp` 在 lpp 之上统一了三件事：

1. 补**时间戳**（lpp 默认只有级别，没有时间）；
2. 级别名宽度对齐（`INFO ` / `WARN ` 各带尾空格）；
3. **ERROR / FATAL 走 stderr**，其余走 stdout（可 `2>err.log` 单独捞错误）。

另外读环境变量 **`LPP_LOG_LEVEL`**（`DEBUG|INFO|WARN|ERROR|FATAL`，也认单字母
`D/I/W/E/F`，大小写不敏感）做级别过滤；**未设置时不过滤**。Python 侧
`datatools/lpp_log.py` 读同一个变量，取值集合一致（唯一差异见该文件的说明）。

## 接入范围与例外

| 子项目 | 状态 | 说明 |
|---|---|---|
| `datatools_cpp` | ✅ 已接入 | 库本体此前零日志输出，examples/tests 的 `std::cout` 已改为 `LOG` |
| `tf2_zmq` | ✅ 已接入 | 不依赖 glog，可安全接入 |
| `standalone_odometry` | ❌ **不接入** | 深度使用 glog 的 `LOG(INFO)` 流式语法。lpp 的 `LOG` 是按参数个数重载的宏，`MODE_GLOG` 下 `LOG(INFO)` 会走 glog 分支；两套宏并存会打架。改造需要全量子项目几百处调用点，且该子项目在本机（macOS，依赖拉不到）无法编译验证，风险不可控。 |

## 为什么 Python 侧没有用 lpp

lpp 的 Python 绑定（`python/lpp/`）里有 `from ._lpp import ...`，而 `_lpp` 是
**nanobind 编译出来的 C++ 扩展**，需要 scikit-build-core + nanobind + CMake
才能构建。为纯 Python 的数据桥引入这套构建链不划算。

所以 Python 侧用 `datatools/lpp_log.py`（标准库 `logging` + 自定义 Formatter）
**复刻 C++ 侧的输出格式**，两侧日志混排时仍可按时间/级别一起过滤。
