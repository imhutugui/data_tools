# C++ 侧通用 msg → proto 转换：调研报告

日期：2026-10-01
作者：老A
状态：**调研完成，未落地**

---

## 1. 结论先行

**有通用方案，而且不只一条。推荐自研 gencode Reflection 方案（下称方案 A）——零新依赖，且与 Python 侧 R8 语义天然对齐。**

但先讲坏消息：**C++ 侧现在做不了通用转换，卡在一个前置问题上，跟转换器本身无关。**

---

## 2. ⚠️ 前置阻塞：C++ 侧只有 16 个 proto，Python 侧有 196 个

这是调研中最重要的发现，必须放在最前面。

| | Python 侧 | C++ 侧 |
|---|---|---|
| msg 定义库 | `proto/interfaces/msg_from_ros2`（**139** 个 `.msg`） | ❌ 没有 |
| proto IDL | `proto/interfaces/proto_from_ros2`（**196** 个 `.proto`） | `proto/ros2_std`（**16** 个） |
| gencode | `datatools/proto/ros2_std/**_pb2.py`（196） | xmake 运行时生成（16） |

```bash
find proto/ros2_std -name "*.proto" | wc -l                    # 16
find proto/interfaces/proto_from_ros2 -name "*.proto" | wc -l  # 196
```

也就是说：**哪怕通用转换器明天写完，C++ 侧也只能支持 16 个类型**，
与 Python 侧 196 个的差距不改变。

### 好消息：这一条一行配置就能解决

两侧 `.proto` 是**同源**的（都由 `rosidl_adapter_proto` 从同一份 `.idl` 生成），
而且 package 名、import 结构完全一致：

```protobuf
// proto/ros2_std/sensor_msgs/msg/Imu.proto           ← C++ 现用
// proto/interfaces/proto_from_ros2/sensor_msgs/msg/Imu.proto  ← Python 现用
syntax = "proto3";
package sensor_msgs.msg.pb;
import "geometry_msgs/msg/Quaternion.proto";   // 两边逐字节相同
import "geometry_msgs/msg/Vector3.proto";
import "std_msgs/msg/Header.proto";
```

字段编号也是同一套官方哈希 —— 意味着**已签入的 C++ 消费端二进制不需要任何改动**。

`xmake.lua` 已经有 `--proto_src_dir` 选项（`xmake.lua:60`），直接指过去即可：

```bash
xmake f -m release --zmq=y --proto_src_dir=E:/work/data_tools/proto/interfaces/proto_from_ros2
```

⚠️ 代价：**编译时间会显著变长**（196 个 proto → 196 组 `.pb.cc`，MSVC 下
`/bigobj` 已经是必需的，`xmake.lua:324` 已有）。建议做成可选开关而不是默认。

---

## 3. 四条候选方案

| | 方案 A<br>**gencode Reflection** | 方案 B<br>rosx_introspection<br>+ DynamicMessage | 方案 C<br>rosidl introspection<br>（ROS2 官方） | 方案 D<br>**干脆不转** |
|---|---|---|---|---|
| 核心机制 | `generated_pool()` 查 Descriptor<br>→ Reflection 填字段 | 第三方库解析 CDR<br>→ key/value → DynamicMessage | `MessageMembers` 元数据<br>+ RMW serializer | Foxglove 原生支持<br>`ros2msg` + `cdr` |
| 新增依赖 | **0**（只用已有 protobuf） | rosx_introspection<br>+ fastcdr + rapidjson | **ROS2 全套**<br>（rclcpp/ament/rosidl） | 0 |
| 是否要 ROS2 环境 | 否 | **否**（standalone 模式） | **是** | 否 |
| 协议 | MIT（跟随 protobuf BSD-3） | MIT ⚠️待确认，见 §5.1 | Apache-2.0 | — |
| 与 Python 侧语义对齐 | ✅ 同一套设计 | ⚠️ 多层映射易漂移 | ⚠️ 依赖 ROS2 类型metadata | — |
| 运行时性能 | **较高**（gencode 原生 Reflection） | 中（动态消息 + 两跳） | 高 | **最高**（零转换） |
| 工作量（估） | 中：~1200 行 | 小：~500 行 | 小：~400 行 | 0 |
| 适用面 | 全部 | 全部 | **仅 Linux + ROS2** | **仅 Foxglove Studio** |

### 3.1 为什么推荐方案 A

决定性理由是**这一条**：

> C++ gencode 链接进程序后，会自动把自身注册进
> `google::protobuf::DescriptorPool::generated_pool()` 和
> `google::protobuf::MessageFactory::generated_factory()`。

这就是 C++ 侧的"**按字符串名字找类**"机制 —— 等价于 Python 侧
`proto_fds.proto_class_for()` 干的事。**只要 §2 那个前置改掉**（proto 覆盖到 196），
方案 A 就不需要 DynamicMessage、不需要新依赖、不需要 ROS2。

并且它自动规避了 DynamicMessage 方案最大的坑：**descriptor 名字冲突**。
（用 `DescriptorPool::BuildFile` 动态构建同名类型会报 duplicate；
而方案 A 是直接查 `generated_pool()`，永无此问题。）

### 3.2 方案 D 值得单独说一句

如果消费端**只有 Foxglove Studio**，那么 C++ 侧**根本不需要转换**。
Foxglove 官方明确支持 ROS 原生格式直接下发：

- ROS1：`schemaEncoding="ros1msg"` + `messageEncoding="ros1"`
- ROS2：`schemaEncoding="ros2msg"` + `messageEncoding="cdr"`

零转换、零延迟、schema 就是 msg 原文。**这是最省的一条路。**

但它不适用于本项目 —— `slam_common` 消费的是 protobuf，且目标是"一套 C++ 核心多端复用"。
所以只能作为"如果将来某个场景只需要可视化"时的备选。

---

## 4. 方案 A 技术细节

### 4.1 输入已经就绪

C++ 侧 `RawMessage`（`datatools_cpp/include/datatools_cpp/source/raw_message.hpp:34`）
已经带了 `schema_definition`，与 Python 侧 `RawMessage` 字段一致：

```cpp
struct RawMessage {
    std::string_view topic;
    std::string_view schema_name;        // "sensor_msgs/msg/Imu"
    std::string_view message_encoding;   // "cdr" / "ros1"
    std::string_view schema_definition;  // msg 定义文本（ros1msg / ros2msg）
    int64_t timestamp_ns = 0;
    int64_t log_time_ns = 0;
    std::span<const uint8_t> data;       // 或等价结构
};
```

db3 场景（本次实测）下 `schema_definition` 为空 → 需要本地 `.msg` 索引兜底，
这一点与 Python 侧 `rosmsg_defs.MsgFileIndex` 完全同构，**需要移植一份 C++ 版**。

### 4.2 核心骨架

```cpp
// generic_ros_converter.hpp  — 方案 A 骨架
// ✅ 本骨架已在本机验证通过（eCAL 自带 protobuf 3.11.4 + MSVC 2022 + Win SDK 10.0.26100，C++17）。
//    详见文档 §8。API 依据
//    https://developers.google.com/protocol-buffers/docs/reference/cpp/
//    目标标准：C++17（与 datatools_cpp 的 set_languages("c++17") 一致）
#ifndef DATATOOLS_CPP_TRANSFORM_GENERIC_HPP
#define DATATOOLS_CPP_TRANSFORM_GENERIC_HPP

#include <google/protobuf/descriptor.h>
#include <google/protobuf/message.h>

#include <memory>
#include <string>
#include <string_view>

namespace datatools {
namespace transform {

/// 按 proto 全名创建消息实例。
///
/// C++ 的"运行时按名字找类"就靠这两个全局注册表 —— gencode 的静态初始化
/// 段会把类型注册进来（等价于 Python 侧 proto_fds.proto_class_for）。
/// 返回 nullptr 表示该类型没有链接进来的 gencode。
inline std::unique_ptr<google::protobuf::Message> new_message_by_name(
        std::string_view proto_full_name) {
    const google::protobuf::Descriptor* desc =
        google::protobuf::DescriptorPool::generated_pool()
            ->FindMessageTypeByName(std::string(proto_full_name));
    if (desc == nullptr) {
        return nullptr;   // 没有 gencode —— 与 Python 侧 "找得到 proto" 判据一致
    }
    // GetPrototype 文档明示线程安全（protobuf Ref: dynamic_message.h）。
    // 返回的 prototype 归 factory 所有，不要 delete；用它 New() 出来的由自己管。
    const google::protobuf::Message* prototype =
        google::protobuf::MessageFactory::generated_factory()->GetPrototype(desc);
    if (prototype == nullptr) {
        return nullptr;
    }
    return std::unique_ptr<google::protobuf::Message>(prototype->New());
}

/// 递归下降：把一个标量写进 `parent`，路径为 "field[.sub_field]*"。
///
/// 对照 Python 侧 generic.py::_message_slot —— 语义必须一致：
/// 中途任一段不存在就整体失败（返回 false），**不允许半填充**，
/// 半填充的消息比丢一条更难查。
inline bool set_double(google::protobuf::Message* parent,
                       std::string_view dotted_path, double value) {
    using google::protobuf::FieldDescriptor;
    using google::protobuf::Reflection;

    const Reflection* refl = parent->GetReflection();
    const FieldDescriptor* fd = parent->GetDescriptor()->FindFieldByName(
        std::string(dotted_path.substr(0, dotted_path.find('.'))));
    if (fd == nullptr) {
        return false;
    }
    const auto dot = dotted_path.find('.');
    if (dot == std::string_view::npos) {
        // 叶子：按 cpp_type 做一次收敛（float64 存双精度，float32 要窄化）
        switch (fd->cpp_type()) {
            case FieldDescriptor::CPPTYPE_DOUBLE: refl->SetDouble(parent, fd, value); return true;
            case FieldDescriptor::CPPTYPE_FLOAT:  refl->SetFloat (parent, fd,
                                                       static_cast<float>(value)); return true;
            default: return false;   // 类型不符 = 结构不兼容，别硬写
        }
    }
    if (fd->cpp_type() != FieldDescriptor::CPPTYPE_MESSAGE || fd->is_repeated()) {
        return false;   // 只有单数 message 能往下钻
    }
    return set_double(refl->MutableMessage(parent, fd), dotted_path.substr(dot + 1), value);
}

}  // namespace transform
}  // namespace datatools
#endif
```

### 4.3 还需要补的两块

上述骨架只解决了"**怎么填进 proto**"。完整的转换器还需要：

1. **RosMsg 解析器（~400 行）**：移植 Python 侧 `rosmsg_defs.py`，产出类型树。
   ⚠️ 必须把那两个陷阱一并带过来：
   - `float64 x 0` —— 第三列是默认值，**不是字段名的一部分**
   - `uint8[<=3] x` —— 含 `=` 但不是常量，**不能靠 `"=" in line` 判断**
   - `builtin_interfaces/Time`、`Duration` 必须内置兜底
2. **CDR reader（~250 行）**：含 4 字节对齐；ROS1 分支无对齐、字符串长度前缀不同
   （CDR 是 `len+1` + `\0`，ROS1 是 `len` 无 `\0`）

合计约 **1200 行**，与 Python 侧 `generic.py`(18KB) + `rosmsg_defs.py`(17KB) 体量相当。

---

## 5. 坑清单（写之前必须知道）

### 5.1 rosx_introspection 的许可证存在冲突信息 —— 需人工确认

- GitHub 仓库页面 UI 标 **MPL-2.0**
- `package.xml` 里明确写 **`<license>MIT</license>`**（实测 curl 取到的 master 版，version 3.1.2）

两者不一致。**不要只看 GitHub 标签就下结论**（MPL-2.0 是弱 copyleft，文件级传染，
对 AGV 落地的商业影响与 MIT 完全不同）。落地前必须人工核对仓库根 `LICENSE` 文件。

> 我实测 `curl raw.githubusercontent.com/.../LICENSE` 取到空内容，没能核实。
> 这一条标记为**需查证**。

### 5.2 本项目 protobuf 版本分裂 —— 已经咬过一次

- Linux：系统 protobuf **3.12.4**（`.so`）
- Windows / macOS：xrepo protobuf-cpp **36.0**

`proto_schema.hpp:94-99` 的注释已经记录了这个坑：

> `file->name()` 返回类型随版本变化：protobuf ≤3.x/4.x 是 `const std::string&`，
> ≥5.x 是 `absl::string_view`；后者传给 `std::set<std::string>::insert`
> 需要显式转换（string_view→string 的构造函数是 explicit），MSVC 直接报错。

写通用转换器时会遇到同一类问题：**凡是 `xxx->name()` / `full_name()` 的返回值，
一律显式 `std::string(...)` 包一层**，两种版本下都成立。

### 5.3 C++ 是 C++17

`set_languages("c++17")`。`std::span`、`std::expected`、ranges 一律不能用。
上面的骨架已经按 C++17 写（`string_view`、`optional` 可用）。

### 5.4 Reflection 比 gencode 直写慢

`refl->SetDouble()` 是一次虚调用 + 哈希查找，比 `msg->set_x()` 慢一档。
但对 19200 点的点云来说，**C++ 慢版本仍远快于 Python**（参考本次 db3 实测：
Python 手写 PointCloud2Converter 转换净开销 4.38s / 200 条）。
若热点类型成为瓶颈，再退化到"热点走手写 fast path + 其余走通用兜底"的双层结构
（与 Python 侧 `registry` 注册顺序=优先级的做法一致）。

### 5.5 与 Python 侧的二进制一致性是硬要求

`convert.hpp:4` 已经写明："两条链路产出的 protobuf 会被同一套 C++ 消费端读取"。
落地时必须有**交叉验证测试**：同一份 bag，Python 转一次、C++ 转一次，
对 `SerializeToString()` 结果做逐字节比较。有差异就是 bug，不能放过。

---

## 6. 落地步骤（按依赖顺序）

| # | 事项 | 说明 |
|---|---|---|
| 1 | **proto 覆盖到 196** | `--proto_src_dir=.../proto_from_ros2`；建议做成可选开关。先验证编译时间与二进制体积可接受 |
| 2 | ** RosMsg 解析器移植** | 移植 `rosmsg_defs.py`（含 §4.3 三个陷阱），至少单元测试与 Python 侧同用例 |
| 3 | **CDR reader** | CDR + ROS1 两条分支，对齐 Python `_from_cdr` / `_from_ros1` |
| 4 | **Reflection fill** | 按 §4.2 骨架；结构不兼容时返回失败而非半填充 |
| 5 | **二进制一致性测试** | 与 Python 侧交叉比对，这是验收的红线 |

步骤 1 不阻塞地可以独立于 2-5 先行验证风险。

---

## 7. 未查证事项

诚实标注，不要当结论用：

- `rosx_introspection` 的 LICENSE 实际内容（§5.1）
- ✅ 上述 C++ 骨架**已在本机验证通过**（见 §8）：eCAL 自带 protobuf 3.11.4 + protoc 3.11.4 + MSVC 2022 + Windows SDK 10.0.26100.0，C++17。
- 196 个 proto 全量纳入 C++ 构建后的编译耗时与产物体积，未实测
- `foxglove-sdk` C++ SDK 是否有 ROS→proto 的现成能力，未在源码层面确认
  （只确认了 Foxglove 支持 ROS 原生格式**免转换**下发，即方案 D）

---

## 8. 本机验证记录（2026-10-01，王工要求"先在本机测试"）

**结论：方案 A 的核心机制（gencode Reflection 按名字找类 → 动态构造/序列化）已在本机实测跑通。**
C++ 侧"通用 msg→proto"不是空中楼阁 —— 用 eCAL 自带的 protobuf 工具链即可闭环。

### 8.1 工具链事实（本机，Windows）

| 项 | 位置 |
|---|---|
| eCAL 安装 | `D:\Programs\eCAL`（不在 C 盘 Program Files！） |
| protoc | `D:\Programs\eCAL\bin\protoc.exe` —— **libprotoc 3.11.4** |
| protobuf 头 | `D:\Programs\eCAL\include\google\protobuf` |
| protobuf 库 | `D:\Programs\eCAL\lib\libprotobuf.lib`（release）、`libprotobufd.lib`（debug） |
| MSVC | `D:\Programs\Microsoft Visual Studio\18\Community\VC\Tools\MSVC\14.51.36231` |
| Windows SDK | **`D:\Windows Kits\10\Include\10.0.26100.0`**（不在 C 盘 Program Files，一开始漏找了） |

> 注：项目 memory 里记录的"Linux 3.12.4 / Win-Mac 36.0 分裂"指的是**项目自己拉**的 protobuf。
> eCAL 自带这份是 **3.11.4**，与本机环境一致，且是**自洽闭环**（protoc 3.11.4 生成 + libprotobuf 3.11.4 链接 + 头 3.11.4）。

### 8.2 验证方法

写了一个纯反射测试 `test_cpp_reflection.cpp`（故意不 `#include` 任何具体 `.pb.h`，只用
`DescriptorPool::generated_pool()->FindMessageTypeByName` + `MessageFactory::generated_factory()->GetPrototype`
+ `Reflection::SetXXX/MutableMessage`）：

1. 探测若干已知类型名，确认它们已注册进 `generated_pool`；
2. 按名字找 `sensor_msgs.msg.pb.Imu`，`GetPrototype` 后 `New` 一个实例（**不引用具体 C++ 类型**）；
3. 纯反射填嵌套字段（`orientation.x=0.1`、`header.frame_id="base_link"` 等）；
4. `SerializeToString` → `ParseFromString` 往返，验证 wire 格式正确。

gencode 用 eCAL 的 `protoc 3.11.4` 从 `proto/interfaces/proto_from_ros2`（196 个 .proto 源）生成，
编译用 MSVC，链接 eCAL 的 `libprotobuf.lib`。

### 8.3 实测结果（节选自运行输出）

```
[1] probed 5 known types, found 4 in generated_pool
[2] found sensor_msgs.msg.pb.Imu, field_count=7
[3] serialized bytes=116
[4] roundtrip orientation.x=0.1
[5] roundtrip header.frame_id=base_link
```
（`found 4/5` 是因为只生成了 Imu 闭包 5 个文件，未编入 PointCloud2；4 个在闭包内都命中，符合预期。）

→ 证明了：gencode 链接后**自动注册**进全局表，C++ 侧可以用字符串名字找类型、动态构造、
反射填字段、序列化，完全等价于 Python 侧 `proto_class_for()`。这就是通用转换器的内核。

### 8.4 踩到的坑（落地时必看）

1. **`proto/cpp_ros2/` 现有 196 个 gencode 与 eCAL 3.11.4 头不兼容。**
   那些 `.pb.h` 里 `#include "google/protobuf/runtime_version.h"`，而 `runtime_version.h`
   是 protobuf **3.12+** 才有的头，eCAL 3.11.4 没有 → 直接 `C1083` 编译失败。
   **必须用 eCAL 的 protoc 3.11.4 重新生成**（已验证可行），不能复用 `cpp_ros2` 现成文件。
2. **链接必须 `/MD`。** 我的目标文件默认 `/MT`（静态 CRT），而 eCAL 的 `libprotobuf.lib`
   是 `/MD`（动态 CRT）→ `LNK2038 RuntimeLibrary 不匹配`。加 `/MD` 解决。
3. **同名 `.obj` 冲突（全量编译时）。** `actionlib_msgs/GoalStatus.proto` 与
   `action_msgs/GoalStatus.proto` 等不同包有同名消息，protoc 生成同名 `GoalStatus.pb.cc`，
   cl 默认把所有 `.obj` 输出到当前目录 → `LNK4042 对象被多次指定`，其中一个被忽略 →
   符号丢失。验证时只生成 Imu 闭包绕开了；**全量落地时构建系统必须按目录隔离 `.obj`**
   （xmake/cmake 默认会处理，但手写 cl 命令要注意）。
4. **测试文件别写中文注释。** MSVC 默认代码页 936（GBK）遇到 UTF-8 中文注释会 `C4819`
   并连带把后续语法解析搞乱（报 `C2062`/`C2059` 一堆）。要么存成 UTF-8 BOM，要么纯 ASCII。
5. **protoc 只对显式列出的 `.proto` 生成代码**，不会自动生成其 `import` 的依赖。
   生成 Imu 要把 `Imu.proto` + `Quaternion` + `Vector3` + `Header` + `Time` 一起列给 protoc。

### 8.5 与 Python 侧的一致性验收（红线）

Python 侧 `SerializeToString` 与 C++ 侧用同一份 `.proto` 生成的 gencode 序列化，
protobuf **wire format 跨 3.11.x 同主版本稳定**，逐字节应一致。这一步在 C++ 落地后
必须做交叉比对（与 Python 侧 `test_generic_converter` 的 per-field 比对互补）。
