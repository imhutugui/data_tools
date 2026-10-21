# C++ 通用 msg → proto 转换器：详细设计

> 文档定位：本文是调研报告 [`CPP_GENERIC_CONVERTER_SURVEY.md`](./CPP_GENERIC_CONVERTER_SURVEY.md) 的**落地实现设计**。
> 调研结论（方案 A：gencode Reflection）已于 2026-10-01 在本机用 eCAL 自带 protobuf 3.11.4 编译运行验证通过。
> 本文给出可执行的实现方案、模块划分、接口契约、ABI 约束与验收红线。
>
> 关联代码注释：`datatools_cpp/include/datatools_cpp/transform/ros1_decode.hpp:13` 已引用本文作为分期计划。

---

## 0. 设计目标与边界

| 项 | 内容 |
|---|---|
| **目标** | C++ 侧实现"定义驱动"的通用 ROS msg → protobuf 转换，覆盖全部 **196** 个 proto 类型，与 Python 侧 R8 语义对齐 |
| **输入** | `RawMessage`（`message_encoding` = `"cdr"`(ROS2) / `"ros1"`(ROS1)，`schema_definition` = msg 文本，可选为空） |
| **输出** | 由类型名动态构造的 `google::protobuf::Message`，可直接 `SerializeToString()` 交给任一后端 |
| **硬红线** | 与 Python 侧 `SerializeToString()` 结果**逐字节一致**（同一套 C++ 消费端读取两条链路产物） |
| **非目标** | 不引入 ROS2 运行时、不引入 DynamicMessage、不依赖新第三方库（零新增依赖） |
| **目标标准** | C++17（`datatools_cpp/xmake.lua:29` 的 `set_languages("c++17")`）。禁用 `std::span` 作为公共接口、`std::expected`、ranges |

---

## 1. 现有 C++ 架构与接入点

### 1.1 已具备的零件

| 模块 | 文件 | 作用 | 现状 |
|---|---|---|---|
| 原始消息 | `include/datatools_cpp/source/raw_message.hpp:34` | `RawMessage`：topic / schema_name / message_encoding / schema_definition / data / size | ✅ 与 Python `RawMessage` 字段逐一对齐 |
| wire 解析/序列化 | `include/datatools_cpp/proto_utils.hpp` | `parse_proto<>()` / `pack_proto<>()`；eCAL/ZMQ 现役为**载荷级裸 proto**（2026-10-14），`pack_proto` 的 9 字节帧头仅 WS raw 使用 | ✅ 通用，与后端无关 |
| schema 生成 | `include/datatools_cpp/proto_schema.hpp` | `schema_name<T>()` / `schema_bytes<T>()` / `schema_base64<T>()`（FileDescriptorSet） | ✅ 基于**具体类型 T**，非通用 |
| 手写转换器 | `include/datatools_cpp/transform/convert.hpp` | `custom_msg_to_pointcloud2()` / `imu_to_proto()` | ⚠️ **仅 2 种类型**（Livox CustomMsg→PCL2、Imu） |
| ROS1 解码 | `include/datatools_cpp/transform/ros1_decode.hpp` | `decode_custom_msg()` / `decode_imu()` | ⚠️ **仅 2 种类型**，且只支持 ROS1 |
| 数据源 | `src/source/{mcap,rosbag1,rosbag2}_reader.cpp` | 读出 `RawMessage` 流 | ✅ 已产出 `RawMessage` |
| 后端 | `message_consumer/publisher.hpp`, `ecal_*`, `ws_*` | 消费/发布 protobuf | ✅ |

### 1.2 缺口（本文要补的）

1. **无 CDR reader**：C++ 侧目前只有 ROS1 解码（且仅 2 型）。ROS2 数据（MCAP/rosbag2 的 `cdr`）**完全无法解码**——这是比"通用"更前置的缺口。
2. **无通用转换器**：`convert.hpp` 写死 2 种类型。任意新类型必须手写，与 Python R8 的"定义驱动兜底"完全不对等。
3. **无 RosMsg 解析器**：C++ 侧没有把 `.msg` 文本解析成类型树的能力（Python `rosmsg_defs.py` 的 C++ 版）。
4. **schema 生成依赖具体类型**：`proto_schema.hpp` 的 `schema_bytes<T>()` 要显式实例化 T。通用场景下只能用 `Descriptor*` 重载（已有 `schema_bytes(const Descriptor*)`，可直接复用）。

### 1.3 接入点

新增模块 `datatools_cpp/transform/generic/`，由数据源层（`mcap_reader` / `rosbag2_reader` / `rosbag1_reader`）在产出 `RawMessage` 后调用，产出**动态 `Message`**。后端发布路径（`pack_proto` → publish）**完全复用现有**，零改动。

```
数据源读取器 ──RawMessage──▶ generic::convert(raw_msg) ──▶ unique_ptr<Message>
                                                            │
                                              SerializeToString + pack_proto
                                                            │
                                                  ┌─────────┴─────────┐
                                                eCAL / ZMQ / WS 发布端   （复用现有）
```

---

## 2. 总体设计

### 2.1 核心机制（已验证）

C++ 侧的"按字符串名字找类" = gencode 静态初始化自动注册进
`DescriptorPool::generated_pool()` + `MessageFactory::generated_factory()`。
这与 Python 侧 `proto_fds.proto_class_for()` 等价（调研报告 §3.1）。

```cpp
// 已本机验证（eCAL protobuf 3.11.4 + MSVC 2022 + C++17）。
std::unique_ptr<Message> new_message_by_name(std::string_view full_name) {
    const Descriptor* d = DescriptorPool::generated_pool()
        ->FindMessageTypeByName(std::string(full_name));   // 链接进来的 gencode 才找得到
    if (!d) return nullptr;                                // 类型未链接 = "不支持"
    return std::unique_ptr<Message>(
        MessageFactory::generated_factory()->GetPrototype(d)->New());
}
```

### 2.2 数据流

```
RawMessage
  │  schema_name = "sensor_msgs/msg/Imu"   message_encoding = "cdr"
  │  schema_definition = (ros2msg 文本 或 空→本地索引兜底)
  ▼
[1] 类型名映射   "sensor_msgs/msg/Imu"  ──▶  "sensor_msgs.msg.pb.Imu"   (proto full name)
[2] new_message_by_name("sensor_msgs.msg.pb.Imu")  ──▶  Message*
[3] RosMsg 解析器   parse(schema_definition 或 本地索引)  ──▶  MessageType 树
[4] CDR/ROS1 reader  decode(raw_msg.data, MessageType)  ──▶  FieldValues（中间表示）
[5] Reflection fill   walk(FieldValues, Message*)       ──▶  填好的 Message
  │
  ▼
SerializeToString() ──▶ pack_proto() ──▶ 后端 publish
```

- **[1] 类型名映射**：ROS2 约定 `sensor_msgs/msg/Imu` ↔ proto `sensor_msgs.msg.pb.Imu`
  （package `sensor_msgs.msg.pb` + 目录 `msg/`）。两侧 `.proto` 同源，映射规则固定（调研 §2）。
- **[3] RosMsg 解析器**：把 msg 定义文本解析成字段树；若 `schema_definition` 为空（db3 场景），
  用本地 `.msg` 索引（139 文件 / 141 类型，对齐 Python `MsgFileIndex`）兜底。
- **[4] CDR reader**：按 MessageType 树逐字段解码 CDR（4B 对齐）或 ROS1（紧凑无对齐）字节，
  产出 `(dotted_path → scalar)` 中间表示。
- **[5] Reflection fill**：递归地把中间表示写进 `Message*`，中途结构不兼容即整体失败（不允许半填充）。

---

## 3. 模块详细设计

### 3.1 RosMsg 解析器（`rosmsg_defs` C++ 版）

**移植来源**：Python `datatools/rosmsg_defs.py`（~17KB）。目标体量 ~400 行 C++。

**数据结构**：

```cpp
namespace datatools::transform::rosmsg {

struct Field {
    std::string name;
    std::string type;        // "float64" / "geometry_msgs/msg/Vector3" / "Header"
    bool is_array = false;
    int  array_len = -1;     // -1 = 变长（vector）；>=0 = 定长数组
    std::string default_value; // 第三列默认值（不是字段名的一部分！）
};

struct MessageType {
    std::string full_name;   // "sensor_msgs/msg/Imu"
    std::string pkg;         // "sensor_msgs"
    std::string msg;         // "Imu"
    std::vector<Field> fields;
    std::vector<std::pair<std::string,std::string>> constants; // 常量（name, value）
};

// 本地 .msg 索引（对齐 Python MsgFileIndex）；db3 等无 schema_definition 时兜底。
class MsgFileIndex {
public:
    // 从 proto/interfaces/msg_from_ros2/ 加载全部 139 个 .msg 到内存 hashmap。
    static const MessageType* lookup(std::string_view type_full_name);
};

// 解析单条 .msg 文本 → MessageType。要带两个陷阱（见 §3.1.1）。
MessageType parse_msg_text(std::string_view text, std::string_view full_name);

}  // namespace datatools::transform::rosmsg
```

**§3.1.1 必须带过来的两个语法陷阱**（与 Python `rosmsg_defs._parse_lines` 一致）

1. **默认值在第三列**：`float64 x 0` —— 第三列 `0` 是默认值，**不是字段名**的一部分。
   解析时必须 `split()` 取前两列得 `(type, name)`，第三列起才是 default。
2. **`=` 不一定表示常量**：`uint8[<=3] x` 含 `=` 但它是**定长数组上界**，不是常量。
   必须用 `_CONST_RE`（常量定义行形如 `float64 FOO=1.0`，整行只有一个 `=` 且前面是 `TYPE NAME=VALUE`）
   区分，不能靠 `"=" in line` 判断。
3. **内置兜底**：`builtin_interfaces/msg/Time`、`Duration` 必须内置（本地 `msg_from_ros2/` 没有这俩，
   但几乎所有类型经 `Header.stamp` 递归依赖；缺了递归第一步就断）。

### 3.2 CDR reader（`cdr_parser` C++ 版）

**移植来源**：Python `datatools/transform/cdr_parser.py`。目标体量 ~250 行。

**编码差异（必须分别处理）**：

| | CDR (ROS2) | ROS1 |
|---|---|---|
| 对齐 | **4 字节对齐**（8 字节类型按 8 对齐） | **紧凑无对齐** |
| string | `uint32 len` + `len` 字节 + `\0`（**含结尾 0**） | `uint32 len` + `len` 字节（**无 `\0`**） |
| 数组 | `uint32 count` + 元素（count 单独 4B 前缀） | 同上 |
| 嵌套 | 内联展开，递归对齐 | 内联展开 |

**接口契约**：

```cpp
namespace datatools::transform {

// 中间表示：字段路径 → 标量值。
// 标量统一用 double 承载（float 窄化在 fill 阶段做）；字符串单独存。
struct FieldValue {
    std::string dotted_path;   // "header.stamp.sec" / "orientation.x"
    double     number = 0;
    std::string str;
    bool       is_string = false;
};
using FieldValues = std::vector<FieldValue>;

// 解码 ros2msg(cdr) 或 ros1msg(ros1) 原始字节 → 中间表示。
// 成功返回 true；字节不足 / 结构不符返回 false。
bool decode_to_fields(const uint8_t* data, size_t size,
                      const rosmsg::MessageType& type,
                      std::string_view message_encoding,   // "cdr" / "ros1"
                      FieldValues& out);

}  // namespace datatools::transform
```

> **注意性能**：Python 侧 PointCloud2 逐点循环是瓶颈（460 万次 `struct.unpack_from`，占 82%）。
> C++ 版天然快；若仍热，热点类型（PointCloud2）走 §5 的手写 fast path，其余走通用解码。
> 不要照搬 Python 的"逐点 Python 循环"——C++ 下应直接按 `PointField` 计算偏移后批量读。

### 3.3 Reflection fill（通用字段写入）

**基于调研骨架**（survey §4.2），扩展支持数组与字符串，并锁定 C++17 写法。

```cpp
namespace datatools::transform {

// 把中间表示写进 msg。中途任一段结构不兼容 → 返回 false（**不允许半填充**）。
// 半填充的消息比丢一条更难查，与 Python 侧一致。
bool fill_message(google::protobuf::Message* msg, const FieldValues& values);

// 内部递归：dotted_path 第一段的字段必须存在；叶子按 cpp_type 收敛；
// 中间段必须是单数 message 才能往下钻。repeated 字段用 AddXXX/MutableXXX。
// 凡 fd->name() / fd->full_name() / field->number() 涉及的 string 返回值，
// 一律显式 std::string(...) 包一层（protobuf 版本分裂坑，见 §4）。
}
```

**字段类型收敛规则**：
- `CPPTYPE_DOUBLE` → `SetDouble`；`CPPTYPE_FLOAT` → `SetFloat`（窄化）；
- `CPPTYPE_INT32/INT64/UINT32/UINT64/BOOL/ENUM` → 按类型 `SetInt32`...；
- `CPPTYPE_STRING` → `SetString`（中间表示的 `is_string` 分支）；
- `CPPTYPE_MESSAGE` → `MutableMessage` 递归。
- repeated：先 `GetRepeatedFieldSize` 校验长度，再 `SetRepeatedX(index, ...)` / `MutableRepeatedMessage(index)`。

### 3.4 Registry（转换器优先级）

对齐 Python `registry` 的"注册顺序=优先级"语义：

```cpp
namespace datatools::transform {

// 类型 full_name → 转换器。手写 fast path 优先，通用兜底注册在最后。
// fast path 签名：bool fn(const RawMessage&, Message& out); 返回 false 表示"我不处理/失败"。
class ConverterRegistry {
public:
    void register_fast_path(std::string_view type, FastPathFn);   // 手写专用（PointCloud2/Imu）
    void set_generic_fallback();                                  // 本文实现的通用转换器
    // 返回 true 表示成功产出 out；false 表示所有转换器都失败（含"类型不支持"）。
    bool convert(const source::RawMessage& in, std::unique_ptr<Message>& out);
};

}  // namespace datatools::transform
```

- 现有 2 个手写转换器（`custom_msg_to_pointcloud2` / `imu_to_proto`）注册为 fast path，**不改其实现**，
  只是从"唯一路径"降级为"优先级最高"。
- 通用转换器作为 fallback：先 `new_message_by_name`，再 `decode_to_fields` + `fill_message`。
- 找不到 gencode（`FindMessageTypeByName` 返回 null）→ 整体返回"类型不支持"（对齐 Python "找得到 proto" 判据）。

### 3.5 错误处理策略

| 场景 | 行为 | 对齐 |
|---|---|---|
| 类型未链接 gencode（`new_message_by_name` 返回 null） | 返回 false（"不支持该类型"） | Python `proto_class_for` 找不到 |
| `schema_definition` 为空且本地索引也查不到 | 返回 false + 明确错误日志 | Python `MsgFileIndex` 兜底失败 |
| CDR/ROS1 解码字节不足 / 结构不符 | 返回 false | Python 解码异常 |
| Reflection fill 中途字段缺失 / 类型不符 | **返回 false，不半填充** | Python `generic.py::_message_slot` 整体失败 |
| `time_mode=hw` 缺 time 字段（R6.2 约定） | **抛/返回明确错误，不静默** | `TimeExtrapError` |

**铁律**：不允许静默返回半截数据（尤其时间戳）——静默错误比显式失败更难定位（R6.2 硬约定）。

---

## 4. ABI / 版本约束（硬性，落地必看）

### 4.1 protobuf 三套并存

| 来源 | 版本 | 用途 |
|---|---|---|
| Linux 系统 | **3.12.4**（`.so`） | Linux 构建 |
| Windows/macOS xrepo | **36.0** | 非 eCAL 模式（xrepo `protobuf-cpp`） |
| **eCAL 自带** | **3.11.4**（protoc + libprotobuf + headers，自洽） | **本机唯一可用的 C++ protobuf 开发工具链** |

### 4.2 eCAL 模式必须用 eCAL 自带 protoc

`google/protobuf/runtime_version.h` 是 protobuf **3.12+** 才有的头；eCAL 3.11.4 的头**没有**它，
而 3.12+ 的 protoc 生成的 `.pb.h` 会 `#include` 它 → `C1083`。
因此 eCAL 模式下 `xmake.lua` 的 `on_load` 必须把 protoc 指向 `ECAL_HOME/bin/protoc.exe`
（已修：按 `is_host("windows")` 选后缀、逐后缀尝试；protoc 是 **host 工具**，不能用 `is_plat`）。

### 4.3 链接 `/MD`

eCAL 的 `libprotobuf.lib` 是 `/MD`（动态 CRT）。默认 cl `/MT` → `LNK2038 RuntimeLibrary 不匹配`。
`xmake.lua:312` 已强制 MSVC `/MD`（通过 `add_cxflags`/msvc toolchain 默认），无需手工加。

### 4.4 同名 `.proto` 与 `.obj` 隔离

196 个 proto 跨包有 5 组同名 basename（`Arrays`/`BasicTypes`/`Empty`/`GoalStatus`/`GoalStatusArray`，
如 `actionlib_msgs` vs `action_msgs` 的 `GoalStatus`）。
xmake 内置 `protobuf.cpp` rule 生成 gencode 时**保持相对子目录层级**，`.obj` 按源目录隔离
→ 不会触发 `LNK4042`。**手写 cl 扁平编译才会撞名**（已踩过，见 survey §8.4）。

### 4.5 第 1 步验证数据（2026-10-01，本机 Windows + eCAL 3.11.4）

| 指标 | 结果 |
|---|---|
| 196 个 `.proto` → gencode | eCAL `protoc 3.11.4` 全量生成 **196×2 文件**（`.pb.cc`+`.pb.h`），耗时 **~12.4s**（按目录分批启动开销；protoc 只对显式列出的文件生成，import 依赖需一起列出） |
| 196 个 `.pb.cc` 编译（xmake 全量） | `xmake build`（含 196 gencode 编译 + 库链接 + tests）= **50.3s**（xmake 并行编译）；单独 cl 循环编译 196 个 `.pb.cc` 约 **3 分 6 秒**（每文件独立进程启动开销，非 xmake 真实耗时） |
| `.obj` 隔离 | xmake 内置 `protobuf.cpp` rule 把 gencode `.obj` 输出到 `build/.objs/.../proto_from_ros2/<pkg>/<msg>/` 保持子目录层级。**5 组同名 basename**（`Arrays`/`BasicTypes`/`Empty`/`GoalStatus`/`GoalStatusArray`，如 `actionlib_msgs` vs `action_msgs` 的 `GoalStatus`）**各自落不同包目录，零 LNK4042**（链接 `build ok` 即铁证；手写扁平 cl 才会撞名触发 LNK4042） |
| 库体积 | `build/windows/x64/release/datatools_cpp.lib` = **48.20 MB**（主体为 196 gencode 机器码；本验证用 `--source=n` 不含 source 层 lz4/sqlite3 对象，开 source 会略增） |
| 配置命令 | `xmake f -m release --ecal=y --proto_src_dir=.../proto_from_ros2`（**必须在原生 PowerShell 下跑**：host=windows 自动选 msvc。Git Bash 会把 host 判成 mingw 且 mingw SDK 路径为 nil → build 报 `cannot get program for cxx`；即便加 `--toolchain=msvc` 也因 host=mingw 报 `not found`） |

> ⚠️ **Git Bash 坑**：在 Git Bash 里 `xmake f` 会把 host 判成 mingw（mingw SDK 路径为 nil）→
> build 报 `cannot get program for cxx`。必须在**原生 PowerShell** 下运行 xmake（host=windows，自动 msvc），
> 或显式 `--toolchain=msvc`（但 host=mingw 时该 toolchain 报 not found，仍应走 PowerShell）。

### 4.6 版本漂移防护

- `Descriptor::full_name()` / `FileDescriptor::name()` 返回值：`protobuf >=5.x` 是 `absl::string_view`，
  `<=4.x` 是 `const std::string&`。**凡传给 `std::set<std::string>` 或 return 给 `std::string` 的，一律 `std::string(...)` 包一层**（`proto_schema.hpp:94-99` 已示范）。
- 通用转换器代码一律照此写，避免 MSVC 在 3.11.4 下报错。

---

## 5. 性能考量

1. **Reflection 比 gencode 直写慢一档**（`refl->SetDouble` 是虚调用 + 哈希查找），
   但对 19200 点的点云，**C++ 反射版仍远快于 Python 手写版**（参考 Python 净开销 4.38s/200 条）。
2. **热点走双层结构**：与 Python `registry` 优先级一致——PointCloud2 等热点类型注册手写 fast path，
   其余走通用兜底。fast path 直接填具体类型（`sensor_msgs::msg::pb::PointCloud2`），绕过 Reflection。
3. **编译时间代价**：196 gencode 让 `xmake build` 增加 ~3 分钟（实测）。建议做成**可选开关**：
   默认 `proto/ros2_std`(16) 保构建快；CI / 落地 / 全类型场景用 `--proto_src_dir` 切 196。
4. **PointCloud2 向量化**：Python 侧有 135x 低垂果实（未落地）。C++ 侧直接按 `PointField` 计算字节偏移、
   批量读取即可，无需逐点反射。

---

## 6. 一致性验收（红线，不可妥协）

两条链路（Python / C++）产出的 protobuf 会被**同一套 C++ 消费端**读取。落地必须有交叉验证：

1. **逐字节比对**：同一份 bag（如 `E:/dataset/ZF0701/ZF0701_0.db3`），Python 转一次、C++ 转一次，
   对 `SerializeToString()` 结果做逐字节比较。有差异 = bug，不放过。
2. **per-field 比对补充**：沿用 Python `test_generic_converter` 的字段级断言（frame_id / stamp / 模长 / covariance 长度等）。
3. **测试落点**：`datatools_cpp/tests/test_source.cpp` 增加 C++ 转 → 反序列化 → 字段断言；
   并新增一个 Python 驱动脚本做两条链路 `SerializeToString` 交叉比对，纳入 `xmake e2e`。
4. **protobuf wire format 跨 3.11.x 同主版本稳定**，逐字节一致可期；但若哪天 protobuf 升主版本需重测。

---

## 7. 落地步骤与分期

| # | 事项 | 依赖 | 状态 |
|---|---|---|---|
| **1** | **proto 覆盖到 196 + eCAL 工具链验证** | — | ✅ 2026-10-01 完成（本文 §4.5） |
| 2 | RosMsg 解析器移植（§3.1，含两陷阱 + Time/Duration 兜底） | 1 | ✅ 2026-10-01 完成（本机编译运行验证） |
| 3 | CDR reader（§3.2，含 ROS1 通用化；补 ROS2 CDR 解码能力） | 2 | ✅ 2026-10-01 完成（本机编译运行验证） |
| 4 | Reflection fill + Registry（§3.3 / §3.4） | 2,3 | ✅ 2026-10-01 完成：Reflection fill（Step 5 验证）+ `transform/generic.hpp`（`convert_generic` RawMessage 一句话入口 + `ConverterRegistry` fast-path 路由/兜底/告警去重，内置 2 个手写转换器已降级为 ROS1 fast path） |
| 5 | 二进制一致性测试（§6） | 1–4 | ✅ 2026-10-01 完成：`test_crosscheck`（196 proto + whole_archive），ZF0701_0.db3 的 Imu/PointCloud2 各 15 条与 Python `SerializeToString()` **逐字节一致**（30/30 PASS） |

**第 3 步优先于第 4 步的可演示性**：即便通用 Reflection fill 没写完，先把 ROS2 CDR 解码补上，
就能让现有 16 个手写/通用类型吃到 ROS2 数据——这是独立价值。

### Step 5 交叉比对暴露并修复的两个真 bug（均已回归覆盖）

1. **CDR string 长度含结尾 `\0`**（OMG CDR 标准，mcap `CdrReader.string()` 读 `len-1` 再跳 1）。
   旧实现把 `\0` 读进内容（proto string 恒多 1 字节）且多跳 1 字节——多跳被后续 4/8 对齐
   **碰巧吸收**，数值字段全对、只有 string +1，只有逐字节比对能暴露。
2. **`uint8[]`/`byte[]`/`char[]`（定长与变长）整体读成一个 bytes 值**（rosidl 有损映射成
   singular `bytes`，Python `_assign` 直接 `setattr(bytes)`）。逐元素 number 回填不了 bytes 字段。

交叉比对链路：`datatools/tests/gen_crosscheck_data.py`（db3 → Python GenericRosConverter →
TSV：`schema \t cdr_hex \t expected_hex`）→ `datatools_cpp/tests/test_crosscheck.cpp` 重放比对。
TSV 数据现场生成不入库（已 gitignore）。

---

## 8. 风险与缓解

| 风险 | 缓解 |
|---|---|
| protobuf 版本分裂（3 套） | eCAL 模式强制用 eCAL protoc 3.11.4；所有 name() 返回值显式 `std::string()` 包裹（§4.6） |
| 196 gencode 与 Python 侧漂移 | 两侧 `.proto` 同源（同 rosidl_adapter_proto），改 `.proto` 后本机重生成；CI 比对 full_name/字段号 |
| C++17 限制（无 `std::expected`/`ranges`） | 错误用 `bool` 返回 + 可选 `std::optional` / 错误码；不引第三方 |
| Reflection 反射性能 | 热点（PointCloud2）走手写 fast path 双层结构（§5.2） |
| db3 无 schema_definition | 本地 `.msg` 索引兜底（§3.1 `MsgFileIndex`），与 Python 同口径 |
| 构建时间增加 ~3 分钟 | 可选开关，默认 16 类型（§5.3） |

---

## 9. 对外接口（建议最终形态）

```cpp
// include/datatools_cpp/transform/generic.hpp
namespace datatools::transform {

// 一句话入口：RawMessage → 动态 Message。false = 不支持/失败（不抛）。
// 内部依次：类型名映射 → new_message_by_name → decode_to_fields → fill_message。
bool convert_generic(const source::RawMessage& in, std::unique_ptr<google::protobuf::Message>& out);

// 注册手写 fast path（现有 PointCloud2/Imu 转换器接入为优先路径）。
void register_fast_path(std::string_view proto_full_name, FastPathFn fn);

}  // namespace datatools::transform
```

调用方（数据源层）只需把现有"手写 convert"分支替换为 `convert_generic`，
后端发布路径（`pack_proto` → publish）零改动。
