// datatools_cpp — ROS msg 定义解析（ros2msg / ros1msg）+ 本地 .msg 索引。
//
// 对应 Python 端 datatools/transform/rosmsg_defs.py（设计文档 docs/CPP_DESIGN.md §3.1）。
// 把 .msg 定义文本解析成字段树，供通用 CDR/ROS1 解码器驱动字节布局。
//
// 必须带过来的三个语法陷阱（与 Python _parse_lines 一致，踩过的坑）：
//   1. 默认值在第三列：`float64 x 0` —— 第三列 0 是默认值，不是字段名的一部分。
//   2. `=` 不一定表示常量：`uint8[<=3] x` 含 `=` 但它是定长数组上界。
//      必须用常量正则（TYPE NAME=VALUE，整行只有一个紧跟标识符的 =）区分，
//      不能靠 `"=" in line` 判断。
//   3. builtin_interfaces/msg/Time、Duration 必须内置 —— 本地 msg_from_ros2/
//      没有这俩，但几乎所有类型经 Header.stamp 递归依赖它。
//
// 定义来源（对齐 Python resolve_type）：
//   * 容器内嵌 schema_definition（MCAP ros2msg / ROS1 拼接格式）优先；
//   * db3 等无定义场景用本地 proto/interfaces/msg_from_ros2/ 索引兜底。
//
// 用法:
//     #include <datatools_cpp/transform/generic/rosmsg_defs.hpp>
//     datatools::transform::rosmsg::TypeTree tree;
//     if (rosmsg::resolve_type("sensor_msgs/msg/Imu", schema_text, tree)) {
//         // tree.defs["sensor_msgs/msg/Imu"] 是根字段列表
//     }

#ifndef DATATOOLS_CPP_TRANSFORM_GENERIC_ROSMSG_DEFS_HPP
#define DATATOOLS_CPP_TRANSFORM_GENERIC_ROSMSG_DEFS_HPP

#include <map>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "datatools_cpp/export.hpp"

namespace datatools {
namespace transform {
namespace rosmsg {

/// 一个字段（或常量）的类型描述。与 Python RosMsgField 对齐。
struct Field {
    std::string name;        // 字段名（默认值第三列不在此）
    std::string base;        // 标量原名（"float64"）或原始消息引用（"Header" / "geometry_msgs/Vector3"）
    bool is_array = false;
    int array_len = -1;      // -1 = 变长/有界（vector）；>=0 = 定长数组长度
    bool is_constant = false;
    std::string constant;    // 常量值（仅 is_constant 时有效）
};

/// 是否标量（bool..float64 + string，对齐 Python _SCALARS）。
/// 注意 time/duration **不是**标量（ROS1 特有原语，走独立解码分支）。
DATATOOLS_CPP_API bool is_scalar_type(std::string_view type);

/// 是否消息类型（非标量、非 time/duration、非常量），对齐 Python is_message。
DATATOOLS_CPP_API bool is_message_type(std::string_view type);

/// 是否 ROS1 的 time/duration 原语（ROS2 用 builtin_interfaces/msg/Time，不是原语）。
DATATOOLS_CPP_API bool is_time_type(std::string_view type);

/// 一条消息的完整字段描述。
struct MessageType {
    std::string full_name;   // "sensor_msgs/msg/Imu"
    std::string pkg;         // "sensor_msgs"
    std::string msg;         // "Imu"
    std::vector<Field> fields;

    const Field* find(std::string_view name) const;
};

/// 一个根类型及其全部依赖的定义集合（与 Python TypeTree 对齐）。
struct TypeTree {
    std::string root;                              // 规范化根类型名
    std::map<std::string, MessageType> defs;       // 规范化类型名 → 字段定义
};

/// 把定义里的类型引用规范化成 `<pkg>/msg/<Type>`（对齐 Python normalize_ref）。
///   Header → std_msgs/msg/Header；Time/Duration → builtin_interfaces/msg/X；
///   sensor_msgs/Imu → sensor_msgs/msg/Imu；标量原样返回。
DATATOOLS_CPP_API std::string normalize_ref(std::string_view base,
                                             std::string_view cur_pkg = "");

/// `nav_msgs/msg/Odometry` → `nav_msgs`。
DATATOOLS_CPP_API std::string type_to_pkg(std::string_view type_name);

/// 规范化 schema_name（对齐 Python proto_fds.normalize_schema_name）：
///   sensor_msgs/Imu → sensor_msgs/msg/Imu；带斜杠的原样去首尾斜杠。
DATATOOLS_CPP_API std::string normalize_schema_name(std::string_view schema_name);

/// 由规范类型名推出 proto full name（§2.2 [1]）：
///   sensor_msgs/msg/Imu → sensor_msgs.msg.pb.Imu（package + .pb + message）。
/// 非法（非三段式）返回空串。
DATATOOLS_CPP_API std::string proto_full_name(std::string_view canonical_type);

/// proto full name → ROS2 规范类型名（proto_full_name() 的逆运算）：
///   "sensor_msgs.msg.pb.Imu" → "sensor_msgs/msg/Imu"。
/// 非法（无 .pb. 段 / 末段不是 msg / 类型名为空）返回空串。
DATATOOLS_CPP_API std::string canonical_type(std::string_view proto_full_name_str);

/// 标量基类型 → (对齐, 尺寸)（ROS2 / ROS1 同口径）。
/// CDR 编解码两端共用这张表 —— 两处各写一份迟早漂移。
DATATOOLS_CPP_API std::pair<int, int> scalar_layout(std::string_view type);

/// 解析单条 .msg 文本 → MessageType（full_name 传入）。常量与字段分离存放。
/// 要带两个陷阱：默认值第三列、`=` 不一定是常量。
DATATOOLS_CPP_API MessageType parse_msg_text(std::string_view text,
                                             std::string_view full_name);

/// 按 ROS1 拼接格式 / ROS2 扁平格式切分定义文本。
/// 返回 [(段名或空, 行), ...]，第一段是主消息（段名为空），仅保留非空段。
DATATOOLS_CPP_API std::vector<std::pair<std::string, std::vector<std::string>>>
split_definition_sections(std::string_view text);

/// 本地 .msg 索引（对齐 Python MsgFileIndex）；db3 等无 schema_definition 时兜底。
///
/// 根目录解析顺序（第一个命中生效）：
///   1. 环境变量 DATATOOLS_MSG_ROOT
///   2. 从当前工作目录向上查找 proto/interfaces/msg_from_ros2
/// 非法/缺失时索引为空（lookup 返回 nullptr），调用方应明确报错。
class DATATOOLS_CPP_API MsgFileIndex {
public:
    /// 进程级共享实例（懒加载一次，线程不安全——与 Python 一致，主循环单线程用）。
    static MsgFileIndex& instance();

    /// 从根目录加载全部 .msg（幂等；根目录无效则索引为空）。
    void load(const std::string& root);

    /// 规范类型名 → 字段定义；未收录返回 nullptr。
    const MessageType* lookup(std::string_view type_full_name);

    /// 已加载的类型数（含内置 Time/Duration）。
    size_t size() const { return defs_.size(); }

    /// 当前生效的根目录（load 后有效，未加载返回空）。
    const std::string& root() const { return root_; }

private:
    std::string root_;
    std::map<std::string, MessageType> defs_;
    bool loaded_ = false;
};

/// 解析根类型并递归拉取全部依赖定义（对齐 Python resolve_type）。
///
/// @param root_type          规范类型名，如 "nav_msgs/msg/Odometry"
/// @param inline_definition  容器内嵌定义文本（MCAP schema / ROS1 拼接格式），
///                           无（db3）传空
/// @param out                成功时输出类型树（含依赖闭包）
/// @return true 成功；false 根类型连本地索引里都找不到（调用方应跳过该 topic）
DATATOOLS_CPP_API bool resolve_type(std::string_view root_type,
                                    std::string_view inline_definition,
                                    TypeTree& out);

}  // namespace rosmsg
}  // namespace transform
}  // namespace datatools

#endif  // DATATOOLS_CPP_TRANSFORM_GENERIC_ROSMSG_DEFS_HPP
