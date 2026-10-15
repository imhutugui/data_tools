// datatools_cpp — ROS msg 定义解析实现（对齐 Python datatools/transform/rosmsg_defs.py）。
//
// 三个必须带过来的语法陷阱（见头文件）：默认值第三列、`=` 不一定是常量、
// builtin Time/Duration 内置兜底。

#include "datatools_cpp/transform/generic/rosmsg_defs.hpp"

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace datatools {
namespace transform {
namespace rosmsg {

namespace {

namespace fs = std::filesystem;

// ROS2 基本类型 → 是否标量（对齐 Python _SCALARS = _PRIMITIVE_SIZES | {"string"}）
bool scalar_set(const std::string& t) {
    static const char* kScalars[] = {
        "bool", "byte", "char",
        "int8", "uint8", "int16", "uint16", "int32", "uint32", "int64", "uint64",
        "float32", "float64", "string",
    };
    for (const char* s : kScalars) {
        if (t == s) return true;
    }
    return false;
}

bool time_type_set(const std::string& t) {
    return t == "time" || t == "duration";
}

// 去掉首尾空白（Python str.strip()）
std::string strip(std::string_view s) {
    size_t b = 0, e = s.size();
    while (b < e && (s[b] == ' ' || s[b] == '\t' || s[b] == '\r' || s[b] == '\n')) ++b;
    while (e > b && (s[e - 1] == ' ' || s[e - 1] == '\t' || s[e - 1] == '\r' || s[e - 1] == '\n')) --e;
    return std::string(s.substr(b, e - b));
}

// `float64[9]` → ("float64", true, 9)；`Pose[]` → ("Pose", true, -1)；
// `uint8[<=3]` → ("uint8", true, -1)（有界 = 变长读法）。
void split_type(const std::string& type_str, std::string& base, bool& is_array,
                int& array_len) {
    base = type_str;
    is_array = false;
    array_len = -1;
    size_t lb = type_str.find('[');
    if (lb == std::string::npos) {
        base = strip(type_str);
        return;
    }
    size_t rb = type_str.rfind(']');
    std::string inside = strip(std::string_view(type_str).substr(
        lb + 1, (rb == std::string::npos ? type_str.size() : rb) - lb - 1));
    base = strip(std::string_view(type_str).substr(0, lb));
    is_array = true;
    if (inside.empty() || inside.rfind("<=", 0) == 0) {
        array_len = -1;  // 变长 / 有界变长
        return;
    }
    try {
        array_len = std::stoi(inside);
    } catch (...) {
        array_len = -1;
    }
}

// 常量行判定（对齐 Python _CONST_RE）：
//   ^\s*(\S+)\s+([A-Za-z_]\w*)\s*=\s*(.*?)\s*$
// 关键：`=` 必须紧跟在标识符后面，`uint8[<=3] x` 含 `=` 但不是常量。
bool match_const(const std::string& line, std::string& type_out,
                 std::string& name_out, std::string& value_out) {
    size_t i = 0;
    const size_t n = line.size();
    auto skip_ws = [&] {
        while (i < n && (line[i] == ' ' || line[i] == '\t')) ++i;
    };
    skip_ws();
    size_t t0 = i;
    while (i < n && line[i] != ' ' && line[i] != '\t') ++i;  // \S+
    if (i == t0 || i >= n) return false;
    type_out = line.substr(t0, i - t0);
    if (i == n || (line[i] != ' ' && line[i] != '\t')) return false;  // \s+
    skip_ws();
    size_t n0 = i;
    if (i >= n) return false;
    if (!(line[i] == '_' || (line[i] >= 'A' && line[i] <= 'Z') ||
          (line[i] >= 'a' && line[i] <= 'z'))) {
        return false;
    }
    ++i;
    while (i < n && (line[i] == '_' || (line[i] >= 'A' && line[i] <= 'Z') ||
                     (line[i] >= 'a' && line[i] <= 'z') ||
                     (line[i] >= '0' && line[i] <= '9'))) {
        ++i;
    }
    if (i == n0) return false;
    name_out = line.substr(n0, i - n0);
    skip_ws();
    if (i >= n || line[i] != '=') return false;
    ++i;
    value_out = strip(std::string_view(line).substr(i));
    return true;
}

// builtin Time/Duration 内置事实（本地 msg_from_ros2/ 缺这俩，但递归依赖必需）。
MessageType builtin_time(const std::string& full) {
    MessageType mt;
    mt.full_name = full;
    mt.pkg = "builtin_interfaces";
    mt.msg = (full.rfind("Duration") != std::string::npos) ? "Duration" : "Time";
    mt.fields.push_back({"sec", "int32", false, -1, false, ""});
    mt.fields.push_back({"nanosec", "uint32", false, -1, false, ""});
    return mt;
}

// 单段定义文本 → 字段列表（对齐 Python _parse_lines）。
std::vector<Field> parse_lines(const std::vector<std::string>& lines) {
    std::vector<Field> out;
    for (const std::string& raw : lines) {
        // 去注释
        size_t hash = raw.find('#');
        std::string line = strip(std::string_view(raw).substr(
            0, hash == std::string::npos ? raw.size() : hash));
        if (line.empty()) continue;

        // 陷阱 2：常量判定（必须用 "=" 紧跟标识符的规则）
        std::string ctype, cname, cvalue;
        if (match_const(line, ctype, cname, cvalue)) {
            std::string cbase;
            bool carr = false;
            int clen = -1;
            split_type(ctype, cbase, carr, clen);
            Field f;
            f.name = cname;
            f.base = cbase;
            f.is_array = carr;
            f.array_len = clen;
            f.is_constant = true;
            f.constant = cvalue;
            out.push_back(std::move(f));
            continue;
        }

        // 字段行：空白分列，第一列类型、第二列字段名、第三列起是默认值（忽略）
        std::istringstream ss(line);
        std::string tcol, ncol;
        if (!(ss >> tcol >> ncol)) continue;  // len(parts) < 2 → 跳过

        std::string base;
        bool is_array = false;
        int array_len = -1;
        split_type(tcol, base, is_array, array_len);
        // 有界字符串 `string<=10 name` → 等价普通 string
        if (base.rfind("string<", 0) == 0) base = "string";

        Field f;
        f.name = ncol;  // 陷阱 1：第三列默认值不属于字段名
        f.base = base;
        f.is_array = is_array;
        f.array_len = array_len;
        out.push_back(std::move(f));
    }
    return out;
}

}  // namespace

// ------------------------------------------------------------------
// 类型名工具
// ------------------------------------------------------------------

bool is_scalar_type(std::string_view type) {
    return scalar_set(std::string(type));
}

bool is_message_type(std::string_view type) {
    std::string t(type);
    return !scalar_set(t) && !time_type_set(t);
}

bool is_time_type(std::string_view type) {
    return time_type_set(std::string(type));
}

std::string normalize_ref(std::string_view base, std::string_view cur_pkg) {
    std::string b(base);
    if (scalar_set(b) || time_type_set(b)) return b;
    if (b == "Header") return "std_msgs/msg/Header";
    if (b == "Time" || b == "Duration") return "builtin_interfaces/msg/" + b;
    if (b.rfind("builtin_interfaces/", 0) == 0 && b.find("/msg/") == std::string::npos) {
        return "builtin_interfaces/msg/" + b.substr(std::string("builtin_interfaces/").size());
    }
    if (b.find("/msg/") != std::string::npos) return b;
    size_t slash = b.find('/');
    if (slash != std::string::npos) {
        return b.substr(0, slash) + "/msg/" + b.substr(slash + 1);
    }
    if (!cur_pkg.empty()) return std::string(cur_pkg) + "/msg/" + b;
    return b;
}

std::string type_to_pkg(std::string_view type_name) {
    size_t slash = type_name.find('/');
    return slash == std::string::npos ? std::string()
                                      : std::string(type_name.substr(0, slash));
}

std::string normalize_schema_name(std::string_view schema_name) {
    if (schema_name.empty()) return "";
    std::string name(schema_name);
    // 去首尾斜杠
    while (!name.empty() && name.front() == '/') name.erase(name.begin());
    while (!name.empty() && name.back() == '/') name.pop_back();
    std::vector<std::string> parts;
    std::string cur;
    for (char c : name) {
        if (c == '/') {
            if (!cur.empty()) parts.push_back(cur);
            cur.clear();
        } else {
            cur.push_back(c);
        }
    }
    if (!cur.empty()) parts.push_back(cur);
    if (parts.size() == 3) {
        if (parts[1] == "msg") return name;
        return name;
    }
    if (parts.size() == 2) return parts[0] + "/msg/" + parts[1];
    return name;
}

std::string proto_full_name(std::string_view canonical_type) {
    std::string s(canonical_type);
    // <pkg>/<kind>/<Type> → <pkg>.<kind>.pb.<Type>
    size_t s1 = s.find('/');
    if (s1 == std::string::npos) return "";
    size_t s2 = s.find('/', s1 + 1);
    if (s2 == std::string::npos) return "";
    std::string pkg = s.substr(0, s1);
    std::string kind = s.substr(s1 + 1, s2 - s1 - 1);
    std::string type = s.substr(s2 + 1);
    if (pkg.empty() || kind.empty() || type.empty()) return "";
    return pkg + "." + kind + ".pb." + type;
}

std::string canonical_type(std::string_view proto_full_name_str) {
    std::string s(proto_full_name_str);
    // <pkg...>.<kind>.pb.<Type> → <pkg>/<kind>/<Type>（kind 必须是 msg）
    size_t p = s.rfind(".pb.");
    if (p == std::string::npos) return "";
    std::string pkg = s.substr(0, p);
    std::string type = s.substr(p + 4);
    if (pkg.empty() || type.empty()) return "";
    for (char& c : pkg) {
        if (c == '.') c = '/';
    }
    if (pkg.size() < 4 || pkg.compare(pkg.size() - 4, 4, "/msg") != 0) return "";
    return pkg + "/" + type;
}

std::pair<int, int> scalar_layout(std::string_view t) {
    if (t == "bool" || t == "byte" || t == "char" ||
        t == "int8" || t == "uint8")  return {1, 1};
    if (t == "int16" || t == "uint16") return {2, 2};
    if (t == "int32" || t == "uint32" || t == "float32") return {4, 4};
    if (t == "int64" || t == "uint64" || t == "float64") return {8, 8};
    return {1, 1};  // 未知 → 保守 1 字节
}

// ------------------------------------------------------------------
// 单条 .msg 文本解析
// ------------------------------------------------------------------

MessageType parse_msg_text(std::string_view text, std::string_view full_name) {
    MessageType mt;
    mt.full_name = std::string(full_name);
    mt.pkg = type_to_pkg(mt.full_name);
    size_t last = mt.full_name.rfind('/');
    mt.msg = last == std::string::npos ? mt.full_name : mt.full_name.substr(last + 1);

    std::vector<std::string> lines;
    size_t pos = 0;
    while (pos <= text.size()) {
        size_t nl = text.find('\n', pos);
        if (nl == std::string_view::npos) {
            lines.emplace_back(text.substr(pos));
            break;
        }
        lines.emplace_back(text.substr(pos, nl - pos));
        pos = nl + 1;
    }
    mt.fields = parse_lines(lines);
    return mt;
}

const Field* MessageType::find(std::string_view name) const {
    for (const Field& f : fields) {
        if (f.name == name) return &f;
    }
    return nullptr;
}

std::vector<std::pair<std::string, std::vector<std::string>>>
split_definition_sections(std::string_view text) {
    std::vector<std::pair<std::string, std::vector<std::string>>> sections;
    std::string cur_name;  // 空 = 主消息段
    bool has_name = false;
    std::vector<std::string> cur_lines;
    bool cur_has_lines = false;

    auto flush = [&] {
        if (cur_has_lines) sections.emplace_back(has_name ? cur_name : "", cur_lines);
        cur_lines.clear();
        cur_has_lines = false;
        has_name = false;
        cur_name.clear();
    };

    size_t pos = 0;
    while (pos <= text.size()) {
        size_t nl = text.find('\n', pos);
        std::string raw(text.substr(
            pos, nl == std::string_view::npos ? std::string_view::npos : nl - pos));
        // 去掉 \r
        if (!raw.empty() && raw.back() == '\r') raw.pop_back();
        std::string stripped = strip(raw);

        // ===== 分隔线（全等号）
        bool sep = !stripped.empty();
        for (char c : stripped) {
            if (c != '=') {
                sep = false;
                break;
            }
        }
        if (sep) {
            flush();
            if (nl == std::string_view::npos) break;
            pos = nl + 1;
            continue;
        }
        // MSG: pkg/Type 段头
        if (stripped.rfind("MSG:", 0) == 0) {
            flush();
            std::string rest = strip(std::string_view(stripped).substr(4));
            if (!rest.empty()) {
                cur_name = rest;
                has_name = true;
            }
            if (nl == std::string_view::npos) break;
            pos = nl + 1;
            continue;
        }
        cur_lines.push_back(raw);
        cur_has_lines = true;
        if (nl == std::string_view::npos) break;
        pos = nl + 1;
    }
    flush();
    return sections;
}

// ------------------------------------------------------------------
// 本地 .msg 索引
// ------------------------------------------------------------------

MsgFileIndex& MsgFileIndex::instance() {
    static MsgFileIndex idx;
    if (!idx.loaded_) {
        std::string root;
        if (const char* env = std::getenv("DATATOOLS_MSG_ROOT")) {
            if (env[0] != '\0') root = env;
        }
        if (root.empty()) {
            // 从 cwd 向上找 proto/interfaces/msg_from_ros2
            std::error_code ec;
            fs::path p = fs::current_path(ec);
            // 每层用**独立**的 error_code：is_directory() 对"候选不存在"会把 ec
            // 置成 ENOENT，若与循环条件共用同一个 ec，第一次落空就 break，
            // 从子目录（如 datatools_cpp/）运行时永远走不到仓库根 —— 实测
            // test_generic / test_proto_to_cdr 的类型解析全挂就是这个原因。
            while (!ec && !p.empty()) {
                fs::path cand = p / "proto" / "interfaces" / "msg_from_ros2";
                std::error_code dec;
                if (fs::is_directory(cand, dec)) {
                    root = cand.string();
                    break;
                }
                fs::path parent = p.parent_path();
                if (parent == p) break;
                p = parent;
            }
        }
        // 即便 root 为空也走 load()：保证内置 Time/Duration 注入。
        idx.load(root);
    }
    return idx;
}

void MsgFileIndex::load(const std::string& root) {
    if (loaded_) return;
    loaded_ = true;
    root_ = root;
    std::error_code ec;

    // 内置 Time/Duration 无条件注入（陷阱 3）：即便根目录无效也必须可解析，
    // 否则几乎所有类型经 Header.stamp 的递归第一步就断。
    auto inject_builtins = [&] {
        if (!defs_.count("builtin_interfaces/msg/Time")) {
            defs_["builtin_interfaces/msg/Time"] =
                builtin_time("builtin_interfaces/msg/Time");
        }
        if (!defs_.count("builtin_interfaces/msg/Duration")) {
            defs_["builtin_interfaces/msg/Duration"] =
                builtin_time("builtin_interfaces/msg/Duration");
        }
    };
    inject_builtins();

    if (!fs::is_directory(root, ec)) return;

    // 目录形如 .../common_interfaces/nav_msgs/msg/Odometry.msg：
    // 只认以 "msg" 结尾的目录，取其父目录名作包名（对齐 Python walk 逻辑）。
    for (auto it = fs::recursive_directory_iterator(
             root, fs::directory_options::skip_permission_denied, ec);
         !ec && it != fs::recursive_directory_iterator(); it.increment(ec)) {
        if (!it->is_directory()) continue;
        if (it->path().filename() != "msg") continue;
        std::string pkg = it->path().parent_path().filename().string();
        for (auto fit = fs::directory_iterator(it->path(), ec);
             !ec && fit != fs::directory_iterator(); fit.increment(ec)) {
            if (!fit->is_regular_file()) continue;
            if (fit->path().extension() != ".msg") continue;
            std::string typ = fit->path().stem().string();
            std::string full = pkg + "/msg/" + typ;
            if (defs_.count(full)) continue;  // 首见优先
            std::ifstream in(fit->path(), std::ios::binary);
            if (!in) continue;
            std::stringstream ss;
            ss << in.rdbuf();
            defs_[full] = parse_msg_text(ss.str(), full);
        }
    }

    // 文件索引里若已含 builtin 则保留文件定义（setdefault 语义，注入已在前）。
}

const MessageType* MsgFileIndex::lookup(std::string_view type_full_name) {
    auto it = defs_.find(std::string(type_full_name));
    return it == defs_.end() ? nullptr : &it->second;
}

// ------------------------------------------------------------------
// 完整类型树解析（对齐 Python resolve_type）
// ------------------------------------------------------------------

namespace {

// 把内联定义文本解析进 defs（对齐 Python _parse_inline）。
void parse_inline(const std::string& text, const std::string& root_type,
                  std::map<std::string, MessageType>& defs) {
    auto sections = split_definition_sections(text);
    if (sections.empty()) return;

    for (size_t i = 0; i < sections.size(); ++i) {
        const std::string& name = sections[i].first;
        std::string canonical;
        if (name.empty()) {
            if (i != 0) continue;  // 只有第一段无名段算主消息
            canonical = root_type;
        } else {
            canonical = normalize_ref(name);
        }
        if (canonical.empty()) continue;
        defs[canonical] = parse_msg_text(
            [&] {
                std::string joined;
                for (const auto& l : sections[i].second) {
                    joined += l;
                    joined += '\n';
                }
                return joined;
            }(),
            canonical);
    }

    if (defs.count(root_type)) return;
    // ROS2 扁平格式兜底：第一段无名即主消息（split 已按此处理，此处对齐 Python 分支）
    const std::string& first_name = sections[0].first;
    if (first_name.empty()) {
        std::string joined;
        for (const auto& l : sections[0].second) {
            joined += l;
            joined += '\n';
        }
        defs[root_type] = parse_msg_text(joined, root_type);
    }
}

}  // namespace

bool resolve_type(std::string_view root_type, std::string_view inline_definition,
                  TypeTree& out) {
    const std::string canonical = normalize_ref(root_type);
    if (canonical.empty()) return false;
    MsgFileIndex& idx = MsgFileIndex::instance();

    std::map<std::string, MessageType> defs;
    if (!inline_definition.empty()) {
        parse_inline(std::string(inline_definition), canonical, defs);
    }

    if (!defs.count(canonical)) {
        // PARTIAL: 依赖本地 .msg 仓库
        const MessageType* local = idx.lookup(canonical);
        if (local == nullptr) return false;
        defs[canonical] = *local;
    }

    // BFS 依赖闭包（guard 防自引用，ROS msg 不允许递归但坏数据要挡住）
    std::vector<std::string> queue{canonical};
    std::vector<std::string> seen{canonical};
    size_t guard = 0;
    auto already_seen = [&](const std::string& s) {
        for (const auto& v : seen) {
            if (v == s) return true;
        }
        return false;
    };
    while (!queue.empty() && guard < 512) {
        ++guard;
        std::string cur = queue.front();
        queue.erase(queue.begin());
        std::string cur_pkg = type_to_pkg(cur);
        auto dit = defs.find(cur);
        if (dit == defs.end()) continue;
        for (const Field& f : dit->second.fields) {
            if (f.is_constant || !is_message_type(f.base)) continue;
            std::string dep = normalize_ref(f.base, cur_pkg);
            if (dep.empty() || already_seen(dep)) continue;
            seen.push_back(dep);
            if (defs.count(dep)) {
                queue.push_back(dep);
                continue;
            }
            const MessageType* subs = nullptr;
            if (!inline_definition.empty()) {
                auto iit = defs.find(dep);
                if (iit != defs.end()) subs = &iit->second;
            }
            if (subs == nullptr) subs = idx.lookup(dep);
            if (subs == nullptr) {
                // 内置 Time/Duration 兜底（陷阱 3：即便索引缺失也必须可解析）
                if (dep == "builtin_interfaces/msg/Time" ||
                    dep == "builtin_interfaces/msg/Duration") {
                    defs[dep] = builtin_time(dep);
                    queue.push_back(dep);
                    continue;
                }
                // 依赖缺失 → 放弃整棵树（宁可不转也不错位：
                // 后续字段的偏移量会全错）
                return false;
            }
            defs[dep] = *subs;
            queue.push_back(dep);
        }
    }

    out.root = canonical;
    out.defs = std::move(defs);
    return true;
}

}  // namespace rosmsg
}  // namespace transform
}  // namespace datatools
