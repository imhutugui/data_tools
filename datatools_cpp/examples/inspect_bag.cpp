// datatools_cpp — 容器话题探查 CLI（D-1 `list --json` 的 C++ 等价物）。
//
// 参考实现：Python datatools/cli.py::_cmd_list_json。slam_common 侧
// (playback_manager.cpp::inspectWorker) 目前 spawn Python `datatools list --json`
// 拿探查结果；本 CLI 让它脱离 Python 依赖 —— 把 spawn 目标换成
// `datatools_inspect <file>` 即可，输出语义完全一致（无需 list/--json 前缀，
// 程序本体就是 inspect，没有其它模式）。
//
// 契约（D-1 硬约束，字段名不得改动）：
//   * stdout 只打**一个** JSON 对象：
//       {"file": "...", "duration_ns": int|null,
//        "topics": [{"name","schema","count","hz"?}]}
//   * duration/hz 拿不到给 null / 省略键，不臆造。
//   * 只读容器索引/统计，不解码载荷。
//   * 任何旁白（错误、用法）一律走 stderr，退出码非 0。
//
// 用法::
//
//     datatools_inspect <file.bag|.db3|.mcap> [--filter STR]

#include <datatools_cpp/source/inspect.hpp>

#include <cstdio>
#include <cstring>
#include <exception>
#include <string>

int main(int argc, char** argv) {
    std::string file;
    std::string filter;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--filter") {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "error: --filter 需要一个参数\n");
                return 2;
            }
            filter = argv[++i];
        } else if (arg == "--help" || arg == "-h") {
            std::fprintf(stderr, "用法: %s <file.bag|.db3|.mcap> [--filter STR]\n"
                                 "  stdout 输出单个 D-1 JSON 对象（同 Python `datatools list --json`）\n",
                         argv[0]);
            return 0;
        } else if (!arg.empty() && arg[0] == '-' && arg != "-") {
            std::fprintf(stderr, "error: 未知选项: %s\n", arg.c_str());
            return 2;
        } else if (file.empty()) {
            file = arg;
        } else {
            std::fprintf(stderr, "error: 多余参数: %s\n", arg.c_str());
            return 2;
        }
    }
    if (file.empty()) {
        std::fprintf(stderr, "用法: %s <file.bag|.db3|.mcap> [--filter STR]\n", argv[0]);
        return 2;
    }

    try {
        const datatools::source::InspectResult result =
            datatools::source::inspect_file(file, filter);
        const std::string json = datatools::source::inspect_to_d1_json(result);
        std::fwrite(json.data(), 1, json.size(), stdout);
        std::fputc('\n', stdout);
        if (std::fflush(stdout) != 0) {
            std::fprintf(stderr, "error: 写 stdout 失败\n");
            return 1;
        }
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
}
