// datatools_cpp — Step 5 验收红线：与 Python 侧 SerializeToString() 逐字节交叉比对。
//
// 数据源: datatools_cpp/tests/crosscheck_data.tsv（由
// datatools/tests/gen_crosscheck_data.py 从 ZF0701_0.db3 生成）:
//     <schema_name>\t<cdr_bytes_hex>\t<expected_proto_bytes_hex>
//
// 对每行: resolve_type(schema) → proto_full_name → convert_generic →
// SerializeToString()，与 expected 逐字节比对。任何差异 = bug，不放过。
//
// 用法:
//   datatools_cpp_crosscheck_test [tsv_path]
//   缺省 tsv 路径: 从 exe 目录逐级向上找 datatools_cpp/tests/crosscheck_data.tsv
//
// 退出码: 0 全部一致；1 有差异/失败。

#include <datatools_cpp/transform/generic/rosmsg_defs.hpp>
#include <datatools_cpp/transform/generic/cdr_reader.hpp>
#include <datatools_cpp/transform/generic/proto_fill.hpp>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include <google/protobuf/message.h>

namespace {

int g_failed = 0;
long g_total_records = 0;

// ---- hex 工具 ----
std::vector<uint8_t> unhex(const std::string& hex) {
    auto nib = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    };
    std::vector<uint8_t> out;
    out.reserve(hex.size() / 2);
    for (size_t i = 0; i + 1 < hex.size(); i += 2) {
        int hi = nib(hex[i]), lo = nib(hex[i + 1]);
        if (hi < 0 || lo < 0) return {};
        out.push_back(static_cast<uint8_t>((hi << 4) | lo));
    }
    return out;
}

std::string to_hex(const uint8_t* p, size_t n) {
    static const char* d = "0123456789abcdef";
    std::string s;
    s.reserve(n * 2);
    for (size_t i = 0; i < n; ++i) {
        s.push_back(d[p[i] >> 4]);
        s.push_back(d[p[i] & 0xF]);
    }
    return s;
}

// ---- 定位 msg_from_ros2 目录并写入 DATATOOLS_MSG_ROOT（同 test_generic.cpp）----
void setup_msg_root(int argc, char** argv) {
    std::filesystem::path cur = (argc > 0)
        ? std::filesystem::path(argv[0]).parent_path()
        : std::filesystem::current_path();
    while (!cur.empty()) {
        std::filesystem::path cand =
            cur / "proto" / "interfaces" / "msg_from_ros2";
        std::error_code ec;
        if (std::filesystem::is_directory(cand, ec)) {
#ifdef _WIN32
            _putenv_s("DATATOOLS_MSG_ROOT", cand.string().c_str());
#else
            setenv("DATATOOLS_MSG_ROOT", cand.string().c_str(), 1);
#endif
            return;
        }
        std::filesystem::path parent = cur.parent_path();
        if (parent == cur) break;
        cur = parent;
    }
    std::fprintf(stderr, "  WARN: msg_from_ros2 目录未找到，索引解析可能失败\n");
}

// ---- 定位 TSV（缺省从 exe 目录逐级向上找）----
std::filesystem::path find_tsv(int argc, char** argv) {
    if (argc > 1) return argv[1];
    std::filesystem::path cur = (argc > 0)
        ? std::filesystem::path(argv[0]).parent_path()
        : std::filesystem::current_path();
    while (!cur.empty()) {
        std::filesystem::path cand =
            cur / "datatools_cpp" / "tests" / "crosscheck_data.tsv";
        std::error_code ec;
        if (std::filesystem::is_regular_file(cand, ec)) return cand;
        std::filesystem::path parent = cur.parent_path();
        if (parent == cur) break;
        cur = parent;
    }
    return {};
}

// 单条记录比对；返回是否一致。不一致时打印首个差异偏移（限 3 条/类型，防爆屏）。
int g_fail_printed = 0;
bool check_record(const std::string& schema,
                  const std::vector<uint8_t>& cdr,
                  const std::vector<uint8_t>& expected) {
    using namespace datatools::transform;

    rosmsg::TypeTree tree;
    if (!rosmsg::resolve_type(schema, "", tree)) {
        std::fprintf(stderr, "  FAIL [%s]: resolve_type 失败\n", schema.c_str());
        return false;
    }
    std::string pfn = rosmsg::proto_full_name(schema);
    std::unique_ptr<google::protobuf::Message> msg;
    if (!convert_generic(pfn, tree, cdr.data(), cdr.size(), "cdr", msg) || !msg) {
        // ---- 首个失败: 拆三步定位 ----
        if (g_fail_printed == 0) {
            ++g_fail_printed;
            auto m1 = new_message_by_name(pfn);
            std::fprintf(stderr, "  DIAG [%s]: pfn=%s cdr=%zu B\n  "
                         "  step1 new_message_by_name => %s\n",
                         schema.c_str(), pfn.c_str(), cdr.size(),
                         m1 ? "ok" : "NULL");
            FieldValues fv;
            bool dec = decode_to_fields(cdr.data(), cdr.size(), tree, "cdr", fv);
            std::fprintf(stderr, "  step2 decode_to_fields => %s (%zu paths)\n",
                         dec ? "ok" : "FAIL", fv.size());
            if (!dec) {
                for (size_t i = 0; i < fv.size() && i < 200; ++i)
                    std::fprintf(stderr, "    path[%zu]=%s\n", i,
                                 fv[i].dotted_path.c_str());
            } else if (m1) {
                bool fl = fill_message(m1.get(), fv);
                std::fprintf(stderr, "  step3 fill_message => %s\n",
                             fl ? "ok" : "FAIL");
            }
        }
        std::fprintf(stderr, "  FAIL [%s]: convert_generic 失败 (pfn=%s, cdr=%zu B)\n",
                     schema.c_str(), pfn.c_str(), cdr.size());
        return false;
    }
    std::string got = msg->SerializeAsString();

    if (got.size() == expected.size() &&
        std::memcmp(got.data(), expected.data(), got.size()) == 0) {
        return true;
    }

    // 逐字节定位首个差异
    size_t n = std::min(got.size(), expected.size());
    size_t diff = n;
    for (size_t i = 0; i < n; ++i) {
        if (got[i] != expected[i]) { diff = i; break; }
    }
    if (g_fail_printed == 0) {
        ++g_fail_printed;
        // 落盘供 Python 逐字节分析（决定性证据，不再依赖终端 hex 窗口）
        {
            std::ofstream f("crosscheck_got.bin", std::ios::binary);
            f.write(got.data(), (std::streamsize)got.size());
        }
        {
            std::ofstream f("crosscheck_want.bin", std::ios::binary);
            f.write(reinterpret_cast<const char*>(expected.data()),
                    (std::streamsize)expected.size());
        }
        std::ofstream f("crosscheck_fail.txt");
        f << "schema=" << schema << "\npfn=" << pfn << "\n"
          << "got_size=" << got.size() << " want_size=" << expected.size() << "\n"
          << "diff_offset=" << diff << "\n";
        std::fprintf(stderr,
                     "  DIAG [%s]: size got=%zu want=%zu diff@%zu\n"
                     "  已落盘 crosscheck_got.bin / crosscheck_want.bin / crosscheck_fail.txt\n",
                     schema.c_str(), got.size(), expected.size(), diff);
    }
    return false;
}

}  // namespace

int main(int argc, char** argv) {
    setup_msg_root(argc, argv);
    std::filesystem::path tsv = find_tsv(argc, argv);
    if (tsv.empty()) {
        std::fprintf(stderr, "ERROR: crosscheck_data.tsv 未找到（可传 argv[1] 指定）\n");
        return 2;
    }
    std::printf("[crosscheck] tsv: %s\n", tsv.string().c_str());

    std::ifstream in(tsv);
    if (!in) {
        std::fprintf(stderr, "ERROR: 无法打开 %s\n", tsv.string().c_str());
        return 2;
    }

    std::string line;
    long line_no = 0;
    while (std::getline(in, line)) {
        ++line_no;
        if (line.empty()) continue;
        // 拆三列: schema \t cdr_hex \t expected_hex
        const auto t1 = line.find('\t');
        const auto t2 = (t1 == std::string::npos) ? std::string::npos
                                                  : line.find('\t', t1 + 1);
        if (t1 == std::string::npos || t2 == std::string::npos) {
            std::fprintf(stderr, "  FAIL line %ld: 列数不是 3\n", line_no);
            ++g_failed;
            continue;
        }
        const std::string schema = line.substr(0, t1);
        const std::string cdr_hex = line.substr(t1 + 1, t2 - t1 - 1);
        const std::string exp_hex = line.substr(t2 + 1);

        std::vector<uint8_t> cdr = unhex(cdr_hex);
        std::vector<uint8_t> want = unhex(exp_hex);
        if (cdr.empty() || want.empty()) {
            std::fprintf(stderr, "  FAIL line %ld [%s]: hex 解析失败\n",
                         line_no, schema.c_str());
            ++g_failed;
            continue;
        }
        ++g_total_records;
        if (!check_record(schema, cdr, want)) ++g_failed;
    }

    std::printf("[crosscheck] %s (%ld records, %d failed)\n",
                g_failed == 0 ? "PASS" : "FAIL", g_total_records, g_failed);
    return g_failed == 0 ? 0 : 1;
}
