// datatools_cpp — 内部工具：zstd 解压（可选依赖）。
//
// MCAP 的 chunk 压缩 "zstd" 就是一整个 zstd frame。这里用 streaming API 解，
// 因为 frame 头里的 content size 可能是"未知"（流式压缩出来的 mcap 常见），
// 不能只靠 ZSTD_getFrameContentSize 一次性分配。
//
// 依赖：xmake 包 zstd。**只在 --zstd=y 时编译进来**（DATATOOLS_CPP_HAS_ZSTD），
// 原因见 xmake.lua：zstd 是新引入的可选依赖，默认关闭可以让没有该包的
// 环境（如离线沙箱）照常构建，只是遇到 zstd chunk 会报一条带指引的错误。

#ifndef DATATOOLS_CPP_SRC_SOURCE_ZSTD_UTIL_HPP
#define DATATOOLS_CPP_SRC_SOURCE_ZSTD_UTIL_HPP

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef DATATOOLS_CPP_HAS_ZSTD
#include <zstd.h>
#endif

namespace datatools {
namespace source {
namespace detail_zstd {

#ifdef DATATOOLS_CPP_HAS_ZSTD

/// 解压一个 zstd frame。
///
/// @param src       压缩数据
/// @param size      压缩数据字节数
/// @param hint_size 预期解压后大小（0 = 未知，按输入 4 倍起步并动态扩容）
/// @return 解压结果；格式错误抛 std::runtime_error
inline std::vector<uint8_t> decompress(const uint8_t* src, size_t size,
                                       size_t hint_size = 0) {
    if (src == nullptr || size == 0) {
        return {};
    }

    // frame 头里写了 content size 就直接用；未知/出错则退回到启发式容量。
    size_t cap = hint_size;
    if (cap == 0) {
        const unsigned long long declared =
            ZSTD_getFrameContentSize(src, size);
        if (declared != ZSTD_CONTENTSIZE_UNKNOWN &&
            declared != ZSTD_CONTENTSIZE_ERROR) {
            cap = static_cast<size_t>(declared);
        }
    }
    if (cap == 0) {
        cap = size * 4;
    }
    if (cap < 64 * 1024) {
        cap = 64 * 1024;
    }

    ZSTD_DStream* dstream = ZSTD_createDStream();
    if (dstream == nullptr) {
        throw std::runtime_error("ZSTD_createDStream: 创建失败（内存不足？）");
    }
    const size_t init_rc = ZSTD_initDStream(dstream);
    if (ZSTD_isError(init_rc)) {
        ZSTD_freeDStream(dstream);
        throw std::runtime_error(std::string("ZSTD_initDStream: ") +
                                 ZSTD_getErrorName(init_rc));
    }

    std::vector<uint8_t> out(cap);
    size_t out_pos = 0;
    ZSTD_inBuffer in{src, size, 0};

    try {
        while (in.pos < in.size) {
            if (out_pos == out.size()) {
                out.resize(out.size() * 2);
            }
            ZSTD_outBuffer ob{out.data() + out_pos, out.size() - out_pos, 0};
            const size_t rc = ZSTD_decompressStream(dstream, &ob, &in);
            if (ZSTD_isError(rc)) {
                throw std::runtime_error(std::string("ZSTD_decompressStream: ") +
                                         ZSTD_getErrorName(rc));
            }
            out_pos += ob.pos;
            // rc == 0 表示这个 frame 解完了；还有剩余输入说明是多 frame 拼接
            if (rc == 0 && in.pos < in.size) {
                ZSTD_initDStream(dstream);  // 准备下一个 frame
            }
        }
    } catch (...) {
        ZSTD_freeDStream(dstream);
        throw;
    }
    ZSTD_freeDStream(dstream);
    out.resize(out_pos);
    return out;
}

#endif  // DATATOOLS_CPP_HAS_ZSTD

}  // namespace detail_zstd
}  // namespace source
}  // namespace datatools

#endif  // DATATOOLS_CPP_SRC_SOURCE_ZSTD_UTIL_HPP
