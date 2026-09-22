// datatools_cpp — 内部工具：LZ4 Frame 解压。
//
// MCAP 的 chunk 压缩 "lz4" 与 ROS1 bag 的 chunk 压缩 "lz4" 都使用 **LZ4 Frame**
// 格式（与 Python 端 lz4.frame / rosbags 的实现一致），这里封装 lz4frame.h。
//
// 依赖：xmake 包 lz4（提供 lz4frame.h + liblz4）。

#ifndef DATATOOLS_CPP_SRC_SOURCE_LZ4_UTIL_HPP
#define DATATOOLS_CPP_SRC_SOURCE_LZ4_UTIL_HPP

#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include <lz4frame.h>

namespace datatools {
namespace source {
namespace detail_lz4 {

/// 解压一个 LZ4 Frame 数据块。
///
/// @param src       压缩数据
/// @param size      压缩数据字节数
/// @param hint_size 预期解压后大小（0 = 未知，按输入 4 倍起步并动态扩容）
/// @return 解压结果；格式错误抛 std::runtime_error
inline std::vector<uint8_t> decompress_frame(const uint8_t* src, size_t size,
                                             size_t hint_size = 0) {
    if (src == nullptr || size == 0) {
        return {};
    }
    LZ4F_dctx* dctx = nullptr;
    const size_t ctx_rc = LZ4F_createDecompressionContext(&dctx, LZ4F_VERSION);
    if (LZ4F_isError(ctx_rc)) {
        throw std::runtime_error(std::string("LZ4F_createDecompressionContext: ") +
                                 LZ4F_getErrorName(ctx_rc));
    }

    std::vector<uint8_t> out(hint_size > 0 ? hint_size
                                           : std::max<size_t>(size * 4, 64 * 1024));
    size_t out_pos = 0;
    size_t src_pos = 0;
    size_t hint = 1;  // 非 0 = 还有数据要解

    try {
        while (hint != 0 && src_pos < size) {
            if (out_pos == out.size()) {
                out.resize(out.size() * 2);
            }
            size_t dst_cap = out.size() - out_pos;
            size_t src_cap = size - src_pos;
            hint = LZ4F_decompress(dctx, out.data() + out_pos, &dst_cap,
                                   src + src_pos, &src_cap, nullptr);
            if (LZ4F_isError(hint)) {
                throw std::runtime_error(std::string("LZ4F_decompress: ") +
                                         LZ4F_getErrorName(hint));
            }
            out_pos += dst_cap;
            src_pos += src_cap;
        }
    } catch (...) {
        LZ4F_freeDecompressionContext(dctx);
        throw;
    }
    LZ4F_freeDecompressionContext(dctx);
    out.resize(out_pos);
    return out;
}

}  // namespace detail_lz4
}  // namespace source
}  // namespace datatools

#endif  // DATATOOLS_CPP_SRC_SOURCE_LZ4_UTIL_HPP
